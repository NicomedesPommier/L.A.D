"""
TerminalConsumer — WebSocket PTY terminal that runs a real bash session
inside the ROS Docker container.

Flow:
  Browser (xterm.js) ↔ WebSocket ↔ TerminalConsumer ↔ PTY ↔ docker exec -it

Linux:   uses pty.fork()  — standard Unix PTY
Windows: uses pywinpty   — Windows ConPTY (same behaviour as Linux PTY)

Both paths provide a real controlling terminal so `docker exec -it` works
and bash behaves normally (prompts, readline, colours, resize).
"""

import asyncio
import json
import os
import queue
import shlex
import signal
import struct
import subprocess
import sys
import threading
import uuid

from asgiref.sync import sync_to_async
from channels.generic.websocket import AsyncWebsocketConsumer

from .models import Canvas
from .qcar import qcar_connection
from .views import DOCKER_CONTAINER, QCAR_CONTAINER, QCAR_ROS_WORKSPACE

_IS_WINDOWS = sys.platform == 'win32'

if _IS_WINDOWS:
    from winpty import PtyProcess
else:
    import fcntl
    import pty
    import select
    import termios


# ── Concurrency cap ───────────────────────────────────────────────────────────
# Each live terminal is a `docker exec -it` bash in the shared ROS container, so
# the number of open terminals is the best proxy for how hard students are loading
# the host. Capping it protects the machine's primary user. Tune via the
# MAX_CONCURRENT_TERMINALS env var; load testing put the safe ceiling at ~10 on the
# dev box (see docs/LOAD_TESTING.md). The counter is process-local — correct for
# the single-process Daphne dev/tunnel setup, but multi-worker ASGI would need a
# shared store (Redis), the same caveat as the Channels layer.
try:
    MAX_CONCURRENT_TERMINALS = max(1, int(os.environ.get("MAX_CONCURRENT_TERMINALS", "10")))
except (TypeError, ValueError):
    MAX_CONCURRENT_TERMINALS = 10

_active_terminals = 0
_terminal_lock = asyncio.Lock()


def active_terminal_count():
    """Live PTY terminal count — read by the analytics system endpoint / monitor."""
    return _active_terminals


class TerminalConsumer(AsyncWebsocketConsumer):

    async def connect(self):
        self.canvas_id = self.scope['url_route']['kwargs']['canvas_id']
        self.master_fd = None       # Unix PTY master fd
        self._pty_pid = None        # Unix child PID
        self._pty_proc = None       # Windows PtyProcess
        self._read_queue = None     # Windows reader queue
        self._running = False
        self._holds_slot = False    # whether we hold a concurrency slot

        # Accept first — calling close() before accept() returns HTTP 403,
        # losing the custom close code and triggering the generic error path.
        await self.accept()

        # ── JWT auth ─────────────────────────────────────────────────────────
        query_string = self.scope.get('query_string', b'').decode()
        token = None
        for param in query_string.split('&'):
            if param.startswith('token='):
                token = param[6:]
                break

        if not token:
            await self.send(text_data='\r\n\x1b[31mNo auth token — please log in again\x1b[0m\r\n')
            await self.close(code=4001)
            return

        try:
            from rest_framework_simplejwt.tokens import AccessToken
            from django.contrib.auth.models import User
            access_token = AccessToken(token)
            user_id = access_token['user_id']
            self.user = await sync_to_async(User.objects.get)(id=user_id)
        except Exception as e:
            await self.send(text_data=f'\r\n\x1b[31mAuthentication failed: {e}\x1b[0m\r\n')
            await self.close(code=4001)
            return

        # ── Canvas ownership ──────────────────────────────────────────────────
        try:
            def _get_canvas():
                c = Canvas.objects.select_related('user').get(
                    id=self.canvas_id, user=self.user
                )
                return c.id, c.user.username, c.connect_to_qcar, qcar_connection(c)

            canvas_id, username, self.connect_to_qcar, self.qcar = await sync_to_async(_get_canvas)()
            self.working_dir = f"/workspaces/{username}/{canvas_id}"
        except Canvas.DoesNotExist:
            await self.send(text_data=f'\r\n\x1b[31mCanvas not found\x1b[0m\r\n')
            await self.close(code=4003)
            return

        # ── Concurrency cap ──────────────────────────────────────────────────
        # Refuse new shells past the cap so a burst of students can't starve the
        # machine's primary user. Checked after auth+ownership so the count only
        # ever reflects shells we actually started.
        if not await self._acquire_slot():
            await self.send(text_data=(
                f'\r\n\x1b[33mServer at capacity '
                f'({MAX_CONCURRENT_TERMINALS} terminals in use).\x1b[0m\r\n'
                'Please try again in a few minutes.\r\n'
            ))
            await self.close(code=4004)
            return

        # ── Start PTY ─────────────────────────────────────────────────────────
        loop = asyncio.get_event_loop()
        try:
            await loop.run_in_executor(None, self._start_pty)
        except Exception as e:
            await self._release_slot()
            await self.send(text_data=(
                f'\r\n\x1b[31mFailed to start terminal: {e}\x1b[0m\r\n'
                f'Make sure Docker container "{DOCKER_CONTAINER}" is running.\r\n'
            ))
            await self.close(code=4002)
            return

        self._running = True
        self._read_task = asyncio.create_task(self._read_loop())

    # ── Concurrency slot ───────────────────────────────────────────────────────

    async def _acquire_slot(self):
        """Take a terminal slot if one is free. Returns False when at capacity."""
        global _active_terminals
        async with _terminal_lock:
            if _active_terminals >= MAX_CONCURRENT_TERMINALS:
                return False
            _active_terminals += 1
            self._holds_slot = True
            return True

    async def _release_slot(self):
        """Release our slot, idempotently (safe to call from both close paths)."""
        global _active_terminals
        if not self._holds_slot:
            return
        self._holds_slot = False
        async with _terminal_lock:
            _active_terminals = max(0, _active_terminals - 1)

    # ── PTY startup ───────────────────────────────────────────────────────────

    def _start_pty(self):
        self._exec_env = {}   # extra env passed into the docker exec (QCar login)
        ros_namespace = '/ws_' + str(self.canvas_id).replace('-', '_')
        # `stty -ixon` disables XON/XOFF flow control so a stray Ctrl+S
        # (XOFF) can't silently freeze the shell's output.
        local_shell = (
            'stty -ixon 2>/dev/null; '
            'source /opt/ros/humble/setup.bash 2>/dev/null; '
            f'[ -f {self.working_dir}/install/setup.bash ] && '
            f'source {self.working_dir}/install/setup.bash 2>/dev/null; '
            f'mkdir -p {self.working_dir} 2>/dev/null; '
            f'cd {self.working_dir} 2>/dev/null || cd /; '
            f'export ROS_NAMESPACE={ros_namespace}; '
            'exec bash'
        )
        if self.connect_to_qcar and self.qcar is None:
            init_cmd = (
                'echo "This workspace has no QCar address yet."; '
                'echo "Set the IP, user and password in the QCar connection of this workspace, then reopen the terminal."; '
                'echo "Opening the container shell instead."; echo; '
                f'{local_shell}'
            )
        elif self.connect_to_qcar:
            # QCar mode: SSH from inside the Docker container to the physical QCar,
            # straight into its lad_qcar container (where LAD code is built and
            # run), or the car's own shell if that container isn't running.
            # ConnectTimeout keeps an unreachable car from leaving a silent,
            # untypeable terminal; ssh exits 255 when it can't connect, and then
            # the user gets the local container shell instead of a dead session.
            # Address and login come from the workspace (workspace/qcar.py); both
            # are validated when saved, the username so it can't be read as an
            # ssh option.
            qcar_ip = self.qcar.ip
            target = shlex.quote(f'{self.qcar.username}@{qcar_ip}')
            ws, box = shlex.quote(QCAR_ROS_WORKSPACE), shlex.quote(QCAR_CONTAINER)
            remote = (
                f"if docker inspect -f '{{{{.State.Running}}}}' {box} 2>/dev/null | grep -q true; then "
                f'exec docker exec -it -w {ws} {box} bash -i; '
                f'else echo "The {QCAR_CONTAINER} container is not running on the QCar: this is the host shell."; '
                'echo "Deploy it with: python scripts/deploy_qcar_onboard.py"; exec bash -l; fi'
            )
            # Log in with the workspace's password instead of leaving an ssh password prompt
            # (it echoes nothing, so the terminal looks dead). The password only
            # travels as the LAD_QCAR_PW env var (docker exec -e, never argv); a
            # throwaway SSH_ASKPASS script hands it to ssh.
            self._exec_env = {'LAD_QCAR_PW': self.qcar.password}
            init_cmd = (
                f'echo "Connecting to the QCar at {qcar_ip} ..."; '
                'lad_ap=$(mktemp); '
                "printf '#!/bin/sh\\necho \"$LAD_QCAR_PW\"\\n' > \"$lad_ap\"; chmod 700 \"$lad_ap\"; "
                'SSH_ASKPASS="$lad_ap" SSH_ASKPASS_REQUIRE=force '
                'ssh -t -o ConnectTimeout=8 -o NumberOfPasswordPrompts=1 -o StrictHostKeyChecking=no '
                f'-o UserKnownHostsFile=/dev/null -o LogLevel=ERROR {target} {shlex.quote(remote)}; '
                'rc=$?; rm -f "$lad_ap"; '
                'if [ $rc -eq 255 ]; then '
                f'echo; echo "Could not log in to the QCar at {qcar_ip} (is it on this network? Check the IP, user and password in the workspace QCar connection)."; '
                'echo "Opening the container shell instead."; echo; '
                f'{local_shell}; '
                'fi'
            )
        else:
            init_cmd = local_shell
        # Tags every process of this session inside the container, so disconnect
        # can end them: killing the docker exec client alone leaves the bash (and,
        # in QCar mode, its ssh session to the car) running forever.
        self._term_id = uuid.uuid4().hex
        self._exec_env['LAD_TERM_ID'] = self._term_id
        if _IS_WINDOWS:
            self._start_pty_windows(init_cmd)
        else:
            self._start_pty_unix(init_cmd)

    def _docker_exec_args(self, init_cmd):
        # `-e NAME` (no value) copies NAME from docker's own environment, so
        # secrets in self._exec_env stay out of the process list.
        env_flags = [a for name in self._exec_env for a in ('-e', name)]
        return ['docker', 'exec', '-it', *env_flags, DOCKER_CONTAINER, 'bash', '-c', init_cmd]

    def _start_pty_unix(self, init_cmd):
        """Linux/Mac: pty.fork() gives docker exec -it a real controlling TTY."""
        pid, master_fd = pty.fork()

        if pid == 0:
            try:
                os.environ.update(self._exec_env)
                os.execvp('docker', self._docker_exec_args(init_cmd))
            except Exception:
                pass
            os._exit(1)

        self.master_fd = master_fd
        self._pty_pid = pid

        # Set default terminal size 80×24
        winsize = struct.pack('HHHH', 24, 80, 0, 0)
        fcntl.ioctl(master_fd, termios.TIOCSWINSZ, winsize)

    def _start_pty_windows(self, init_cmd):
        """Windows: pywinpty (ConPTY) — behaves identically to pty.fork() on Linux.

        Uses docker exec -it so bash gets a proper TTY and behaves normally.
        A background thread feeds output into a queue for the async read loop.
        """
        env = os.environ.copy()
        env['TERM'] = 'xterm-256color'
        env.update(self._exec_env)

        self._pty_proc = PtyProcess.spawn(
            self._docker_exec_args(init_cmd),
            dimensions=(24, 80),
            env=env,
        )
        self._read_queue = queue.Queue()
        threading.Thread(target=self._windows_reader_thread, daemon=True).start()

    def _windows_reader_thread(self):
        """Blocking reader in a daemon thread — feeds self._read_queue."""
        try:
            while self._pty_proc.isalive():
                data = self._pty_proc.read(4096)
                if data:
                    if isinstance(data, str):
                        data = data.encode('utf-8', errors='replace')
                    self._read_queue.put(data)
        except Exception:
            pass
        self._read_queue.put(None)  # EOF sentinel

    # ── Output reading loop ────────────────────────────────────────────────────

    async def _read_loop(self):
        loop = asyncio.get_event_loop()
        while self._running:
            try:
                data = await loop.run_in_executor(None, self._read_chunk)
                if data is None:
                    break
                if data:
                    await self.send(bytes_data=data)
            except Exception:
                break
        self._running = False
        try:
            await self.close()
        except Exception:
            pass

    def _read_chunk(self):
        if _IS_WINDOWS:
            return self._read_chunk_windows()
        return self._read_chunk_unix()

    def _read_chunk_unix(self):
        try:
            r, _, _ = select.select([self.master_fd], [], [], 0.3)
            if r:
                return os.read(self.master_fd, 4096)
            if self._pty_pid is not None:
                try:
                    pid, _ = os.waitpid(self._pty_pid, os.WNOHANG)
                    if pid != 0:
                        return None
                except ChildProcessError:
                    return None
            return b''
        except OSError:
            return None

    def _read_chunk_windows(self):
        try:
            data = self._read_queue.get(timeout=0.3)
            return data  # None = EOF sentinel
        except queue.Empty:
            if self._pty_proc is not None and not self._pty_proc.isalive():
                return None
            return b''

    # ── Cleanup ───────────────────────────────────────────────────────────────

    async def disconnect(self, close_code):
        self._running = False
        await self._release_slot()

        if hasattr(self, '_read_task'):
            self._read_task.cancel()
            try:
                await self._read_task
            except (asyncio.CancelledError, Exception):
                pass

        if _IS_WINDOWS:
            if self._pty_proc is not None:
                try:
                    self._pty_proc.terminate(force=True)
                except Exception:
                    pass
                self._pty_proc = None
        else:
            if self._pty_pid is not None:
                try:
                    os.kill(self._pty_pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                loop = asyncio.get_event_loop()
                try:
                    await loop.run_in_executor(None, self._reap_child)
                except Exception:
                    pass

            if self.master_fd is not None:
                try:
                    os.close(self.master_fd)
                    self.master_fd = None
                except Exception:
                    pass

        try:
            await asyncio.get_event_loop().run_in_executor(None, self._end_container_session)
        except Exception:
            pass

    def _end_container_session(self):
        """SIGHUP every process in the container started by this terminal."""
        tid = getattr(self, '_term_id', None)
        if not tid:
            return
        script = (
            'for p in /proc/[0-9]*; do '
            f'grep -qz "LAD_TERM_ID={tid}" "$p/environ" 2>/dev/null && kill -HUP "${{p#/proc/}}"; '
            'done; true'
        )
        subprocess.run(['docker', 'exec', DOCKER_CONTAINER, 'bash', '-c', script],
                       capture_output=True, timeout=10)

    def _reap_child(self):
        if self._pty_pid is None:
            return
        try:
            os.waitpid(self._pty_pid, 0)
        except Exception:
            pass

    # ── Input from browser ────────────────────────────────────────────────────

    async def receive(self, text_data=None, bytes_data=None):
        loop = asyncio.get_event_loop()

        # Heartbeat: reply to client pings so it can detect a half-open socket
        # (looks connected but is silently dead) and reconnect.
        if text_data:
            try:
                _hb = json.loads(text_data)
            except (json.JSONDecodeError, ValueError):
                _hb = None
            if _hb and _hb.get('type') == 'ping':
                await self.send(text_data='{"type":"pong"}')
                return

        if _IS_WINDOWS:
            if self._pty_proc is None:
                return
            if bytes_data:
                text = bytes_data.decode('utf-8', errors='replace')
                await loop.run_in_executor(None, self._pty_proc.write, text)
            elif text_data:
                try:
                    msg = json.loads(text_data)
                    if msg.get('type') == 'resize':
                        cols = int(msg.get('cols', 80))
                        rows = int(msg.get('rows', 24))
                        await loop.run_in_executor(
                            None, self._pty_proc.setwinsize, rows, cols
                        )
                except (json.JSONDecodeError, ValueError):
                    await loop.run_in_executor(None, self._pty_proc.write, text_data)
        else:
            if self.master_fd is None:
                return
            if bytes_data:
                await loop.run_in_executor(None, os.write, self.master_fd, bytes_data)
            elif text_data:
                try:
                    msg = json.loads(text_data)
                    if msg.get('type') == 'resize':
                        cols = int(msg.get('cols', 80))
                        rows = int(msg.get('rows', 24))
                        winsize = struct.pack('HHHH', rows, cols, 0, 0)
                        await loop.run_in_executor(
                            None,
                            fcntl.ioctl,
                            self.master_fd,
                            termios.TIOCSWINSZ,
                            winsize,
                        )
                except (json.JSONDecodeError, ValueError):
                    await loop.run_in_executor(
                        None, os.write, self.master_fd, text_data.encode()
                    )
