#!/usr/bin/env python3
"""
Deploy LAD's onboard container (qcar_docker/qcar_onboard) to the physical QCar.

  python scripts/deploy_qcar_onboard.py --host 192.168.1.50      # upload, build on the car, (re)start lad_qcar
  python scripts/deploy_qcar_onboard.py --host 192.168.1.50 --upload-only

Uploads to ~/lad_onboard on the car:
  qcar_docker/qcar_onboard/*      Dockerfile, run.sh, launch, Fast DDS profile
  qcar_docker/qcar/rosws/src/lad_maps → src/lad_maps
  qcar_docker/qcar/rosws/src/qcar_bringup → src/qcar_bringup (Nav2 launch + bridge)
  qcar_docker/maps/*.osm|*.yaml   → maps/
plus the car's own ~/ros2/src/qcar2_interfaces → src/ (exactly what its hardware
node was built with). Also installs host/qcar2_lad_launch.py into the car's
qcar2_nodes package (hardware nodes, all four CSI cameras), applies
host/patch_rgbd.py (no empty RealSense frames) and rebuilds it.

Needs paramiko (in LAD's backend venv). The car's address comes from --host (or
the QCAR_IP environment variable; asked for when neither is given), the login
from --user / QCAR_USERNAME (default nvidia) and QCAR_PASSWORD (asked for when
unset). Nothing about the car is read from the repository.
"""
import argparse
import getpass
import os
import posixpath
import sys

import paramiko

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ONBOARD = os.path.join(ROOT, 'qcar_docker', 'qcar_onboard')
LAD_MAPS = os.path.join(ROOT, 'qcar_docker', 'qcar', 'rosws', 'src', 'lad_maps')
QCAR_BRINGUP = os.path.join(ROOT, 'qcar_docker', 'qcar', 'rosws', 'src', 'qcar_bringup')
MAPS = os.path.join(ROOT, 'qcar_docker', 'maps')
REMOTE = 'lad_onboard'          # relative to the car user's home
TEXT_EXT = {'.py', '.sh', '.xml', '.yaml', '.yml', '.cfg', '.txt', '.md', ''}


def run(ssh, cmd, timeout=3600):
    """Run cmd on the car, stream its output, return the exit status."""
    _, stdout, _ = ssh.exec_command(f'bash -lc {sh_quote(cmd)} 2>&1', timeout=timeout, get_pty=True)
    for line in iter(stdout.readline, ''):
        sys.stdout.write(line)
        sys.stdout.flush()
    return stdout.channel.recv_exit_status()


def sh_quote(s):
    return "'" + s.replace("'", "'\"'\"'") + "'"


def put_tree(sftp, local, remote, skip=('__pycache__', 'host'), only_ext=None):
    """Upload a directory; text files go up with LF line endings."""
    mkdirs(sftp, remote)
    for name in sorted(os.listdir(local)):
        if name in skip or name.startswith('.'):
            continue
        lp, rp = os.path.join(local, name), posixpath.join(remote, name)
        if os.path.isdir(lp):
            if only_ext is None:
                put_tree(sftp, lp, rp, skip)
            continue
        ext = os.path.splitext(name)[1]
        if only_ext and ext not in only_ext:
            continue
        put_file(sftp, lp, rp)


def put_file(sftp, lp, rp):
    with open(lp, 'rb') as f:
        data = f.read()
    if os.path.splitext(lp)[1] in TEXT_EXT:
        data = data.replace(b'\r\n', b'\n')
    with sftp.open(rp, 'wb') as f:
        f.write(data)


def mkdirs(sftp, path):
    cur = '/' if path.startswith('/') else ''
    for p in filter(None, path.split('/')):
        cur = posixpath.join(cur, p) if cur else p
        try:
            sftp.stat(cur)
        except FileNotFoundError:
            sftp.mkdir(cur)


def main():
    # Docker/colcon output is UTF-8; a Windows console (cp1252) would crash on it.
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--host', default=os.environ.get('QCAR_IP', ''), help="the QCar's IP address (or set QCAR_IP)")
    ap.add_argument('--user', default=os.environ.get('QCAR_USERNAME', 'nvidia'), help='SSH user on the car')
    ap.add_argument('--upload-only', action='store_true', help='upload files, do not build or restart')
    args = ap.parse_args()

    host = args.host.strip() or input("QCar IP address: ").strip()
    if not host:
        sys.exit('No QCar address given.')
    user = args.user
    password = os.environ.get('QCAR_PASSWORD') or getpass.getpass(f'SSH password for {user}@{host}: ')

    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(host, username=user, password=password, timeout=10)
    sftp = ssh.open_sftp()
    print(f'Connected to {user}@{host}')

    run(ssh, f'rm -rf ~/{REMOTE} && mkdir -p ~/{REMOTE}/src ~/{REMOTE}/maps')
    home = sftp.normalize('.')
    base = posixpath.join(home, REMOTE)
    put_tree(sftp, ONBOARD, base)
    put_tree(sftp, LAD_MAPS, posixpath.join(base, 'src', 'lad_maps'))
    put_tree(sftp, QCAR_BRINGUP, posixpath.join(base, 'src', 'qcar_bringup'), skip=('__pycache__', 'test'))
    put_tree(sftp, MAPS, posixpath.join(base, 'maps'), only_ext={'.osm', '.yaml'})
    put_file(sftp, os.path.join(ONBOARD, 'host', 'qcar2_lad_launch.py'),
             posixpath.join(home, 'ros2', 'src', 'qcar2_nodes', 'launch', 'qcar2_lad_launch.py'))
    put_file(sftp, os.path.join(ONBOARD, 'host', 'patch_rgbd.py'), posixpath.join(base, 'patch_rgbd.py'))
    print('Uploaded.')

    rc = run(ssh, f'cp -r ~/ros2/src/qcar2_interfaces ~/{REMOTE}/src/ && chmod +x ~/{REMOTE}/run.sh')
    if rc:
        sys.exit('Could not copy qcar2_interfaces from ~/ros2/src on the car.')
    if run(ssh, f'python3 ~/{REMOTE}/patch_rgbd.py'):
        sys.exit('Could not patch rgbd.cpp on the car (see message above).')

    print('Rebuilding qcar2_nodes on the host (LAD launch file, rgbd patch)...')
    rc = run(ssh, 'set -o pipefail; source /opt/ros/humble/setup.bash && cd ~/ros2 && '
                  'colcon build --packages-select qcar2_nodes 2>&1 | tail -3')
    if rc:
        sys.exit('qcar2_nodes build failed on the car.')

    if args.upload_only:
        return
    print('Building and starting lad_qcar on the car (first build takes a while)...')
    rc = run(ssh, f'~/{REMOTE}/run.sh')
    ssh.close()
    sys.exit(rc)


if __name__ == '__main__':
    main()
