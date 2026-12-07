"""Per-workspace connection to a physical QCar.

A QCar workspace stores the robot's address and SSH login on the canvas itself:
the person who creates the workspace types them in. Nothing about a robot lives
in the repository or in a shared config file.

The password is encrypted with a key derived from SECRET_KEY before it reaches
the database and is never sent back by the API. Rotating SECRET_KEY makes the
stored passwords unreadable; the owner then types the password again.
"""
from __future__ import annotations

import base64
import hashlib
import ipaddress
import os
import re
from dataclasses import dataclass

from cryptography.fernet import Fernet, InvalidToken
from django.conf import settings

from core.ip_config import load_network_config

# Quanser's factory login. Only used for a workspace that has no login of its
# own (created before the login was stored per workspace).
DEFAULT_QCAR_USERNAME = 'nvidia'
DEFAULT_QCAR_PASSWORD = 'nvidia'

# The login name ends up as `user@host` on an ssh command line, so it must
# never start with '-' (it would be read as an ssh option) or carry shell text.
_USERNAME_RE = re.compile(r'^[A-Za-z_][A-Za-z0-9_.-]{0,31}$')


def qcar_workspace_policy() -> str:
    """Who may create QCar workspaces: 'all' (default), 'staff' or 'off'.

    Set QCAR_WORKSPACES in the backend environment. A QCar workspace makes the
    server open SSH connections to an address typed by the user, so a public
    deployment without a robot should set it to 'off' (or 'staff').
    """
    value = os.environ.get('QCAR_WORKSPACES', 'all').strip().lower()
    return value if value in ('all', 'staff', 'off') else 'all'


def user_may_use_qcar(user) -> bool:
    policy = qcar_workspace_policy()
    if policy == 'off':
        return False
    if policy == 'staff':
        return bool(user and user.is_staff)
    return True


def _public_ips_allowed() -> bool:
    return os.environ.get('QCAR_ALLOW_PUBLIC_IP', '').strip().lower() in ('1', 'true', 'yes')


def clean_qcar_ip(value) -> str:
    """Return a validated IPv4 address for a QCar, or raise ValueError."""
    text = str(value or '').strip()
    try:
        ip = ipaddress.ip_address(text)
    except ValueError:
        raise ValueError('Enter the QCar address as an IPv4 address, for example 192.168.1.50.')
    if ip.version != 4:
        raise ValueError('Only IPv4 addresses are supported for the QCar.')
    if ip.is_loopback or ip.is_unspecified or ip.is_multicast or ip.is_reserved:
        raise ValueError('That address cannot be a QCar on the network.')
    if not ip.is_private and not _public_ips_allowed():
        raise ValueError('The QCar address must be on a private network '
                         '(set QCAR_ALLOW_PUBLIC_IP=true on the server to allow public addresses).')
    return str(ip)


def clean_qcar_username(value) -> str:
    text = str(value or '').strip() or DEFAULT_QCAR_USERNAME
    if not _USERNAME_RE.match(text):
        raise ValueError('The QCar username may only contain letters, digits, ".", "_" and "-".')
    return text


def _fernet() -> Fernet:
    digest = hashlib.sha256(b'lad-qcar-credentials:' + settings.SECRET_KEY.encode('utf-8')).digest()
    return Fernet(base64.urlsafe_b64encode(digest))


def encrypt_password(password: str) -> str:
    return _fernet().encrypt(password.encode('utf-8')).decode('ascii') if password else ''


def decrypt_password(token: str) -> str:
    if not token:
        return ''
    try:
        return _fernet().decrypt(token.encode('ascii')).decode('utf-8')
    except (InvalidToken, ValueError):
        return ''


@dataclass(frozen=True)
class QCarConnection:
    ip: str
    username: str
    password: str

    @property
    def rosbridge_ws(self) -> str:
        cfg = load_network_config()
        return f'{cfg.scheme_ws}://{self.ip}:{cfg.rosbridge_port}'


def qcar_connection(canvas) -> QCarConnection | None:
    """The QCar this canvas talks to, or None when it has no address.

    Workspaces created before the address was stored per canvas fall back to the
    optional server-wide QCAR_IP / QCAR_USERNAME / QCAR_PASSWORD environment
    variables.
    """
    if not canvas.connect_to_qcar:
        return None
    ip = canvas.qcar_ip or load_network_config().qcar_ip
    if not ip:
        return None
    username = canvas.qcar_username or os.environ.get('QCAR_USERNAME', DEFAULT_QCAR_USERNAME)
    password = decrypt_password(canvas.qcar_password_enc) or os.environ.get('QCAR_PASSWORD', DEFAULT_QCAR_PASSWORD)
    return QCarConnection(ip=str(ip), username=username, password=password)
