"""Workspace path safety helpers.

Canvas file paths are user-controlled and get concatenated onto the canvas's
Docker directory (`<canvas.docker_path>/<path>`) before being handed to
`docker exec` (cat/tee/rm/mkdir). Without validation a path like
`../../../etc/passwd` would let an authenticated user read/write/delete outside
their own canvas inside the shared ROS container. `clean_workspace_path` is the
single chokepoint that rejects traversal at every input boundary.
"""

from pathlib import PurePosixPath


def clean_workspace_path(value):
    """Return a safe, normalized canvas-relative POSIX path or raise ValueError.

    Rejects: empty values, null bytes, absolute paths, and any `..` segment.
    Backslashes are normalized to `/` first so Windows-style traversal can't
    sneak through.
    """
    raw = str(value or "").replace("\\", "/").strip()
    if not raw or "\x00" in raw:
        raise ValueError("Path is empty or contains a null byte.")

    p = PurePosixPath(raw)  # construction already collapses '.' and '//'
    if p.is_absolute() or ".." in p.parts:
        raise ValueError("Path must be relative and may not contain '..'.")

    parts = [seg for seg in p.parts if seg not in ("", ".")]
    if not parts:
        raise ValueError("Path resolves to an empty location.")
    return "/".join(parts)
