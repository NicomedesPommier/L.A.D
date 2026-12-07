#!/usr/bin/env python3
"""
Patch Quanser's qcar2_nodes/src/rgbd.cpp on the QCar host (idempotent).

When the RealSense has no new frame yet (QERR_WOULD_BLOCK), rgbd.cpp "resends
the last frame" — but the cv::Mat it sends is a fresh local, so it publishes an
EMPTY 0x0 image. Every consumer chokes on those: web_video_server's resize
throws and drops the stream (LAD's camera widget shows one frame, then
nothing), and perception nodes crash on an empty cv::Mat. With the patch the
node simply skips publishing until a real frame arrives.

Run by scripts/deploy_qcar_onboard.py; prints 'patched', 'already patched' or
exits non-zero if the code no longer matches.
"""
import os
import re
import sys

path = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/ros2/src/qcar2_nodes/src/rgbd.cpp')
src = open(path, newline='').read()
if 'LAD: never publish an empty frame' in src:
    print('already patched')
    sys.exit(0)

nl = '\r\n' if '\r\n' in src else '\n'
pattern = re.compile(
    r'(?P<ind>[ \t]*)// Try to send the same frame as last time\r?\n'
    r'[ \t]*(?P<build>msg = cv_bridge::CvImage\(hdr, sensor_msgs::image_encodings::\w+, (?P<mat>\w+)\)\.toImageMsg\(\);)\r?\n'
    r'[ \t]*(?P<pub>\w+\.publish\(\*msg\);)')


def guard(m):
    i = m['ind']
    return nl.join([
        f'{i}// LAD: never publish an empty frame (no new frame yet -> nothing to resend)',
        f'{i}if (!{m["mat"]}.empty())',
        f'{i}{{',
        f'{i}    {m["build"]}',
        f'{i}    {m["pub"]}',
        f'{i}}}',
    ])


out, n = pattern.subn(guard, src)
if n != 2:
    sys.exit(f'rgbd.cpp: expected 2 resend blocks, found {n}; not patching')
if not os.path.exists(path + '.bak-lad'):
    open(path + '.bak-lad', 'w', newline='').write(src)
open(path, 'w', newline='').write(out)
print('patched')
