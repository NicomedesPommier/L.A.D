"""Browser workspace namespace helper, shared by the Nav2 launch files and bridge."""

import re

_CANVAS_ID = re.compile(r'^[0-9a-fA-F]{8}([-_][0-9a-fA-F]{4}){3}[-_][0-9a-fA-F]{12}$')


def normalize_sim_ns(raw):
    """Topic namespace for a sim_ns argument ('' stays '' = root topics).

    A bare canvas id (as shown in the URL, with dashes) becomes /ws_<id_with_underscores>,
    the namespace the browser really publishes on. ROS names cannot contain dashes.
    """
    ns = (raw or '').strip().strip('/')
    if not ns:
        return ''
    if _CANVAS_ID.match(ns):
        ns = f'ws_{ns}'
    return '/' + ns.replace('-', '_')
