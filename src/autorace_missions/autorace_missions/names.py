"""Mission and sign names, shared by all nodes (same names as autorace_sim/missions.py).

The `missions` parameter switches missions on/off: the real arena does not have all of them.
  all | none | comma list, e.g. 'traffic_light,parking'   (true/false = all/none)
"""
MISSIONS = ('traffic_light', 'intersection', 'construction', 'parking', 'level_crossing',
            'tunnel')

SIGNS = ('intersection', 'left', 'right', 'noentry', 'construction', 'parking', 'stop', 'tunnel')

# the sign that starts a mission (the traffic light has no sign: it is seen directly)
MISSION_SIGN = {
    'intersection': 'intersection',
    'construction': 'construction',
    'parking': 'parking',
    'level_crossing': 'stop',
    'tunnel': 'tunnel',
}


def parse_missions(text):
    """'all' / 'true' / 'none' / 'false' / 'a,b' (or a list) -> tuple in lap order."""
    if isinstance(text, (list, tuple)):
        names = [str(n).strip() for n in text]
    else:
        text = (text or '').strip().lower()
        if text in ('all', 'true'):
            return MISSIONS
        if text in ('', 'none', 'false'):
            return ()
        names = [n.strip() for n in text.split(',') if n.strip()]
    unknown = sorted(set(names) - set(MISSIONS))
    if unknown:
        raise ValueError(f'unknown mission(s) {unknown}; known: {", ".join(MISSIONS)}')
    return tuple(m for m in MISSIONS if m in names)
