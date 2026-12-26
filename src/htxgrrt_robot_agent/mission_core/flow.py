"""
Which skill of a mission comes next.

Blocks are a workflow's, as c2_ui saves them: {id, type, p, blocks?}. blocks is the lane of a
repeat (walked here) or of va (its anomaly skills, never walked). laps: {repeat id: lap, from 1}.
"""

SKILL_NAME = {
    'repeat': 'Repeat', 'wait': 'Wait', 'ask': 'Wait for operator', 'notify': 'Notify operator',
    'goto': 'Go to waypoint', 'photos': 'Take photos', 'va': 'Toggle Video Analytics',
    'sound': 'Toggle Sound',
}


def walk(blocks):
    """Every block, lanes included."""
    for b in blocks:
        yield b
        yield from walk(b.get('blocks') or [])


def find(blocks, block_id):
    return next((b for b in walk(blocks) if b['id'] == block_id), None)


def path_to(blocks, block_id):
    """The blocks around one, outermost first, itself last; [] when it is not there."""
    for b in blocks:
        inside = [] if b['id'] == block_id else path_to(b.get('blocks') or [], block_id)
        if inside or b['id'] == block_id:
            return [b, *inside]
    return []


def laps_of(blocks, block_id, laps):
    """The lap of every repeat around a block, outermost first; a repeat counts its own."""
    return [laps[b['id']] for b in path_to(blocks, block_id)
            if b['type'] == 'repeat' and b['id'] in laps]


def step_name(block):
    """Name what a block does: 'Go to POI3', or the skill's name."""
    if block is None:
        return ''
    if block['type'] == 'goto':
        return f'Go to {block["p"].get("pin_name") or "waypoint"}'
    if block['type'] in ('va', 'sound'):
        what = 'Video analytics' if block['type'] == 'va' else 'Sound'
        return f'{what} {"on" if block["p"]["on"] else "off"}'
    return SKILL_NAME[block['type']]


def _enter(lane, start, laps):
    """Find the first skill to do in lane[start:], or None. Entering a repeat starts its lap 1."""
    for b in lane[start:]:
        if b['type'] != 'repeat':
            return b
        if b['blocks'] and b['p']['times'] >= 1:
            laps[b['id']] = 1
            return _enter(b['blocks'], 0, laps)
    return None


def first(blocks, laps):
    return _enter(blocks, 0, laps)


def _lane_of(blocks, block_id, owner=None):
    """(owner repeat or None, lane, index) of a walked block."""
    for i, b in enumerate(blocks):
        if b['id'] == block_id:
            return owner, blocks, i
        if b['type'] == 'repeat':
            hit = _lane_of(b['blocks'], block_id, b)
            if hit:
                return hit
    return None


def after(blocks, block_id, laps):
    """(next skill or None, ids of repeats that started another lap). Updates laps."""
    relapped = []
    while True:
        hit = _lane_of(blocks, block_id)
        if hit is None:
            return None, relapped
        owner, lane, i = hit
        b = _enter(lane, i + 1, laps)
        if b is not None:
            return b, relapped
        if owner is None:
            return None, relapped
        lap = laps.get(owner['id'], 1)
        if lap < owner['p']['times']:
            laps[owner['id']] = lap + 1
            relapped.append(owner['id'])
            return _enter(owner['blocks'], 0, laps), relapped
        block_id = owner['id']
