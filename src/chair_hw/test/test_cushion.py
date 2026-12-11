from chair_hw.cushion import CushionStack

HOME = ['servo hold', 'wait 0.5', 'cyl retract 7000', 'wait_cyl 7.5']
EJECT = ['servo fire', 'wait 0.5', 'servo hold', 'wait 0.5']


def stack(**kw):
    return CushionStack(per_load=2, top_ms=4800, step_ms=1400, home_lines=HOME, eject_lines=EJECT, **kw)


def ext(lines):
    return [ln for ln in lines if ln.startswith('cyl extend')]


def test_targets_match_measurement():
    s = stack()
    assert s.target(1) == 4800 and s.target(2) == 3400 and s.target(3) == 2000


def test_reload_then_arm_extends_from_zero():
    s = stack()
    lines, pos, n = s.plan(('reload', 'arm'))
    assert ext(lines) == ['cyl extend 3400'] and pos == 3400 and n == 2


def test_unknown_position_homes_first():
    s = stack()  # 起動直後（位置が分からない）
    lines, pos, n = s.plan(('arm',))
    assert lines[:4] == HOME and ext(lines) == ['cyl extend 3400'] and pos == 3400


def test_eject_then_arm_next_one_by_one_step():
    s = stack(pos_ms=3400)
    assert s.armed
    lines, pos, n = s.plan(('eject', 'arm'))
    assert lines[:4] == EJECT and ext(lines) == ['cyl extend 1400'] and 'cyl retract 7000' not in lines
    assert pos == 4800 and n == 1


def test_last_cushion_does_not_arm_after_eject():
    s = stack(count=1, pos_ms=4800)
    lines, pos, n = s.plan(('eject', 'arm'))
    assert lines == EJECT and n == 0 and pos == 4800
    s.count, s.pos_ms = n, pos
    assert not s.armed


def test_three_cushions_fit_and_check():
    s = stack()
    s.per_load = 3
    assert s.check() == ''
    lines, pos, n = s.plan(('reload', 'arm', 'eject', 'arm', 'eject', 'arm', 'eject', 'arm'))
    assert ext(lines) == ['cyl extend 2000', 'cyl extend 1400', 'cyl extend 1400'] and n == 0 and pos == 4800
    s.per_load = 5
    assert s.check() != ''
