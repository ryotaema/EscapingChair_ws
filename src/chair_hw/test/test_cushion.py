from chair_hw.cushion import CushionStack

HOME = ['servo hold', 'wait 0.5', 'cyl retract 7000', 'wait_cyl 7.5']
EJECT = ['servo fire', 'wait 0.5', 'servo hold', 'wait 0.5']


def stack(**kw):
    return CushionStack(per_load=2, heights_ms=[4800, 3400, 2000], home_lines=HOME, eject_lines=EJECT, **kw)


def ext(lines):
    return [ln for ln in lines if ln.startswith('cyl extend')]


def test_targets_match_measurement():
    s = stack()
    assert s.target(1) == 4800 and s.target(2) == 3400 and s.target(3) == 2000


def test_reload_then_arm_extends_from_zero():
    s = stack()
    lines, pos, n, ready = s.plan(('reload', 'arm'))
    assert ext(lines) == ['cyl extend 3400'] and pos == 3400 and n == 2


def test_unknown_position_homes_first():
    s = stack()  # 起動直後（位置が分からない）
    lines, pos, n, ready = s.plan(('arm',))
    assert lines[:4] == HOME and ext(lines) == ['cyl extend 3400'] and pos == 3400


def test_eject_then_arm_next_one_by_one_step():
    s = stack(pos_ms=3400, ready=True)
    assert s.armed
    lines, pos, n, ready = s.plan(('eject', 'arm'))
    assert lines[:4] == EJECT and ext(lines) == ['cyl extend 1400'] and 'cyl retract 7000' not in lines
    assert pos == 4800 and n == 1


def test_last_cushion_does_not_arm_after_eject():
    s = stack(count=1, pos_ms=4800, ready=True)
    lines, pos, n, ready = s.plan(('eject', 'arm'))
    assert lines == EJECT and n == 0 and pos == 4800
    s.count, s.pos_ms, s.ready = n, pos, ready
    assert not s.armed


def test_three_cushions_fit_and_check():
    s = stack()
    s.per_load = 3
    assert s.check() == ''
    lines, pos, n, ready = s.plan(('reload', 'arm', 'eject', 'arm', 'eject', 'arm', 'eject', 'arm'))
    assert ext(lines) == ['cyl extend 2000', 'cyl extend 1400', 'cyl extend 1400'] and n == 0 and pos == 4800
    s.per_load = 4  # 3 枚分しか書いていない
    assert s.check() != ''


def test_after_manual_height_fire_then_raise_one_step():
    """十字キーで 1 枚目の高さを合わせて（位置は分からない）投げたら，1 枚分だけ上げる（0 点に戻らない）"""
    s = stack()  # pos_ms=None
    lines, pos, n, ready = s.plan(('eject', 'arm'))
    assert lines == EJECT + ['cyl extend 1400', 'wait_cyl 2.4'] and pos is None and n == 1 and ready
    s.pos_ms, s.count, s.ready = pos, n, ready
    assert s.armed
    lines, pos, n, ready = s.plan(('eject', 'arm'))  # 最後の 1 枚
    assert lines == EJECT and n == 0 and not ready


def test_arm_with_unknown_position_but_not_after_fire_homes():
    s = stack(count=1)
    lines, pos, n, ready = s.plan(('arm',))
    assert lines[:4] == HOME and ext(lines) == ['cyl extend 4800'] and pos == 4800 and ready


def test_handover_armed_then_eject_fires_first():
    """GUI で押し上げた状態を引き継げば，射出はすぐ投げる（0 点に縮めない）"""
    st = CushionStack(per_load=2, heights_ms=[4800, 3400], home_lines=['HOME'], eject_lines=['FIRE'])
    st.pos_ms, st.ready = 3400, True
    lines, pos, n, ready = st.plan(('eject', 'arm'))
    assert lines[0] == 'FIRE' and 'HOME' not in lines and pos == 4800 and n == 1 and ready


def test_heights_per_count_can_be_uneven():
    """枚数ごとに決めた高さを使う（間隔が揃っていなくてよい）"""
    s = CushionStack(per_load=4, heights_ms=[4800, 3400, 2100, 700], home_lines=HOME, eject_lines=EJECT)
    assert s.check() == ''
    lines, pos, n, ready = s.plan(('reload', 'arm', 'eject', 'arm', 'eject', 'arm', 'eject', 'arm'))
    assert ext(lines) == ['cyl extend 700', 'cyl extend 1400', 'cyl extend 1300', 'cyl extend 1400'] and pos == 4800


def test_after_manual_fire_raises_by_difference_of_heights():
    s = CushionStack(per_load=3, heights_ms=[4800, 3500, 2000], home_lines=HOME, eject_lines=EJECT)
    lines, pos, n, ready = s.plan(('eject', 'arm'))  # 残り 3 → 2 枚．位置は分からない
    assert ext(lines) == ['cyl extend 1500'] and n == 2 and ready


def test_heights_must_decrease():
    assert CushionStack(per_load=2, heights_ms=[3400, 4800]).check() != ''
    assert CushionStack(per_load=2, heights_ms=[4800, -1]).check() != ''
