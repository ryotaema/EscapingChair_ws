from chair_hw.joy_map import JoyConfig, JoyMapper

L1, R1, CROSS, CIRCLE, SQUARE, TRIANGLE, SHARE, PS, OPTIONS, UP, DOWN = 9, 10, 0, 1, 2, 3, 4, 5, 6, 11, 12


def buttons(*pressed):
    b = [0] * 15
    for i in pressed:
        b[i] = 1
    return b


def axes(lx=0.0, ly=0.0, rx=0.0, ry=0.0, lt=0.0):
    return [lx, ly, rx, ry, lt, 0.0]


def test_no_drive_without_deadman():
    m = JoyMapper(JoyConfig())
    out = m.update(axes(ly=1.0, rx=1.0), buttons(), 'MANUAL')
    assert out.linear == 0.0 and out.angular == 0.0 and not out.deadman


def test_drive_with_deadman_and_turbo():
    c = JoyConfig()
    m = JoyMapper(c)
    out = m.update(axes(ly=1.0, rx=-1.0), buttons(L1), 'MANUAL')
    assert out.linear == c.max_linear_mps and out.angular == -c.max_angular_rps
    out = m.update(axes(ly=-1.0), buttons(L1, R1), 'MANUAL')
    assert out.linear == -c.turbo_linear_mps


def test_turbo_with_trigger():
    c = JoyConfig(button_turbo=-1, axis_turbo=4)
    m = JoyMapper(c)
    assert m.update(axes(ly=1.0), buttons(L1, R1), 'MANUAL').linear == c.max_linear_mps  # R1 は使わない
    assert m.update(axes(ly=1.0, lt=-0.3), buttons(L1), 'MANUAL').linear == c.max_linear_mps  # 浅い
    assert m.update(axes(ly=1.0, lt=-1.0), buttons(L1), 'MANUAL').linear == c.turbo_linear_mps
    assert m.update(axes(ly=1.0, lt=1.0), buttons(L1), 'MANUAL').linear == c.turbo_linear_mps  # 符号はどちらでも
    assert m.update(axes(ly=1.0, lt=-1.0), buttons(), 'MANUAL').linear == 0.0  # L1 なしでは走らない


def test_deadzone_and_small_tilt_is_slow():
    c = JoyConfig()
    m = JoyMapper(c)
    assert m.update(axes(ly=0.05), buttons(L1), 'MANUAL').linear == 0.0
    small = m.update(axes(ly=0.5), buttons(L1), 'MANUAL').linear
    assert 0.0 < small < 0.5 * c.max_linear_mps


def test_eject_is_fire_only_in_manual_and_fires_once():
    m = JoyMapper(JoyConfig())
    out = m.update(axes(), buttons(CIRCLE), 'WATCH')
    assert out.services == () and 'MANUAL' in out.refused[0][1]
    m.update(axes(), buttons(), 'MANUAL')
    out = m.update(axes(), buttons(CIRCLE), 'MANUAL')  # L1 は要らない
    assert out.services == ('ejector/fire',)
    out = m.update(axes(), buttons(CIRCLE), 'MANUAL')  # 押しっぱなしでは 2 回目を呼ばない
    assert out.services == ()


def test_cylinder_only_while_held_in_manual():
    m = JoyMapper(JoyConfig())
    assert m.update(axes(), buttons(L1, UP), 'MANUAL').cyl == 1
    assert m.update(axes(), buttons(L1, DOWN), 'MANUAL').cyl == -1
    assert m.update(axes(), buttons(L1, UP, DOWN), 'MANUAL').cyl == 0
    assert m.update(axes(), buttons(UP), 'MANUAL').cyl == 1  # L1 は要らない
    assert m.update(axes(), buttons(L1, UP), 'AUTO').cyl == 0


def test_manual_button_always_works_and_auto_needs_deadman():
    m = JoyMapper(JoyConfig())
    assert m.update(axes(), buttons(SHARE), 'WATCH').services == ('behavior/manual',)
    m.update(axes(), buttons(), 'MANUAL')
    assert m.update(axes(), buttons(OPTIONS), 'MANUAL').services == ()
    m.update(axes(), buttons(), 'MANUAL')
    assert m.update(axes(), buttons(L1, OPTIONS), 'MANUAL').services == ('behavior/auto',)
    m.update(axes(), buttons(), 'EMERGENCY')
    assert m.update(axes(), buttons(L1, PS), 'EMERGENCY').services == ('behavior/reset',)


def test_short_messages_do_not_crash():
    m = JoyMapper(JoyConfig())
    out = m.update([0.0], [1], 'MANUAL')
    assert out.linear == 0.0 and out.services == ()


def test_taunt_buttons_work_any_time_once():
    m = JoyMapper(JoyConfig())
    assert m.update(axes(), buttons(14), 'WATCH').taunts == (9,)  # L1 も MANUAL も要らない
    assert m.update(axes(), buttons(14), 'WATCH').taunts == ()    # 押しっぱなしでは 1 回だけ
    assert m.update(axes(), buttons(13), 'MANUAL').taunts == (10,)
    assert m.update(axes(), buttons(), 'MANUAL').taunts == ()



def test_shift_with_dpad_sends_manual_lines_and_holds_cylinder():
    m = JoyMapper(JoyConfig(button_turbo=-1, button_voice_shift=R1))
    out = m.update(axes(), buttons(R1, UP), 'MANUAL')
    assert out.taunts == (5,) and out.cyl == 0     # R1＋上：あいさつ．シリンダは動かさない
    assert m.update(axes(), buttons(R1, UP), 'MANUAL').taunts == ()  # 押しっぱなしでは 1 回だけ
    assert m.update(axes(), buttons(R1, DOWN), 'MANUAL').taunts == (6,)
    assert m.update(axes(), buttons(R1, 14), 'WATCH').taunts == (7,)
    assert m.update(axes(), buttons(R1, 13), 'WATCH').taunts == (8,)
    out = m.update(axes(), buttons(UP), 'MANUAL')  # R1 を離せば十字キー上はシリンダ
    assert out.cyl == 1 and out.taunts == ()
