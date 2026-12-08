import math

from chair_hw import eject_seq
from chair_hw.kinematics import DriveParams, max_speed_mps, twist_to_mv, wheel_motor_rpm


def test_forward_uses_signs():
    p = DriveParams(sign_l=1, sign_r=-1)
    l, r, clipped = twist_to_mv(0.1, 0.0, p)
    assert l > 0 and r < 0 and l == -r and not clipped


def test_rpm_matches_wheel_geometry():
    p = DriveParams(wheel_radius_m=0.1, gear_ratio=5.0, pulley_ratio=2.0)
    rl, rr = wheel_motor_rpm(2 * math.pi * 0.1 / 60, 0.0, p)  # 車輪 1 r/min
    assert math.isclose(rl, 10.0) and math.isclose(rr, 10.0)


def test_turn_left_slows_left_wheel():
    p = DriveParams(sign_l=1, sign_r=1)
    l, r, _ = twist_to_mv(0.0, 1.0, p)
    assert l < 0 < r


def test_clip_keeps_ratio():
    p = DriveParams(sign_l=1, sign_r=1, max_mv=1000)
    l, r, clipped = twist_to_mv(5.0, 1.0, p)
    assert clipped and max(abs(l), abs(r)) == 1000
    l0, r0, _ = twist_to_mv(0.5, 0.1, DriveParams(sign_l=1, sign_r=1, max_mv=100000))
    assert math.isclose(l / r, l0 / r0, rel_tol=1e-2)


def test_zero_is_zero_even_with_offset():
    assert twist_to_mv(0.0, 0.0, DriveParams(mv_offset=50))[:2] == (0, 0)


def test_max_speed():
    # 3300 mV / 1.25 = 2640 r/min → ギヤ 1/100 → 26.4 r/min → 半径 0.075 m で約 0.207 m/s
    p = DriveParams(wheel_radius_m=0.075, gear_ratio=100.0, pulley_ratio=1.0, mv_per_motor_rpm=1.25, max_mv=3300)
    assert math.isclose(max_speed_mps(p), 2640 / 100 / 60 * 2 * math.pi * 0.075)


class Act:
    def __init__(self):
        self.calls = []

    def servo(self, us):
        self.calls.append(('servo', us))

    def cyl(self, a, ms, d):
        self.calls.append(('cyl', a, ms, d))


def test_sequence_runs_in_order_and_waits():
    t = [0.0]
    act = Act()
    steps = eject_seq.parse(['servo fire', 'wait 0.5', 'cyl extend 300', 'wait_cyl 2'], {'servo_fire_us': 1800})
    seq = eject_seq.Sequence(steps, act, clock=lambda: t[0])
    assert not seq.update(None)
    assert act.calls == [('servo', 1800)]
    t[0] = 0.6
    assert not seq.update(None)  # シリンダを動かして，動き出すのを待つ
    assert act.calls[-1] == ('cyl', 'extend', 300, 100)
    t[0] = 0.7
    assert not seq.update({'state': ['CYL_MOVING']})
    t[0] = 1.0
    assert seq.update({'state': []})


def test_wait_cyl_fails_and_does_not_fire_if_cylinder_keeps_moving():
    t = [0.0]
    act = Act()
    steps = eject_seq.parse(['cyl extend 1500', 'wait_cyl 2.5', 'servo fire'], {'servo_fire_us': 1800})
    seq = eject_seq.Sequence(steps, act, clock=lambda: t[0])
    assert not seq.update({'state': ['CYL_MOVING']})
    t[0] = 2.0
    assert not seq.update({'state': ['CYL_MOVING']})
    t[0] = 2.6
    assert seq.update({'state': ['CYL_MOVING']})  # 押し上げきれずに止まらない → 失敗
    assert seq.failed
    assert ('servo', 1800) not in act.calls  # 投げない
    assert act.calls[-1] == ('cyl', 'stop', 0, 100)


def test_arm_then_fire_when_cylinder_stops_in_time():
    t = [0.0]
    act = Act()
    steps = eject_seq.parse(['cyl extend 1500', 'wait_cyl 2.5', 'servo fire'], {'servo_fire_us': 1800})
    seq = eject_seq.Sequence(steps, act, clock=lambda: t[0])
    assert not seq.update({'state': ['CYL_MOVING']})
    t[0] = 1.6
    assert seq.update({'state': []})
    assert not seq.failed and act.calls[-1] == ('servo', 1800)
