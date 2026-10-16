"""ChairBehavior のシナリオテスト。安全に関わるルールはここで固定する。"""
import math

import pytest

from chair_behavior.core.machine import ChairBehavior
from chair_behavior.core.model import Intent, PersonObs, Posture, SafetyObs, TauntKind
from chair_behavior.core.params import BehaviorParams

DT = 0.05  # 20 Hz

PRESETS = {
    "none": dict(detected=False),
    "far": dict(detected=True, distance_m=3.0, intent=Intent.APPROACH, posture=Posture.STANDING),
    "near": dict(detected=True, distance_m=0.8, intent=Intent.APPROACH, posture=Posture.STANDING),
    "sit_sign": dict(detected=True, distance_m=0.6, intent=Intent.SIT_SIGN, posture=Posture.CROUCHING),
    "on_floor": dict(detected=True, distance_m=0.6, posture=Posture.ON_FLOOR),
    "seated": dict(detected=True, distance_m=0.3, posture=Posture.SITTING),
    "nan_distance": dict(detected=True, distance_m=math.nan),
}


class FakeEject:
    def __init__(self, ok=True):
        self.ok = ok

    def done(self):
        return True

    def succeeded(self):
        return self.ok


class FakeActuators:
    def __init__(self):
        self.ejects = 0
        self.taunts = []

    def eject(self):
        self.ejects += 1
        return FakeEject()

    def taunt(self, kind, state):
        self.taunts.append(kind)


class Harness:
    def __init__(self, **overrides):
        self.act = FakeActuators()
        self.bh = ChairBehavior(BehaviorParams(**overrides), self.act)
        self.now = 0.0
        self.person = "none"
        self.estop = False
        self.safety_alive = True
        self.cmds = []
        self.states = []

    def run(self, seconds, person=None):
        if person is not None:
            self.person = person
        for _ in range(int(round(seconds / DT))):
            self.now += DT
            if self.person is not None:
                self.bh.on_person(PersonObs(stamp=self.now, **PRESETS[self.person]))
            if self.safety_alive:
                self.bh.on_safety(SafetyObs(self.now, self.estop))
            r = self.bh.step(self.now)
            self.cmds.append((r.linear, r.angular))
            self.states.append(r.state)
        return self.bh.fsm.leaf

    def command(self, name):
        self.bh.command(name)
        return self.run(DT)

    def to_wary(self):
        self.command("auto")
        assert self.run(1.0, "far") == "WATCH"
        assert self.run(1.0, "near") == "WARY"


def test_starts_in_manual_and_does_not_move():
    h = Harness()
    assert h.run(1.0, "sit_sign") == "MANUAL"
    assert all(c == (0.0, 0.0) for c in h.cmds)
    assert h.act.ejects == 0


def test_full_cycle_sit_failed():
    h = Harness()
    h.to_wary()
    assert h.run(0.5, "sit_sign") == "ESCAPE"
    assert any(lin != 0.0 for lin, _ in h.cmds[-5:])
    assert h.act.ejects == 1
    assert h.run(2.0) == "OBSERVE"
    assert h.cmds[-1] == (0.0, 0.0)
    assert h.run(1.0, "on_floor") == "COOLDOWN"
    assert TauntKind.FAILED_SIT in h.act.taunts
    assert h.run(4.0, "far") == "WATCH"


def test_robot_lost_when_person_sits():
    h = Harness()
    h.to_wary()
    h.run(0.5, "sit_sign")
    h.run(2.0)
    assert h.run(1.0, "seated") == "COOLDOWN"
    assert h.act.taunts[-1] == TauntKind.ROBOT_LOST


@pytest.mark.parametrize("action", ["walk_away", "stand_still"])
def test_feint_returns_to_watch_without_eject(action):
    h = Harness()
    h.to_wary()
    if action == "walk_away":
        assert h.run(1.0, "far") == "WATCH"
    else:
        h.run(h.bh.params.wary_timeout_s, "near")
        assert "WATCH" in h.states[-20:]
    assert h.act.ejects == 0
    assert h.act.taunts == [TauntKind.FEINT]


def test_short_sit_sign_does_not_trigger_escape():
    h = Harness()
    h.to_wary()
    n = h.bh.params.sit_sign_on_frames - 1
    h.run(n * DT, "sit_sign")
    assert h.run(0.5, "near") == "WARY"
    assert h.act.ejects == 0


def test_estop_from_escape_requires_manual_reset():
    h = Harness()
    h.to_wary()
    h.run(0.4, "sit_sign")
    assert h.bh.fsm.leaf == "ESCAPE"
    h.estop = True
    assert h.run(DT) == "EMERGENCY"
    assert h.cmds[-1] == (0.0, 0.0)
    assert h.command("reset") == "EMERGENCY"  # 押されたままのリセットは無効
    h.estop = False
    assert h.run(2.0, "sit_sign") == "EMERGENCY"  # 解除しても勝手に復帰しない
    assert all(c == (0.0, 0.0) for c in h.cmds[-40:])
    assert h.command("reset") == "MANUAL"


def test_safety_signal_loss_triggers_emergency():
    h = Harness()
    h.to_wary()
    h.safety_alive = False
    assert h.run(h.bh.params.safety_timeout_s + 2 * DT) == "EMERGENCY"


def test_stale_perception_means_person_lost():
    h = Harness()
    h.command("auto")
    assert h.run(1.0, "far") == "WATCH"
    h.person = None  # 認識ノードが止まった
    assert h.run(1.0) == "SEARCH"


def test_no_double_eject_until_reload():
    h = Harness()
    h.to_wary()
    h.run(0.5, "sit_sign")
    h.run(2.0)
    h.run(1.0, "on_floor")
    h.run(4.0, "far")
    assert h.run(1.0, "near") == "WARY"
    h.run(1.0, "sit_sign")
    assert "ESCAPE" not in h.states[-20:]
    assert h.act.ejects == 1

    h.command("reload")
    assert h.bh.ctx.ejected  # AUTO 中の再装填は無効
    h.command("manual")
    h.command("reload")
    assert not h.bh.ctx.ejected
    h.to_wary()
    assert h.run(0.5, "sit_sign") == "ESCAPE"
    assert h.act.ejects == 2


def test_manual_cmd_times_out():
    h = Harness()
    h.bh.on_manual_cmd(0.3, 0.1, stamp=h.now)
    h.run(DT)
    assert h.cmds[-1] == (0.3, 0.1)
    h.run(1.0)
    assert h.cmds[-1] == (0.0, 0.0)


def test_nan_distance_is_not_near():
    h = Harness()
    h.command("auto")
    assert h.run(1.0, "nan_distance") == "WATCH"


def test_auto_requires_safety_signal_at_startup():
    h = Harness()
    h.safety_alive = False  # マイコンがまだ起動していない
    h.run(1.0, "far")
    assert h.command("auto") == "MANUAL"
    assert "EMERGENCY" not in h.states  # 未受信は「途絶」ではない
    h.safety_alive = True
    assert h.command("auto") == "SEARCH"


def test_autostart_waits_for_safety_signal():
    h = Harness(autostart=True)
    h.safety_alive = False
    assert h.run(1.0) == "MANUAL"
    h.safety_alive = True
    assert h.run(0.2) == "SEARCH"
    h.command("manual")
    assert h.run(0.5) == "MANUAL"  # 一度 AUTO に入ったら autostart は再発火しない
