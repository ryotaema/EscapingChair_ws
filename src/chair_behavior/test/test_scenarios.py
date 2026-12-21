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
        self.eject_ok = True

    def eject(self):
        self.ejects += 1
        return FakeEject(self.eject_ok)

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
    assert h.act.ejects == 1  # 座布団は逃走と同時に出す（けが防止）
    assert h.run(2.0) == "OBSERVE"
    assert h.cmds[-1] == (0.0, 0.0)
    assert h.act.taunts[-1] == TauntKind.ESCAPED  # 逃げ切ったら煽る（音声は画像を見てセリフを作る）
    assert h.run(1.0, "on_floor") == "COOLDOWN"
    assert h.act.taunts[-1] == TauntKind.FAILED_SIT  # 逃げ切った直後でも，尻もちは間引かない
    assert h.run(4.0, "far") == "RETURN"  # 人が離れたら，逃げた分だけ前進して戻る
    assert h.cmds[-1][0] > 0.0
    assert h.run(3.0) == "WATCH"
    assert abs(h.bh.ctx.offset_m) < 0.02


@pytest.mark.parametrize("distance", [0.79, 0.93, math.nan])
def test_uncertain_seat_keeps_stopped(monkeypatch, distance):
    monkeypatch.setitem(PRESETS, "low", dict(detected=True, distance_m=distance, posture=Posture.SITTING))
    h = Harness(seat_confirm_distance_m=0.7)
    h.command("auto")
    assert h.run(2.0, "low") == "LOW_HOLD"
    assert TauntKind.ROBOT_LOST not in h.act.taunts
    assert h.act.ejects == 0 and all(cmd == (0., 0.) for cmd in h.cmds)
    assert h.run(0.2, "seated") == "LOW_HOLD"
    assert h.run(0.5, "seated") == "OCCUPIED"
    assert h.act.taunts.count(TauntKind.ROBOT_LOST) == 1


def test_low_hold_safety_loss(monkeypatch):
    monkeypatch.setitem(PRESETS, "low", dict(detected=True, distance_m=0.9, posture=Posture.SITTING))
    h = Harness(seat_confirm_distance_m=0.7)
    h.to_wary()
    assert h.run(1.0, "low") == "LOW_HOLD"
    h.safety_alive = False
    assert h.run(0.7) == "EMERGENCY"


def test_robot_lost_when_person_sits():
    h = Harness()
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    assert h.run(1.0, "seated") == "OCCUPIED"
    assert h.act.taunts[-1] == TauntKind.ROBOT_LOST
    assert h.run(3.0) == "OCCUPIED"  # 座っている間は動かない
    assert all(c == (0.0, 0.0) for c in h.cmds[-60:])
    assert h.run(h.bh.params.occupied_clear_s + 0.2, "far") == "COOLDOWN"


def test_feint_crouch_does_not_eject_when_confirm_is_set():
    h = Harness(eject_confirm_s=0.4)
    h.to_wary()
    assert h.run(0.35, "sit_sign") == "ESCAPE"  # しゃがみかけて，腰が止まる
    h.run(2.0, "near")
    assert h.act.ejects == 0
    assert not h.bh.ctx.ejected  # 座布団は残るので，次は逃げられる
    assert h.bh.ctx.offset_m < -0.5


def test_seated_without_escape_is_noticed():
    h = Harness(require_cushion_for_escape=True)
    h.command("auto")
    h.run(1.0, "far")
    assert h.run(1.0, "seated") == "OCCUPIED"  # WATCH 中に座られても気づく
    assert h.act.taunts[-1] == TauntKind.ROBOT_LOST


def test_return_aborts_when_person_comes_near():
    h = Harness()
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    h.run(1.0, "on_floor")
    assert h.run(3.5, "far") == "RETURN"
    assert h.run(0.5, "near") == "WARY"
    assert h.cmds[-1] == (0.0, 0.0)
    assert h.bh.ctx.offset_m < -0.1  # 戻りきっていない分は覚えている


def test_reload_in_manual_keeps_home_but_manual_drive_resets_it():
    h = Harness()
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    offset = h.bh.ctx.offset_m
    assert offset < -0.5
    h.command("manual")  # オペレーターの再装填（MANUAL を通るだけ）
    h.command("reload")
    h.command("auto")
    assert h.bh.ctx.offset_m == offset
    h.command("manual")
    h.bh.on_manual_cmd(0.2, 0.0, stamp=h.now)  # 手で動かした
    h.run(0.2)
    assert h.bh.ctx.offset_m == 0.0


def test_sit_sign_right_after_watch_escapes_without_waiting_for_wary():
    h = Harness()
    h.command("auto")
    assert h.run(0.3, "far") == "WATCH"
    assert h.run(0.4, "sit_sign") == "ESCAPE"  # watch_min_s（1 秒）を待たない


def test_no_return_when_disabled():
    h = Harness(return_home=False)
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    h.run(1.0, "on_floor")
    assert h.run(6.0, "far") == "WATCH"
    assert "RETURN" not in h.states


def test_confirmed_eject_waits_for_sit_sign_to_continue():
    h = Harness(eject_confirm_s=0.4)
    h.to_wary()
    assert h.run(0.5, "sit_sign") == "ESCAPE"
    assert h.act.ejects == 0
    h.run(0.5)
    assert h.act.ejects == 1


@pytest.mark.parametrize("action", ["walk_away", "stand_still"])
def test_feint_returns_to_watch_without_eject(action):
    h = Harness(taunt_min_gap_s=0.0)  # 既定（3 秒）だと，始めの一言の直後のフェイントは言わない
    h.to_wary()
    if action == "walk_away":
        assert h.run(1.0, "far") == "WATCH"
    else:
        h.run(h.bh.params.wary_timeout_s, "near")
        assert "WATCH" in h.states[-20:]
    assert h.act.ejects == 0
    assert h.act.taunts == [TauntKind.READY, TauntKind.FEINT]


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
    h.run(1.0, "sit_sign")
    h.run(1.5)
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
    h.run(1.0, "far")  # 人が離れてから AUTO に戻す（座る兆候のままなら WATCH からすぐ逃げる）
    h.to_wary()
    assert h.run(1.0, "sit_sign") == "ESCAPE"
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


def test_no_return_while_person_vanished_near_the_chair():
    # 座面のセンサがないので，近くで見えなくなった人は座っている（カメラの死角）かもしれない
    h = Harness()
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    assert h.bh.ctx.offset_m < -0.5
    h.run(12.0, "none")  # 0.6 m で見えなくなった（OBSERVE・COOLDOWN を過ぎても）
    assert "RETURN" not in h.states
    assert all(c == (0.0, 0.0) for c in h.cmds[-200:])
    h.run(2.0, "far")  # 離れたところで人が見えたら戻ってよい
    assert "RETURN" in h.states[-40:]


def test_person_lost_far_away_still_returns():
    h = Harness()
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    h.run(1.0, "on_floor")
    h.run(1.0, "far")
    h.run(5.0, "none")  # 3 m 先で見えなくなっただけ
    assert "RETURN" in h.states


def test_vanish_rule_can_be_disabled():
    h = Harness(seat_vanish_distance_m=0.0)
    h.to_wary()
    h.run(1.0, "sit_sign")
    h.run(1.5)
    h.run(12.0, "none")
    assert "RETURN" in h.states


def test_manual_eject_marks_ejected_so_it_does_not_escape():
    h = Harness()
    h.command("ejected")  # MANUAL のまま，コントローラで射出した
    assert h.bh.ctx.ejected
    h.to_wary()
    h.run(1.0, "sit_sign")
    assert "ESCAPE" not in h.states[-20:]
    assert h.act.ejects == 0


def test_ejected_command_is_ignored_in_auto():
    h = Harness()
    h.command("auto")
    h.run(0.2)
    h.command("ejected")
    h.run(0.2)
    assert not h.bh.ctx.ejected


def _escape_once(h):
    assert h.run(1.0, "near") == "WARY"
    assert h.run(0.5, "sit_sign") == "ESCAPE"
    h.run(2.0)
    h.run(1.0, "on_floor")
    h.run(4.0, "far")
    h.run(3.0)


def test_two_cushions_escape_twice_then_stop():
    h = Harness(cushions_per_load=2)
    assert h.bh.ctx.cushions == 2
    h.command("auto")
    h.run(1.0, "far")
    _escape_once(h)
    assert h.act.ejects == 1 and h.bh.ctx.cushions == 1 and not h.bh.ctx.ejected
    _escape_once(h)
    assert h.act.ejects == 2 and h.bh.ctx.cushions == 0 and h.bh.ctx.ejected
    h.run(1.0, "near")
    h.run(1.0, "sit_sign")
    assert "ESCAPE" not in h.states[-30:]  # 残っていなければ逃げない
    h.command("manual")
    h.command("reload")
    assert h.bh.ctx.cushions == 2


def test_manual_eject_takes_one_of_two():
    h = Harness(cushions_per_load=2)
    h.command("ejected")
    assert h.bh.ctx.cushions == 1 and not h.bh.ctx.ejected


def test_cushions_at_start_from_gui():
    """GUI で 1 枚投げてから自動運転を起動したとき（残り 1 枚を引き継ぐ）．入れ直せば装填枚数に戻る"""
    h = Harness(cushions_per_load=2, cushions_at_start=1)
    assert h.bh.ctx.cushions == 1
    h.command("reload")
    assert h.bh.ctx.cushions == 2


def test_eject_refused_keeps_cushion_count():
    """射出機構が前の手順の途中で断ったとき，残りの枚数を減らさない（12/11 の通しで 0 枚になり逃げなくなった）"""
    h = Harness(cushions_per_load=2)
    h.command("auto")
    h.run(1.0, "far")
    h.act.eject_ok = False
    assert h.run(1.0, "near") == "WARY"
    h.run(0.5, "sit_sign")
    assert "ESCAPE" in h.states
    assert h.act.ejects == 1 and h.bh.ctx.cushions == 2


def test_ready_line_every_time_auto_starts():
    h = Harness()
    h.run(0.5)
    assert h.act.taunts == []
    h.command("auto")
    assert h.act.taunts == [TauntKind.READY]
    h.run(1.0)
    h.command("manual")
    h.command("auto")          # 座布団を入れ直して再開したときも言う
    assert h.act.taunts == [TauntKind.READY, TauntKind.READY]
