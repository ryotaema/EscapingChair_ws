import pytest

from chair_behavior.core.fsm import HierarchicalStateMachine, State, Transition


class Recorder(State):
    def __init__(self, log, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.log = log

    def on_enter(self, ctx):
        self.log.append(f"enter {self.name}")

    def on_exit(self, ctx):
        self.log.append(f"exit {self.name}")


def make(transitions, log=None):
    log = [] if log is None else log
    states = [
        Recorder(log, "ROOT", initial="A"),
        Recorder(log, "A", "ROOT", initial="A1"),
        Recorder(log, "A1", "A"),
        Recorder(log, "A2", "A"),
        Recorder(log, "B", "ROOT"),
    ]
    return HierarchicalStateMachine(states, transitions, root="ROOT"), log


def test_start_descends_initial_children():
    fsm, log = make([])
    fsm.start(None, 0.0)
    assert fsm.path == "ROOT/A/A1"
    assert log == ["enter ROOT", "enter A", "enter A1"]


def test_exit_and_enter_order_uses_common_ancestor():
    fsm, log = make([Transition("A1", "B", event="go")])
    fsm.start(None, 0.0)
    log.clear()
    fsm.step(None, {"go"}, 1.0)
    assert fsm.path == "ROOT/B"
    assert log == ["exit A1", "exit A", "enter B"]


def test_parent_transition_has_priority():
    fsm, _ = make([
        Transition("A1", "A2", event="x"),
        Transition("ROOT", "B", event="x"),
    ])
    fsm.start(None, 0.0)
    fsm.step(None, {"x"}, 0.0)
    assert fsm.leaf == "B"


def test_transition_to_active_state_is_ignored():
    fsm, log = make([Transition("ROOT", "A", event="x")])
    fsm.start(None, 0.0)
    log.clear()
    assert fsm.step(None, {"x"}, 0.0) is None
    assert log == []


def test_after_uses_time_since_source_entered():
    fsm, _ = make([Transition("A1", "A2", after=2.0)])
    fsm.start(None, 0.0)
    fsm.step(None, set(), 1.9)
    assert fsm.leaf == "A1"
    fsm.step(None, set(), 2.0)
    assert fsm.leaf == "A2"


def test_guard_blocks_transition():
    fsm, _ = make([Transition("A1", "B", event="go", guard=lambda ctx: ctx["ok"])])
    fsm.start(None, 0.0)
    fsm.step({"ok": False}, {"go"}, 0.0)
    assert fsm.leaf == "A1"
    fsm.step({"ok": True}, {"go"}, 0.0)
    assert fsm.leaf == "B"


def test_undefined_state_is_rejected():
    with pytest.raises(ValueError):
        make([Transition("A1", "NOPE", event="go")])
