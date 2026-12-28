"""射出（と装填に戻す）手順を，1 行 1 動作の文字列で書いて順に実行する．"""
import time

CYL_ACTIONS = ('extend', 'retract', 'stop')


def parse(lines, names=None):
    """文字列のリスト → 動作のリスト．"""
    names = names or {}
    steps = []
    for i, raw in enumerate(lines, 1):
        words = raw.split('#')[0].split()
        if not words:
            continue
        try:
            steps.append(_parse_one(words, names))
        except (ValueError, IndexError) as e:
            raise ValueError(f'{i} 行目「{raw.strip()}」: {e}') from None
    return steps


def _parse_one(w, names):
    op = w[0]
    if op == 'servo':
        arg = w[1]
        if arg == 'off':
            return ('servo', 0)
        if arg in ('fire', 'hold'):
            us = int(names.get(f'servo_{arg}_us', 0))
            if us <= 0:
                raise ValueError(f'servo_{arg}_us がまだ決まっていない（0）')
            return ('servo', us)
        us = int(arg)
        if not 500 <= us <= 2500:
            raise ValueError('パルス幅は 500〜2500 µs')
        return ('servo', us)
    if op == 'cyl':
        action = w[1]
        if action not in CYL_ACTIONS:
            raise ValueError(f'cyl のあとは {" / ".join(CYL_ACTIONS)}')
        ms = int(w[2]) if len(w) > 2 else 0
        duty = int(w[3]) if len(w) > 3 else 100
        if not 0 <= ms <= 65535 or not 1 <= duty <= 100:
            raise ValueError('ms は 0〜65535，速さは 1〜100 %')
        return ('cyl', action, ms, duty)
    if op == 'wait':
        return ('wait', float(w[1]))
    if op == 'wait_cyl':
        return ('wait_cyl', float(w[1]) if len(w) > 1 else 3.0)
    raise ValueError(f'知らない動作 {op}（servo / cyl / wait / wait_cyl）')


class Sequence:
    """update() を周期的に呼ぶと順に進む．"""

    def __init__(self, steps, act, clock=time.monotonic):
        self.steps = list(steps)
        self.act = act
        self.clock = clock
        self.i = 0
        self.until = None
        self.started_cyl = False
        self.log = []  # 実行した動作（表示用）
        self.failed = ''  # 失敗したときの理由（そこで止まる）

    @property
    def done(self):
        return self.i >= len(self.steps) or bool(self.failed)

    def update(self, status):
        """status: STATUS の dict（無ければ None）．"""
        now = self.clock()
        while not self.done:
            s = self.steps[self.i]
            if s[0] == 'wait':
                if self.until is None:
                    self.until = now + s[1]
                if now < self.until:
                    return False
            elif s[0] == 'wait_cyl':
                if self.until is None:
                    self.until = now + s[1]
                    self.started_cyl = False
                moving = bool(status) and 'CYL_MOVING' in status['state']
                self.started_cyl |= moving
                if moving and now >= self.until:
                    self.failed = f'wait_cyl {s[1]:g}: 時間内にシリンダが止まらない'
                    self.act.cyl('stop', 0, 100)
                    return True
                # 指令の直後はまだ CYL_MOVING が立っていないことがあるので，0.2 秒は待つ
                if now < self.until and (moving or (not self.started_cyl and now < self.until - s[1] + 0.2)):
                    return False
            elif s[0] == 'servo':
                self.act.servo(s[1])
            elif s[0] == 'cyl':
                self.act.cyl(s[1], s[2], s[3])
            self.log.append(' '.join(str(x) for x in s))
            self.i += 1
            self.until = None
        return True
