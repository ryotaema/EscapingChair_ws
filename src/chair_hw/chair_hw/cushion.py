"""座布団の残りの枚数と，シリンダの位置（0 点から伸ばした時間）から，射出機構の手順を組み立てる．ROS に依存しない．

シリンダには位置のセンサが無いので，位置は「一番下まで縮めた 0 点から，速さ 100% で伸ばした時間 [ms]」で持つ．
座布団が n 枚残っているときに一番上の座布団が投げる高さに来る位置は
    target(n) = top_ms − step_ms × (n − 1)
（12/11 に測った値: 1 枚 4800 ms，2 枚 3400 ms → top_ms 4800，step_ms 1400）．
位置が分からないとき（起動直後，手でシリンダを動かしたあと，手順が失敗したあと）は，先に 0 点まで縮めてから伸ばす．
"""
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class CushionStack:
    per_load: int = 2            # 座布団を入れるとき（reload のあと）に入れる枚数
    top_ms: int = 4800           # 残り 1 枚のとき，0 点から伸ばす時間
    step_ms: int = 1400          # 1 枚分
    home_lines: list = field(default_factory=list)   # 0 点に縮める手順（reload_steps）
    eject_lines: list = field(default_factory=list)  # 投げてリンクを戻す手順（eject_steps）
    count: int = -1              # 残りの枚数（-1 なら per_load）
    pos_ms: Optional[int] = None  # シリンダの位置．None = 分からない

    def __post_init__(self):
        if self.count < 0:
            self.count = self.per_load

    def target(self, n: int) -> int:
        return max(0, self.top_ms - self.step_ms * (n - 1))

    def check(self) -> str:
        """設定のおかしいところ（なければ ''）"""
        if self.per_load < 1:
            return f'cushions_per_load が {self.per_load}（1 以上にする）'
        if self.top_ms - self.step_ms * (self.per_load - 1) < 0:
            return f'{self.per_load} 枚は入らない（cushion_top_ms − cushion_step_ms × (枚数 − 1) が負）'
        return ''

    @property
    def armed(self) -> bool:
        """一番上の座布団が投げる高さにある（すぐ投げられる）"""
        return self.count > 0 and self.pos_ms is not None and self.pos_ms == self.target(self.count)

    def plan(self, parts):
        """parts（'reload' / 'arm' / 'eject' の並び）→ (手順の行, 終わったあとの位置, 終わったあとの枚数)"""
        lines, pos, n = [], self.pos_ms, self.count
        for part in parts:
            if part == 'reload':
                lines += self.home_lines
                pos, n = 0, self.per_load
            elif part == 'eject':
                lines += self.eject_lines
                n = max(0, n - 1)
            elif part == 'arm':
                if n <= 0:
                    continue  # 残っていなければ押し上げない
                t = self.target(n)
                if pos is None or pos > t:
                    lines += self.home_lines  # 位置が分からない・上げすぎ → 0 点から
                    pos = 0
                if t > pos:
                    lines += [f'cyl extend {t - pos}', f'wait_cyl {(t - pos) / 1000 + 1.0:.1f}']
                pos = t
            else:
                raise ValueError(part)
        return lines, pos, n
