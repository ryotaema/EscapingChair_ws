#!/usr/bin/env python3
"""sim を条件ごと・seed ごとに何回も回して，椅子の振る舞いと認識を比べる（カメラ位置・姿勢推定モデルの比較など）．

  python3 tools/sim_eval.py                          # 既定の条件（カメラ位置 2 案 × モデル）を seed 8 個ずつ
  python3 tools/sim_eval.py --seeds 4 --duration 300 --parallel 6
  python3 tools/sim_eval.py --config "now:camera_z=0.86,camera_pitch=20,camera_hfov=90,detector=rtmo_s" \\
                            --config "tall:camera_z=1.1,camera_pitch=30,camera_hfov=103,detector=rtmo_s"
  python3 tools/sim_eval.py --report-only --out sim_eval_out   # 結果の集計だけやり直す

- 認識は疑似関節（perception:=synthetic）．detector で姿勢推定モデルの弱点のまね方を選ぶ（core/synthetic.py）．
- Gazebo はカメラの描画を切って，実時間より速く回す（--rtf）．並列に回すときは ROS_DOMAIN_ID と
  IGN_PARTITION を分ける．
- 各回の結果は OUT/<条件>_s<seed>.json，集計は OUT/summary.md．
先に colcon build して install/setup.bash を読み込んでおくこと．
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

DEFAULT_CONFIGS = {
    # 仮置き（URDF）：背もたれの上，0.86 m，20° 下向き．水平 68° は前カメラを 640x480 で使うときの値
    "now_rtmo_s": "camera_z=0.86,camera_pitch=20,camera_hfov=68,detector=rtmo_s",
    "now_topdown_m": "camera_z=0.86,camera_pitch=20,camera_hfov=68,detector=topdown_m",
    # 案：1.1 m，30° 下向き（camera_coverage.py で座る途中の肩・腰・膝が 0.4〜0.8 m で写る）
    "tall_rtmo_s": "camera_z=1.1,camera_pitch=30,camera_hfov=68,detector=rtmo_s",
    "tall_topdown_m": "camera_z=1.1,camera_pitch=30,camera_hfov=68,detector=topdown_m",
    # 参考：以前の仮の画角（水平 90°）．画角が狭くなった影響を見る
    "now90_rtmo_s": "camera_z=0.86,camera_pitch=20,camera_hfov=90,detector=rtmo_s",
    # 参考：姿勢推定が近距離でも取りこぼさない場合（判定ロジックだけの限界）
    "now_ideal": "camera_z=0.86,camera_pitch=20,camera_hfov=68,detector=ideal",
    # 参考：認識を通さず sim の真値をそのまま behavior に渡す（振る舞い側の限界）
    "truth": "perception=truth",
}


def fast_world(out_dir: str, rtf: float) -> str:
    """カメラの描画（Sensors）を外し，実時間比を上げた world を作る"""
    share = subprocess.run(["ros2", "pkg", "prefix", "--share", "chair_gazebo"], capture_output=True, text=True,
                           check=True).stdout.strip()
    sdf = open(os.path.join(share, "worlds", "arena.sdf")).read()
    sdf = re.sub(r'<plugin filename="ignition-gazebo-sensors-system".*?</plugin>', "", sdf, flags=re.S)
    sdf = re.sub(r"<real_time_factor>[^<]*</real_time_factor>", f"<real_time_factor>{rtf}</real_time_factor>", sdf)
    path = os.path.abspath(os.path.join(out_dir, "world_fast.sdf"))
    with open(path, "w") as f:
        f.write(sdf)
    return path


def run_one(slot: int, name: str, args: dict, seed: int, a, world: str) -> str:
    args = dict(args)
    out = os.path.abspath(os.path.join(a.out, f"{name}_s{seed}.json"))
    if os.path.exists(out) and not a.force:
        return f"{name} s{seed}: 既にある（--force で上書き）"
    # Gazebo のパーティションは回ごとに変える（前の回の Gazebo が残っていても混ざらない）
    part = f"sim_eval_{os.getpid()}_{name}_s{seed}"
    env = dict(os.environ, ROS_DOMAIN_ID=str(a.domain_base + slot), IGN_PARTITION=part, GZ_PARTITION=part)
    cmd = ["ros2", "launch", "chair_bringup", "sim.launch.py", "gui:=false", f"world:={world}",
           f"perception:={args.pop('perception', 'synthetic')}", f"seed:={seed}", f"eval_out:={out}", f"eval_duration:={a.duration}",
           f"eval_label:={name}"] + [f"{k}:={v}" for k, v in args.items()]
    log = open(os.path.join(a.out, "logs", f"{name}_s{seed}.log"), "w")
    t0 = time.monotonic()
    # launch が終わっても Gazebo（ign gazebo）が残ることがあるので、プロセスグループごと止める
    proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    timed_out = False
    try:
        proc.wait(timeout=a.duration / 0.8 + 120)
    except subprocess.TimeoutExpired:
        timed_out = True
    _kill_group(proc)
    if timed_out:
        return f"{name} s{seed}: 時間切れ（logs を確認）"
    ok = os.path.exists(out)
    return f"{name} s{seed}: {'完了' if ok else '失敗（logs を確認）'} {time.monotonic() - t0:.0f} s"


def _kill_group(proc: subprocess.Popen) -> None:
    for sig, wait in ((signal.SIGINT, 10), (signal.SIGKILL, 0)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            try:
                os.killpg(proc.pid, 0)  # まだ残っているか
            except ProcessLookupError:
                return
            time.sleep(0.5)
    proc.wait()


def parse_config(s: str) -> tuple[str, dict]:
    name, _, body = s.partition(":")
    return name, dict(kv.split("=", 1) for kv in body.split(",") if kv)


# ---------- 集計 ----------
def pct(n: int, d: int) -> str:
    return f"{100 * n / d:.0f}%（{n}/{d}）" if d else "—"


def med(xs) -> str:
    return f"{np.median(xs):.2f}" if len(xs) else "—"


def report(out_dir: str, names: list[str]) -> str:
    rows = []
    for name in names:
        files = sorted(glob.glob(os.path.join(out_dir, f"{name}_s*.json")))
        if not files:
            continue
        rs = [json.load(open(f)) for f in files]
        s = [r["summary"] for r in rs]
        sits = sum(x["sit_trials"] for x in s)
        fell = sum(x["sit_fell"] for x in s)
        seated = sum(x["sit_seated"] for x in s)
        sign = [v for x in s for v in x["sit_sign_after_s"]]
        esc = [v for x in s for v in x["escape_after_s"]]
        fc = sum(x["feint_trials"]["feint_crouch"] for x in s)
        fce = sum(x["feint_escapes"]["feint_crouch"] for x in s)
        fs = sum(x["feint_trials"]["feint_stop"] for x in s)
        fse = sum(x["feint_escapes"]["feint_stop"] for x in s)
        # 射出を数え始める前の結果には無い
        fcj = sum(x["feint_ejects"]["feint_crouch"] for x in s) if all("feint_ejects" in x for x in s) else None
        sj = sum(x["sit_ejects"] for x in s) if all("sit_ejects" in x for x in s) else None
        near = [r["near"] for r in rs]
        nf = sum(n["frames"] for n in near)
        rows.append([name, str(len(rs)), pct(sits - len(esc), sits), med(esc), med(sign),
                     pct(sum(n["hip"] for n in near), nf), pct(sum(n["detected"] for n in near), nf),
                     pct(fce, fc), "—" if fcj is None else pct(fcj, fc), pct(fse, fs), pct(fell, sits),
                     "—" if sj is None else pct(sj, sits)])
    head = ["条件", "回数", "座ろうとしたのに逃げなかった", "逃げ始めるまで [s]", "座る兆候が初めて出るまで [s]",
            "0.8 m 以内で腰が取れた", "0.8 m 以内で人を検出", "しゃがみかけで逃げた", "しゃがみかけで射出",
            "立ち止まりで逃げた", "座らせなかった（尻もち）", "座ろうとしたときに射出"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    lines += ["| " + " | ".join(r) + " |" for r in rows]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", action="append", default=[], help="名前:引数=値,...（sim.launch.py の引数）")
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--seed-base", type=int, default=1)
    ap.add_argument("--duration", type=float, default=600.0, help="1 回の長さ（sim 時間 [s]）")
    ap.add_argument("--rtf", type=float, default=4.0, help="実時間比の目標（CPU が追いつかなければ下がる）")
    ap.add_argument("--parallel", type=int, default=6)
    ap.add_argument("--domain-base", type=int, default=60, help="並列ごとの ROS_DOMAIN_ID の始まり")
    ap.add_argument("--out", default="sim_eval_out")
    ap.add_argument("--force", action="store_true", help="結果があってもやり直す")
    ap.add_argument("--report-only", action="store_true")
    a = ap.parse_args()

    configs = dict(parse_config(c) for c in a.config) if a.config else \
        {k: dict(kv.split("=") for kv in v.split(",")) for k, v in DEFAULT_CONFIGS.items()}
    os.makedirs(os.path.join(a.out, "logs"), exist_ok=True)

    if not a.report_only:
        if not os.environ.get("AMENT_PREFIX_PATH"):
            sys.exit("先に source install/setup.bash を実行する")
        world = fast_world(a.out, a.rtf)
        jobs = [(name, args, a.seed_base + i) for i in range(a.seeds) for name, args in configs.items()]
        print(f"{len(jobs)} 回（{len(configs)} 条件 × {a.seeds} seed），各 {a.duration:.0f} 秒（sim），並列 {a.parallel}")
        slots = list(range(a.parallel))
        with ThreadPoolExecutor(a.parallel) as ex:
            def job(j):
                slot = slots.pop()
                try:
                    return run_one(slot, *j, a, world)
                finally:
                    slots.append(slot)
            for msg in ex.map(job, jobs):
                print(msg, flush=True)

    table = report(a.out, list(configs))
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write(table + "\n")
    print("\n" + table)


if __name__ == "__main__":
    main()
