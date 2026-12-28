"""cmd_vel（前後の速さ・旋回の速さ）→ 左右のドライバへの速度指令 [mV]．"""
import math
from dataclasses import dataclass


@dataclass
class DriveParams:
    wheel_radius_m: float = 0.075
    tread_m: float = 0.386
    gear_ratio: float = 100.0     # モーター → ギヤの出力軸（BLH230K-100）
    pulley_ratio: float = 1.0     # ギヤの出力軸 → 車輪
    sign_l: int = 1
    sign_r: int = -1
    mv_per_motor_rpm: float = 1.25
    mv_offset: float = 0.0        # 回すときに足す（回り始めの不感帯の分）
    max_mv: int = 3300


def wheel_motor_rpm(v, w, p: DriveParams):
    """前進 v [m/s]，左旋回 w [rad/s] → 左右のモーター軸の回転数（前進を正）"""
    k = 60.0 / (2 * math.pi * p.wheel_radius_m) * p.gear_ratio * p.pulley_ratio
    return (v - w * p.tread_m / 2) * k, (v + w * p.tread_m / 2) * k


def rpm_to_mv(rpm, p: DriveParams):
    if abs(rpm) < 1e-6:
        return 0.0
    return math.copysign(abs(rpm) * p.mv_per_motor_rpm + p.mv_offset, rpm)


def twist_to_mv(v, w, p: DriveParams):
    """→ (l_mv, r_mv, 切ったか)．"""
    rl, rr = wheel_motor_rpm(v, w, p)
    ml, mr = rpm_to_mv(rl, p), rpm_to_mv(rr, p)
    peak = max(abs(ml), abs(mr))
    clipped = peak > p.max_mv
    if clipped:
        ml, mr = ml * p.max_mv / peak, mr * p.max_mv / peak
    return int(round(p.sign_l * ml)), int(round(p.sign_r * mr)), clipped


def max_speed_mps(p: DriveParams):
    """まっすぐ進むときの最高速度の見込み"""
    rpm = (p.max_mv - p.mv_offset) / p.mv_per_motor_rpm
    return rpm / (p.gear_ratio * p.pulley_ratio) / 60.0 * 2 * math.pi * p.wheel_radius_m
