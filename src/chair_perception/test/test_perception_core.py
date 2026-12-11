import math

import numpy as np
import pytest

from chair_perception.core.camera import CameraModel
from chair_perception.core.classify import (INTENT_APPROACH, INTENT_SIT_SIGN, POSTURE_CROUCHING,
                                            POSTURE_ON_FLOOR, POSTURE_SITTING, POSTURE_STANDING)
from chair_perception.core.features import measure
from chair_perception.core.params import PerceptionParams
from chair_perception.core.pipeline import Pipeline
from chair_perception.core.synthetic import DetectorModel, degrade, faces_camera, joints_3d, observe, torso_context

# URDF の仮置きと同じ: 背もたれ上部 x=-0.07 z=0.86、20° 下向き、水平画角 90°、640x480
CAM = CameraModel.from_fov(640, 480, math.radians(90), [-0.07, 0.0, 0.86], math.radians(20))


def person(x, y=0.0, hip=0.9, facing_camera=True):
    yaw = math.pi if facing_camera else 0.0  # 椅子は +x を向く。人がこちらを向く = -x 向き
    return observe(CAM, joints_3d(x, y, yaw, hip), facing_camera)


def test_camera_roundtrip():
    p = np.array([1.5, 0.3, 0.4])
    u, v = CAM.project(p)
    assert np.allclose(CAM.point_at_depth(u, v, (CAM.rotation.T @ (p - CAM.position))[2]), p)
    g = CAM.intersect_height(u, v, 0.4)
    assert np.allclose(g, p)
    assert CAM.intersect_height(320, 0, 0.0) is None  # 画像上端は水平より上を見ている → 床に届かない


@pytest.mark.parametrize("x, hip, facing", [
    (3.0, 0.9, True), (1.5, 0.9, True), (0.45, 0.9, False),   # 立っている
    (0.45, 0.45, False), (0.45, 0.2, False),                  # 背を向けて座る・尻もち（足が奥に出る）
    (1.2, 0.45, True), (1.2, 0.2, True),                      # こちらを向いて座る（足が手前に出る）
])
def test_measure_distance_and_hip(x, hip, facing):
    kp, sc = person(x, hip=hip, facing_camera=facing)
    m = measure(kp, sc, CAM, PerceptionParams())
    assert m.distance_m == pytest.approx(x, abs=0.05)
    assert m.hip_height_m == pytest.approx(hip, abs=0.05)
    assert m.bearing_rad == pytest.approx(0.0, abs=0.05)


def test_ground_only_when_hips_too_small():
    # 遠くて腰幅が物差しに使えない（20 px 未満）ときは足首と床で求める
    kp, sc = person(4.5)
    m = measure(kp, sc, CAM, PerceptionParams())
    assert m.source == "ground"
    assert m.distance_m == pytest.approx(4.5, abs=0.1)


def test_measure_torso_when_ankles_cut():
    # 2.0 m で足首を画面外に見切れさせる（足首のスコアを 0 に）
    kp, sc = person(2.0)
    sc[[11, 12, 15, 16]] = [0.9, 0.0, 0.0, 0.0]  # 片側の腰も隠れて腰幅は使えない
    m = measure(kp, sc, CAM, PerceptionParams())
    assert m.source == "torso"
    assert m.distance_m == pytest.approx(2.0, rel=0.1)


def run_sequence(frames, params=None, dt=1 / 15):
    pipe = Pipeline(CAM, params)
    results = []
    for i, (x, hip, facing) in enumerate(frames):
        kp, sc = person(x, hip=hip, facing_camera=facing)
        results.append(pipe.process(i * dt, kp[None], sc[None]).target)
    return results


def test_approach_then_sit_sign_then_sitting():
    fps = 15
    frames = [(3.0 - 0.8 * i / fps, 0.9, True) for i in range(int(2.5 * fps))]          # 0.8 m/s で接近
    frames += [(0.45, 0.9, False)] * fps                                                 # 背を向けて立つ
    frames += [(0.45, 0.9 - 0.45 * i / fps, False) for i in range(fps)]                  # 1 秒で腰を下ろす
    frames += [(0.45, 0.45, False)] * fps                                                # 座った
    r = run_sequence(frames)
    approach = r[10:int(2.5 * fps)]
    assert sum(t.j.intent == INTENT_APPROACH for t in approach) > 0.8 * len(approach)
    assert all(t.j.posture == POSTURE_STANDING for t in r[: int(3.5 * fps)])
    lowering = r[int(3.5 * fps):int(4.5 * fps)]
    assert sum(t.j.intent == INTENT_SIT_SIGN for t in lowering) >= 5
    assert any(t.j.posture == POSTURE_CROUCHING for t in lowering)
    assert r[-1].j.posture == POSTURE_SITTING
    assert r[-1].j.intent != INTENT_SIT_SIGN


def test_standing_still_is_not_sit_sign():
    r = run_sequence([(0.6, 0.9, False)] * 45)
    assert all(t.j.intent != INTENT_SIT_SIGN for t in r)
    assert r[-1].j.posture == POSTURE_STANDING


def test_on_floor():
    frames = [(1.2, 0.9, True)] * 30 + [(1.2, 0.9 - 0.7 * i / 5, True) for i in range(5)] + [(1.2, 0.2, True)] * 15
    r = run_sequence(frames)
    assert r[-1].j.posture == POSTURE_ON_FLOOR


def test_target_is_nearest_with_hysteresis():
    pipe = Pipeline(CAM)
    a, b = person(2.0, 0.6), person(2.2, -0.6)
    kp = np.stack([a[0], b[0]])
    sc = np.stack([a[1], b[1]])
    r = pipe.process(0.0, kp, sc)
    assert r.target.m.distance_m == pytest.approx(2.0, abs=0.1)
    first = r.target.track_id
    # 少しだけ近い人が出ても切り替えない
    b = person(1.9, -0.6)
    r = pipe.process(0.1, np.stack([a[0], b[0]]), np.stack([a[1], b[1]]))
    assert r.target.track_id == first
    # 十分近ければ切り替える
    b = person(1.4, -0.6)
    r = pipe.process(0.2, np.stack([a[0], b[0]]), np.stack([a[1], b[1]]))
    assert r.target.track_id != first


def test_tracks_keep_ids():
    pipe = Pipeline(CAM)
    ids = []
    for i in range(10):
        a, b = person(2.0 - 0.05 * i, 0.6), person(2.5, -0.7)
        r = pipe.process(i / 15, np.stack([a[0], b[0]]), np.stack([a[1], b[1]]))
        ids.append(tuple(p.track_id for p in r.people))
    assert len(set(ids)) == 1


def test_faces_camera():
    assert faces_camera(CAM, 1.5, 0.0, math.pi)      # こちらを向いて立つ
    assert not faces_camera(CAM, 0.45, 0.0, 0.0)     # 座面に背を向ける


def test_degraded_keypoints_still_measure():
    # sim の疑似認識と同じ程度の誤差（画素 2 px、関節の抜け 5%）でも距離と腰の高さが大きく外れない
    rng = np.random.default_rng(0)
    errs = []
    for _ in range(50):
        kp, sc = degrade(*person(2.0), rng, pixel_noise_px=2.0, keypoint_dropout=0.05, score_noise=0.1)
        m = measure(kp, sc, CAM, PerceptionParams())
        errs.append((abs(m.distance_m - 2.0), abs(m.hip_height_m - 0.9)))
    e = np.median(errs, axis=0)
    assert e[0] < 0.15 and e[1] < 0.05


# ---------- レンズ歪み ----------
# 一般的な Webカメラ程度の樽型歪み
CAM_D = CameraModel.from_fov(640, 480, math.radians(90), [-0.07, 0.0, 0.86], math.radians(20),
                             distortion_model="plumb_bob", d=[-0.2, 0.05, 0.0, 0.0, 0.0])


def test_distortion_roundtrip():
    g = np.stack(np.meshgrid(np.linspace(0, 639, 9), np.linspace(0, 479, 7)), -1).reshape(-1, 2)
    u = CAM_D.undistort(g)
    assert np.isfinite(u).all()
    assert np.allclose(CAM_D.distort(u), g, atol=1e-3)
    assert np.allclose(CAM.undistort(g), g)  # 歪みなしなら何もしない


@pytest.mark.parametrize("x, y, hip, yaw", [
    (0.45, 0.0, 0.45, 0.0), (1.5, 0.9, 0.9, math.pi), (3.0, 1.5, 0.9, math.pi), (2.0, -1.4, 0.9, math.pi)])
def test_measure_with_distortion(x, y, hip, yaw):
    kp, sc = observe(CAM_D, joints_3d(x, y, yaw, hip), yaw != 0.0)
    m = measure(kp, sc, CAM_D, PerceptionParams())
    assert m.distance_m == pytest.approx(math.hypot(x, y), abs=0.01)
    assert m.hip_height_m == pytest.approx(hip, abs=0.01)


def test_distortion_matters_off_center():
    # 画像の端に写る人は、補正しないと腰の高さが数 cm 以上ずれる
    kp, sc = observe(CAM_D, joints_3d(3.0, 1.5, math.pi), True)
    assert abs(measure(kp, sc, CAM, PerceptionParams()).hip_height_m - 0.9) > 0.04


# ---------- 接近速度 ----------
def noisy_run(xs, params=None, fps=30, seed=0):
    rng = np.random.default_rng(seed)
    pipe = Pipeline(CAM, params)
    out = []
    for i, x in enumerate(xs):
        kp, sc = degrade(*person(x, 0.1), rng, pixel_noise_px=2.0, keypoint_dropout=0.05, score_noise=0.1)
        out.append(pipe.process(i / fps, kp[None], sc[None]).target)
    return out


def test_standing_far_is_not_approach():
    # 3 m で立っているだけなら、距離のノイズがあっても APPROACH がほとんど出ない
    r = noisy_run([3.0] * 240)[30:]
    assert sum(t.j.intent == INTENT_APPROACH for t in r) < 0.05 * len(r)
    # 以前の 0.4 s の最小二乗では 3 割前後出ていた
    r = noisy_run([3.0] * 240, PerceptionParams(approach_filter="window"))[30:]
    assert sum(t.j.intent == INTENT_APPROACH for t in r) > 0.15 * len(r)


def test_walking_in_is_approach():
    fps, v = 30, 0.8
    walk = [4.0 - v * i / fps for i in range(int(3.2 / v * fps))]
    r = noisy_run([4.0] * 60 + walk + [0.8] * 60)
    w = r[60:60 + len(walk)]
    first = next(i for i, t in enumerate(w) if t.j.intent == INTENT_APPROACH)
    assert first < fps  # 歩き出して 1 秒以内に APPROACH
    assert sum(t.j.intent == INTENT_APPROACH for t in w) > 0.8 * len(w)
    assert w[len(w) // 2].j.approach_mps == pytest.approx(-v, abs=0.2)
    assert r[-1].j.intent != INTENT_APPROACH  # 止まれば消える


def test_range_filter_rejects_jump_then_resets():
    from chair_perception.core.kalman import RangeFilter
    p = PerceptionParams()
    f = RangeFilter(p)
    for i in range(30):
        f.update(i / 30, 2.0)
    f.update(1.0, 3.0)  # 推定方法の切り替えなどで 1 フレームだけ飛んだ
    assert f.distance == pytest.approx(2.0, abs=0.01)
    for i in range(p.outlier_reset):
        f.update(1.0 + (i + 1) / 30, 3.0)  # 飛んだまま続けば、そちらに移る
    assert f.distance == pytest.approx(3.0, abs=0.01)


# ---------- 姿勢推定の弱点のまね（カメラ位置の比較用） ----------
def test_torso_context_matches_camera_coverage():
    # 仮置きでは 0.45 m に立つ人の胴はほとんど写らない。1.1 m・30°・103° なら半分写る
    tall = CameraModel.from_fov(640, 480, math.radians(103), [-0.07, 0.0, 1.1], math.radians(30))
    ideal = lambda cam: np.array([cam.project(p, distort=False) for p in joints_3d(0.45, 0.0, 0.0)])
    assert torso_context(ideal(CAM), 480) < 0.25
    assert 0.4 < torso_context(ideal(tall), 480) < 0.6


def test_detector_model_misses_hips_when_close():
    rng = np.random.default_rng(0)
    near, far = DetectorModel("rtmo_s", rng), DetectorModel("rtmo_s", rng)
    hips_near = np.mean([near(CAM, joints_3d(0.45, 0.0, 0.0), False)[1][[11, 12]] > 0 for _ in range(400)])
    hips_far = np.mean([far(CAM, joints_3d(3.0, 0.0, math.pi), True)[1][[11, 12]] > 0 for _ in range(400)])
    assert 0.35 < hips_near < 0.55   # crop_test の RTMO-s（胴 0.2 で 45%）
    assert hips_far > 0.9


# ---------- カメラを 90° 回して付けたとき（画像と CameraInfo を回す） ----------
from chair_perception.core.camera import (normalize_rotation, rotate_image,  # noqa: E402
                                          rotate_intrinsics, rotate_pixels)

# 前カメラ 640x480 のキャリブレーション（innomaker_u20cam_640x480.yaml）に近い値．接線方向も 0 でなくする
K_RAW = [497.0, 0.0, 322.5, 0.0, 498.5, 236.0, 0.0, 0.0, 1.0]
D_RAW = {"plumb_bob": [-0.42, 0.21, 0.0021, -0.0013, -0.05],
         "rational_polynomial": [-0.4, 0.2, 0.002, -0.001, -0.05, 0.01, 0.02, -0.03],
         "equidistant": [-0.05, 0.01, -0.002, 0.0005]}


def _optical_rotation(deg):
    """画像を時計回りに deg 回したときの，回したあとの光学座標 = R @ 回す前の光学座標"""
    c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[deg]
    # 時計回り 90°：右 → 下，下 → 左．x' = -y, y' = x
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


@pytest.mark.parametrize("model", list(D_RAW))
@pytest.mark.parametrize("deg", [0, 90, 180, 270])
def test_rotated_camera_info_matches_rotated_pixels(model, deg):
    """回す前の画像に写した点を rotate_pixels で回したもの = 回した CameraInfo で写したもの"""
    import cv2
    rng = np.random.default_rng(0)
    pts = np.column_stack([rng.uniform(-0.6, 0.6, 50), rng.uniform(-0.45, 0.45, 50), np.ones(50)])
    w, h = 640, 480

    def proj(k, d, p):
        km, z = np.array(k).reshape(3, 3), np.zeros(3)
        if model == "equidistant":
            out, _ = cv2.fisheye.projectPoints(p.reshape(-1, 1, 3), z, z, km, np.array(d))
        else:
            out, _ = cv2.projectPoints(p.reshape(-1, 1, 3), z, z, km, np.array(d))
        return out.reshape(-1, 2)

    raw = proj(K_RAW, D_RAW[model], pts)
    w2, h2, k2, d2 = rotate_intrinsics(w, h, K_RAW, model, D_RAW[model], deg)
    assert (w2, h2) == ((h, w) if deg in (90, 270) else (w, h))
    rotated = proj(k2, d2, pts @ _optical_rotation(deg).T)
    assert np.allclose(rotate_pixels(raw, w, h, deg), rotated, atol=1e-6)


@pytest.mark.parametrize("deg", [0, 90, 180, 270])
def test_rotate_image_matches_rotate_pixels(deg):
    img = np.zeros((48, 64, 3), np.uint8)
    img[5, 7] = 255  # (u, v) = (7, 5)
    out = rotate_image(img, deg)
    v, u = np.argwhere(out[:, :, 0] == 255)[0]
    assert np.allclose(rotate_pixels([[7, 5]], 64, 48, deg), [[u, v]])


def test_normalize_rotation():
    assert normalize_rotation(-90) == 270 and normalize_rotation("90") == 90 and normalize_rotation(360) == 0
    with pytest.raises(ValueError):
        normalize_rotation(45)


def test_portrait_camera_measures_like_landscape():
    """縦長に付けて画像を回したカメラでも，回した CameraInfo を使えば距離と腰の高さが同じに出る"""
    w, h, k, d = rotate_intrinsics(640, 480, [400.0, 0, 319.5, 0, 400.0, 239.5, 0, 0, 1], "plumb_bob", [0.0] * 5, 90)
    cam = CameraModel.from_k(w, h, k, [-0.07, 0.0, 0.86], math.radians(20))
    assert (cam.width, cam.height) == (480, 640)
    # 回した画像の上下方向は元の横方向なので，縦の画角が広い
    assert 2 * math.atan(h / 2 / cam.fy) > 2 * math.atan(w / 2 / cam.fx)
    for x, hip, facing in [(1.5, 0.9, True), (0.45, 0.45, False)]:
        kp, sc = observe(cam, joints_3d(x, 0.0, math.pi if facing else 0.0, hip), facing)
        m = measure(kp, sc, cam, PerceptionParams())
        assert m.distance_m == pytest.approx(x, abs=0.05)
        assert m.hip_height_m == pytest.approx(hip, abs=0.05)


def test_facing_front_back():
    from chair_perception.core.classify import FACING_BACK, FACING_FRONT, facing
    p = PerceptionParams()
    for x in (2.5, 1.2, 0.6):
        assert facing(*person(x, facing_camera=True), p) == FACING_FRONT
        assert facing(*person(x, facing_camera=False), p) == FACING_BACK


def _turn_frames(fps=15, front=True):
    frames = [(2.0 - 0.8 * i / fps, 0.9, front) for i in range(int(1.8 * fps))]  # 近づく（0.56 m まで）
    frames += [(0.56, 0.9, False)] * fps                                         # 後ろを向いて立つ（腰は下げない）
    return frames


def test_sit_sign_on_back_after_front():
    r = run_sequence(_turn_frames(), PerceptionParams(sit_sign_on_back=True))
    turned = r[int(1.8 * 15):]
    assert sum(t.j.intent == INTENT_SIT_SIGN for t in turned) >= 5


def test_sit_sign_on_back_off_by_default():
    r = run_sequence(_turn_frames())
    assert all(t.j.intent != INTENT_SIT_SIGN for t in r)


def test_back_without_front_is_not_sit_sign():
    """カメラの後ろから来て、背を向けたまま椅子の前を通る人（正面を見ていない）"""
    r = run_sequence(_turn_frames(front=False), PerceptionParams(sit_sign_on_back=True))
    assert all(t.j.intent != INTENT_SIT_SIGN for t in r)


def test_backing_in_without_front_is_sit_sign_when_enabled():
    """後ろ向きのまま椅子に近づいてくる人（正面を見せない）"""
    r = run_sequence(_turn_frames(front=False), PerceptionParams(sit_sign_on_back=True, sit_sign_back_approach_mps=0.1))
    assert sum(t.j.intent == INTENT_SIT_SIGN for t in r) >= 3


def test_walking_away_with_back_is_not_sit_sign():
    """椅子の前から背を向けて離れていく人"""
    frames = [(0.5 + 0.8 * i / 15, 0.9, False) for i in range(30)]
    r = run_sequence(frames, PerceptionParams(sit_sign_on_back=True, sit_sign_back_approach_mps=0.1))
    assert all(t.j.intent != INTENT_SIT_SIGN for t in r)


def test_back_standing_near_is_sit_sign_when_enabled():
    """座る人は椅子のすぐ前（0.56 m）で振り向いて止まる"""
    frames = [(0.56, 0.9, True)] * 15 + [(0.56, 0.9, False)] * 15
    p = PerceptionParams(sit_sign_on_back=True, sit_sign_back_after_front_s=0.0, sit_sign_back_near_m=0.7)
    assert sum(t.j.intent == INTENT_SIT_SIGN for t in run_sequence(frames, p)) >= 5


def test_back_standing_farther_is_not_sit_sign():
    """振り返って立っているだけの人（0.9 m）"""
    frames = [(0.9, 0.9, True)] * 15 + [(0.9, 0.9, False)] * 15
    p = PerceptionParams(sit_sign_on_back=True, sit_sign_back_after_front_s=0.0, sit_sign_back_near_m=0.7,
                         sit_sign_back_approach_mps=0.2)
    assert all(t.j.intent != INTENT_SIT_SIGN for t in run_sequence(frames, p))


def test_crouch_facing_chair_is_not_sit_sign():
    """椅子の方を向いたまましゃがむ（非常停止ボタンに手を伸ばす）のは座る兆候にしない．背を向けてなら座る兆候"""
    fps = 15
    def frames(facing):
        return ([(0.8, 0.9, facing)] * fps + [(0.8, 0.9 - 0.3 * i / fps, facing) for i in range(fps)]
                + [(0.8, 0.6, facing)] * fps)
    p = PerceptionParams(sit_sign_descend_skip_front=True)
    assert all(t.j.intent != INTENT_SIT_SIGN for t in run_sequence(frames(True), p))
    assert sum(t.j.intent == INTENT_SIT_SIGN for t in run_sequence(frames(False), p)) >= 5
