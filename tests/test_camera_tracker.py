# -*- coding: utf-8 -*-
"""
test_camera_tracker.py - CameraPositionTracker のテストコード

USBカメラが接続されていなくても実行可能。
ArUcoマーカー画像を合成してフレームを直接渡すことで、
位置推定ロジックを検証する。

実行方法:
    cd raspy
    python tests/test_camera_tracker.py
"""

import sys
import os
import math
import time

# src ディレクトリをパスに追加
sys.path.append(
    os.path.join(os.path.dirname(os.path.dirname(__file__)),
                 "magnetic_mapper", "src")
)

import numpy as np
import cv2

from camera_tracker import (
    CameraPositionTracker,
    BackgroundCameraTracker,
    _create_aruco_detector,
    _detect_markers,
)

# テスト結果の集計用
_pass_count = 0
_fail_count = 0


def assert_true(condition, message):
    """テスト判定ヘルパー"""
    global _pass_count, _fail_count
    if condition:
        _pass_count += 1
        print(f"  ✓ PASS: {message}")
    else:
        _fail_count += 1
        print(f"  ✗ FAIL: {message}")


def assert_near(actual, expected, tolerance, message):
    """数値の近似一致テスト"""
    diff = abs(actual - expected)
    assert_true(diff <= tolerance, f"{message} (actual={actual:.4f}, expected={expected:.4f}, diff={diff:.4f})")


# ==============================================================================
# テスト用ArUcoマーカー画像の生成
# ==============================================================================
def generate_aruco_marker_image(marker_id=0, marker_px=100, image_size=(640, 480),
                                 center=None, dictionary_id=cv2.aruco.DICT_4X4_50):
    """指定IDのArUcoマーカーを含むテスト用画像を生成する。

    Args:
        marker_id: マーカーID
        marker_px: マーカーの一辺のピクセルサイズ
        image_size: 生成画像のサイズ (width, height)
        center: マーカーの配置中心 (cx, cy)。Noneの場合は画像中心。
        dictionary_id: ArUco辞書ID

    Returns:
        numpy.ndarray: マーカーが描画されたグレースケール画像 (BGR)
    """
    w, h = image_size
    if center is None:
        center = (w // 2, h // 2)

    # ArUcoマーカー画像を生成
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker_img = cv2.aruco.generateImageMarker(dictionary, marker_id, marker_px)
    else:
        marker_img = cv2.aruco.drawMarker(dictionary, marker_id, marker_px)

    # 白背景の画像を作成
    canvas = np.ones((h, w), dtype=np.uint8) * 255

    # マーカーを指定位置に配置
    cx, cy = center
    x1 = cx - marker_px // 2
    y1 = cy - marker_px // 2
    x2 = x1 + marker_px
    y2 = y1 + marker_px

    # 画像の範囲内にクリップ
    sx1 = max(0, x1)
    sy1 = max(0, y1)
    sx2 = min(w, x2)
    sy2 = min(h, y2)
    mx1 = sx1 - x1
    my1 = sy1 - y1
    mx2 = marker_px - (x2 - sx2)
    my2 = marker_px - (y2 - sy2)

    canvas[sy1:sy2, sx1:sx2] = marker_img[my1:my2, mx1:mx2]

    # BGRに変換（camera_tracker は BGR を受け取る）
    bgr = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)
    return bgr


# ==============================================================================
# テスト 1: ArUcoマーカー検出の基本動作
# ==============================================================================
def test_aruco_detection():
    print("\n[テスト1] ArUcoマーカー検出の基本動作")
    print("-" * 50)

    # テスト画像を生成（ID=0のマーカーを画像中心に配置）
    frame = generate_aruco_marker_image(marker_id=0, marker_px=80)

    # 検出器を作成
    aruco_dict, detector = _create_aruco_detector()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids = _detect_markers(gray, aruco_dict, detector)

    assert_true(ids is not None, "マーカーが検出された")
    if ids is not None:
        assert_true(0 in ids.flatten(), "マーカーID=0が検出された")
        assert_true(len(corners) == 1, f"検出マーカー数が1個 (実際: {len(corners)})")

    # 存在しないIDのマーカー画像
    frame_other = generate_aruco_marker_image(marker_id=5, marker_px=80)
    gray_other = cv2.cvtColor(frame_other, cv2.COLOR_BGR2GRAY)
    corners2, ids2 = _detect_markers(gray_other, aruco_dict, detector)
    assert_true(ids2 is not None and 5 in ids2.flatten(), "マーカーID=5が検出された")
    if ids2 is not None:
        assert_true(0 not in ids2.flatten(), "マーカーID=0は検出されない")


# ==============================================================================
# テスト 2: CameraPositionTracker の初期化とデフォルト値
# ==============================================================================
def test_tracker_init():
    print("\n[テスト2] CameraPositionTracker の初期化とデフォルト値")
    print("-" * 50)

    tracker = CameraPositionTracker(
        camera_id=0,
        marker_id=0,
        marker_size=0.04,
        pixels_per_meter=2000.0,
    )

    pos = tracker.get_position()
    assert_near(pos[0], 0.0, 1e-9, "初期X座標は0")
    assert_near(pos[1], 0.0, 1e-9, "初期Y座標は0")
    assert_near(pos[2], 0.0, 1e-9, "初期Z座標は0")
    assert_true(not tracker.is_detected(), "初期状態では未検出")
    assert_true(not tracker.is_opened(), "start()前はカメラ未起動")


# ==============================================================================
# テスト 3: フレーム直接入力による位置推定（カメラ不要）
# ==============================================================================
def test_update_position_with_frame():
    print("\n[テスト3] フレーム直接入力による位置推定")
    print("-" * 50)

    image_w, image_h = 640, 480
    marker_px = 80         # マーカーの一辺 80ピクセル
    marker_size_m = 0.04   # マーカーの一辺 4cm

    # pixels_per_meter = 80px / 0.04m = 2000 px/m
    ppm = marker_px / marker_size_m

    # 原点は画像中心
    origin = (image_w / 2.0, image_h / 2.0)

    tracker = CameraPositionTracker(
        camera_id=0,
        marker_id=0,
        marker_size=marker_size_m,
        marker_offset_y=0.03,
        pixels_per_meter=ppm,
        origin_pixel=origin,
        camera_width=image_w,
        camera_height=image_h,
    )

    # ArUco検出器だけ手動で初期化（カメラは起動しない）
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # --- テスト3a: マーカーを画像中心に配置 ---
    frame_center = generate_aruco_marker_image(
        marker_id=0, marker_px=marker_px,
        image_size=(image_w, image_h), center=(320, 240)
    )
    pos = tracker.update_position(frame=frame_center, timestamp=1.0)

    assert_true(tracker.is_detected(), "マーカーが検出された")
    # マーカーが原点(画像中心)にあるため、マーカー位置=(0,0)
    # センサー位置 = マーカー位置 + (0, +0.03, 0)
    assert_near(pos[0], 0.0, 0.01, "中心配置時のX座標 ≈ 0")
    assert_near(pos[1], 0.03, 0.01, "中心配置時のY座標 ≈ +0.03 (オフセット)")
    assert_near(pos[2], 0.0, 1e-9, "Z座標は常に0")

    print(f"  (参考) 検出位置: X={pos[0]:.4f}m, Y={pos[1]:.4f}m, Z={pos[2]:.4f}m")

    # --- テスト3b: マーカーを右に5cm (100px) 移動 ---
    shift_px = 100  # 2000px/m → 100px = 0.05m
    frame_right = generate_aruco_marker_image(
        marker_id=0, marker_px=marker_px,
        image_size=(image_w, image_h), center=(320 + shift_px, 240)
    )
    pos2 = tracker.update_position(frame=frame_right, timestamp=2.0)

    assert_true(tracker.is_detected(), "移動後もマーカーが検出された")
    assert_near(pos2[0], 0.05, 0.01, "右に5cm移動時のX座標 ≈ +0.05m")
    assert_near(pos2[1], 0.03, 0.01, "右に5cm移動時のY座標 ≈ +0.03m (オフセットのみ)")

    print(f"  (参考) 検出位置: X={pos2[0]:.4f}m, Y={pos2[1]:.4f}m, Z={pos2[2]:.4f}m")

    # --- テスト3c: マーカーを下に8cm (160px) 移動 ---
    # ※ 画像下端(480px)に余白を残すため、cy=400 (下端440px) に配置
    frame_down = generate_aruco_marker_image(
        marker_id=0, marker_px=marker_px,
        image_size=(image_w, image_h), center=(320, 240 + 160)
    )
    pos3 = tracker.update_position(frame=frame_down, timestamp=3.0)

    assert_near(pos3[0], 0.0, 0.01, "下に8cm移動時のX座標 ≈ 0m")
    assert_near(pos3[1], 0.11, 0.01, "下に8cm移動時のY座標 ≈ +0.08 + 0.03 = +0.11m")

    print(f"  (参考) 検出位置: X={pos3[0]:.4f}m, Y={pos3[1]:.4f}m, Z={pos3[2]:.4f}m")


# ==============================================================================
# テスト 4: マーカーが検出されない場合のフォールバック
# ==============================================================================
def test_no_marker_fallback():
    print("\n[テスト4] マーカー未検出時のフォールバック動作")
    print("-" * 50)

    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        pixels_per_meter=2000.0,
    )
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # まずマーカーありで位置を更新
    frame_ok = generate_aruco_marker_image(marker_id=0, marker_px=80)
    pos1 = tracker.update_position(frame=frame_ok)
    assert_true(tracker.is_detected(), "マーカーあり画像で検出成功")

    saved_pos = pos1

    # マーカーなしの真っ白画像を入力
    blank = np.ones((480, 640, 3), dtype=np.uint8) * 255
    pos2 = tracker.update_position(frame=blank)

    assert_true(not tracker.is_detected(), "白画像では未検出")
    assert_near(pos2[0], saved_pos[0], 1e-9, "未検出時は前回のX座標を保持")
    assert_near(pos2[1], saved_pos[1], 1e-9, "未検出時は前回のY座標を保持")

    # 間違ったIDのマーカーを入力（ID=5を配置、ID=0を探す）
    frame_wrong_id = generate_aruco_marker_image(marker_id=5, marker_px=80)
    pos3 = tracker.update_position(frame=frame_wrong_id)

    assert_true(not tracker.is_detected(), "別IDのマーカーでは未検出")
    assert_near(pos3[0], saved_pos[0], 1e-9, "別ID時も前回のX座標を保持")


# ==============================================================================
# テスト 5: reset() の動作
# ==============================================================================
def test_reset():
    print("\n[テスト5] reset() の動作")
    print("-" * 50)

    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        pixels_per_meter=2000.0,
    )
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # 位置を更新
    frame = generate_aruco_marker_image(marker_id=0, marker_px=80, center=(400, 300))
    tracker.update_position(frame=frame)
    assert_true(tracker.is_detected(), "更新後は検出済み")

    pos_before = tracker.get_position()
    assert_true(pos_before != (0.0, 0.0, 0.0), "更新後は非ゼロ位置")

    # リセット
    tracker.reset(x=1.0, y=2.0, z=3.0)
    pos_after = tracker.get_position()
    assert_near(pos_after[0], 1.0, 1e-9, "reset後のX座標 = 1.0")
    assert_near(pos_after[1], 2.0, 1e-9, "reset後のY座標 = 2.0")
    assert_near(pos_after[2], 3.0, 1e-9, "reset後のZ座標 = 3.0")
    assert_true(not tracker.is_detected(), "reset後は未検出状態に戻る")

    # 引数なしリセット
    tracker.reset()
    pos_zero = tracker.get_position()
    assert_near(pos_zero[0], 0.0, 1e-9, "引数なしreset後のX座標 = 0")
    assert_near(pos_zero[1], 0.0, 1e-9, "引数なしreset後のY座標 = 0")


# ==============================================================================
# テスト 6: calibrate() の動作
# ==============================================================================
def test_calibrate():
    print("\n[テスト6] calibrate() の動作")
    print("-" * 50)

    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        pixels_per_meter=None,
    )

    # 2点間 200px = 0.1m → 2000 px/m
    tracker.calibrate(
        known_distance_m=0.1,
        point1_px=(100, 200),
        point2_px=(300, 200),
    )
    assert_near(tracker._pixels_per_meter, 2000.0, 1.0,
                "calibrate() で pixels_per_meter が正しく算出される")

    # 斜め方向: (0,0) → (300,400) = 500px = 0.25m → 2000 px/m
    tracker.calibrate(
        known_distance_m=0.25,
        point1_px=(0, 0),
        point2_px=(300, 400),
    )
    assert_near(tracker._pixels_per_meter, 2000.0, 1.0,
                "斜め方向の calibrate() も正しく算出される")


# ==============================================================================
# テスト 7: マーカーサイズからの自動キャリブレーション
# ==============================================================================
def test_auto_calibrate():
    print("\n[テスト7] マーカーサイズからの自動キャリブレーション")
    print("-" * 50)

    marker_px = 80
    marker_size_m = 0.04
    expected_ppm = marker_px / marker_size_m  # 2000

    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0,
        marker_size=marker_size_m,
        pixels_per_meter=None,  # 自動キャリブレーション
    )
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # マーカー画像で update_position を呼ぶと自動キャリブレーションが実行される
    frame = generate_aruco_marker_image(marker_id=0, marker_px=marker_px)
    tracker.update_position(frame=frame)

    assert_true(tracker._pixels_per_meter is not None,
                "自動キャリブレーションにより pixels_per_meter が設定された")
    if tracker._pixels_per_meter is not None:
        assert_near(tracker._pixels_per_meter, expected_ppm, expected_ppm * 0.1,
                    f"自動推定値 ≈ {expected_ppm:.0f} px/m (±10%)")
        print(f"  (参考) 自動推定値: {tracker._pixels_per_meter:.1f} px/m")


# ==============================================================================
# テスト 8: オフセット補正の正確性
# ==============================================================================
def test_offset_correction():
    print("\n[テスト8] マーカー→センサーのオフセット補正")
    print("-" * 50)

    ppm = 2000.0
    offset_y = 0.03  # デフォルト 3cm

    # オフセットあり
    tracker_with = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        marker_offset_y=offset_y, pixels_per_meter=ppm,
    )
    tracker_with._aruco_dict, tracker_with._aruco_detector = _create_aruco_detector()

    # オフセットなし（比較用）
    tracker_without = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        marker_offset_y=0.0, pixels_per_meter=ppm,
    )
    tracker_without._aruco_dict, tracker_without._aruco_detector = _create_aruco_detector()

    frame = generate_aruco_marker_image(marker_id=0, marker_px=80, center=(320, 240))

    pos_with = tracker_with.update_position(frame=frame)
    pos_without = tracker_without.update_position(frame=frame)

    y_diff = pos_with[1] - pos_without[1]
    assert_near(y_diff, offset_y, 0.001,
                f"Y方向のオフセット差 = {offset_y}m")
    assert_near(pos_with[0] - pos_without[0], 0.0, 0.001,
                "X方向のオフセット差 = 0 (Y方向のみ)")


# ==============================================================================
# テスト 9: 連続位置追跡（移動シミュレーション）
# ==============================================================================
def test_continuous_tracking():
    print("\n[テスト9] 連続位置追跡（マーカー移動シミュレーション）")
    print("-" * 50)

    ppm = 2000.0
    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        marker_offset_y=0.0,  # オフセットなしで純粋な位置を検証
        pixels_per_meter=ppm,
        origin_pixel=(320.0, 240.0),
    )
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # マーカーを5段階で右に移動 (0, 50, 100, 150, 200 px)
    positions = []
    for step in range(5):
        cx = 320 + step * 50  # 50px = 0.025m ずつ移動
        frame = generate_aruco_marker_image(
            marker_id=0, marker_px=80,
            image_size=(640, 480), center=(cx, 240)
        )
        pos = tracker.update_position(frame=frame, timestamp=float(step))
        positions.append(pos)
        print(f"  ステップ{step}: center_px=({cx}, 240) → "
              f"pos=({pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f})m")

    # X座標が単調増加していることを確認
    x_values = [p[0] for p in positions]
    is_monotonic = all(x_values[i] < x_values[i+1] for i in range(len(x_values)-1))
    assert_true(is_monotonic, "X座標が単調増加している")

    # 移動量の確認 (1ステップ = 50px / 2000px/m = 0.025m)
    for i in range(1, len(positions)):
        dx = positions[i][0] - positions[i-1][0]
        assert_near(dx, 0.025, 0.005, f"ステップ{i}の移動量 ≈ 0.025m")


# ==============================================================================
# テスト 10: BackgroundCameraTracker のスレッド動作（モック）
# ==============================================================================
def test_background_tracker():
    print("\n[テスト10] BackgroundCameraTracker の基本動作（モック）")
    print("-" * 50)

    # BackgroundCameraTracker はカメラを start() で開くため、
    # ここでは内部の CameraPositionTracker の構造だけテストする
    bg = BackgroundCameraTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        pixels_per_meter=2000.0, sample_rate_hz=30,
    )

    # 初期状態の確認
    pos = bg.get_position()
    assert_near(pos[0], 0.0, 1e-9, "BG初期X座標 = 0")
    assert_near(pos[1], 0.0, 1e-9, "BG初期Y座標 = 0")
    assert_true(not bg.is_detected(), "BG初期状態は未検出")

    # reset テスト
    bg.reset(x=5.0, y=10.0)
    pos2 = bg.get_position()
    assert_near(pos2[0], 5.0, 1e-9, "BG reset後のX座標 = 5.0")
    assert_near(pos2[1], 10.0, 1e-9, "BG reset後のY座標 = 10.0")

    # tracker プロパティ
    assert_true(bg.tracker is not None, "tracker プロパティでアクセス可能")
    assert_true(isinstance(bg.tracker, CameraPositionTracker),
                "内部は CameraPositionTracker インスタンス")


# ==============================================================================
# テスト 11: 遠近法によるZ座標推定
# ==============================================================================
def test_perspective_z_estimation():
    print("\n[テスト11] 遠近法によるZ座標推定")
    print("-" * 50)

    # 基準高さ D0 = 0.50m、基準マーカーサイズ = 80px
    tracker = CameraPositionTracker(
        camera_id=0, marker_id=0, marker_size=0.04,
        marker_offset_y=0.0,
        base_distance_m=0.50,
    )
    tracker._aruco_dict, tracker._aruco_detector = _create_aruco_detector()

    # 基準面 (Z=0): 80px
    frame_base = generate_aruco_marker_image(marker_id=0, marker_px=80, center=(320, 240))
    pos0 = tracker.update_position(frame=frame_base, timestamp=1.0)
    assert_near(pos0[2], 0.0, 0.01, "基準サイズ(80px)で Z ≈ 0.0m")

    # カメラに近づく (100px): D = 0.50 * (80 / 100) = 0.40m → Z = 0.50 - 0.40 = +0.10m
    frame_near = generate_aruco_marker_image(marker_id=0, marker_px=100, center=(320, 240))
    pos_near = tracker.update_position(frame=frame_near, timestamp=2.0)
    assert_near(pos_near[2], 0.10, 0.015, "拡大時(100px)で Z ≈ +0.10m")

    # カメラから遠ざかる (64px): D = 0.50 * (80 / 64) = 0.625m → Z = 0.50 - 0.625 = -0.125m
    frame_far = generate_aruco_marker_image(marker_id=0, marker_px=64, center=(320, 240))
    pos_far = tracker.update_position(frame=frame_far, timestamp=3.0)
    assert_near(pos_far[2], -0.125, 0.015, "縮小時(64px)で Z ≈ -0.125m")


# ==============================================================================
# メイン
# ==============================================================================
if __name__ == "__main__":
    print("=" * 60)
    print("  CameraPositionTracker テストスイート")
    print("=" * 60)
    print("※ USBカメラ不要（合成画像でテスト）\n")

    test_aruco_detection()
    test_tracker_init()
    test_update_position_with_frame()
    test_no_marker_fallback()
    test_reset()
    test_calibrate()
    test_auto_calibrate()
    test_offset_correction()
    test_continuous_tracking()
    test_background_tracker()
    test_perspective_z_estimation()

    print("\n" + "=" * 60)
    print(f"  テスト結果: {_pass_count} PASS / {_fail_count} FAIL")
    print("=" * 60)

    if _fail_count > 0:
        print("⚠ 一部テストが失敗しました。")
        sys.exit(1)
    else:
        print("✓ 全テスト合格！")
        sys.exit(0)
