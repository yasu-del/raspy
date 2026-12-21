# -*- coding: utf-8 -*-
"""
camera_tracker.py - USBカメラ＋ArUcoマーカーによる位置推定モジュール

概要:
    真上に設置したUSBカメラでArUcoマーカーを検出し、
    センサーの世界座標系での位置 (x, y, z) [m] を推定する。

    マーカーはセンサーからY軸方向に -3cm 離した位置に貼付されている前提。
    カメラで検出したマーカー位置にオフセット補正を加えることで、
    センサー自体の位置を返す。

前提:
    - USBカメラを測定面の真上に下向き固定
    - ArUcoマーカー (4x4_50辞書, デフォルトID=0) をセンサー近くに貼付
    - マーカーとセンサーの位置関係: sensor_pos = marker_pos + (0, +0.03, 0) m
      （マーカーがセンサーの -Y 方向に 3cm → センサーはマーカーの +Y 方向に 3cm）

座標系:
    - カメラ画像の右方向 → 世界X軸正
    - カメラ画像の下方向 → 世界Y軸正（物理空間で手前方向に相当）
    - Z軸は遠近法（マーカーの見かけの大きさ変化）から推定:
      基準高さ(Z=0)よりカメラに近づくと Z > 0、遠ざかると Z < 0 [m]

使い方:
    from camera_tracker import CameraPositionTracker

    tracker = CameraPositionTracker(
        camera_id=0,
        marker_size=0.04,         # マーカーの一辺 4cm
        pixels_per_meter=5000.0,  # 1mあたりのピクセル数（キャリブレーション後に設定）
    )
    tracker.start()

    pos = tracker.update_position(timestamp=time.time())
    print(pos)  # (x, y, z) [m]

    tracker.release()

依存ライブラリ:
    pip install opencv-contrib-python numpy
"""

import time
import threading
import numpy as np
if __package__:
    from .camera_calibration import apply_profile
else:
    from camera_calibration import apply_profile

try:
    import cv2
    _CV2_AVAILABLE = True
except ImportError:
    _CV2_AVAILABLE = False


# ==============================================================================
# ArUco辞書・検出器の初期化（OpenCVバージョン互換）
# ==============================================================================
def _create_aruco_detector(dictionary_id=None):
    """OpenCV 4.7+ と 4.6以前の両方に対応したArUco検出器を生成する。

    Returns:
        (dictionary, detector_or_parameters):
            - OpenCV 4.7+: (dictionary, ArucoDetector)
            - OpenCV 4.6-: (dictionary, DetectorParameters)
    """
    if dictionary_id is None:
        dictionary_id = cv2.aruco.DICT_4X4_50
    dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)

    # OpenCV 4.7+ では ArucoDetector クラスが導入された
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return dictionary, detector
    else:
        # OpenCV 4.6以前
        params = cv2.aruco.DetectorParameters_create()
        return dictionary, params


def _detect_markers(gray, dictionary, detector_or_params):
    """ArUcoマーカーを検出する（OpenCVバージョン互換）。

    Returns:
        (corners, ids): 検出されたマーカーのコーナー座標とID
    """
    if hasattr(detector_or_params, "detectMarkers"):
        # OpenCV 4.7+ ArucoDetector
        corners, ids, _ = detector_or_params.detectMarkers(gray)
    else:
        # OpenCV 4.6以前
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, dictionary, parameters=detector_or_params
        )
    return corners, ids


# ==============================================================================
# CameraPositionTracker
# ==============================================================================
class CameraPositionTracker:
    """USBカメラ＋ArUcoマーカーによる位置推定クラス。

    tracker.py の PositionTracker と同じインターフェース
    （update_position / get_position / reset）を提供する。
    """

    def __init__(
        self,
        camera_id=0,
        marker_id=0,
        marker_size=0.04,
        marker_offset_y=0.03,
        pixels_per_meter=None,
        origin_pixel=None,
        base_distance_m=0.5,
        base_marker_px=None,
        focal_length_px=None,
        camera_width=640,
        camera_height=480,
    ):
        """
        Args:
            camera_id (int): USBカメラのデバイスID（通常 0）。
            marker_id (int): 追跡対象のArUcoマーカーID（デフォルト 0）。
            marker_size (float): ArUcoマーカーの一辺の物理サイズ [m]（デフォルト 4cm）。
            marker_offset_y (float): マーカー中心から印刷の下辺側への距離 [m]。
                マーカーがセンサーの -Y 方向に 3cm の位置にあるため、
                センサー位置 = マーカー位置 + (0, +0.03, 0) → デフォルト 0.03。
            pixels_per_meter (float | None): 基準面(Z=0)における1メートルあたりのピクセル数。
                None の場合は calibrate() で設定するか、
                マーカーサイズから自動推定を試みる。
            origin_pixel (tuple[float, float] | None): 世界座標の原点に対応する
                画像上のピクセル座標 (px, py)。None の場合は画像中心を原点とする。
            base_distance_m (float): カメラから基準面(Z=0)までの距離(高さ) [m]（デフォルト 0.5m）。
            base_marker_px (float | None): 基準面(Z=0)でのマーカー1辺のピクセル長さ。
                None の場合は初回検出時または set_origin_to_current() 時に自動設定する。
            focal_length_px (float | None): カメラの焦点距離 [px]。
                指定した場合は marker_size と合わせてカメラからの絶対距離を直接算出する。
            camera_width (int): カメラ解像度 横 [px]。
            camera_height (int): カメラ解像度 縦 [px]。
        """
        if not _CV2_AVAILABLE:
            raise RuntimeError(
                "OpenCV (cv2) がインストールされていません。\n"
                "  pip install opencv-contrib-python\n"
                "を実行してください。"
            )

        self._camera_id = camera_id
        self._marker_id = marker_id
        self._marker_size = marker_size
        self._marker_offset = (0.0, marker_offset_y, 0.0)
        self._camera_width = camera_width
        self._camera_height = camera_height

        # スケール変換・遠近法Z推定パラメータ
        self._pixels_per_meter = pixels_per_meter
        self._base_distance_m = base_distance_m
        self._init_base_marker_px = base_marker_px
        self._base_marker_px = base_marker_px
        self._focal_length_px = focal_length_px
        if origin_pixel is not None:
            self._origin_px = origin_pixel
        else:
            self._origin_px = (camera_width / 2.0, camera_height / 2.0)

        # 位置推定結果
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0

        # 検出の信頼性フラグ
        self._detected = False
        self.status = "カメラの最初のフレームを待っています"
        self._last_time = None

        # カメラ・ArUco検出器（start() で初期化）
        self._cap = None
        self._aruco_dict = None
        self._aruco_detector = None

    # ------------------------------------------------------------------
    # カメラ制御
    # ------------------------------------------------------------------
    def start(self):
        """カメラを起動し、ArUco検出器を初期化する。"""
        self._cap = cv2.VideoCapture(self._camera_id)
        if not self._cap.isOpened():
            raise RuntimeError(
                f"USBカメラ (ID={self._camera_id}) を開けませんでした。\n"
                "接続を確認してください。"
            )
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._camera_width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._camera_height)

        self._aruco_dict, self._aruco_detector = _create_aruco_detector()
        print(f"[CameraTracker] カメラ起動 (ID={self._camera_id}, "
              f"{self._camera_width}x{self._camera_height})")

    def release(self):
        """カメラリソースを解放する。"""
        if self._cap is not None:
            self._cap.release()
            self._cap = None
            print("[CameraTracker] カメラを解放しました。")

    def is_opened(self):
        """カメラが正常に開いているかを返す。"""
        return self._cap is not None and self._cap.isOpened()

    # ------------------------------------------------------------------
    # 位置推定（tracker.py と同じインターフェース）
    # ------------------------------------------------------------------
    def update_position(self, frame=None, timestamp=None):
        """カメラ画像からマーカーを検出し、センサーの推定座標を返す。

        tracker.py の PositionTracker.update_position() と同じ構造。
        accel/quaternion の代わりにカメラフレームを入力として受け取る。

        Args:
            frame (numpy.ndarray | None):
                カメラフレーム画像 (BGR)。
                None の場合は内部カメラから1フレーム取得する。
            timestamp (float | None):
                データ取得時刻 (time.time() の値)。
                None の場合はメソッド内部で time.time() を取得する。

        Returns:
            tuple[float, float, float]: 世界座標系での推定位置 (x, y, z) [m]。
                マーカーが検出できなかった場合は前回の位置を返す。
        """
        # フレーム取得
        self._detected = False
        self.status = "カメラ映像を取得できません"
        if frame is None:
            if not self.is_opened():
                self._detected = False
                return self.pos_x, self.pos_y, self.pos_z
            ret, frame = self._cap.read()
            if not ret or frame is None:
                self._detected = False
                return self.pos_x, self.pos_y, self.pos_z

        now = timestamp if timestamp is not None else time.time()
        # グレースケール変換
        if len(frame.shape) == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = frame

        # ArUcoマーカー検出
        corners, ids = self._find_marker(gray)

        if ids is None or len(ids) == 0:
            self.status = f"ArUco 4x4_50 ID={self._marker_id} 未検出。黒枠全体をカメラに正対させてください"
            self._detected = False
            return self.pos_x, self.pos_y, self.pos_z

        # 指定IDのマーカーを探す
        marker_corners = None
        for i, mid in enumerate(ids.flatten()):
            if mid == self._marker_id:
                marker_corners = corners[i][0]  # shape: (4, 2)
                break

        if marker_corners is None:
            self.status = f"マーカーID不一致: 検出={ids.flatten().tolist()} 指定={self._marker_id}"
            self._detected = False
            return self.pos_x, self.pos_y, self.pos_z

        # マーカー中心のピクセル座標と1辺の平均ピクセル長さを計算
        center_px = np.mean(marker_corners, axis=0)  # (cx, cy)
        avg_side_px = self._calc_marker_side_px(marker_corners)
        if avg_side_px <= 0:
            self.status = "マーカー辺長が不正です"
            return self.get_position()
        self.inverse_px = 1.0 / avg_side_px

        # pixels_per_meter が未設定の場合、マーカーサイズから自動推定
        if self._pixels_per_meter is None:
            self._auto_calibrate_from_marker(marker_corners)

        if self._pixels_per_meter is None or self._pixels_per_meter <= 0:
            self.status = "マーカーサイズを確認してください"
            self._detected = False
            return self.pos_x, self.pos_y, self.pos_z

        # 遠近法Z推定用の基準マーカーサイズ（初回検出時に自動設定）
        if self._base_marker_px is None and avg_side_px > 0:
            self._base_marker_px = avg_side_px

        # Z座標の推定（ピンホールカメラモデル / 遠近法）
        # カメラに近づくとマーカーが大きく見え (Z > 0)、遠ざかると小さく見える (Z < 0)
        if avg_side_px > 0 and self._base_distance_m is not None and self._base_distance_m > 0:
            if self._focal_length_px is not None and self._focal_length_px > 0 and self._marker_size > 0:
                current_dist_m = (self._focal_length_px * self._marker_size) / avg_side_px
                pos_z = self._base_distance_m - current_dist_m
            elif self._base_marker_px is not None and self._base_marker_px > 0:
                current_dist_m = self._base_distance_m * (self._base_marker_px / avg_side_px)
                pos_z = self._base_distance_m - current_dist_m
            else:
                pos_z = 0.0
        else:
            pos_z = 0.0

        # 高さに連動した X, Y スケール補正（基準面での pixels_per_meter を距離比でスケーリング）
        if self._base_marker_px is not None and self._base_marker_px > 0 and avg_side_px > 0:
            current_ppm = self._pixels_per_meter * (avg_side_px / self._base_marker_px)
        else:
            current_ppm = self._pixels_per_meter

        # ピクセル座標 → 世界座標 [m] に変換
        # 原点ピクセルからの差分をメートルに変換
        marker_x = (center_px[0] - self._origin_px[0]) / current_ppm
        marker_y = (center_px[1] - self._origin_px[1]) / current_ppm

        # マーカー位置にオフセットを加えてセンサー位置を計算
        dx, dy = self._sensor_offset(marker_corners)
        self.pos_x = marker_x + dx
        self.pos_y = marker_y + dy
        self.pos_z = pos_z

        self._detected = True
        self.status = f"ID={self._marker_id} 検出済み"
        self._last_time = now

        return self.pos_x, self.pos_y, self.pos_z

    def get_position(self):
        """現在の推定位置を返す。"""
        return self.pos_x, self.pos_y, self.pos_z

    def reset(self, x=0.0, y=0.0, z=0.0):
        """推定位置をリセットし、基準マーカーサイズも初期状態に戻す。"""
        self.pos_x = x
        self.pos_y = y
        self.pos_z = z
        self._base_marker_px = self._init_base_marker_px
        self._detected = False
        self._last_time = None

    def is_detected(self):
        """直近の update_position() でマーカーが検出されたかを返す。"""
        return self._detected

    # ------------------------------------------------------------------
    # キャリブレーション
    # ------------------------------------------------------------------
    def calibrate(self, known_distance_m, point1_px, point2_px):
        """2点間の既知距離 [m] とピクセル座標から pixels_per_meter を算出する。

        使い方:
            既知の距離（例: 定規の10cm = 0.1m）の両端のピクセル座標を指定する。

        Args:
            known_distance_m (float): 2点間の実距離 [m]。
            point1_px (tuple[float, float]): 点1のピクセル座標 (px, py)。
            point2_px (tuple[float, float]): 点2のピクセル座標 (px, py)。
        """
        dx = point2_px[0] - point1_px[0]
        dy = point2_px[1] - point1_px[1]
        pixel_distance = (dx ** 2 + dy ** 2) ** 0.5

        if known_distance_m <= 0 or pixel_distance <= 0:
            print("[CameraTracker] キャリブレーション失敗: 距離が0です。")
            return

        self._pixels_per_meter = pixel_distance / known_distance_m
        print(f"[CameraTracker] キャリブレーション完了: "
              f"{self._pixels_per_meter:.1f} px/m")

    def set_origin_to_current(self):
        """現在のマーカー位置を世界座標の原点 (0, 0) に設定する。

        カメラの1フレームを取得し、マーカーのピクセル座標を原点として記録する。
        """
        if not self.is_opened():
            print("[CameraTracker] カメラが起動していません。")
            return False

        ret, frame = self._cap.read()
        if not ret:
            print("[CameraTracker] フレーム取得に失敗しました。")
            return False

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self._find_marker(gray)

        if ids is None:
            print("[CameraTracker] マーカーが検出されませんでした。")
            return False

        for i, mid in enumerate(ids.flatten()):
            if mid == self._marker_id:
                marker_corners = corners[i][0]
                center = np.mean(marker_corners, axis=0)
                avg_side_px = self._calc_marker_side_px(marker_corners)
                self._origin_px = (float(center[0]), float(center[1]))
                if avg_side_px > 0:
                    self._base_marker_px = avg_side_px
                self.pos_x, self.pos_y = self._sensor_offset(marker_corners)
                self.pos_z = 0.0
                print(f"[CameraTracker] 原点設定完了: "
                      f"pixel=({self._origin_px[0]:.0f}, {self._origin_px[1]:.0f}), "
                      f"base_size={avg_side_px:.1f}px (Z=0基準)")
                return True

        print(f"[CameraTracker] マーカーID={self._marker_id} が見つかりません。")
        return False

    def interactive_calibrate(self):
        """対話式キャリブレーション。

        カメラ映像を表示しながら、2点をクリックして既知距離を入力する。
        """
        if not self.is_opened():
            print("[CameraTracker] カメラが起動していません。")
            return

        points = []

        def on_mouse(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN and len(points) < 2:
                points.append((x, y))
                print(f"  点{len(points)}: ({x}, {y})")

        window_name = "Calibration - 2点をクリック (qで中止)"
        cv2.namedWindow(window_name)
        cv2.setMouseCallback(window_name, on_mouse)

        print("[CameraTracker] キャリブレーション開始")
        print("  既知の距離の両端2点をクリックしてください。")

        while True:
            ret, frame = self._cap.read()
            if not ret:
                break

            # クリック済みの点を描画
            for pt in points:
                cv2.circle(frame, pt, 5, (0, 0, 255), -1)
            if len(points) == 2:
                cv2.line(frame, points[0], points[1], (0, 255, 0), 2)

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(30) & 0xFF

            if key == ord("q"):
                print("[CameraTracker] キャリブレーション中止")
                cv2.destroyWindow(window_name)
                return

            if len(points) == 2:
                break

        cv2.destroyWindow(window_name)

        try:
            dist_str = input("  2点間の実距離を入力してください [m] (例: 0.1): ")
            known_dist = float(dist_str)
        except (ValueError, EOFError):
            print("[CameraTracker] 無効な入力です。キャリブレーション中止。")
            return

        self.calibrate(known_dist, points[0], points[1])

    # ------------------------------------------------------------------
    # 内部メソッド
    # ------------------------------------------------------------------
    def _find_marker(self, gray):
        def detect(image):
            return _detect_markers(image, self._aruco_dict, self._aruco_detector)

        corners, ids = detect(gray)
        if ids is not None and self._marker_id in ids:
            return corners, ids

        # 正立時の下側が左に来るよう時計回りに90度回転。四隅の順番は維持する。
        rotated = np.ascontiguousarray(np.rot90(gray, -1))
        points, found = detect(rotated)
        if found is not None and self._marker_id in found:
            return [np.stack((p[..., 1], gray.shape[0] - 1 - p[..., 0]), axis=-1)
                    for p in points], found

        if gray.shape[1] <= 800:
            enlarged = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
            points, found = detect(enlarged)
            if found is not None and len(found):
                return [(p + 0.5) / 2 - 0.5 for p in points], found
        return corners, ids

    def _sensor_offset(self, corners):
        # ArUcoの印刷方向で上辺中央から下辺中央へ向かう単位ベクトル。
        down = corners[3] - corners[0] + corners[2] - corners[1]
        length = np.linalg.norm(down)
        if length == 0:
            raise ValueError("マーカーの上下方向を判定できません")
        return tuple(float(v) * self._marker_offset[1] for v in down / length)

    @staticmethod
    def _calc_marker_side_px(marker_corners):
        """マーカーの4辺の平均ピクセル長さを算出する。"""
        side_lengths = []
        for i in range(4):
            p1 = marker_corners[i]
            p2 = marker_corners[(i + 1) % 4]
            side_lengths.append(float(np.linalg.norm(p2 - p1)))
        return float(np.mean(side_lengths))

    def _auto_calibrate_from_marker(self, marker_corners):
        """検出されたマーカーの辺のピクセル長さと既知の物理サイズから
        pixels_per_meter を自動推定する。

        Args:
            marker_corners: マーカーの4隅のピクセル座標 shape=(4, 2)
        """
        avg_side_px = self._calc_marker_side_px(marker_corners)

        if avg_side_px > 0 and self._marker_size > 0:
            self._pixels_per_meter = avg_side_px / self._marker_size
            print(f"[CameraTracker] マーカーサイズから自動キャリブレーション: "
                  f"{self._pixels_per_meter:.1f} px/m "
                  f"(マーカー辺={avg_side_px:.1f}px, "
                  f"実寸={self._marker_size*100:.1f}cm)")

    def capture_frame(self):
        """デバッグ・可視化用: 現在のカメラフレームを取得して返す。

        Returns:
            numpy.ndarray | None: BGRフレーム画像。取得失敗時は None。
        """
        if not self.is_opened():
            return None
        ret, frame = self._cap.read()
        return frame if ret else None

    def capture_debug_frame(self):
        """検出結果を描画したデバッグ用フレームを返す。

        Returns:
            tuple[numpy.ndarray | None, bool]:
                (描画済みフレーム, マーカー検出成否)
        """
        if not self.is_opened():
            return None, False

        ret, frame = self._cap.read()
        if not ret:
            return None, False

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self._find_marker(gray)

        detected = False
        if ids is not None:
            # 全マーカーの枠を描画
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i, mid in enumerate(ids.flatten()):
                if mid == self._marker_id:
                    center = np.mean(corners[i][0], axis=0).astype(int)
                    # マーカー中心に十字を描画
                    cv2.drawMarker(
                        frame, tuple(center),
                        (0, 255, 0), cv2.MARKER_CROSS, 20, 2
                    )
                    # 位置情報をテキスト表示
                    pos = self.get_position()
                    cv2.putText(
                        frame,
                        f"Sensor: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m",
                        (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0), 2,
                    )
                    detected = True

        # 原点を表示
        ox, oy = int(self._origin_px[0]), int(self._origin_px[1])
        cv2.drawMarker(frame, (ox, oy), (0, 0, 255), cv2.MARKER_CROSS, 15, 1)
        cv2.putText(frame, "Origin", (ox + 5, oy - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)

        return frame, detected


# ==============================================================================
# BackgroundCameraTracker（BackgroundPositionTracker と同等のスレッド版）
# ==============================================================================
class BackgroundCameraTracker:
    """バックグラウンドスレッドで連続的にカメラ位置追跡を行うクラス。

    tracker.py の BackgroundPositionTracker と同じ構造。
    メインスレッドは get_position() で最新の位置を取得できる。
    カメラ読み取りを単一スレッドに閉じることで、
    スレッド安全性を確保している。
    """

    def __init__(
        self,
        camera_id=0,
        marker_id=0,
        marker_size=0.04,
        marker_offset_y=0.03,
        pixels_per_meter=None,
        origin_pixel=None,
        base_distance_m=0.5,
        base_marker_px=None,
        focal_length_px=None,
        sample_rate_hz=30,
        camera_width=640,
        camera_height=480,
    ):
        """
        Args:
            sample_rate_hz (float): 位置更新の目標周波数 [Hz]（デフォルト 30Hz）。
            その他の引数は CameraPositionTracker と同じ。
        """
        self._tracker = CameraPositionTracker(
            camera_id=camera_id,
            marker_id=marker_id,
            marker_size=marker_size,
            marker_offset_y=marker_offset_y,
            pixels_per_meter=pixels_per_meter,
            origin_pixel=origin_pixel,
            base_distance_m=base_distance_m,
            base_marker_px=base_marker_px,
            focal_length_px=focal_length_px,
            camera_width=camera_width,
            camera_height=camera_height,
        )
        self._interval = 1.0 / sample_rate_hz
        self._running = False
        self._thread = None
        self._lock = threading.Lock()
        self._depth_scale = 1.0
        self._depth_offset = 0.0
        self.profile = {}

    def start(self):
        """カメラを起動し、バックグラウンド追跡を開始する。"""
        self._tracker.start()
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._update_loop, daemon=True)
        self._thread.start()
        print(f"[BackgroundCameraTracker] バックグラウンド追跡開始 "
              f"({1.0/self._interval:.0f}Hz)")

    def stop(self):
        """バックグラウンド追跡を停止し、カメラを解放する。"""
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._tracker.release()
        print("[BackgroundCameraTracker] 停止しました。")

    def _update_loop(self):
        """バックグラウンドスレッドのメインループ。"""
        while self._running:
            start_t = time.time()
            try:
                with self._lock:
                    self._tracker.update_position()
            except Exception as e:
                with self._lock:
                    self._tracker._detected = False
                    self._tracker.status = f"追跡エラー: {e}"

            elapsed = time.time() - start_t
            sleep_t = max(0.001, self._interval - elapsed)
            time.sleep(sleep_t)

    def get_position(self):
        """現在の推定位置をスレッドセーフに取得する。

        Returns:
            tuple[float, float, float]: (x, y, z) [m]
        """
        with self._lock:
            return self._tracker.get_position()

    def is_detected(self):
        """直近のフレームでマーカーが検出されたか。"""
        with self._lock:
            return self._tracker.is_detected()

    def measure_point(self, samples=15, timeout=10, *, depth_only=False):
        """静止中の異なるフレームからX、Z、辺長の逆数の中央値を取得する。"""
        values = []
        last = time.time()
        deadline = time.monotonic() + timeout
        while len(values) < samples:
            if time.monotonic() >= deadline:
                raise RuntimeError(f"カメラ校正の検出不足 ({len(values)}/{samples})。{self.tracking_status()}")
            with self._lock:
                stamp = self._tracker._last_time
                if self._tracker.is_detected() and stamp is not None and stamp > last:
                    x, down, toward = self._tracker.get_position()
                    values.append(-toward if depth_only else (x, -down, self._tracker.inverse_px))
                    last = stamp
            if len(values) < samples:
                time.sleep(0.01)
        return np.median(values, axis=0).tolist()

    def measure_depth(self, samples=15, timeout=10):
        return self.measure_point(samples, timeout, depth_only=True)

    def calibrate_depth(self, near, far, raw_near, raw_far, origin):
        """2点間で奥行きのみを線形補正する。引数の単位はm。"""
        if not np.isfinite([near, far, raw_near, raw_far, origin]).all() or not 0 < near < far:
            raise ValueError("校正距離は正の値で、近点、遠点の順に指定してください。")
        if raw_far - raw_near < 0.001:
            raise ValueError("奥行きの差が小さいか逆転しています。マーカーの距離と傾きを確認してください。")
        scale = (far - near) / (raw_far - raw_near)
        with self._lock:
            self._depth_scale = scale
            self._depth_offset = near - origin - scale * raw_near
        return scale

    def detected_position(self, max_age=0.25):
        """検出状態と位置を同じフレームから取得し、古い座標を除外する。"""
        with self._lock:
            stamp = self._tracker._last_time
            if not self._tracker.is_detected() or stamp is None:
                return None
            if time.time() - stamp > max_age:
                self._tracker.status = "カメラ画像の処理が遅れています"
                return None
            x, y, toward = self._tracker.get_position()
            depth = self._depth_offset - toward * self._depth_scale
            if self.profile:
                x, depth, up = apply_profile(self.profile, x, depth, -y, self._tracker.inverse_px)
                return x, -up, -depth
            return x, y, -depth

    def tracking_status(self):
        with self._lock:
            return self._tracker.status

    def reset(self, x=0.0, y=0.0, z=0.0):
        """位置をリセットする。"""
        with self._lock:
            self._tracker.reset(x, y, z)

    def set_origin_to_current(self):
        """現在のマーカー位置を原点に設定する。"""
        with self._lock:
            return self._tracker.set_origin_to_current()

    @property
    def tracker(self):
        """内部の CameraPositionTracker への参照（キャリブレーション等で使用）。"""
        return self._tracker


# ==============================================================================
# テスト・動作確認用
# ==============================================================================
if __name__ == "__main__":
    print("=" * 60)
    print("  CameraPositionTracker 動作テスト")
    print("=" * 60)
    print("ArUcoマーカー (4x4_50辞書, ID=0) をカメラに映してください。")
    print("終了: Ctrl+C または 'q' キー\n")

    tracker = CameraPositionTracker(
        camera_id=0,
        marker_id=0,
        marker_size=0.04,
    )
    tracker.start()

    # 初回検出時にマーカー位置を原点に設定
    origin_set = False

    try:
        while True:
            frame, detected = tracker.capture_debug_frame()
            if frame is None:
                print("フレーム取得失敗")
                break

            # 初回検出時に原点をセット
            if detected and not origin_set:
                tracker.set_origin_to_current()
                origin_set = True
                print("[テスト] マーカーを検出 → 現在位置を原点に設定しました")

            # 位置更新
            pos = tracker.update_position()

            # ターミナル表示
            status = "検出中" if detected else "未検出"
            print(
                f"\r[{status}] センサー位置: "
                f"X={pos[0]:+7.4f}m, Y={pos[1]:+7.4f}m, Z={pos[2]:+7.4f}m",
                end="",
            )

            # 画面表示
            cv2.imshow("CameraTracker Test", frame)
            if cv2.waitKey(30) & 0xFF == ord("q"):
                break

    except KeyboardInterrupt:
        pass
    finally:
        tracker.release()
        cv2.destroyAllWindows()
        print("\n\nテストを終了しました。")
