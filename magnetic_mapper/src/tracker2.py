# -*- coding: utf-8 -*-
"""
tracker.py - PDR（歩行者デッドレコニング）＋ スムージングによる位置推定モジュール

変更点:
  - 2重積分によるドリフトを防ぐため、歩行の着地衝撃（ピーク）を検知して
    1歩ずつ位置を更新する PDR 方式に変更。
  - コマ送りになる位置更新を滑らかにするため、指数移動平均（Lerp）による
    スムージング処理を組み込み。
  - 既存の sensor.py / recorder.py / BackgroundPositionTracker との完全な互換性を維持。
"""

import math
import time
import threading


class PositionTracker:
    """加速度とクォータニオンから、PDR方式で世界座標系での位置を推定するクラス。"""

    def __init__(self,
                 step_length=0.65,
                 step_threshold=1.2,
                 min_step_interval=0.35,
                 smoothing_factor=0.15,
                 use_smoothing=True,
                 # 既存コードとの引数互換性のため残置（PDRでは未使用）
                 zero_velocity_threshold=0.06,
                 damping_factor=0.98):
        """
        Args:
            step_length (float): 1歩あたりの歩幅 [m]（デフォルト: 0.65m）
            step_threshold (float): 1歩と判定する加速度ノルムの閾値 [m/s^2]
                                    ※ sensor.py側で移動平均(10サンプル)がかかるため低めに設定
            min_step_interval (float): 連続誤検知を防ぐ最小歩数間隔 [秒]
            smoothing_factor (float): スムージング追従速度 (0.01〜1.0)。小さいほど滑らか
            use_smoothing (bool): get_position() 等で滑らかに補間した座標を返すか
        """
        # PDRで計算される目標座標 [m]（1歩ごとに更新）
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0

        # スムージング済みの表示・記録用座標 [m]（毎フレーム更新）
        self.smooth_x = 0.0
        self.smooth_y = 0.0
        self.smooth_z = 0.0

        # PDRパラメータ
        self.step_length = step_length
        self.step_threshold = step_threshold
        self.min_step_interval = min_step_interval
        self.smoothing_factor = max(0.01, min(1.0, smoothing_factor))
        self.use_smoothing = use_smoothing

        # 歩数検知用の状態管理
        self._last_step_time = 0.0
        self._is_above_threshold = False
        self.step_count = 0

    def update_position(self, accel, quaternion, timestamp=None):
        """加速度とクォータニオンから位置を更新し、現在の推定座標を返す。

        Args:
            accel: (ax, ay, az) [m/s^2]
            quaternion: (w, x, y, z)
            timestamp: time.time() の値 (Noneの場合はメソッド内で取得)

        Returns:
            tuple[float, float, float]: 世界座標系での推定位置 (x, y, z) [m]
        """
        if accel is None or quaternion is None:
            return self.get_position()

        now = timestamp if timestamp is not None else time.time()

        # ステップ1: 加速度の大きさ（ノルム）を計算
        ax, ay, az = accel
        accel_norm = math.sqrt(ax * ax + ay * ay + az * az)

        # ステップ2: ピーク検知（閾値を超えた立ち上がりで1歩と判定）
        if accel_norm > self.step_threshold:
            if not self._is_above_threshold and (now - self._last_step_time) >= self.min_step_interval:
                # ステップ3: クォータニオンから水平面の進行方向（Yaw角）を算出
                yaw = self._quaternion_to_yaw(quaternion)

                # 進行方向に1歩分だけ目標座標を進める
                self.pos_x += self.step_length * math.cos(yaw)
                self.pos_y += self.step_length * math.sin(yaw)

                self._last_step_time = now
                self._is_above_threshold = True
                self.step_count += 1
        else:
            # 閾値を下回ったら次の1歩を検知できる状態に戻す（ヒステリシス）
            if accel_norm < self.step_threshold * 0.7:
                self._is_above_threshold = False

        # ステップ4: 表示・記録用の座標を目標座標に向かって滑らかに近づける（Lerp）
        self.smooth_x += (self.pos_x - self.smooth_x) * self.smoothing_factor
        self.smooth_y += (self.pos_y - self.smooth_y) * self.smoothing_factor
        self.smooth_z += (self.pos_z - self.smooth_z) * self.smoothing_factor

        return self.get_position()

    def reset(self, x=0.0, y=0.0, z=0.0):
        """推定位置を既知の座標にリセットし、歩数・履歴を初期化"""
        self.pos_x = float(x)
        self.pos_y = float(y)
        self.pos_z = float(z)
        self.smooth_x = float(x)
        self.smooth_y = float(y)
        self.smooth_z = float(z)
        self._last_step_time = 0.0
        self._is_above_threshold = False
        self.step_count = 0

    def get_position(self):
        """現在の推定位置 (x, y, z) を返す"""
        if self.use_smoothing:
            return self.smooth_x, self.smooth_y, self.smooth_z
        return self.pos_x, self.pos_y, self.pos_z

    def get_raw_pdr_position(self):
        """スムージング前の生のPDR座標 (x, y, z) を返す"""
        return self.pos_x, self.pos_y, self.pos_z

    @staticmethod
    def _quaternion_to_yaw(quaternion):
        """クォータニオン (w, x, y, z) から水平面の向き（Yaw角 [rad]）を計算"""
        w, x, y, z = quaternion
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)


class BackgroundPositionTracker:
    """バックグラウンド・スレッド式ポジショントラッカー。

    sensor.py から高頻度で加速度・クォータニオンを読み取り、
    PDRの歩数検知とスムージング補間を独立スレッドで継続実行します。
    """

    def __init__(self, sensor, sample_rate_hz=50, **tracker_kwargs):
        self.sensor = sensor
        self.interval = 1.0 / sample_rate_hz
        self.tracker = PositionTracker(**tracker_kwargs)
        self._running = False
        self._thread = None
        self._lock = threading.Lock()

    def start(self):
        """バックグラウンド更新を開始"""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._update_loop, daemon=True)
        self._thread.start()

    def stop(self):
        """バックグラウンド更新を停止"""
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None

    def _update_loop(self):
        while self._running:
            start_t = time.time()
            try:
                acc = self.sensor.read_linear_acceleration()
                quat = self.sensor.read_quaternion()
                with self._lock:
                    self.tracker.update_position(acc, quat, timestamp=start_t)
            except Exception:
                pass

            elapsed = time.time() - start_t
            sleep_t = max(0.001, self.interval - elapsed)
            time.sleep(sleep_t)

    def get_position(self):
        """現在の推定位置 (x, y, z) を取得（recorder.py の position 引数にそのまま渡せる）"""
        with self._lock:
            return self.tracker.get_position()

    def get_step_count(self):
        """現在の累計歩数を取得"""
        with self._lock:
            return self.tracker.step_count

    def reset(self, x=0.0, y=0.0, z=0.0):
        with self._lock:
            self.tracker.reset(x, y, z)