from sensor import BNO055Sensor
from traker2 import BackgroundPositionTracker  # ← ファイル名に合わせて変更
from recorder import DataRecorder
import time

sensor = BNO055Sensor(mode="NDOF_FMC_OFF")
tracker = BackgroundPositionTracker(sensor, sample_rate_hz=50, step_length=0.65)
recorder = DataRecorder(enable_ema=True)

tracker.start()
try:
    for _ in range(100):
        pos = tracker.get_position()          # (x, y, z) を取得
        mag = sensor.read_magnetic_vector()   # (bx, by, bz) を取得
        if mag is not None:
            recorder.record(position=pos, mag_vector=mag)
            print(f"歩数: {tracker.get_step_count()} | 位置: ({pos[0]:.2f}, {pos[1]:.2f})")
        time.sleep(0.1)
finally:
    tracker.stop()
    recorder.flush()