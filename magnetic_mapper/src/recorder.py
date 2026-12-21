import csv
import os
import math
from datetime import datetime


class DataRecorder:
    """磁気マッピングデータ記録・誤差低減フィルタリングクラス。

    リアルタイム記録時の各種ノイズ低減フィルタ（適応的外れ値・レンジ異常判定、
    EMA平滑化、同一セル加重平均＆重複排除、スパイクノイズ除去、安全なアトミック書き込み）
    および CSV出力・後処理機能を提供します。
    """
    # 信頼フラグ判定に使うデフォルト閾値 [μT]
    RELIABLE_STD_THRESHOLD = 3.0
    DEFAULT_SPIKE_THRESHOLD = 150.0      # 突発的な飛び値（スパイク）判定閾値 [μT]
    DEFAULT_MAX_RANGE_THRESHOLD = 20.0   # サンプル内 (max - min) の許容上限 [μT]
    DEFAULT_RELATIVE_STD_RATIO = 0.05    # 強磁場対応: 磁束密度に対する標準偏差の相対許容率 (5%)
    DEFAULT_RELATIVE_RANGE_RATIO = 0.15  # 強磁場対応: 磁束密度に対するレンジの相対許容率 (15%)
    CSV_HEADER = [
        'r', 'c',
        'bx', 'by', 'bz', 'b_total',
        'n_samples',
        'bx_std', 'by_std', 'bz_std',
        'bx_min', 'bx_max',
        'by_min', 'by_max',
        'bz_min', 'bz_max',
        'is_reliable',
        'timestamp',
        'z'
    ]

    def __init__(self, filename=None, buffer_size=1, on_record_callback=None,
                 reliable_std_threshold=RELIABLE_STD_THRESHOLD,
                 filter_unreliable=False,
                 enable_ema=True,
                 ema_alpha=0.7,
                 ema_pos_threshold=0.05,
                 enable_cell_merging=True,
                 cell_resolution=0.05,
                 deduplicate_csv_rows=True,
                 spike_threshold=DEFAULT_SPIKE_THRESHOLD,
                 max_range_threshold=DEFAULT_MAX_RANGE_THRESHOLD,
                 relative_std_ratio=DEFAULT_RELATIVE_STD_RATIO,
                 relative_range_ratio=DEFAULT_RELATIVE_RANGE_RATIO,
                 preserve_existing=True):
        """
        Args:
            filename               : 出力CSVファイルパス。省略時は data/recorded_data.csv。
            buffer_size            : バッファサイズ（1なら即時ファイル書き込み）。
            on_record_callback     : リアルタイム処理用の通知コールバック関数。
            reliable_std_threshold : 信頼できるとみなす標準偏差の下限閾値 [μT]（デフォルト: 3.0）。
            filter_unreliable      : Trueの場合、信頼性の低いデータ(is_reliable=0)を一切記録せずスキップ。
                                     False(デフォルト)の場合は記録欠損を防ぎつつ、良質データがあれば上書き保護・差し替えを行う。
            enable_ema             : Trueの場合、セル統合無効時や移動微小時に指数移動平均(EMA)を適用（デフォルト: True）。
            ema_alpha              : EMAの平滑化係数 (0.0 < alpha <= 1.0)。小さいほど滑らかになる。
            ema_pos_threshold      : EMAを適用する最大移動距離 [m]（デフォルト: 0.05m）。
            enable_cell_merging    : Trueの場合、同一グリッド座標(r, c)の重複測定を加重平均して統合（デフォルト: True）。
            cell_resolution        : 同一セル判定に使う座標丸め解像度 [m]（デフォルト: 0.05m）。
            deduplicate_csv_rows   : Trueの場合、同一セル統合時にCSV上の重複行を残さず最新1行へ更新（デフォルト: True）。
            spike_threshold        : 直前測定値からの急激な変化量 [μT] をスパイクとして検知する基準閾値。
            max_range_threshold    : サンプル内 (max - min) の許容下限上限 [μT]（Noneで無効）。
            relative_std_ratio     : 強磁場での誤除外を防ぐ標準偏差の相対許容率（例: 0.05 で |B| の5%まで許容）。
            relative_range_ratio   : 強磁場での誤除外を防ぐレンジの相対許容率（例: 0.15 で |B| の15%まで許容）。
            preserve_existing      : True(デフォルト)の場合、同名の既存CSVにデータがあれば連番付きファイル名
                                     （例: recorded_data_1.csv, recorded_data_2.csv）へ退避して残し、
                                     新しい測定データを新規CSVファイルとして作成する（上書き消去を防ぐ）。
        """
        if filename is None:
            # このファイル(recorder.py)の位置から3階層上(raspy/)のパスを取得
            base_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            self.filename = os.path.join(base_dir, "data", "recorded_data.csv")
        else:
            self.filename = filename

        # リアルタイム性を高めるため、デフォルトでバッファサイズを1に設定
        self.buffer_size = buffer_size
        self.buffer = []

        # リアルタイム処理用のコールバック関数（GUI等に直接データを送るため）
        self.on_record_callback = on_record_callback

        # 誤差低減フィルタ関連のパラメータ
        self.reliable_std_threshold = reliable_std_threshold
        self.filter_unreliable = filter_unreliable
        self.enable_ema = enable_ema
        self.ema_alpha = max(0.01, min(1.0, ema_alpha))
        self.ema_pos_threshold = max(0.0, ema_pos_threshold)
        self.enable_cell_merging = enable_cell_merging
        self.cell_resolution = cell_resolution
        self.deduplicate_csv_rows = deduplicate_csv_rows
        self.spike_threshold = spike_threshold
        self.max_range_threshold = max_range_threshold
        self.relative_std_ratio = max(0.0, relative_std_ratio)
        self.relative_range_ratio = max(0.0, relative_range_ratio)
        self.preserve_existing = preserve_existing
        self.archived_previous_file = None

        # 直前データの保持（スパイク判定・EMA平滑化用）
        self.prev_mag = None       # (bx, by, bz)
        self.prev_pos = None       # (c, r)

        # 同一セル統合用キャッシュと重複行管理
        self.cell_history = {}     # {(snapped_c, snapped_r): dict}
        self._rows = []            # セッション内の確定行リスト
        self._cell_row_idx = {}    # {cell_key: self._rows内のインデックス}
        self._dirty_rewrite = False

        # ディレクトリが存在しない場合は作成
        os.makedirs(os.path.dirname(os.path.abspath(self.filename)), exist_ok=True)

        # 既存の記録データがある場合は連番付き(_1, _2...)で残し、今回分は新しく作成する
        if self.preserve_existing:
            self._preserve_existing_file()

        # 初期化時にファイルを新規作成し、ヘッダーを書き込む
        with open(self.filename, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(self.CSV_HEADER)

    @staticmethod
    def _has_data_rows(filepath):
        """CSVファイルにヘッダー以外のデータ行が1件以上含まれているか確認する。"""
        try:
            with open(filepath, mode='r', encoding='utf-8') as f:
                reader = csv.reader(f)
                next(reader, None)  # ヘッダー行をスキップ
                for row in reader:
                    if row and any(cell.strip() for cell in row):
                        return True
        except OSError:
            return False
        return False

    @staticmethod
    def _make_next_numbered_path(filepath):
        """既存パスと同じディレクトリ内で次の連番（_1, _2, _3...）ファイルパスを生成する。"""
        import re
        dir_part = os.path.dirname(filepath)
        scan_dir = dir_part if dir_part else "."
        stem, ext = os.path.splitext(os.path.basename(filepath))
        pattern = re.compile(rf"^{re.escape(stem)}_(\d+){re.escape(ext)}$")

        max_num = 0
        try:
            for entry in os.listdir(scan_dir):
                m = pattern.match(entry)
                if m:
                    num = int(m.group(1))
                    if num > max_num:
                        max_num = num
        except OSError:
            pass

        seq = max_num + 1
        candidate = os.path.join(dir_part, f"{stem}_{seq}{ext}") if dir_part else f"{stem}_{seq}{ext}"
        while os.path.exists(candidate):
            seq += 1
            candidate = os.path.join(dir_part, f"{stem}_{seq}{ext}") if dir_part else f"{stem}_{seq}{ext}"
        return candidate

    def _preserve_existing_file(self):
        """既存の出力先CSVにデータが入っている場合、連番付きファイル名(_1, _2...)へ退避して過去データを残す。"""
        if not os.path.exists(self.filename) or not self._has_data_rows(self.filename):
            return

        archive_path = self._make_next_numbered_path(self.filename)
        try:
            os.replace(self.filename, archive_path)
            self.archived_previous_file = archive_path
            print(f"[情報] 過去の測定データを残しました: {archive_path}")
        except OSError:
            # 既存ファイルが別アプリで開かれてロック中などの場合は、新しい方を連番にして過去データを保護
            new_path = self._make_next_numbered_path(self.filename)
            self.filename = new_path
            print(f"[情報] 過去データを保護するため新しいファイルを作成します: {self.filename}")

    def _snap_coord(self, val):
        """同一セル判定用に座標を解像度単位へ丸める。"""
        if self.cell_resolution and self.cell_resolution > 0:
            return round(round(val / self.cell_resolution) * self.cell_resolution, 4)
        return round(val, 2)

    @staticmethod
    def _rotate_vector_by_quaternion(vector, quaternion):
        """姿勢クォータニオン (w, x, y, z) でセンサー座標系のベクトルを世界座標系へ回転変換する。"""
        w, x, y, z = float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if norm < 1e-9:
            return float(vector[0]), float(vector[1]), float(vector[2])
        w, x, y, z = w / norm, x / norm, y / norm, z / norm

        vx, vy, vz = float(vector[0]), float(vector[1]), float(vector[2])
        rx = vx * (1 - 2 * (y * y + z * z)) + vy * 2 * (x * y - w * z) + vz * 2 * (x * z + w * y)
        ry = vx * 2 * (x * y + w * z) + vy * (1 - 2 * (x * x + z * z)) + vz * 2 * (y * z - w * x)
        rz = vx * 2 * (x * z - w * y) + vy * 2 * (y * z + w * x) + vz * (1 - 2 * (x * x + y * y))
        return rx, ry, rz

    def _rewrite_csv(self):
        """統合済み行リストでCSVファイルを安全に再構成し、重複行を解消する（アトミック置換）。"""
        tmp_path = f"{self.filename}.tmp"
        with open(tmp_path, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(self.CSV_HEADER)
            writer.writerows(self._rows)
        os.replace(tmp_path, self.filename)
        self.buffer.clear()
        self._dirty_rewrite = False

    def record(self, position, mag_vector, timestamp=None,
               n_samples=1,
               mag_std=(0.0, 0.0, 0.0),
               mag_min=(None, None, None),
               mag_max=(None, None, None),
               offset_tare=(0.0, 0.0, 0.0),
               quaternion=None):
        """位置情報・磁束密度・統計情報を検証・補正して記録する。

        Args:
            position   : (x, y) または (x, y, z) のタプル。c=x, r=y, z=z として記録。
            mag_vector : (bx, by, bz) [μT]。複数サンプルの平均値を渡すこと。
            timestamp  : ISO形式の文字列。省略時は現在時刻を使用。
            n_samples  : 平均に使用したサンプル数。
            mag_std    : (bx_std, by_std, bz_std) 各軸の標準偏差 [μT]。
            mag_min    : (bx_min, by_min, bz_min) 各軸のサンプル最小値 [μT]。
            mag_max    : (bx_max, by_max, bz_max) 各軸のサンプル最大値 [μT]。
            offset_tare: (tare_x, tare_y, tare_z) 環境磁界相殺オフセット [μT]。
            quaternion : (w, x, y, z) 姿勢クォータニオン。指定時はセンサー座標系の磁気ベクトルを
                         世界座標系へ回転変換してからオフセット相殺・記録を行う。
        """
        if timestamp is None:
            timestamp = datetime.now().isoformat()

        c = float(position[0])  # pos_x
        r = float(position[1])  # pos_y
        z = float(position[2]) if len(position) >= 3 else 0.0

        raw_bx, raw_by, raw_bz = float(mag_vector[0]), float(mag_vector[1]), float(mag_vector[2])
        if quaternion is not None:
            if any(math.isnan(float(q)) or math.isinf(float(q)) for q in quaternion):
                return False
            raw_bx, raw_by, raw_bz = self._rotate_vector_by_quaternion((raw_bx, raw_by, raw_bz), quaternion)

        bx = raw_bx - float(offset_tare[0])
        by = raw_by - float(offset_tare[1])
        bz = raw_bz - float(offset_tare[2])
        bx_std, by_std, bz_std = float(mag_std[0]), float(mag_std[1]), float(mag_std[2])

        # ── 1. 異常値・NaN・Inf ガード ──
        if any(math.isnan(v) or math.isinf(v) for v in (bx, by, bz, c, r, z, bx_std, by_std, bz_std)):
            return False

        b_total_raw = math.sqrt(bx**2 + by**2 + bz**2)

        # ── 2. スパイクノイズ（突発的な飛び値）の検知 ──
        pos_dist = 0.0
        if self.prev_pos is not None:
            pos_dist = math.sqrt((c - self.prev_pos[0]) ** 2 + (r - self.prev_pos[1]) ** 2)

        is_spike = False
        if self.prev_mag is not None and self.spike_threshold is not None:
            diff_mag = math.sqrt(
                (bx - self.prev_mag[0]) ** 2 +
                (by - self.prev_mag[1]) ** 2 +
                (bz - self.prev_mag[2]) ** 2
            )
            prev_b_total = math.sqrt(self.prev_mag[0]**2 + self.prev_mag[1]**2 + self.prev_mag[2]**2)
            # 強磁場領域での急峻な磁場勾配を誤検知しないよう、相対閾値と併用
            eff_spike_thresh = max(self.spike_threshold, prev_b_total * 2.0)
            if pos_dist < 1.0 and diff_mag > eff_spike_thresh:
                is_spike = True

        # ── 3. 適応的かつ厳格な信頼度判定 (is_reliable) ──
        # 地磁気帯では厳格(3.0μT)に、強磁場付近では信号規模に応じた相対誤差も考慮
        eff_std_thresh = max(self.reliable_std_threshold, b_total_raw * self.relative_std_ratio)
        std_ok = (
            bx_std <= eff_std_thresh and
            by_std <= eff_std_thresh and
            bz_std <= eff_std_thresh
        )

        # サンプル内レンジ (max - min) チェック: トリム平均をすり抜ける外れ値混入を検知
        range_ok = True
        if self.max_range_threshold is not None:
            eff_range_thresh = max(self.max_range_threshold, b_total_raw * self.relative_range_ratio)
            rx = abs(mag_max[0] - mag_min[0]) if (mag_min[0] is not None and mag_max[0] is not None) else 0.0
            ry = abs(mag_max[1] - mag_min[1]) if (mag_min[1] is not None and mag_max[1] is not None) else 0.0
            rz = abs(mag_max[2] - mag_min[2]) if (mag_min[2] is not None and mag_max[2] is not None) else 0.0
            if max(rx, ry, rz) > eff_range_thresh:
                range_ok = False

        sample_ok = (n_samples >= 2) or (n_samples == 1 and std_ok)
        is_reliable = int(std_ok and range_ok and sample_ok and not is_spike)

        # 不良データの厳格除外モード
        if self.filter_unreliable and is_reliable == 0:
            return False

        cell_key = (self._snap_coord(c), self._snap_coord(r)) if self.enable_cell_merging else None

        # 良質データが既に存在するセル、または既に仮記録済みのセルに後から不良データが来た場合はスキップ
        if is_reliable == 0 and cell_key is not None:
            if cell_key in self.cell_history or (self.deduplicate_csv_rows and cell_key in self._cell_row_idx):
                return False

        # min/max が渡されていない場合は値で代用
        bx_min = float(mag_min[0]) if mag_min[0] is not None else bx
        bx_max = float(mag_max[0]) if mag_max[0] is not None else bx
        by_min = float(mag_min[1]) if mag_min[1] is not None else by
        by_max = float(mag_max[1]) if mag_max[1] is not None else by
        bz_min = float(mag_min[2]) if mag_min[2] is not None else bz
        bz_max = float(mag_max[2]) if mag_max[2] is not None else bz

        # ── 4. 同一グリッドセルの厳密な加重平均、または EMA 平滑化 ──
        # ※ cell_merging 有効時はEMAによる初期値偏重を避け、サンプル数に基づく不偏の加重平均を行う
        is_existing_cell_update = False
        if self.enable_cell_merging and is_reliable == 1:
            if cell_key in self.cell_history:
                prev_entry = self.cell_history[cell_key]
                total_n = prev_entry['n'] + n_samples
                bx = (prev_entry['bx'] * prev_entry['n'] + bx * n_samples) / total_n
                by = (prev_entry['by'] * prev_entry['n'] + by * n_samples) / total_n
                bz = (prev_entry['bz'] * prev_entry['n'] + bz * n_samples) / total_n
                z = (prev_entry['z'] * prev_entry['n'] + z * n_samples) / total_n
                # 各軸の標準偏差もプール(RMS)統合して不確実性を正確に反映
                bx_std = math.sqrt((prev_entry['bx_std']**2 * prev_entry['n'] + bx_std**2 * n_samples) / total_n)
                by_std = math.sqrt((prev_entry['by_std']**2 * prev_entry['n'] + by_std**2 * n_samples) / total_n)
                bz_std = math.sqrt((prev_entry['bz_std']**2 * prev_entry['n'] + bz_std**2 * n_samples) / total_n)
                n_samples = total_n
                bx_min = min(prev_entry['bx_min'], bx_min)
                bx_max = max(prev_entry['bx_max'], bx_max)
                by_min = min(prev_entry['by_min'], by_min)
                by_max = max(prev_entry['by_max'], by_max)
                bz_min = min(prev_entry['bz_min'], bz_min)
                bz_max = max(prev_entry['bz_max'], bz_max)

            self.cell_history[cell_key] = {
                'bx': bx, 'by': by, 'bz': bz, 'z': z, 'n': n_samples,
                'bx_std': bx_std, 'by_std': by_std, 'bz_std': bz_std,
                'bx_min': bx_min, 'bx_max': bx_max,
                'by_min': by_min, 'by_max': by_max,
                'bz_min': bz_min, 'bz_max': bz_max
            }
            if self.deduplicate_csv_rows and cell_key in self._cell_row_idx:
                is_existing_cell_update = True
        elif self.enable_ema and self.prev_mag is not None and is_reliable == 1:
            # セル統合を使わない連続記録時は、微小移動範囲内で EMA 平滑化を適用
            if pos_dist <= self.ema_pos_threshold:
                bx = self.ema_alpha * bx + (1.0 - self.ema_alpha) * self.prev_mag[0]
                by = self.ema_alpha * by + (1.0 - self.ema_alpha) * self.prev_mag[1]
                bz = self.ema_alpha * bz + (1.0 - self.ema_alpha) * self.prev_mag[2]

        # 更新された値から b_total を再計算
        b_total = math.sqrt(bx**2 + by**2 + bz**2)

        # 信頼できるデータの場合のみ直前値を更新（不良データによる次フレームへの影響を防ぐ）
        if is_reliable == 1:
            self.prev_mag = (bx, by, bz)
            self.prev_pos = (c, r)

        row = [
            round(r, 4), round(c, 4),
            round(bx, 4), round(by, 4), round(bz, 4), round(b_total, 4),
            n_samples,
            round(bx_std, 4), round(by_std, 4), round(bz_std, 4),
            round(bx_min, 4), round(bx_max, 4),
            round(by_min, 4), round(by_max, 4),
            round(bz_min, 4), round(bz_max, 4),
            is_reliable,
            timestamp,
            round(z, 4)
        ]

        if is_existing_cell_update:
            # 同一セルの再測定時はCSV上の重複行を増やさず、統合済みの行で差し替える
            idx = self._cell_row_idx[cell_key]
            self._rows[idx] = row
            self._dirty_rewrite = True
        else:
            if cell_key is not None and self.deduplicate_csv_rows:
                self._cell_row_idx[cell_key] = len(self._rows)
            self._rows.append(row)
            self.buffer.append(row)

        # バッファが規定値に達した、または重複行差し替えが発生した場合に書き込む
        if (self._dirty_rewrite and self.buffer_size <= 1) or len(self.buffer) >= self.buffer_size:
            self.flush()

        # リアルタイムで外部（可視化プログラム等）にデータを通知
        if self.on_record_callback:
            self.on_record_callback(row)

        return True

    def get_latest_points(self):
        """現在記録されている統合済みベクトル点リストをリアルタイム可視化向けの辞書形式で返す。"""
        points = []
        for row in self._rows:
            points.append({
                "x": float(row[1]),
                "y": float(row[0]),
                "z": float(row[18]) if len(row) >= 19 else 0.0,
                "bx": float(row[2]),
                "by": float(row[3]),
                "bz": float(row[4]),
                "b_total": float(row[5]),
                "n_samples": int(row[6]),
                "is_reliable": int(row[16]),
                "timestamp": row[17],
            })
        return points

    def flush(self):
        """バッファ内のデータをファイルに反映してバッファをクリアする"""
        if self._dirty_rewrite:
            self._rewrite_csv()
            return
        if not self.buffer:
            return
        with open(self.filename, mode='a', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerows(self.buffer)
        self.buffer.clear()

    def save_to_csv(self, filename=None):
        """互換性のためのメソッド。現在は残りのバッファをフラッシュする役割を持つ。"""
        self.flush()

    @staticmethod
    def clean_csv(input_filepath, output_filepath=None,
                  remove_unreliable=True,
                  deduplicate_cells=True,
                  max_std_threshold=RELIABLE_STD_THRESHOLD,
                  relative_std_ratio=DEFAULT_RELATIVE_STD_RATIO,
                  reject_cell_outliers=True,
                  sort_by_position=True):
        """既存のCSVファイルから誤差の大きいデータを除去・統合してクリーンなCSVを生成する後処理関数。

        Args:
            input_filepath       : 入力元CSVパス。
            output_filepath      : 出力先CSVパス（省略時は input_filepath + '_clean.csv'）。
            remove_unreliable    : Trueの場合、is_reliable=0 の行を除外。
            deduplicate_cells    : Trueの場合、同一 (r, c) セルの重複測定を平均化。
            max_std_threshold    : 許容する標準偏差の下限上限 [μT]。
            relative_std_ratio   : 強磁場領域での標準偏差相対許容率（|B| に対する割合）。
            reject_cell_outliers : Trueの場合、同一セルに3件以上ある際に中央値から大きく外れた測定回を除外。
            sort_by_position     : Trueの場合、(r, c) 昇順でソート。Falseの場合は元の測定順を維持。

        Returns:
            str: 生成されたクリーンCSVのパス
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        if output_filepath is None:
            base, ext = os.path.splitext(input_filepath)
            output_filepath = f"{base}_clean{ext}"

        cell_data = {}  # {(r, c): [entries]}
        valid_rows = []
        header = None

        with open(input_filepath, mode='r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None)

            for row in reader:
                if not row or len(row) < 17:
                    continue
                try:
                    r = float(row[0])
                    c = float(row[1])
                    bx = float(row[2])
                    by = float(row[3])
                    bz = float(row[4])
                    b_tot = float(row[5])
                    n_samp = int(row[6]) if row[6] else 1
                    bx_std = float(row[7])
                    by_std = float(row[8])
                    bz_std = float(row[9])
                    is_rel = int(row[16])
                    z_val = float(row[18]) if len(row) >= 19 and row[18] != "" else 0.0

                    if any(math.isnan(v) or math.isinf(v) for v in (r, c, z_val, bx, by, bz, b_tot)):
                        continue

                    # 誤差フィルター判定（強磁場領域では相対誤差も許容）
                    if remove_unreliable and is_rel == 0:
                        continue
                    eff_std_limit = max(max_std_threshold, b_tot * max(0.0, relative_std_ratio))
                    if max(bx_std, by_std, bz_std) > eff_std_limit:
                        continue

                    key = (round(r, 2), round(c, 2))
                    if deduplicate_cells:
                        if key not in cell_data:
                            cell_data[key] = []
                        cell_data[key].append((bx, by, bz, n_samp, row, z_val))
                    else:
                        valid_rows.append(row)

                except ValueError:
                    continue

        if deduplicate_cells:
            # 重複セルのロバスト加重平均化
            for (r, c), entries in cell_data.items():
                if len(entries) >= 3 and reject_cell_outliers:
                    # 各軸の中央値を算出し、中央値からの距離が極端な外れ値を除外
                    med_x = sorted(e[0] for e in entries)[len(entries) // 2]
                    med_y = sorted(e[1] for e in entries)[len(entries) // 2]
                    med_z = sorted(e[2] for e in entries)[len(entries) // 2]
                    dists = [math.sqrt((e[0] - med_x)**2 + (e[1] - med_y)**2 + (e[2] - med_z)**2) for e in entries]
                    med_dist = sorted(dists)[len(dists) // 2]
                    outlier_limit = max(10.0, med_dist * 3.0)
                    filtered = [e for e, d in zip(entries, dists) if d <= outlier_limit]
                    if filtered:
                        entries = filtered

                if len(entries) == 1:
                    valid_rows.append(entries[0][4])
                else:
                    tot_n = sum(e[3] for e in entries)
                    avg_bx = sum(e[0] * e[3] for e in entries) / tot_n
                    avg_by = sum(e[1] * e[3] for e in entries) / tot_n
                    avg_bz = sum(e[2] * e[3] for e in entries) / tot_n
                    avg_z = sum(e[5] * e[3] for e in entries) / tot_n
                    avg_btot = math.sqrt(avg_bx**2 + avg_by**2 + avg_bz**2)

                    # 代表のタイムスタンプ等は最新のものを利用
                    base_row = list(entries[-1][4])
                    base_row[0] = r
                    base_row[1] = c
                    base_row[2] = round(avg_bx, 4)
                    base_row[3] = round(avg_by, 4)
                    base_row[4] = round(avg_bz, 4)
                    base_row[5] = round(avg_btot, 4)
                    base_row[6] = tot_n
                    base_row[16] = 1  # 統合後は信頼フラグ1
                    if len(base_row) >= 19:
                        base_row[18] = round(avg_z, 4)
                    valid_rows.append(base_row)

        # ソート (r昇順, c昇順)
        if sort_by_position:
            valid_rows.sort(key=lambda x: (float(x[0]), float(x[1])))

        with open(output_filepath, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            if header:
                writer.writerow(header)
            writer.writerows(valid_rows)

        return output_filepath

    @staticmethod
    def correct_loop_closure(input_filepath, output_filepath=None,
                             start_pos=(0.0, 0.0),
                             end_pos=None,
                             use_timestamp=True):
        """ループ閉じ込み（Loop Closure）による位置の累積ドリフト逆補正。

        測定開始点と終了点（通常は同じスタート地点に戻ってきた状態）のズレを検出し、
        測定中に時間とともに蓄積した位置ドリフト誤差を過去の全データに対して線形按分して解消します。
        元のCSVファイルを変更せず、補正済みの新しいCSVファイルを別名で生成します。

        Args:
            input_filepath  : 入力元CSVパス。
            output_filepath : 出力先CSVパス（省略時は input_filepath + '_loop_corrected.csv'）。
            start_pos       : 測定開始時の真の座標 (x, y) / (c, r)（デフォルト: (0.0, 0.0)）。
            end_pos         : 測定終了時の真の座標 (x, y) / (c, r)（省略時は start_pos と同じ地点）。
            use_timestamp   : Trueの場合、経過時間比率で補正。Falseの場合は測定点数のインデックス比率で補正。

        Returns:
            dict: {
                "output_filepath": 出力先ファイルパス,
                "total_rows": 補正されたデータ行数,
                "drift_x": 検出されたX軸(c)の総ドリフト量 [m],
                "drift_y": 検出されたY軸(r)の総ドリフト量 [m],
                "drift_total": 検出された総ドリフト距離 [m]
            }
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        if output_filepath is None:
            base, ext = os.path.splitext(input_filepath)
            output_filepath = f"{base}_loop_corrected{ext}"

        if end_pos is None:
            end_pos = start_pos

        true_c_start, true_r_start = float(start_pos[0]), float(start_pos[1])
        true_c_end, true_r_end = float(end_pos[0]), float(end_pos[1])

        rows = []
        header = None

        with open(input_filepath, mode='r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None)
            for r in reader:
                if r and len(r) >= 2:
                    rows.append(r)

        if len(rows) < 2:
            raise ValueError(f"補正を行うには最低2点以上のデータが必要です（現在: {len(rows)}件）")

        # 測定上の最初と最後の位置を取得
        try:
            first_r = float(rows[0][0])
            first_c = float(rows[0][1])
            last_r = float(rows[-1][0])
            last_c = float(rows[-1][1])
        except ValueError as e:
            raise ValueError(f"位置データのパースに失敗しました: {e}")

        # 開始点と終了点でのズレ（ドリフト量）を算出
        init_err_c = first_c - true_c_start
        init_err_r = first_r - true_r_start

        drift_c = last_c - true_c_end
        drift_r = last_r - true_r_end
        drift_total = math.sqrt(drift_c**2 + drift_r**2)

        # タイムスタンプのパース
        times = []
        parse_ts_success = False
        if use_timestamp and len(rows[0]) >= 18:
            try:
                for row in rows:
                    ts_str = row[17].strip()
                    # ISO形式などのパース
                    dt = datetime.fromisoformat(ts_str)
                    times.append(dt.timestamp())
                parse_ts_success = True
            except Exception:
                times = []
                parse_ts_success = False

        corrected_rows = []
        n_rows = len(rows)

        if parse_ts_success and times[-1] > times[0]:
            t_start = times[0]
            t_total = times[-1] - t_start
        else:
            t_start = 0.0
            t_total = max(1.0, float(n_rows - 1))

        for idx, row in enumerate(rows):
            new_row = list(row)
            try:
                meas_r = float(row[0])
                meas_c = float(row[1])

                # 時間比率またはインデックス比率による補正重み w (0.0 〜 1.0)
                if parse_ts_success and t_total > 0:
                    w = (times[idx] - t_start) / t_total
                else:
                    w = idx / max(1, n_rows - 1)

                w = max(0.0, min(1.0, w))

                # 線形按分による補正値
                corr_c = meas_c - (init_err_c + w * (drift_c - init_err_c))
                corr_r = meas_r - (init_err_r + w * (drift_r - init_err_r))

                new_row[0] = round(corr_r, 4)  # r (pos_y)
                new_row[1] = round(corr_c, 4)  # c (pos_x)
            except ValueError:
                pass

            corrected_rows.append(new_row)

        with open(output_filepath, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            if header:
                writer.writerow(header)
            writer.writerows(corrected_rows)

        print(f"[Loop Closure] 位置累積ドリフトを補正しました:")
        print(f"  ・補正件数     : {len(corrected_rows)} 件")
        print(f"  ・検出ドリフト : X(c)={drift_c:+.3f}m, Y(r)={drift_r:+.3f}m (総ズレ: {drift_total:.3f}m)")
        print(f"  ・出力ファイル : {output_filepath}")

        return {
            "output_filepath": output_filepath,
            "total_rows": len(corrected_rows),
            "drift_x": drift_c,
            "drift_y": drift_r,
            "drift_total": drift_total
        }

    @staticmethod
    def smooth_spatial_vectors(input_filepath, output_filepath=None,
                               radius=0.4, sigma=None):
        """空間的な近傍ガウス平滑化により、歩行測定時の微小な位置ブレと磁気ノイズを低減する。

        各測定点の周囲 radius [m] 以内にある測定点同士を、距離に応じたガウス重みと
        サンプル数 (n_samples) で加重平均します。

        Args:
            input_filepath  : 入力元CSVパス。
            output_filepath : 出力先CSVパス（省略時は input_filepath + '_smoothed.csv'）。
            radius          : 平滑化の探索半径 [m]（デフォルト: 0.4m）。
            sigma           : ガウス重みの標準偏差 [m]（省略時は radius / 2.0）。

        Returns:
            str: 生成された平滑化CSVのパス
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        if output_filepath is None:
            base, ext = os.path.splitext(input_filepath)
            output_filepath = f"{base}_smoothed{ext}"

        if sigma is None or sigma <= 0:
            sigma = max(1e-4, radius * 0.5)

        header = None
        points = []
        with open(input_filepath, mode='r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None)
            for row in reader:
                if not row or len(row) < 7:
                    continue
                try:
                    r = float(row[0])
                    c = float(row[1])
                    bx = float(row[2])
                    by = float(row[3])
                    bz = float(row[4])
                    n_samp = max(1, int(row[6])) if row[6] else 1
                    z = float(row[18]) if len(row) >= 19 and row[18] != "" else 0.0
                    points.append((r, c, z, bx, by, bz, n_samp, row))
                except ValueError:
                    continue

        smoothed_rows = []
        two_sigma_sq = 2.0 * (sigma ** 2)
        for i, (ri, ci, zi, bxi, byi, bzi, ni, row_i) in enumerate(points):
            w_sum = 0.0
            sx = sy = sz = 0.0
            for j, (rj, cj, zj, bxj, byj, bzj, nj, _) in enumerate(points):
                dist = math.sqrt((ci - cj) ** 2 + (ri - rj) ** 2 + (zi - zj) ** 2)
                if dist <= radius:
                    w = math.exp(-(dist ** 2) / two_sigma_sq) * nj
                    w_sum += w
                    sx += bxj * w
                    sy += byj * w
                    sz += bzj * w

            new_row = list(row_i)
            if w_sum > 0:
                avg_bx, avg_by, avg_bz = sx / w_sum, sy / w_sum, sz / w_sum
                avg_btot = math.sqrt(avg_bx ** 2 + avg_by ** 2 + avg_bz ** 2)
                new_row[2] = round(avg_bx, 4)
                new_row[3] = round(avg_by, 4)
                new_row[4] = round(avg_bz, 4)
                new_row[5] = round(avg_btot, 4)
            smoothed_rows.append(new_row)

        with open(output_filepath, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            if header:
                writer.writerow(header)
            writer.writerows(smoothed_rows)

        return output_filepath

    @staticmethod
    def export_for_visualizer(input_filepath, output_filepath=None, shift_origin=False):
        """記録済みCSVを visualizer.py が小数座標・Z軸そのままに描画できる形式へ変換出力する。

        visualizer.py は 1列目が 'timestamp' のフォーマットであれば (x, y, z) を整数に丸めず
        小数座標のまま 3D/2D 空間へ展開できるため、歩行軌跡の可視化に最適です。

        Args:
            input_filepath  : 入力元CSVパス。
            output_filepath : 出力先CSVパス（省略時は input_filepath + '_vis.csv'）。
            shift_origin    : Trueの場合、最小の x, y 座標を 0 にシフト（負座標へ歩いた際の2D表示対策）。

        Returns:
            str: 可視化用CSVのパス
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        if output_filepath is None:
            base, ext = os.path.splitext(input_filepath)
            output_filepath = f"{base}_vis{ext}"

        parsed = []
        with open(input_filepath, mode='r', encoding='utf-8') as f:
            reader = csv.reader(f)
            next(reader, None)
            for row in reader:
                if not row or len(row) < 6:
                    continue
                try:
                    y = float(row[0])
                    x = float(row[1])
                    bx = float(row[2])
                    by = float(row[3])
                    bz = float(row[4])
                    ts = row[17] if len(row) >= 18 else ""
                    z = float(row[18]) if len(row) >= 19 and row[18] != "" else 0.0
                    parsed.append((ts, x, y, z, bx, by, bz))
                except ValueError:
                    continue

        if shift_origin and parsed:
            min_x = min(p[1] for p in parsed)
            min_y = min(p[2] for p in parsed)
            parsed = [(ts, x - min_x, y - min_y, z, bx, by, bz) for ts, x, y, z, bx, by, bz in parsed]

        with open(output_filepath, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp', 'x', 'y', 'z', 'bx', 'by', 'bz'])
            for ts, x, y, z, bx, by, bz in parsed:
                writer.writerow([ts, round(x, 4), round(y, 4), round(z, 4),
                                 round(bx, 4), round(by, 4), round(bz, 4)])

        return output_filepath

    @staticmethod
    def process_walking_data(input_filepath, output_filepath=None,
                             start_pos=None, end_pos=None,
                             smooth_radius=0.35,
                             export_visualizer_format=True,
                             shift_origin=False):
        """歩きながら記録したCSVに対し、誤差低減から可視化用出力までを一括実行する。

        処理順:
          1. (start_pos 指定時) ループ閉じ込みによる歩行ドリフト逆補正
          2. clean_csv による不良行・外れ値除外と重複セル加重平均
          3. (smooth_radius > 0 時) 近傍ガウス空間平滑化
          4. (export_visualizer_format 時) visualizer.py 互換の小数値維持CSVを生成

        Returns:
            dict: 生成された標準CSVと可視化用CSVのパス情報
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        base, ext = os.path.splitext(input_filepath)
        final_csv = output_filepath or f"{base}_processed{ext}"
        temp_files = []
        current_path = input_filepath

        try:
            if start_pos is not None:
                # ドリフト計算が不良行に引きずられないよう、測定順を保ったまま不良行のみ先に除外
                prefilter_tmp = f"{base}_tmp_pre{ext}"
                loop_tmp = f"{base}_tmp_loop{ext}"
                temp_files.extend([prefilter_tmp, loop_tmp])
                DataRecorder.clean_csv(
                    current_path, prefilter_tmp,
                    remove_unreliable=True, deduplicate_cells=False, sort_by_position=False
                )
                DataRecorder.correct_loop_closure(prefilter_tmp, loop_tmp, start_pos=start_pos, end_pos=end_pos)
                current_path = loop_tmp

            clean_tmp = f"{base}_tmp_clean{ext}" if smooth_radius and smooth_radius > 0 else final_csv
            if clean_tmp != final_csv:
                temp_files.append(clean_tmp)
            DataRecorder.clean_csv(current_path, clean_tmp)
            current_path = clean_tmp

            if smooth_radius and smooth_radius > 0:
                DataRecorder.smooth_spatial_vectors(current_path, final_csv, radius=smooth_radius)

            vis_csv = None
            if export_visualizer_format:
                f_base, f_ext = os.path.splitext(final_csv)
                vis_csv = DataRecorder.export_for_visualizer(
                    final_csv, f"{f_base}_vis{f_ext}", shift_origin=shift_origin
                )

            return {
                "processed_csv": final_csv,
                "visualizer_csv": vis_csv
            }
        finally:
            for p in temp_files:
                if os.path.exists(p):
                    os.remove(p)



