import csv
import os
import math
from datetime import datetime


class DataRecorder:
    """磁気マッピングデータ記録・誤差低減フィルタリングクラス。
    
    リアルタイム記録時の各種ノイズ低減フィルタ（外れ値・レンジ異常判定、
    EMA平滑化、同一セル加重平均＆重複排除、スパイクノイズ除去など）および
    CSV出力・後処理機能を提供します。
    """
    # 信頼フラグ判定に使うデフォルト閾値 [μT]
    RELIABLE_STD_THRESHOLD = 3.0
    DEFAULT_SPIKE_THRESHOLD = 150.0  # 突発的な飛び値（スパイク）判定閾値 [μT]
    DEFAULT_MAX_RANGE_THRESHOLD = 20.0  # サンプル内 (max - min) の許容上限 [μT]
    CSV_HEADER = [
        'r', 'c',
        'bx', 'by', 'bz', 'b_total',
        'n_samples',
        'bx_std', 'by_std', 'bz_std',
        'bx_min', 'bx_max',
        'by_min', 'by_max',
        'bz_min', 'bz_max',
        'is_reliable',
        'timestamp'
    ]

    def __init__(self, filename=None, buffer_size=1, on_record_callback=None,
                 reliable_std_threshold=3.0,
                 filter_unreliable=True,
                 enable_ema=True,
                 ema_alpha=0.7,
                 ema_pos_threshold=0.05,
                 enable_cell_merging=True,
                 cell_resolution=0.05,
                 deduplicate_csv_rows=True,
                 spike_threshold=DEFAULT_SPIKE_THRESHOLD,
                 max_range_threshold=DEFAULT_MAX_RANGE_THRESHOLD):
        """
        Args:
            filename               : 出力CSVファイルパス。省略時は data/recorded_data.csv。
            buffer_size            : バッファサイズ（1なら即時ファイル書き込み）。
            on_record_callback     : リアルタイム処理用の通知コールバック関数。
            reliable_std_threshold : 信頼できるとみなす標準偏差の上限値 [μT]（デフォルト: 3.0）。
            filter_unreliable      : Trueの場合、信頼性の低いデータ(is_reliable=0)をCSVに書き込まずスキップ（デフォルト: True）。
            enable_ema             : Trueの場合、同一位置近辺での指数移動平均(EMA)フィルタを適用してノイズ低減（デフォルト: True）。
            ema_alpha              : EMAの平滑化係数 (0.0 < alpha <= 1.0)。小さいほど滑らかになる。
            ema_pos_threshold      : EMAを適用する最大移動距離 [m]（デフォルト: 0.05m。別座標へ移動した際の値混入を防止）。
            enable_cell_merging    : Trueの場合、同一グリッド座標(r, c)の重複測定を加重平均して統合（デフォルト: True）。
            cell_resolution        : 同一セル判定に使う座標丸め解像度 [m]（デフォルト: 0.05m。微小な位置ブレを吸収）。
            deduplicate_csv_rows   : Trueの場合、同一セル統合時にCSV上の重複行を残さず最新1行へ更新（デフォルト: True）。
            spike_threshold        : 直前測定値からの急激な変化量 [μT] をスパイク（外れ値）として検知する閾値。
            max_range_threshold    : サンプル内 (max - min) の許容上限 [μT]。これを超える外れ値混入を検知（Noneで無効）。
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

        # 直前データの保持（スパイク判定・EMA平滑化用）
        self.prev_mag = None       # (bx, by, bz)
        self.prev_pos = None       # (c, r)

        # 同一セル統合用キャッシュと重複行管理
        self.cell_history = {}     # {(snapped_c, snapped_r): dict}
        self._rows = []            # セッション内の確定行リスト
        self._cell_row_idx = {}    # {cell_key: self._rows内のインデックス}
        self._dirty_rewrite = False

        # ディレクトリが存在しない場合は作成
        os.makedirs(os.path.dirname(self.filename), exist_ok=True)

        # 初期化時にファイルを新規作成し、ヘッダーを書き込む
        with open(self.filename, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(self.CSV_HEADER)

    def _snap_coord(self, val):
        """同一セル判定用に座標を解像度単位へ丸める。"""
        if self.cell_resolution and self.cell_resolution > 0:
            return round(round(val / self.cell_resolution) * self.cell_resolution, 4)
        return round(val, 2)

    def _rewrite_csv(self):
        """統合済み行リストでCSVファイルを再構成し、重複行を解消する。"""
        with open(self.filename, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(self.CSV_HEADER)
            writer.writerows(self._rows)
        self.buffer.clear()
        self._dirty_rewrite = False

    def record(self, position, mag_vector, timestamp=None,
               n_samples=1,
               mag_std=(0.0, 0.0, 0.0),
               mag_min=(None, None, None),
               mag_max=(None, None, None),
               offset_tare=(0.0, 0.0, 0.0)):
        """位置情報・磁束密度・統計情報を検証・補正して記録する。

        Args:
            position   : (x, y) または (x, y, z) のタプル。c=x, r=y として記録。
            mag_vector : (bx, by, bz) [μT]。複数サンプルの平均値を渡すこと。
            timestamp  : ISO形式の文字列。省略時は現在時刻を使用。
            n_samples  : 平均に使用したサンプル数。
            mag_std    : (bx_std, by_std, bz_std) 各軸の標準偏差 [μT]。
            mag_min    : (bx_min, by_min, bz_min) 各軸のサンプル最小値 [μT]。
            mag_max    : (bx_max, by_max, bz_max) 各軸のサンプル最大値 [μT]。
            offset_tare: (tare_x, tare_y, tare_z) 環境磁界相殺オフセット [μT]。
        """
        if timestamp is None:
            timestamp = datetime.now().isoformat()

        c = float(position[0])  # pos_x
        r = float(position[1])  # pos_y
        bx = float(mag_vector[0]) - float(offset_tare[0])
        by = float(mag_vector[1]) - float(offset_tare[1])
        bz = float(mag_vector[2]) - float(offset_tare[2])

        # ── 1. 異常値・NaN・Inf ガード ──
        if any(math.isnan(v) or math.isinf(v) for v in (bx, by, bz, c, r)):
            return False

        bx_std, by_std, bz_std = mag_std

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
            # 位置の移動量が小さいにもかかわらず磁界が激変した場合はスパイクと判定
            if pos_dist < 1.0 and diff_mag > self.spike_threshold:
                is_spike = True

        # ── 3. 厳格な信頼度判定 (is_reliable) ──
        # フィルタ計算や履歴更新を行う前に不良データを判定し、正常値の汚染を防ぐ
        std_ok = (
            bx_std <= self.reliable_std_threshold and
            by_std <= self.reliable_std_threshold and
            bz_std <= self.reliable_std_threshold
        )

        # サンプル内レンジ (max - min) チェック: トリム平均をすり抜ける外れ値混入を検知
        range_ok = True
        if self.max_range_threshold is not None:
            rx = abs(mag_max[0] - mag_min[0]) if (mag_min[0] is not None and mag_max[0] is not None) else 0.0
            ry = abs(mag_max[1] - mag_min[1]) if (mag_min[1] is not None and mag_max[1] is not None) else 0.0
            rz = abs(mag_max[2] - mag_min[2]) if (mag_min[2] is not None and mag_max[2] is not None) else 0.0
            if max(rx, ry, rz) > self.max_range_threshold:
                range_ok = False

        sample_ok = (n_samples >= 2) or (n_samples == 1 and std_ok)
        is_reliable = int(std_ok and range_ok and sample_ok and not is_spike)

        # 不良データの書き込み除外オプション（prev_mag や cell_history も更新しない）
        if self.filter_unreliable and is_reliable == 0:
            return False

        # ── 4. 指数移動平均 (EMA) フィルタによる微小ジッター・ノイズ低減 ──
        if self.enable_ema and self.prev_mag is not None and is_reliable == 1:
            # ほぼ同一地点に留まっているときのみ平滑化を適用（別地点への移動時は値を混ぜない）
            if pos_dist <= self.ema_pos_threshold:
                bx = self.ema_alpha * bx + (1.0 - self.ema_alpha) * self.prev_mag[0]
                by = self.ema_alpha * by + (1.0 - self.ema_alpha) * self.prev_mag[1]
                bz = self.ema_alpha * bz + (1.0 - self.ema_alpha) * self.prev_mag[2]

        # min/max が渡されていない場合は値で代用
        bx_min = mag_min[0] if mag_min[0] is not None else bx
        bx_max = mag_max[0] if mag_max[0] is not None else bx
        by_min = mag_min[1] if mag_min[1] is not None else by
        by_max = mag_max[1] if mag_max[1] is not None else by
        bz_min = mag_min[2] if mag_min[2] is not None else bz
        bz_max = mag_max[2] if mag_max[2] is not None else bz

        # ── 5. 同一グリッドセルの加重平均（重複測定による精度向上） ──
        cell_key = None
        is_existing_cell_update = False
        if self.enable_cell_merging and is_reliable == 1:
            cell_key = (self._snap_coord(c), self._snap_coord(r))
            if cell_key in self.cell_history:
                prev_entry = self.cell_history[cell_key]
                # 加重平均: (既存平均 * 過去サンプル数 + 今回値 * 今回サンプル数) / 合計サンプル数
                total_n = prev_entry['n'] + n_samples
                bx = (prev_entry['bx'] * prev_entry['n'] + bx * n_samples) / total_n
                by = (prev_entry['by'] * prev_entry['n'] + by * n_samples) / total_n
                bz = (prev_entry['bz'] * prev_entry['n'] + bz * n_samples) / total_n
                n_samples = total_n
                bx_min = min(prev_entry['bx_min'], bx_min)
                bx_max = max(prev_entry['bx_max'], bx_max)
                by_min = min(prev_entry['by_min'], by_min)
                by_max = max(prev_entry['by_max'], by_max)
                bz_min = min(prev_entry['bz_min'], bz_min)
                bz_max = max(prev_entry['bz_max'], bz_max)
                self.cell_history[cell_key] = {
                    'bx': bx, 'by': by, 'bz': bz, 'n': total_n,
                    'bx_min': bx_min, 'bx_max': bx_max,
                    'by_min': by_min, 'by_max': by_max,
                    'bz_min': bz_min, 'bz_max': bz_max
                }
                if self.deduplicate_csv_rows and cell_key in self._cell_row_idx:
                    is_existing_cell_update = True
            else:
                self.cell_history[cell_key] = {
                    'bx': bx, 'by': by, 'bz': bz, 'n': n_samples,
                    'bx_min': bx_min, 'bx_max': bx_max,
                    'by_min': by_min, 'by_max': by_max,
                    'bz_min': bz_min, 'bz_max': bz_max
                }

        # 更新された値から b_total を再計算
        b_total = math.sqrt(bx**2 + by**2 + bz**2)

        # 信頼できるデータの場合のみ直前値を更新（不良データによる次フレームへの影響を防ぐ）
        if is_reliable == 1:
            self.prev_mag = (bx, by, bz)
            self.prev_pos = (c, r)

        row = [
            r, c,
            round(bx, 4), round(by, 4), round(bz, 4), round(b_total, 4),
            n_samples,
            round(bx_std, 4), round(by_std, 4), round(bz_std, 4),
            round(bx_min, 4), round(bx_max, 4),
            round(by_min, 4), round(by_max, 4),
            round(bz_min, 4), round(bz_max, 4),
            is_reliable,
            timestamp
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
                  max_std_threshold=3.0):
        """既存のCSVファイルから誤差の大きいデータを除去・統合してクリーンなCSVを生成する後処理関数。

        Args:
            input_filepath    : 入力元CSVパス。
            output_filepath   : 出力先CSVパス（省略時は input_filepath + '_clean.csv'）。
            remove_unreliable : Trueの場合、is_reliable=0 の行を除外。
            deduplicate_cells : Trueの場合、同一 (r, c) セルの重複測定を平均化。
            max_std_threshold : 許容する最大標準偏差 [μT]。これを超える行は除外。

        Returns:
            str: 生成されたクリーンCSVのパス
        """
        if not os.path.exists(input_filepath):
            raise FileNotFoundError(f"ファイルが見つかりません: {input_filepath}")

        if output_filepath is None:
            base, ext = os.path.splitext(input_filepath)
            output_filepath = f"{base}_clean{ext}"

        cell_data = {}  # {(r, c): [rows]}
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

                    # 誤差フィルター判定
                    if remove_unreliable and is_rel == 0:
                        continue
                    if max(bx_std, by_std, bz_std) > max_std_threshold:
                        continue

                    key = (round(r, 2), round(c, 2))
                    if deduplicate_cells:
                        if key not in cell_data:
                            cell_data[key] = []
                        cell_data[key].append((bx, by, bz, n_samp, row))
                    else:
                        valid_rows.append(row)

                except ValueError:
                    continue

        if deduplicate_cells:
            # 重複セルの平均化
            for (r, c), entries in cell_data.items():
                if len(entries) == 1:
                    valid_rows.append(entries[0][4])
                else:
                    tot_n = sum(e[3] for e in entries)
                    avg_bx = sum(e[0] * e[3] for e in entries) / tot_n
                    avg_by = sum(e[1] * e[3] for e in entries) / tot_n
                    avg_bz = sum(e[2] * e[3] for e in entries) / tot_n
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
                    valid_rows.append(base_row)

        # ソート (r昇順, c昇順)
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


