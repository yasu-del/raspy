# -*- coding: utf-8 -*-
import tkinter as tk
from tkinter import ttk
from tkinter import filedialog
from tkinter import messagebox
import math
import os
import csv
from itertools import product

try:
    import numpy as _np
except ImportError:
    _np = None

try:
    from scipy.interpolate import RBFInterpolator as _RBFInterpolator
except ImportError:
    _RBFInterpolator = None


def _norm3(x, y, z):
    """Python 3.7互換の3次元ベクトルのノルム計算。"""
    return math.sqrt(x * x + y * y + z * z)


def _dist3(p, q):
    """Python 3.7互換の3次元2点間ユークリッド距離（math.dist代替）。"""
    dx = p[0] - q[0]
    dy = p[1] - q[1]
    dz = p[2] - q[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _solve_linear_system(matrix, rhs):
    """ガウス消去法（部分ピボット選択）で matrix * X = rhs を解く。"""
    n = len(matrix)
    m = len(rhs[0])
    a = [row[:] for row in matrix]
    b = [row[:] for row in rhs]

    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-12:
            return None
        if pivot != col:
            a[col], a[pivot] = a[pivot], a[col]
            b[col], b[pivot] = b[pivot], b[col]

        diag = a[col][col]
        for j in range(col, n):
            a[col][j] /= diag
        for k in range(m):
            b[col][k] /= diag

        for r in range(n):
            if r == col:
                continue
            factor = a[r][col]
            if not factor:
                continue
            for j in range(col, n):
                a[r][j] -= factor * a[col][j]
            for k in range(m):
                b[r][k] -= factor * b[col][k]
    return b


def _build_rbf_field(samples, epsilon, smoothing=0.05, max_centers=120):
    """実測サンプルから3D磁場ベクトル (bx, by, bz) を返すRBF補間関数を構築する。

    逆マルチクアドラティック基底 phi(r) = 1 / sqrt(1 + (r / epsilon)^2) に
    正則化（smoothing）を加えてノイズによる波打ちを抑える。
    scipy -> numpy -> 純Python の順で利用可能な計算バックエンドを選ぶ。
    """
    if len(samples) < 2 or epsilon <= 0:
        return None

    # 計算量が重くなりすぎないよう代表点を均等に間引く
    if len(samples) > max_centers:
        step = len(samples) / max_centers
        centers = [samples[int(i * step)] for i in range(max_centers)]
    else:
        centers = list(samples)

    inv_eps = 1.0 / epsilon

    if _RBFInterpolator is not None and _np is not None:
        try:
            pts = _np.array([s[:3] for s in centers], dtype=float)
            vals = _np.array([s[3:6] for s in centers], dtype=float)
            rbf = _RBFInterpolator(
                pts, vals,
                kernel="inverse_multiquadric",
                epsilon=inv_eps,
                smoothing=smoothing,
            )

            def eval_scipy(p):
                v = rbf(_np.array([p], dtype=float))[0]
                return (float(v[0]), float(v[1]), float(v[2]))

            return eval_scipy
        except Exception:
            pass

    if _np is not None:
        try:
            pts = _np.array([s[:3] for s in centers], dtype=float)
            vals = _np.array([s[3:6] for s in centers], dtype=float)
            diff = pts[:, None, :] - pts[None, :, :]
            dist_sq = _np.sum(diff * diff, axis=2)
            phi = 1.0 / _np.sqrt(1.0 + dist_sq * (inv_eps * inv_eps))
            phi[_np.diag_indices(len(centers))] += smoothing
            weights = _np.linalg.solve(phi, vals)

            def eval_numpy(p):
                d = pts - _np.array(p, dtype=float)
                r_sq = _np.sum(d * d, axis=1)
                k = 1.0 / _np.sqrt(1.0 + r_sq * (inv_eps * inv_eps))
                v = k @ weights
                return (float(v[0]), float(v[1]), float(v[2]))

            return eval_numpy
        except Exception:
            pass

    # 純Pythonフォールバック（scipy/numpy未導入環境向け）
    n = len(centers)
    inv_eps_sq = inv_eps * inv_eps
    mat = [[0.0] * n for _ in range(n)]
    rhs = [[s[3], s[4], s[5]] for s in centers]
    for i in range(n):
        pi = centers[i][:3]
        mat[i][i] = 1.0 + smoothing
        for j in range(i + 1, n):
            pj = centers[j][:3]
            dx = pi[0] - pj[0]
            dy = pi[1] - pj[1]
            dz = pi[2] - pj[2]
            val = 1.0 / math.sqrt(1.0 + (dx*dx + dy*dy + dz*dz) * inv_eps_sq)
            mat[i][j] = val
            mat[j][i] = val

    weights = _solve_linear_system(mat, rhs)
    if weights is None:
        return None
    pts_list = [s[:3] for s in centers]

    def eval_pure(p):
        px, py, pz = p
        bx = by = bz = 0.0
        for (cx, cy, cz), (wx, wy, wz) in zip(pts_list, weights):
            dx = px - cx
            dy = py - cy
            dz = pz - cz
            k = 1.0 / math.sqrt(1.0 + (dx*dx + dy*dy + dz*dz) * inv_eps_sq)
            bx += k * wx
            by += k * wy
            bz += k * wz
        return (bx, by, bz)

    return eval_pure


def estimate_field_lines(data, use_rbf=True, smoothing=0.05, extrapolate=False):
    """実測ベクトルをRBF補間（または逆距離加重）で滑らかに補間し、両方向に磁力線をたどる。

    Args:
        data: {'x', 'y', 'z', 'bx', 'by', 'bz'} を持つ辞書のリスト。
        use_rbf: True のとき平滑化付きRBF補間と中点法(RK2)で滑らかな磁力線を推定する。
        smoothing: RBF補間の正則化パラメータ（大きいほど測定ノイズを強く平滑化）。
        extrapolate: True のとき測定点の隙間や少し外側の未測定領域まで延長して復元する。
    """
    axes = ('x', 'y', 'z')
    if not data:
        return []
    bounds = [(min(d[k] for d in data), max(d[k] for d in data)) for k in axes]
    span = max(hi - lo for lo, hi in bounds)
    if not span:
        return []
    # 密に重複したサンプルに偏らないよう、小領域ごとに代表点を作る。
    cell = span / 24
    bins = {}
    for d in data:
        key = tuple(math.floor(d[k] / cell) for k in axes)
        bins.setdefault(key, []).append(d)
    samples = [tuple(sum(d[k] for d in group) / len(group)
                     for k in (*axes, 'bx', 'by', 'bz')) for group in bins.values()]
    reach = 4 * cell
    if 3 <= len(samples) <= 64:
        nn_dists = sorted(
            min(_dist3(a[:3], b[:3]) for j, b in enumerate(samples) if i != j)
            for i, a in enumerate(samples)
        )
        median_nn = nn_dists[len(nn_dists) // 2]
        reach = max(reach, min(0.55 * span, 1.5 * median_nn))
    neighbors = {}
    for s in samples:
        key = tuple(math.floor(p / reach) for p in s[:3])
        for i, j, k in product((-1, 0, 1), repeat=3):
            neighbors.setdefault((key[0]+i, key[1]+j, key[2]+k), []).append(s)

    rbf_eval = _build_rbf_field(samples, epsilon=2.5 * cell, smoothing=smoothing) if use_rbf else None

    if extrapolate:
        margin = 0.25 * span
        trace_bounds = [(lo - margin, hi + margin) for lo, hi in bounds]
    else:
        # 平面測定（Z=0一定など）で1歩目に範囲外終了しないよう、薄い軸だけ最小限の厚みを持たせる
        min_half = 2.5 * cell
        trace_bounds = [
            ((lo + hi) * 0.5 - min_half, (lo + hi) * 0.5 + min_half)
            if (hi - lo) < 2.0 * min_half else (lo, hi)
            for lo, hi in bounds
        ]

    max_sample_norm = max((_norm3(s[3], s[4], s[5]) for s in samples), default=0.0)
    min_field_norm = max_sample_norm * 0.02

    def sample_field(p):
        if not extrapolate:
            key = tuple(math.floor(v / reach) for v in p)
            count = 0
            for s in neighbors.get(key, ()):
                if _dist3(p, s[:3]) < reach:
                    count += 1
                    if count >= 3:
                        break
            if count < 3:
                return None

        if rbf_eval is not None:
            bx, by, bz = rbf_eval(p)
            norm = _norm3(bx, by, bz)
            if norm < min_field_norm or not norm:
                return None
            return (bx, by, bz, norm)

        # フォールバック: 逆距離加重
        key = tuple(math.floor(v / reach) for v in p)
        bx = by = bz = 0.0
        count = 0
        for s in neighbors.get(key, ()):
            dist = _dist3(p, s[:3])
            if dist >= reach:
                continue
            weight = (1 - dist / reach)**2 / max(dist, cell / 4)**2
            bx += weight * s[3]
            by += weight * s[4]
            bz += weight * s[5]
            count += 1
        norm = _norm3(bx, by, bz)
        if count < 3 or not norm:
            return None
        return (bx, by, bz, norm)

    step_size = cell / 2

    def trace(seed, sign):
        path = []
        p = seed
        for _ in range(120):
            f1 = sample_field(p)
            if f1 is None:
                break
            bx1, by1, bz1, n1 = f1
            # 中点法 (RK2) で曲率に沿った滑らかな磁力線を描く
            mid = tuple(v + sign * (step_size * 0.5) * b / n1
                        for v, b in zip(p, (bx1, by1, bz1)))
            f2 = sample_field(mid)
            if f2 is not None:
                bx, by, bz, norm = f2
            else:
                bx, by, bz, norm = bx1, by1, bz1, n1

            q = tuple(v + sign * step_size * b / norm for v, b in zip(p, (bx, by, bz)))
            if any(v < lo or v > hi for v, (lo, hi) in zip(q, trace_bounds)):
                break
            if len(path) > 3 and _dist3(q, path[-2]) < cell / 4:
                break
            path.append(q)
            if len(path) > 6 and _dist3(q, seed) < cell / 2:
                break
            p = q
        return path

    lines = []
    covered = set()
    def region(p):
        return tuple(round(v / (2 * cell)) for v in p)

    for s in samples[::max(1, math.ceil(len(samples) / 64))]:
        seed = s[:3]
        if region(seed) in covered:
            continue
        line = trace(seed, -1)[::-1] + [seed] + trace(seed, 1)
        if len(line) >= 5:
            lines.append(line)
            covered.update(map(region, line))
    return lines

class Camera3D:
    """3D空間上の視点操作・透視投影処理クラス"""
    def __init__(self):
        self.yaw = math.pi / 4
        self.pitch = math.pi / 6
        self.distance = 30.0
        self.zoom_factor = 1.0
        self.side_view = False
        self.fov = 800.0
        self.center_x = 0
        self.center_y = 0

    def rotate(self, dx, dy):
        self.side_view = False
        self.yaw -= dx * 0.01
        self.pitch += dy * 0.01
        self.pitch = max(-math.pi/2 + 0.01, min(math.pi/2 - 0.01, self.pitch))

    def zoom(self, delta):
        self.zoom_factor = max(0.05, min(10.0, self.zoom_factor * (1.0 - delta * 0.1)))

    def fit(self, width, height, radius, arrow_px):
        # 右の凡例と矢印の余白を確保し、回転しても測定範囲の外接球を収める。
        plot_width = max(1, width - 105)
        self.center_x, self.center_y = plot_width / 2, height / 2
        available = max(1, min(plot_width, height) / 2 - arrow_px - 15)
        ratio = self.fov / available
        self.distance = max(1.0, radius * (ratio if self.side_view else math.hypot(1, ratio))
                            * self.zoom_factor)

    def vector_end(self, point, max_px, peak):
        """強度を対数圧縮し、奥行き方向の短縮と矢印の方向を保つ。"""
        mag = point['b_total']
        x, y, z = point['x'], point['y'], point['z']
        if not mag:
            return self.project(x, y, z)
        length = max_px * math.log1p(mag) / math.log1p(peak)
        depth = self.distance if self.side_view else self.project(x, y, z)[2]
        scale = length * depth / (self.fov * mag)
        return self.project(x + point['bx'] * scale, y + point['by'] * scale,
                            z + point['bz'] * scale)

    def project(self, x, y, z):
        if self.side_view:
            scale = self.fov / self.distance
            return (self.center_x + x * scale, self.center_y - z * scale,
                    max(0.21, self.distance + y))
        xy_cos, xy_sin = math.cos(self.yaw), math.sin(self.yaw)
        x1 = x * xy_cos - y * xy_sin
        y1 = x * xy_sin + y * xy_cos
        
        yz_cos, yz_sin = math.cos(self.pitch), math.sin(self.pitch)
        y2 = y1 * yz_cos - z * yz_sin
        z2 = y1 * yz_sin + z * yz_cos

        z2 += self.distance
        if z2 <= 0.1: z2 = 0.1

        factor = self.fov / z2
        px = x1 * factor + self.center_x
        py = -y2 * factor + self.center_y
        return px, py, z2

class UnifiedMagneticVisualizer:
    """2D / 3D 統合 磁気マップ・ビジュアライザ (視認性改善版)"""
    
    THEME = {
        "BG_MAIN": "#f2f2f7",
        "BG_CARD": "#ffffff",
        "BG_INPUT": "#e5e5ea",
        "FG_MAIN": "#1c1c1e",
        "FG_MUTED": "#636366",
        "ACCENT": "#007aff",
        "GRID_BORDER": "#d1d1d6",
        "SELECTION": "#007aff",
        "HIGHLIGHT": "#ff3b30"
    }

    def __init__(self, data_file="data/magnetic_data.csv"):
        self.data_file = data_file
        self.loaded_file_path = ""
        self.measuring_data_2d = {}
        self.measuring_data_3d = []
        
        self.rows, self.cols = 10, 10
        self.selected_cell = (0, 0)
        self.selected_3d_index = None
        self.is_dragging = False
        
        self.camera = Camera3D()
        self.last_mouse_x = self.last_mouse_y = 0

        self.root = None
        self.mode_var = None
        self.autoscale_var = None
        self.vector_show_2d_var = None
        self.text_show_2d_var = None
        self.show_axes_3d_var = None
        self.vector_scale_3d_var = None
        self.min_ut_var = None
        self.max_ut_var = None

    def _parse_csv(self, file_path):
        if not os.path.exists(file_path):
            raise FileNotFoundError(f"ファイルが見つかりません: {file_path}")

        new_data_2d, new_data_3d = {}, []
        max_r, max_c = 0, 0

        with open(file_path, 'r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None)
            is_timestamp = header and len(header) >= 7 and "timestamp" in header[0].lower()

            for row in reader:
                if not row: continue
                try:
                    if is_timestamp:
                        if len(row) < 7: continue
                        orig_x, orig_y, orig_z = float(row[1]), float(row[2]), float(row[3])
                        bx, by, bz = float(row[4]), float(row[5]), float(row[6])
                        c, r = int(round(orig_x)), int(round(orig_y))
                    else:
                        if len(row) < 6: continue
                        r, c = int(float(row[0])), int(float(row[1]))
                        orig_x, orig_y, orig_z = float(c), float(r), 0.0
                        bx, by, bz = float(row[2]), float(row[3]), float(row[4])

                    b_total = math.sqrt(bx**2 + by**2 + bz**2)
                    item = {"bx": bx, "by": by, "bz": bz, "b_total": b_total, "orig_x": orig_x, "orig_y": orig_y, "orig_z": orig_z}
                    new_data_2d[(r, c)] = item
                    new_data_3d.append(item)

                    max_r, max_c = max(max_r, r), max(max_c, c)
                except ValueError: pass

        if not new_data_3d:
            raise ValueError(f"有効な測定データがありません: {file_path}")

        cx = sum(d['orig_x'] for d in new_data_3d) / len(new_data_3d)
        cy = sum(d['orig_y'] for d in new_data_3d) / len(new_data_3d)
        cz = sum(d['orig_z'] for d in new_data_3d) / len(new_data_3d)

        max_dist = 0.1
        for d in new_data_3d:
            d['x'], d['y'], d['z'] = d['orig_x'] - cx, d['orig_y'] - cy, d['orig_z'] - cz
            max_dist = max(max_dist, math.sqrt(d['x']**2 + d['y']**2 + d['z']**2))

        self.measuring_data_2d, self.measuring_data_3d = new_data_2d, new_data_3d
        self.rows, self.cols = max_r + 1 if new_data_2d else 10, max_c + 1 if new_data_2d else 10
        self.loaded_file_path = file_path

        self.camera = Camera3D()
        self.radius = max_dist
        self.side_radius = max(0.1, max(math.hypot(d['x'], d['z']) for d in new_data_3d))
        self.peak = max(d['b_total'] for d in new_data_3d)
        self.low = min(d['b_total'] for d in new_data_3d)
        self.field_lines = None
        return "3D" if is_timestamp else "2D"

    def plot_field_lines(self):
        self.root = tk.Tk()
        self.root.title("BNO055 磁気マップ・ビジュアライザ (高視認性版)")
        self.root.geometry("1100x750")
        self.root.minsize(950, 650)

        self.mode_var = tk.StringVar(value="2D")
        self.autoscale_var = tk.BooleanVar(value=True)
        self.vector_show_2d_var = tk.BooleanVar(value=True)
        self.text_show_2d_var = tk.BooleanVar(value=False)
        self.show_axes_3d_var = tk.BooleanVar(value=True)
        self.lines_var = tk.BooleanVar(value=False)
        self.extrapolate_var = tk.BooleanVar(value=False)
        self.vector_scale_3d_var = tk.DoubleVar(value=34)
        self.min_ut_var = tk.DoubleVar(value=20.0)
        self.max_ut_var = tk.DoubleVar(value=100.0)

        self.apply_theme()
        self._build_ui()

        if self.data_file and os.path.exists(self.data_file):
            self._load_file(self.data_file)

        self.root.mainloop()

    def apply_theme(self):
        t = self.THEME
        self.root.configure(bg=t["BG_MAIN"])
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", background=t["BG_MAIN"], foreground=t["FG_MAIN"])
        style.configure("TFrame", background=t["BG_MAIN"])
        style.configure("Card.TFrame", background=t["BG_CARD"], relief="flat")
        style.configure("TLabel", background=t["BG_MAIN"], foreground=t["FG_MAIN"], font=("Helvetica", 10))
        style.configure("Card.TLabel", background=t["BG_CARD"], foreground=t["FG_MAIN"], font=("Helvetica", 9))
        style.configure("Header.TLabel", background=t["BG_CARD"], foreground=t["ACCENT"], font=("Helvetica", 11, "bold"))
        style.configure("Title.TLabel", background=t["BG_MAIN"], foreground=t["ACCENT"], font=("Helvetica", 16, "bold"))
        style.configure("TButton", background=t["BG_INPUT"], foreground=t["FG_MAIN"], borderwidth=0, font=("Helvetica", 9, "bold"))
        style.configure("Accent.TButton", background=t["ACCENT"], foreground="#ffffff")

    def _build_ui(self):
        t = self.THEME
        main_frame = ttk.Frame(self.root, padding=15)
        main_frame.pack(fill="both", expand=True)

        ttk.Label(main_frame, text="磁気マッピング・ビジュアライザ", style="Title.TLabel").pack(anchor="w", pady=(0, 10))

        content_frame = ttk.Frame(main_frame)
        content_frame.pack(fill="both", expand=True)

        left_panel = ttk.Frame(content_frame, width=340)
        left_panel.pack(side="left", fill="y", padx=(0, 15))
        left_panel.pack_propagate(False)

        right_panel = ttk.Frame(content_frame)
        right_panel.pack(side="right", fill="both", expand=True)

        mode_card = ttk.Frame(left_panel, style="Card.TFrame", padding=10)
        mode_card.pack(fill="x", pady=(0, 10))
        ttk.Label(mode_card, text="表示モード設定", style="Header.TLabel").pack(anchor="w", pady=(0, 4))
        
        row_mode = ttk.Frame(mode_card, style="Card.TFrame")
        row_mode.pack(fill="x")
        for m in ["2D", "3D"]:
            tk.Radiobutton(row_mode, text=f"{m}モード", value=m, variable=self.mode_var, command=self.on_mode_change, font=("Helvetica", 9, "bold"), bg=t["BG_CARD"]).pack(side="left", padx=10)

        ttk.Button(row_mode, text="側面 (XZ)", command=self.show_side_view).pack(side="left")

        file_card = ttk.Frame(left_panel, style="Card.TFrame", padding=10)
        file_card.pack(fill="x", pady=(0, 10))
        ttk.Button(file_card, text="CSVを開く", command=self.load_csv_dialog, style="Accent.TButton").pack(fill="x", pady=(0, 5))
        self.file_label = ttk.Label(file_card, text="ファイル未選択", wraplength=280)
        self.file_label.pack(anchor="w")
        self.legacy_side = tk.BooleanVar(value=False)
        self.legacy_check = tk.Checkbutton(
            file_card, text="旧・横撮影CSVの磁場補正（−X → +Z）",
            variable=self.legacy_side, command=self.toggle_legacy_side,
            state="disabled", bg=t["BG_CARD"])
        self.legacy_check.pack(anchor="w")

        color_card = ttk.Frame(left_panel, style="Card.TFrame", padding=10)
        color_card.pack(fill="x", pady=(0, 10))
        ttk.Label(color_card, text="可視化設定", style="Header.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))

        self.chk_auto = tk.Checkbutton(color_card, text="色の範囲を自動調整", variable=self.autoscale_var, command=self.redraw, bg=t["BG_CARD"])
        self.chk_auto.grid(row=1, column=0, columnspan=2, sticky="w")
        self.chk_lines = tk.Checkbutton(color_card, text="推定磁力線", variable=self.lines_var,
                                        command=self.redraw, bg=t["BG_CARD"])
        self.chk_lines.grid(row=1, column=1, sticky="e")

        self.chk_vec2d = tk.Checkbutton(color_card, text="[2D] 磁気ベクトル表示", variable=self.vector_show_2d_var, command=self.redraw, bg=t["BG_CARD"])
        self.chk_vec2d.grid(row=2, column=0, columnspan=2, sticky="w")
        
        self.chk_txt2d = tk.Checkbutton(color_card, text="[2D] セル内に数値を表示", variable=self.text_show_2d_var, command=self.redraw, bg=t["BG_CARD"])
        self.chk_txt2d.grid(row=3, column=0, columnspan=2, sticky="w")

        self.chk_axes3d = tk.Checkbutton(color_card, text="[3D] XYZガイド軸を表示", variable=self.show_axes_3d_var, command=self.redraw, bg=t["BG_CARD"])
        self.chk_axes3d.grid(row=4, column=0, columnspan=2, sticky="w")

        self.chk_extrap = tk.Checkbutton(color_card, text="[3D] 未測定域もRBF復元", variable=self.extrapolate_var, command=self.on_extrapolate_change, bg=t["BG_CARD"])
        self.chk_extrap.grid(row=5, column=0, columnspan=2, sticky="w")

        ttk.Label(color_card, text="矢印の長さ（対数）", style="Card.TLabel").grid(row=6, column=0, sticky="w")
        self.slider_vecscale3d = ttk.Scale(color_card, from_=8, to=80, variable=self.vector_scale_3d_var, command=lambda _: self.redraw())
        self.slider_vecscale3d.grid(row=6, column=1, sticky="ew", pady=(2, 6))
        ttk.Button(color_card, text="全体表示", command=self.fit_view).grid(row=0, column=1, sticky="e")

        ttk.Label(color_card, text="最小 (uT):", style="Card.TLabel").grid(row=7, column=0, sticky="w", pady=2)
        tk.Spinbox(color_card, from_=0, to=1000, width=5, textvariable=self.min_ut_var, command=self.redraw).grid(row=7, column=1, sticky="e", pady=2)
        ttk.Label(color_card, text="最大 (uT):", style="Card.TLabel").grid(row=8, column=0, sticky="w", pady=2)
        tk.Spinbox(color_card, from_=1, to=10000, width=5, textvariable=self.max_ut_var, command=self.redraw).grid(row=8, column=1, sticky="e", pady=2)

        self.stats_card = ttk.Frame(left_panel, style="Card.TFrame", padding=10)
        self.stats_card.pack(fill="both", expand=True)
        
        ttk.Label(self.stats_card, text="選択中のデータ詳細", style="Header.TLabel").pack(anchor="w", pady=(0, 5))
        self.sel_pos_lbl = ttk.Label(self.stats_card, text="位置: --", style="Card.TLabel")
        self.sel_pos_lbl.pack(anchor="w")
        
        self.sel_total_lbl = ttk.Label(self.stats_card, text="-- uT", font=("Helvetica", 24, "bold"), foreground=t["ACCENT"], background=t["BG_CARD"])
        self.sel_total_lbl.pack(anchor="center", pady=(5, 5))
        
        self.bar_canvas = tk.Canvas(self.stats_card, width=300, height=80, bg=t["BG_CARD"], highlightthickness=0)
        self.bar_canvas.pack(fill="x", pady=5)

        self.canvas_frame = ttk.Frame(right_panel, style="Card.TFrame", padding=8)
        self.canvas_frame.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(self.canvas_frame, bd=0, highlightthickness=0, bg=t["BG_INPUT"])
        self.canvas.pack(fill="both", expand=True)

        self.canvas.bind("<Configure>", lambda e: self.redraw())
        self.canvas.bind("<ButtonPress-1>", self.on_mouse_press)
        self.canvas.bind("<B1-Motion>", self.on_mouse_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_mouse_release)
        self.canvas.bind("<Motion>", self.on_mouse_hover)
        self.canvas.bind("<MouseWheel>", self.on_mouse_wheel)
        self.canvas.bind("<Button-4>", self.on_mouse_wheel)
        self.canvas.bind("<Button-5>", self.on_mouse_wheel)

        self.update_control_states()
        self.draw_mini_bars(0, 0, 0)

    def update_control_states(self):
        is_2d = (self.mode_var.get() == "2D")
        self.chk_vec2d.configure(state="normal" if is_2d else "disabled")
        self.chk_txt2d.configure(state="normal" if is_2d else "disabled")
        self.chk_axes3d.configure(state="disabled" if is_2d else "normal")
        self.chk_lines.configure(state="disabled" if is_2d else "normal")
        self.chk_extrap.configure(state="disabled" if is_2d else "normal")
        self.slider_vecscale3d.configure(state="disabled" if is_2d else "normal")
        self.update_selection_info()

    def on_extrapolate_change(self):
        if self.extrapolate_var.get() and not self.lines_var.get():
            self.lines_var.set(True)
        self.field_lines = None
        self.redraw()

    def toggle_legacy_side(self):
        # 2Dと3Dで測定点を共有。CSV本体は変更せず、OFFで逆回転する。
        correct = self.legacy_side.get()
        for d in self.measuring_data_3d:
            x, z = d['bx'], d['bz']
            d['bx'], d['bz'] = (z, -x) if correct else (-z, x)
        self.field_lines = None
        self.update_selection_info()
        self.redraw()

    def show_side_view(self):
        self.camera.zoom_factor = 1.0
        self.mode_var.set("3D")
        self.camera.yaw = 0.0
        self.camera.pitch = -math.pi / 2
        self.camera.side_view = True
        self.on_mode_change()

    def on_mode_change(self):
        if self.mode_var.get() == "2D":
            self.camera.side_view = False
        self.canvas.delete("tooltip")
        self.update_control_states()
        self.redraw()

    def fit_view(self):
        self.camera.zoom_factor = 1.0
        self.redraw()

    def get_color(self, val):
        min_val, max_val = self.min_ut_var.get(), self.max_ut_var.get()

        v = 0.5 if max_val == min_val else (val - min_val) / (max_val - min_val)
        v = max(0.0, min(1.0, v))
        
        # 常にRainbowカラーマップを適用
        h = 240.0 * (1.0 - v)
        c = 0.95 * 0.85
        x = c * (1.0 - abs((h / 60.0) % 2.0 - 1.0))
        m = 0.95 - c
        
        if 0 <= h < 60: r, g, b = c, x, 0
        elif 60 <= h < 120: r, g, b = x, c, 0
        elif 120 <= h < 180: r, g, b = 0, c, x
        elif 180 <= h < 240: r, g, b = 0, x, c
        else: r, g, b = c, 0, c
        
        return f"#{int((r+m)*255):02x}{int((g+m)*255):02x}{int((b+m)*255):02x}"

    def redraw(self):
        if self.autoscale_var.get() and self.measuring_data_3d:
            self.min_ut_var.set(round(self.low, 1))
            self.max_ut_var.set(round(self.peak, 1))
        if self.mode_var.get() == "2D": self.draw_2d_grid()
        else: self.draw_3d_scene()
        self.draw_colorbar()

    def draw_colorbar(self):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 100 or h < 100: return
        
        self.canvas.delete("colorbar")
        cb_w, cb_h = 15, h * 0.6
        x1, y1 = w - cb_w - 30, (h - cb_h) / 2
        
        steps = 40
        min_v, max_v = self.min_ut_var.get(), self.max_ut_var.get()
        
        for i in range(steps):
            val = min_v + (i / (steps - 1)) * (max_v - min_v)
            color = self.get_color(val)
            y_rect1 = y1 + cb_h - (i / steps) * cb_h
            y_rect2 = y1 + cb_h - ((i + 1) / steps) * cb_h
            self.canvas.create_rectangle(x1, y_rect2, x1 + cb_w, y_rect1, fill=color, outline="", tags="colorbar")
            
        self.canvas.create_rectangle(x1, y1, x1 + cb_w, y1 + cb_h, outline=self.THEME["GRID_BORDER"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1, text=f"{max_v:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1 + cb_h/2, text=f"{(max_v+min_v)/2:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1 + cb_h, text=f"{min_v:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 + cb_w/2, y1 - 15, text="uT", fill=self.THEME["FG_MAIN"], tags="colorbar")

    def draw_2d_grid(self):
        self.canvas.delete("all")
        t = self.THEME
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w <= 1 or h <= 1 or not self.measuring_data_2d: return

        self.cell_w, self.cell_h = w / self.cols, h / self.rows

        for r in range(self.rows):
            for c in range(self.cols):
                x1, y1 = c * self.cell_w, r * self.cell_h
                x2, y2 = (c + 1) * self.cell_w, (r + 1) * self.cell_h

                fill_col = t["BG_INPUT"]
                if (r, c) in self.measuring_data_2d:
                    fill_col = self.get_color(self.measuring_data_2d[(r, c)]["b_total"])

                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill_col, outline=t["GRID_BORDER"])

                if self.text_show_2d_var.get() and (r, c) in self.measuring_data_2d:
                    d = self.measuring_data_2d[(r, c)]
                    self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text=f"{d['b_total']:.1f}", font=("Helvetica", 8, "bold"), fill="#11111b")

                if self.vector_show_2d_var.get() and (r, c) in self.measuring_data_2d:
                    d = self.measuring_data_2d[(r, c)]
                    b_horiz = math.sqrt(d["bx"]**2 + d["by"]**2)
                    if b_horiz > 1e-4:
                        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                        arrow_len = max(5.0, min(1.0, b_horiz / 100.0) * min(self.cell_w, self.cell_h) * 0.4)
                        self.canvas.create_line(cx, cy, cx + (d["bx"]/b_horiz)*arrow_len, cy - (d["by"]/b_horiz)*arrow_len, arrow=tk.LAST, fill="#ffffff", width=2)

        if self.measuring_data_2d:
            r, c = self.selected_cell
            self.canvas.create_rectangle(c*self.cell_w+2, r*self.cell_h+2, (c+1)*self.cell_w-2, (r+1)*self.cell_h-2, outline=t["SELECTION"], width=3)

    def draw_3d_scene(self):
        self.canvas.delete("all")
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w <= 1 or h <= 1 or not self.measuring_data_3d: return

        radius = self.side_radius if self.camera.side_view else self.radius
        max_px = self.vector_scale_3d_var.get()
        self.camera.fit(w, h, radius, max_px * 1.25)
        render_list = []

        if self.lines_var.get():
            if self.field_lines is None:
                self.field_lines = estimate_field_lines(
                    self.measuring_data_3d,
                    use_rbf=True,
                    extrapolate=self.extrapolate_var.get(),
                )
            if not self.field_lines:
                self.canvas.create_text(12, 12, anchor="nw", fill=self.THEME["FG_MAIN"],
                                        text="磁力線を推定できません。測定点を増やしてください。")
            for line in self.field_lines:
                projected = [self.camera.project(*p) for p in line]
                if all(depth > 0.2 for _, _, depth in projected):
                    self.canvas.create_line([(x, y) for x, y, _ in projected],
                                            fill="#829ab1", width=1.5, tags="field_line")

        if self.show_axes_3d_var.get():
            px0, py0, z0 = self.camera.project(0, 0, 0)
            a = 45 * self.camera.distance / self.camera.fov
            for ax, ay, az, col in [(a,0,0,"#ff3b30"), (0,a,0,"#34c759"), (0,0,a,"#007aff")]:
                px, py, z1 = self.camera.project(ax, ay, az)
                render_list.append({'type': 'axis', 'depth': (z0+z1)/2, 'x1': px0, 'y1': py0, 'x2': px, 'y2': py, 'color': col})

        for i, d in enumerate(self.measuring_data_3d):
            px1, py1, z1 = self.camera.project(d['x'], d['y'], d['z'])
            px2, py2, z2 = self.camera.vector_end(d, max_px, self.peak)
            
            render_list.append({
                'type': 'vector', 'depth': (z1+z2)/2, 'x1': px1, 'y1': py1, 'x2': px2, 'y2': py2, 
                'color': self.get_color(d['b_total']), 'b_total': d['b_total'], 'is_selected': (i == self.selected_3d_index)
            })

        render_list.sort(key=lambda item: item['depth'], reverse=True)

        for item in render_list:
            if item['depth'] <= 0.2: continue
            if item['type'] == 'axis':
                self.canvas.create_line(item['x1'], item['y1'], item['x2'], item['y2'], fill=item['color'], width=2, arrow=tk.LAST, dash=(4, 4))
            elif item['type'] == 'vector':
                min_v, max_v = self.min_ut_var.get(), self.max_ut_var.get()
                mag_ratio = max(0.4, min(2.5, 0.4 + 1.6 * ((item['b_total'] - min_v) / (max_v - min_v)) if max_v > min_v else 1.0))
                thickness = 1.0 + mag_ratio
                length = math.hypot(item['x2'] - item['x1'], item['y2'] - item['y1'])
                if length > 2:
                    head = min(10, length * 0.45)
                    self.canvas.create_line(item['x1'], item['y1'], item['x2'], item['y2'],
                                            fill=item['color'], width=thickness, arrow=tk.LAST,
                                            arrowshape=(head * 0.8, head, head * 0.4))
                r = thickness * 1.5
                self.canvas.create_oval(item['x1']-r, item['y1']-r, item['x1']+r, item['y1']+r, fill=item['color'], outline="")
                
                if item.get('is_selected'):
                    r_h = r + 4
                    self.canvas.create_oval(item['x1']-r_h, item['y1']-r_h, item['x1']+r_h, item['y1']+r_h, outline=self.THEME["HIGHLIGHT"], width=2)

    def on_mouse_press(self, event):
        self.is_dragging = False
        if self.mode_var.get() == "2D":
            if not self.measuring_data_2d: return
            c, r = int(event.x / self.cell_w), int(event.y / self.cell_h)
            if 0 <= c < self.cols and 0 <= r < self.rows:
                self.selected_cell = (r, c)
                self.redraw()
                self.update_selection_info()
        else:
            self.last_mouse_x, self.last_mouse_y = event.x, event.y
            if not self.measuring_data_3d: return
            
            min_dist_sq, best_idx = 225, -1
            for i, d in enumerate(self.measuring_data_3d):
                px, py, z = self.camera.project(d['x'], d['y'], d['z'])
                if z <= 0.2: continue
                dist_sq = (event.x - px)**2 + (event.y - py)**2
                if dist_sq < min_dist_sq:
                    min_dist_sq, best_idx = dist_sq, i
            
            self.selected_3d_index = best_idx if best_idx != -1 else None
            self.update_selection_info()
            self.redraw()

    def on_mouse_drag(self, event):
        self.is_dragging = True
        self.canvas.delete("tooltip")
        if self.mode_var.get() == "3D":
            self.camera.rotate(event.x - self.last_mouse_x, event.y - self.last_mouse_y)
            self.last_mouse_x, self.last_mouse_y = event.x, event.y
            self.redraw()

    def on_mouse_release(self, event):
        self.is_dragging = False

    def on_mouse_hover(self, event):
        if self.is_dragging: return
        self.canvas.delete("tooltip")
        
        target_val = None
        if self.mode_var.get() == "2D" and self.measuring_data_2d:
            c, r = int(event.x / self.cell_w), int(event.y / self.cell_h)
            if (r, c) in self.measuring_data_2d:
                target_val = self.measuring_data_2d[(r, c)]['b_total']
        elif self.mode_var.get() == "3D" and self.measuring_data_3d:
            for d in self.measuring_data_3d:
                px, py, z = self.camera.project(d['x'], d['y'], d['z'])
                if z > 0.2 and (event.x - px)**2 + (event.y - py)**2 < 100:
                    target_val = d['b_total']
                    break
        
        if target_val is not None:
            tx, ty = event.x + 15, event.y + 15
            txt = self.canvas.create_text(tx + 5, ty + 10, text=f"{target_val:.1f} uT", anchor="w", font=("Helvetica", 9, "bold"), fill=self.THEME["FG_MAIN"], tags="tooltip")
            bbox = self.canvas.bbox(txt)
            bg = self.canvas.create_rectangle(bbox[0]-4, bbox[1]-2, bbox[2]+4, bbox[3]+2, fill="#ffffff", outline=self.THEME["GRID_BORDER"], tags="tooltip")
            self.canvas.tag_lower(bg, txt)

    def on_mouse_wheel(self, event):
        if self.mode_var.get() == "3D":
            self.camera.zoom(-1 if event.num == 4 or event.delta > 0 else 1)
            self.redraw()

    def update_selection_info(self):
        d = None
        if self.mode_var.get() == "2D":
            r, c = self.selected_cell
            d = self.measuring_data_2d.get((r, c))
            pos_text = f"【2D】 セル ({c}, {r})"
        else:
            if self.selected_3d_index is not None:
                d = self.measuring_data_3d[self.selected_3d_index]
                pos_text = f"【3D】 X:{d['orig_x']:.1f}, Y:{d['orig_y']:.1f}, Z:{d['orig_z']:.1f}"
            else:
                pos_text = "矢印をクリックして選択"

        if d:
            self.sel_pos_lbl.configure(text=pos_text)
            self.sel_total_lbl.configure(text=f"{d['b_total']:.2f} uT")
            self.draw_mini_bars(d['bx'], d['by'], d['bz'])
        else:
            self.sel_pos_lbl.configure(text=pos_text)
            self.sel_total_lbl.configure(text="-- uT")
            self.draw_mini_bars(0, 0, 0)

    def draw_mini_bars(self, bx, by, bz):
        c = self.bar_canvas
        c.delete("all")
        
        w, h = 300, 80
        center_x = 150
        max_val = max(abs(bx), abs(by), abs(bz), 1.0)
        scale = 100 / max_val
        
        labels = [("Bx", bx, "#ff3b30"), ("By", by, "#34c759"), ("Bz", bz, "#007aff")]
        for i, (name, val, color) in enumerate(labels):
            y = 15 + i * 22
            c.create_text(20, y, text=name, anchor="w", font=("Helvetica", 9, "bold"), fill=self.THEME["FG_MAIN"])
            c.create_text(45, y, text=f"{val:6.1f}", anchor="w", font=("Consolas", 9), fill=self.THEME["FG_MUTED"])
            
            bar_len = abs(val) * scale
            if val >= 0:
                c.create_rectangle(center_x, y-6, center_x + bar_len, y+6, fill=color, outline="")
            else:
                c.create_rectangle(center_x - bar_len, y-6, center_x, y+6, fill=color, outline="")
                
        c.create_line(center_x, 5, center_x, h-5, fill=self.THEME["GRID_BORDER"], dash=(2, 2))

    def _load_file(self, file_path):
        try:
            self.mode_var.set(self._parse_csv(file_path))
            self.legacy_side.set(False)
            self.legacy_check.configure(state="normal" if self.mode_var.get() == "3D" else "disabled")
            self.file_label.configure(text=os.path.basename(file_path))
            self.selected_cell = (0, 0)
            self.selected_3d_index = None
            self.update_control_states()
            self.redraw()
        except Exception as e:
            messagebox.showerror("エラー", f"読込失敗: {e}")

    def load_csv_dialog(self):
        p = filedialog.askopenfilename(filetypes=[("CSV", "*.csv")])
        if p: self._load_file(p)

if __name__ == "__main__":
    app = UnifiedMagneticVisualizer()
    app.plot_field_lines()
