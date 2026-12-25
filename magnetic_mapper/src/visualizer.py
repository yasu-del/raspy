# -*- coding: utf-8 -*-
import tkinter as tk
from tkinter import ttk
from tkinter import filedialog
from tkinter import messagebox
import math
import os
import csv


class Camera3D:
    """3D空間上の視点操作・透視投影処理クラス"""
    def __init__(self):
        self.yaw = math.pi / 4
        self.pitch = math.pi / 6
        self.distance = 30.0
        self.fov = 800.0
        self.center_x = 0
        self.center_y = 0

    def rotate(self, dx, dy):
        self.yaw += dx * 0.01
        self.pitch += dy * 0.01
        self.pitch = max(-math.pi / 2 + 0.01, min(math.pi / 2 - 0.01, self.pitch))

    def zoom(self, delta):
        self.distance *= (1.0 - delta * 0.1)
        self.distance = max(5.0, min(200.0, self.distance))

    def project(self, x, y, z):
        xy_cos, xy_sin = math.cos(self.yaw), math.sin(self.yaw)
        x1 = x * xy_cos - y * xy_sin
        y1 = x * xy_sin + y * xy_cos

        yz_cos, yz_sin = math.cos(self.pitch), math.sin(self.pitch)
        y2 = y1 * yz_sin + z * yz_cos
        z2 = y1 * yz_cos - z * yz_sin

        z2 += self.distance
        if z2 <= 0.1:
            z2 = 0.1

        factor = self.fov / z2
        px = x1 * factor + self.center_x
        py = -y2 * factor + self.center_y
        return px, py, z2


class UnifiedMagneticVisualizer:
    """2D / 3D 統合 磁気マップ・ビジュアライザ (XY部屋サイズガイド・定規＋開始位置オフセット対応版)"""

    THEME = {
        "BG_MAIN": "#f2f2f7",
        "BG_CARD": "#ffffff",
        "BG_INPUT": "#e5e5ea",
        "FG_MAIN": "#1c1c1e",
        "FG_MUTED": "#636366",
        "ACCENT": "#007aff",
        "GRID_BORDER": "#d1d1d6",
        "SELECTION": "#007aff",
        "HIGHLIGHT": "#ff3b30",
        "ROOM_WALL": "#48484a",
        "ROOM_GRID": "#c7c7cc",
        "ROOM_TICK": "#636366",
    }

    def __init__(self, data_file="data/magnetic_data.csv"):
        self.data_file = data_file
        self.loaded_file_path = ""
        self.measuring_data_2d = {}
        self.measuring_data_3d = []

        self.rows, self.cols = 10, 10
        self.min_r, self.min_c = 0, 0
        self.max_r, self.max_c = 9, 9
        self.disp_min_r, self.disp_min_c = 0, 0
        self.disp_rows, self.disp_cols = 10, 10
        self.grid_pad_l = 36
        self.grid_pad_t = 26
        self.grid_pad_r = 60
        self.grid_pad_b = 26
        self.cell_w = 1.0
        self.cell_h = 1.0

        self.selected_cell = (0, 0)
        self.selected_3d_index = None
        self.is_dragging = False

        self.camera = Camera3D()
        self.last_mouse_x = self.last_mouse_y = 0

        self.root = None
        self.mode_var = None
        self.autoscale_var = None
        self.align_x_var = None
        self.vector_show_2d_var = None
        self.text_show_2d_var = None
        self.show_axes_3d_var = None
        self.vector_scale_3d_var = None
        self.min_ut_var = None
        self.max_ut_var = None

        # 案2：部屋サイズガイド・定規＋開始位置オフセット用変数
        self.show_room_guide_var = None
        self.room_w_var = None
        self.room_d_var = None
        self.grid_step_var = None
        self.origin_mode_var = None
        self.offset_x_var = None
        self.offset_y_var = None

    @staticmethod
    def _safe_float(var, default, min_val=None, max_val=None):
        """入力途中や不正値でも落ちないように安全に float を取得"""
        if var is None:
            val = default
        else:
            try:
                val = float(var.get())
                if not math.isfinite(val):
                    val = default
            except (ValueError, tk.TclError):
                val = default
        if min_val is not None:
            val = max(min_val, val)
        if max_val is not None:
            val = min(max_val, val)
        return val

    def _get_room_bounds(self):
        """部屋サイズ・グリッド間隔・開始位置オフセットから (x0, x1, y0, y1, w, d, step) を返す"""
        w = self._safe_float(self.room_w_var, 6.0, min_val=0.5, max_val=100.0)
        d = self._safe_float(self.room_d_var, 4.0, min_val=0.5, max_val=100.0)
        step = self._safe_float(self.grid_step_var, 1.0, min_val=0.2, max_val=20.0)

        mode = self.origin_mode_var.get() if self.origin_mode_var is not None else "角 (0, 0)"
        if mode == "角 (0, 0)":
            ox, oy = 0.0, 0.0
        elif mode == "中央":
            ox, oy = w / 2.0, d / 2.0
        else:
            ox = self._safe_float(self.offset_x_var, 0.0, min_val=-50.0, max_val=100.0)
            oy = self._safe_float(self.offset_y_var, 0.0, min_val=-50.0, max_val=100.0)

        x0, x1 = -ox, w - ox
        y0, y1 = -oy, d - oy
        return x0, x1, y0, y1, w, d, step

    @staticmethod
    def _detect_initial_heading(raw_records, turn_thresh_deg=25.0, min_seg_dist=0.15):
        """最初に大きく曲がるまでの直進区間を検出し、(基準進行角[rad], 直進終了インデックス) を返す"""
        if len(raw_records) < 2:
            return 0.0, 0

        x0, y0 = raw_records[0]["raw_x"], raw_records[0]["raw_y"]
        base_angle = None
        last_x, last_y = x0, y0
        straight_end_idx = 0

        for i in range(1, len(raw_records)):
            x, y = raw_records[i]["raw_x"], raw_records[i]["raw_y"]
            dx, dy = x - last_x, y - last_y
            if math.hypot(dx, dy) < min_seg_dist:
                continue

            ang = math.atan2(dy, dx)
            if base_angle is None:
                base_angle = ang
                straight_end_idx = i
            else:
                diff = math.atan2(math.sin(ang - base_angle), math.cos(ang - base_angle))
                if abs(math.degrees(diff)) >= turn_thresh_deg:
                    break
                straight_end_idx = i
            last_x, last_y = x, y

        if straight_end_idx == 0:
            return (base_angle if base_angle is not None else 0.0), 0

        dx_tot = raw_records[straight_end_idx]["raw_x"] - x0
        dy_tot = raw_records[straight_end_idx]["raw_y"] - y0
        if math.hypot(dx_tot, dy_tot) < 1e-6:
            return 0.0, 0
        return math.atan2(dy_tot, dx_tot), straight_end_idx

    def _parse_csv(self, file_path):
        if not os.path.exists(file_path):
            raise FileNotFoundError(f"ファイルが見つかりません: {file_path}")

        raw_records = []
        is_timestamp = False

        with open(file_path, 'r', encoding='utf-8') as f:
            reader = csv.reader(f)
            header = next(reader, None)
            is_timestamp = bool(header and len(header) >= 7 and "timestamp" in header[0].lower())

            for row in reader:
                if not row:
                    continue
                try:
                    if is_timestamp:
                        if len(row) < 7:
                            continue
                        raw_x, raw_y, raw_z = float(row[1]), float(row[2]), float(row[3])
                        bx, by, bz = float(row[4]), float(row[5]), float(row[6])
                    else:
                        if len(row) < 6:
                            continue
                        raw_r, raw_c = float(row[0]), float(row[1])
                        raw_x, raw_y, raw_z = raw_c, raw_r, 0.0
                        bx, by, bz = float(row[2]), float(row[3]), float(row[4])

                    raw_records.append({
                        "raw_x": raw_x, "raw_y": raw_y, "raw_z": raw_z,
                        "bx": bx, "by": by, "bz": bz
                    })
                except ValueError:
                    pass

        if not raw_records:
            return

        align_to_x = self.align_x_var.get() if self.align_x_var is not None else True
        if align_to_x:
            theta, straight_end_idx = self._detect_initial_heading(raw_records)
            x0, y0 = raw_records[0]["raw_x"], raw_records[0]["raw_y"]
            cos_t, sin_t = math.cos(-theta), math.sin(-theta)

            for i, rec in enumerate(raw_records):
                dx = rec["raw_x"] - x0
                dy = rec["raw_y"] - y0
                rx = dx * cos_t - dy * sin_t
                ry = dx * sin_t + dy * cos_t
                if i <= straight_end_idx:
                    ry = 0.0

                rbx = rec["bx"] * cos_t - rec["by"] * sin_t
                rby = rec["bx"] * sin_t + rec["by"] * cos_t

                rec["x"], rec["y"], rec["z"] = rx, ry, rec["raw_z"]
                rec["bx"], rec["by"] = rbx, rby
        else:
            for rec in raw_records:
                rec["x"], rec["y"], rec["z"] = rec["raw_x"], rec["raw_y"], rec["raw_z"]

        grouped_2d, grouped_3d = {}, {}
        min_r, max_r = None, None
        min_c, max_c = None, None

        for rec in raw_records:
            if is_timestamp:
                orig_x, orig_y, orig_z = rec["x"], rec["y"], rec["z"]
                c, r = int(round(orig_x)), int(round(orig_y))
            else:
                if align_to_x:
                    c, r = int(round(rec["x"])), int(round(rec["y"]))
                else:
                    r, c = int(rec["y"]), int(rec["x"])
                orig_x, orig_y, orig_z = float(c), float(r), rec["z"]

            bx, by, bz = rec["bx"], rec["by"], rec["bz"]

            key_2d = (r, c)
            if key_2d not in grouped_2d:
                grouped_2d[key_2d] = {
                    "bx_sum": 0.0, "by_sum": 0.0, "bz_sum": 0.0, "count": 0,
                    "orig_x": orig_x, "orig_y": orig_y, "orig_z": orig_z
                }
            g2 = grouped_2d[key_2d]
            g2["bx_sum"] += bx
            g2["by_sum"] += by
            g2["bz_sum"] += bz
            g2["count"] += 1

            key_3d = (orig_x, orig_y, orig_z)
            if key_3d not in grouped_3d:
                grouped_3d[key_3d] = {
                    "bx_sum": 0.0, "by_sum": 0.0, "bz_sum": 0.0, "count": 0,
                    "orig_x": orig_x, "orig_y": orig_y, "orig_z": orig_z
                }
            g3 = grouped_3d[key_3d]
            g3["bx_sum"] += bx
            g3["by_sum"] += by
            g3["bz_sum"] += bz
            g3["count"] += 1

            min_r = r if min_r is None else min(min_r, r)
            max_r = r if max_r is None else max(max_r, r)
            min_c = c if min_c is None else min(min_c, c)
            max_c = c if max_c is None else max(max_c, c)

        if not grouped_3d:
            return

        new_data_2d = {}
        for key, g in grouped_2d.items():
            n = g["count"]
            bx, by, bz = g["bx_sum"] / n, g["by_sum"] / n, g["bz_sum"] / n
            b_total = math.sqrt(bx**2 + by**2 + bz**2)
            new_data_2d[key] = {
                "bx": bx, "by": by, "bz": bz, "b_total": b_total,
                "orig_x": g["orig_x"], "orig_y": g["orig_y"], "orig_z": g["orig_z"],
                "count": n
            }

        new_data_3d = []
        for g in grouped_3d.values():
            n = g["count"]
            bx, by, bz = g["bx_sum"] / n, g["by_sum"] / n, g["bz_sum"] / n
            b_total = math.sqrt(bx**2 + by**2 + bz**2)
            new_data_3d.append({
                "bx": bx, "by": by, "bz": bz, "b_total": b_total,
                "orig_x": g["orig_x"], "orig_y": g["orig_y"], "orig_z": g["orig_z"],
                "count": n
            })

        # 測り始めの位置（最初の測定点）を3D空間の原点(0,0,0)＝中央に設定
        cx = new_data_3d[0]['orig_x']
        cy = new_data_3d[0]['orig_y']
        cz = new_data_3d[0]['orig_z']

        max_dist = 0.1
        for d in new_data_3d:
            d['x'], d['y'], d['z'] = d['orig_x'] - cx, d['orig_y'] - cy, d['orig_z'] - cz
            max_dist = max(max_dist, math.sqrt(d['x']**2 + d['y']**2 + d['z']**2))

        self.measuring_data_2d, self.measuring_data_3d = new_data_2d, new_data_3d
        if new_data_2d:
            self.min_r = min(0, min_r)
            self.min_c = min(0, min_c)
            self.max_r = max_r
            self.max_c = max_c
            self.rows = max_r - self.min_r + 1
            self.cols = max_c - self.min_c + 1
        else:
            self.min_r, self.min_c = 0, 0
            self.max_r, self.max_c = 9, 9
            self.rows, self.cols = 10, 10
        self.loaded_file_path = file_path

        # 部屋ガイドも含めて全体が収まるカメラ距離を設定
        x0, x1, y0, y1, _, _, _ = self._get_room_bounds()
        room_dist = max(
            math.hypot(x0, y0), math.hypot(x1, y0),
            math.hypot(x1, y1), math.hypot(x0, y1)
        )
        self.camera = Camera3D()
        self.camera.distance = max(12.0, max(max_dist, room_dist) * 2.4)

    def plot_field_lines(self):
        self.root = tk.Tk()
        self.root.title("BNO055 磁気マップ・ビジュアライザ (部屋サイズガイド対応版)")
        self.root.geometry("1160x820")
        self.root.minsize(980, 720)

        self.mode_var = tk.StringVar(value="3D")
        self.autoscale_var = tk.BooleanVar(value=True)
        self.align_x_var = tk.BooleanVar(value=True)
        self.vector_show_2d_var = tk.BooleanVar(value=True)
        self.text_show_2d_var = tk.BooleanVar(value=False)
        self.show_axes_3d_var = tk.BooleanVar(value=True)
        self.vector_scale_3d_var = tk.DoubleVar(value=0.1)
        self.min_ut_var = tk.DoubleVar(value=20.0)
        self.max_ut_var = tk.DoubleVar(value=100.0)

        # 案2：部屋サイズガイド用変数
        self.show_room_guide_var = tk.BooleanVar(value=True)
        self.room_w_var = tk.StringVar(value="6.0")
        self.room_d_var = tk.StringVar(value="4.0")
        self.grid_step_var = tk.StringVar(value="1.0")
        self.origin_mode_var = tk.StringVar(value="角 (0, 0)")
        self.offset_x_var = tk.StringVar(value="0.0")
        self.offset_y_var = tk.StringVar(value="0.0")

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
        style.configure("Header.TLabel", background=t["BG_CARD"], foreground=t["ACCENT"], font=("Helvetica", 10, "bold"))
        style.configure("Title.TLabel", background=t["BG_MAIN"], foreground=t["ACCENT"], font=("Helvetica", 15, "bold"))
        style.configure("TButton", background=t["BG_INPUT"], foreground=t["FG_MAIN"], borderwidth=0, font=("Helvetica", 9, "bold"))
        style.configure("Accent.TButton", background=t["ACCENT"], foreground="#ffffff")

    def _bind_spinbox(self, spinbox, callback):
        spinbox.bind("<Return>", lambda _e: callback())
        spinbox.bind("<FocusOut>", lambda _e: callback())

    def _build_ui(self):
        t = self.THEME
        main_frame = ttk.Frame(self.root, padding=12)
        main_frame.pack(fill="both", expand=True)

        ttk.Label(main_frame, text="磁気マッピング・ビジュアライザ", style="Title.TLabel").pack(anchor="w", pady=(0, 8))

        content_frame = ttk.Frame(main_frame)
        content_frame.pack(fill="both", expand=True)

        left_panel = ttk.Frame(content_frame, width=345)
        left_panel.pack(side="left", fill="y", padx=(0, 12))
        left_panel.pack_propagate(False)

        right_panel = ttk.Frame(content_frame)
        right_panel.pack(side="right", fill="both", expand=True)

        # --- 表示モード & CSV読込 ---
        top_card = ttk.Frame(left_panel, style="Card.TFrame", padding=8)
        top_card.pack(fill="x", pady=(0, 8))

        row_mode = ttk.Frame(top_card, style="Card.TFrame")
        row_mode.pack(fill="x", pady=(0, 6))
        ttk.Label(row_mode, text="表示:", style="Header.TLabel").pack(side="left", padx=(0, 6))
        for m in ["2D", "3D"]:
            tk.Radiobutton(
                row_mode, text=f"{m}モード", value=m, variable=self.mode_var,
                command=self.on_mode_change, font=("Helvetica", 9, "bold"), bg=t["BG_CARD"]
            ).pack(side="left", padx=6)

        ttk.Button(top_card, text="CSVを開く", command=self.load_csv_dialog, style="Accent.TButton").pack(fill="x", pady=(0, 4))
        self.file_label = ttk.Label(top_card, text="ファイル未選択", style="Card.TLabel", wraplength=310)
        self.file_label.pack(anchor="w")

        # --- 部屋サイズガイド（案2：目盛り定規＋開始位置オフセット） ---
        room_card = ttk.Frame(left_panel, style="Card.TFrame", padding=8)
        room_card.pack(fill="x", pady=(0, 8))
        room_card.columnconfigure(1, weight=1)
        room_card.columnconfigure(3, weight=1)

        ttk.Label(room_card, text="部屋サイズガイド (XY)", style="Header.TLabel").grid(
            row=0, column=0, columnspan=4, sticky="w", pady=(0, 4)
        )

        self.chk_room = tk.Checkbutton(
            room_card, text="床グリッド・目盛り定規を表示",
            variable=self.show_room_guide_var, command=self.on_room_guide_change, bg=t["BG_CARD"]
        )
        self.chk_room.grid(row=1, column=0, columnspan=4, sticky="w", pady=(0, 4))

        ttk.Label(room_card, text="幅 X(m):", style="Card.TLabel").grid(row=2, column=0, sticky="w", pady=2)
        self.spn_room_w = tk.Spinbox(
            room_card, from_=0.5, to=100.0, increment=0.5, width=6,
            textvariable=self.room_w_var, command=self.on_room_param_change
        )
        self.spn_room_w.grid(row=2, column=1, sticky="w", padx=(2, 8), pady=2)
        self._bind_spinbox(self.spn_room_w, self.on_room_param_change)

        ttk.Label(room_card, text="奥行 Y(m):", style="Card.TLabel").grid(row=2, column=2, sticky="w", pady=2)
        self.spn_room_d = tk.Spinbox(
            room_card, from_=0.5, to=100.0, increment=0.5, width=6,
            textvariable=self.room_d_var, command=self.on_room_param_change
        )
        self.spn_room_d.grid(row=2, column=3, sticky="w", padx=(2, 0), pady=2)
        self._bind_spinbox(self.spn_room_d, self.on_room_param_change)

        ttk.Label(room_card, text="目盛り(m):", style="Card.TLabel").grid(row=3, column=0, sticky="w", pady=2)
        self.spn_grid_step = tk.Spinbox(
            room_card, from_=0.5, to=10.0, increment=0.5, width=6,
            textvariable=self.grid_step_var, command=self.redraw
        )
        self.spn_grid_step.grid(row=3, column=1, sticky="w", padx=(2, 8), pady=2)
        self._bind_spinbox(self.spn_grid_step, self.redraw)

        ttk.Label(room_card, text="開始位置:", style="Card.TLabel").grid(row=3, column=2, sticky="w", pady=2)
        self.cmb_origin = ttk.Combobox(
            room_card, textvariable=self.origin_mode_var,
            values=["角 (0, 0)", "中央", "手動"], state="readonly", width=8
        )
        self.cmb_origin.grid(row=3, column=3, sticky="w", padx=(2, 0), pady=2)
        self.cmb_origin.bind("<<ComboboxSelected>>", lambda _e: self.on_origin_mode_change())

        ttk.Label(room_card, text="壁距離 X:", style="Card.TLabel").grid(row=4, column=0, sticky="w", pady=2)
        self.spn_off_x = tk.Spinbox(
            room_card, from_=-50.0, to=100.0, increment=0.5, width=6,
            textvariable=self.offset_x_var, command=self.redraw
        )
        self.spn_off_x.grid(row=4, column=1, sticky="w", padx=(2, 8), pady=2)
        self._bind_spinbox(self.spn_off_x, self.redraw)

        ttk.Label(room_card, text="壁距離 Y:", style="Card.TLabel").grid(row=4, column=2, sticky="w", pady=2)
        self.spn_off_y = tk.Spinbox(
            room_card, from_=-50.0, to=100.0, increment=0.5, width=6,
            textvariable=self.offset_y_var, command=self.redraw
        )
        self.spn_off_y.grid(row=4, column=3, sticky="w", padx=(2, 0), pady=2)
        self._bind_spinbox(self.spn_off_y, self.redraw)

        # --- 可視化設定 ---
        color_card = ttk.Frame(left_panel, style="Card.TFrame", padding=8)
        color_card.pack(fill="x", pady=(0, 8))
        color_card.columnconfigure(1, weight=1)
        color_card.columnconfigure(3, weight=1)

        ttk.Label(color_card, text="可視化設定", style="Header.TLabel").grid(
            row=0, column=0, columnspan=4, sticky="w", pady=(0, 4)
        )

        self.chk_auto = tk.Checkbutton(
            color_card, text="オートスケール（自動調整）",
            variable=self.autoscale_var, command=self.redraw, bg=t["BG_CARD"]
        )
        self.chk_auto.grid(row=1, column=0, columnspan=4, sticky="w")

        self.chk_align_x = tk.Checkbutton(
            color_card, text="最初の直進をX軸に揃える",
            variable=self.align_x_var, command=self.on_align_change, bg=t["BG_CARD"]
        )
        self.chk_align_x.grid(row=2, column=0, columnspan=4, sticky="w")

        self.chk_vec2d = tk.Checkbutton(
            color_card, text="[2D] 磁気ベクトル",
            variable=self.vector_show_2d_var, command=self.redraw, bg=t["BG_CARD"]
        )
        self.chk_vec2d.grid(row=3, column=0, columnspan=2, sticky="w")

        self.chk_txt2d = tk.Checkbutton(
            color_card, text="[2D] 数値表示",
            variable=self.text_show_2d_var, command=self.redraw, bg=t["BG_CARD"]
        )
        self.chk_txt2d.grid(row=3, column=2, columnspan=2, sticky="w")

        self.chk_axes3d = tk.Checkbutton(
            color_card, text="[3D] XYZガイド軸を表示",
            variable=self.show_axes_3d_var, command=self.redraw, bg=t["BG_CARD"]
        )
        self.chk_axes3d.grid(row=4, column=0, columnspan=4, sticky="w")

        ttk.Label(color_card, text="[3D] 矢印倍率:", style="Card.TLabel").grid(row=5, column=0, columnspan=2, sticky="w", pady=(2, 0))
        self.slider_vecscale3d = ttk.Scale(
            color_card, from_=0.01, to=2.0, variable=self.vector_scale_3d_var,
            command=lambda _: self.redraw()
        )
        self.slider_vecscale3d.grid(row=5, column=2, columnspan=2, sticky="ew", pady=(2, 4))

        ttk.Label(color_card, text="最小(uT):", style="Card.TLabel").grid(row=6, column=0, sticky="w", pady=2)
        spn_min = tk.Spinbox(color_card, from_=0, to=1000, width=6, textvariable=self.min_ut_var, command=self.redraw)
        spn_min.grid(row=6, column=1, sticky="w", pady=2)
        self._bind_spinbox(spn_min, self.redraw)

        ttk.Label(color_card, text="最大(uT):", style="Card.TLabel").grid(row=6, column=2, sticky="w", pady=2)
        spn_max = tk.Spinbox(color_card, from_=1, to=10000, width=6, textvariable=self.max_ut_var, command=self.redraw)
        spn_max.grid(row=6, column=3, sticky="w", pady=2)
        self._bind_spinbox(spn_max, self.redraw)

        # --- 選択中のデータ詳細 ---
        self.stats_card = ttk.Frame(left_panel, style="Card.TFrame", padding=8)
        self.stats_card.pack(fill="both", expand=True)

        ttk.Label(self.stats_card, text="選択中のデータ詳細", style="Header.TLabel").pack(anchor="w", pady=(0, 4))
        self.sel_pos_lbl = ttk.Label(self.stats_card, text="位置: --", style="Card.TLabel")
        self.sel_pos_lbl.pack(anchor="w")

        self.sel_total_lbl = ttk.Label(
            self.stats_card, text="-- uT", font=("Helvetica", 22, "bold"),
            foreground=t["ACCENT"], background=t["BG_CARD"]
        )
        self.sel_total_lbl.pack(anchor="center", pady=(4, 4))

        self.bar_canvas = tk.Canvas(self.stats_card, width=300, height=78, bg=t["BG_CARD"], highlightthickness=0)
        self.bar_canvas.pack(fill="x", pady=2)

        # --- 描画キャンバス ---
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

    def _sync_offset_fields(self):
        """開始位置モード（角 / 中央 / 手動）に応じて壁距離 X・Y 表示と有効状態を更新"""
        mode = self.origin_mode_var.get()
        w = self._safe_float(self.room_w_var, 6.0, min_val=0.5, max_val=100.0)
        d = self._safe_float(self.room_d_var, 4.0, min_val=0.5, max_val=100.0)

        if mode == "角 (0, 0)":
            self.offset_x_var.set("0.0")
            self.offset_y_var.set("0.0")
        elif mode == "中央":
            self.offset_x_var.set(f"{w / 2.0:.1f}")
            self.offset_y_var.set(f"{d / 2.0:.1f}")

        guide_on = self.show_room_guide_var.get()
        manual_state = "normal" if (guide_on and mode == "手動") else "disabled"
        self.spn_off_x.configure(state=manual_state)
        self.spn_off_y.configure(state=manual_state)

    def on_room_guide_change(self):
        self.update_control_states()
        self.redraw()

    def on_room_param_change(self):
        self._sync_offset_fields()
        self.redraw()

    def on_origin_mode_change(self):
        self._sync_offset_fields()
        self.redraw()

    def on_align_change(self):
        if self.loaded_file_path and os.path.exists(self.loaded_file_path):
            prev_yaw, prev_pitch = self.camera.yaw, self.camera.pitch
            self._load_file(self.loaded_file_path)
            self.camera.yaw, self.camera.pitch = prev_yaw, prev_pitch
            self.redraw()

    def update_control_states(self):
        is_2d = (self.mode_var.get() == "2D")
        self.chk_vec2d.configure(state="normal" if is_2d else "disabled")
        self.chk_txt2d.configure(state="normal" if is_2d else "disabled")
        self.chk_axes3d.configure(state="disabled" if is_2d else "normal")
        self.slider_vecscale3d.configure(state="disabled" if is_2d else "normal")

        room_state = "normal" if self.show_room_guide_var.get() else "disabled"
        self.spn_room_w.configure(state=room_state)
        self.spn_room_d.configure(state=room_state)
        self.spn_grid_step.configure(state=room_state)
        self.cmb_origin.configure(state="readonly" if self.show_room_guide_var.get() else "disabled")
        self._sync_offset_fields()

        self.update_selection_info()

    def on_mode_change(self):
        self.canvas.delete("tooltip")
        self.update_control_states()
        self.redraw()

    def get_color(self, val):
        if self.autoscale_var.get():
            if not self.measuring_data_3d:
                return self.THEME["BG_INPUT"]
            vals = [d["b_total"] for d in self.measuring_data_3d]
            min_val, max_val = min(vals), max(vals)
            self.min_ut_var.set(round(min_val, 1))
            self.max_ut_var.set(round(max_val, 1))
        else:
            min_val = self._safe_float(self.min_ut_var, 20.0)
            max_val = self._safe_float(self.max_ut_var, 100.0)

        v = 0.5 if max_val == min_val else (val - min_val) / (max_val - min_val)
        v = max(0.0, min(1.0, v))

        h = 240.0 * (1.0 - v)
        c = 0.95 * 0.85
        x = c * (1.0 - abs((h / 60.0) % 2.0 - 1.0))
        m = 0.95 - c

        if 0 <= h < 60:
            r, g, b = c, x, 0
        elif 60 <= h < 120:
            r, g, b = x, c, 0
        elif 120 <= h < 180:
            r, g, b = 0, c, x
        elif 180 <= h < 240:
            r, g, b = 0, x, c
        else:
            r, g, b = c, 0, c

        return f"#{int((r + m) * 255):02x}{int((g + m) * 255):02x}{int((b + m) * 255):02x}"

    def redraw(self):
        if self.mode_var.get() == "2D":
            self.draw_2d_grid()
        else:
            self.draw_3d_scene()
        self.draw_colorbar()

    def draw_colorbar(self):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 100 or h < 100:
            return

        self.canvas.delete("colorbar")
        cb_w, cb_h = 15, h * 0.6
        x1, y1 = w - cb_w - 18, (h - cb_h) / 2

        steps = 40
        min_v = self._safe_float(self.min_ut_var, 20.0)
        max_v = self._safe_float(self.max_ut_var, 100.0)

        for i in range(steps):
            val = min_v + (i / (steps - 1)) * (max_v - min_v)
            color = self.get_color(val)
            y_rect1 = y1 + cb_h - (i / steps) * cb_h
            y_rect2 = y1 + cb_h - ((i + 1) / steps) * cb_h
            self.canvas.create_rectangle(x1, y_rect2, x1 + cb_w, y_rect1, fill=color, outline="", tags="colorbar")

        self.canvas.create_rectangle(x1, y1, x1 + cb_w, y1 + cb_h, outline=self.THEME["GRID_BORDER"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1, text=f"{max_v:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1 + cb_h / 2, text=f"{(max_v + min_v) / 2:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 - 5, y1 + cb_h, text=f"{min_v:.0f}", anchor="e", fill=self.THEME["FG_MAIN"], tags="colorbar")
        self.canvas.create_text(x1 + cb_w / 2, y1 - 15, text="uT", fill=self.THEME["FG_MAIN"], tags="colorbar")

    # ------------------------------------------------------------------
    # 案2：部屋サイズガイド・定規描画（2D / 3D 共通ロジック）
    # ------------------------------------------------------------------
    @staticmethod
    def _build_ruler_ticks(length, step):
        """0 から length までの目盛り位置リストを作成（末尾が半端なら length も追加）"""
        ticks = []
        v = 0.0
        max_iter = 200
        count = 0
        while v < length - 1e-6 and count < max_iter:
            ticks.append(round(v, 4))
            v += step
            count += 1
        ticks.append(round(length, 4))
        return ticks

    def _draw_line_3d(self, p1, p2, **kwargs):
        x1, y1, z1 = self.camera.project(*p1)
        x2, y2, z2 = self.camera.project(*p2)
        if z1 > 0.2 and z2 > 0.2:
            self.canvas.create_line(x1, y1, x2, y2, **kwargs)

    def _draw_text_3d(self, p, text, **kwargs):
        px, py, z = self.camera.project(*p)
        if z > 0.2:
            self.canvas.create_text(px, py, text=text, **kwargs)

    def draw_room_guide_3d(self):
        """3Dの XY平面 (z=0) に部屋の外枠・格子線・目盛り定規・寸法ラベルを描画"""
        t = self.THEME
        x0, x1, y0, y1, w, d, step = self._get_room_bounds()
        tick_len = max(0.12, min(0.35, min(w, d) * 0.04))

        x_ticks = self._build_ruler_ticks(w, step)
        y_ticks = self._build_ruler_ticks(d, step)

        # X方向の格子線と定規目盛り
        for gx in x_ticks:
            wx = x0 + gx
            if 1e-6 < gx < w - 1e-6:
                self._draw_line_3d((wx, y0, 0), (wx, y1, 0), fill=t["ROOM_GRID"], width=1)
            self._draw_line_3d((wx, y0, 0), (wx, y0 - tick_len, 0), fill=t["ROOM_TICK"], width=1)
            self._draw_text_3d((wx, y0 - tick_len * 2.1, 0), f"{gx:g}", fill=t["ROOM_TICK"], font=("Helvetica", 8))

        # Y方向の格子線と定規目盛り
        for gy in y_ticks:
            wy = y0 + gy
            if 1e-6 < gy < d - 1e-6:
                self._draw_line_3d((x0, wy, 0), (x1, wy, 0), fill=t["ROOM_GRID"], width=1)
            self._draw_line_3d((x0, wy, 0), (x0 - tick_len, wy, 0), fill=t["ROOM_TICK"], width=1)
            if gy > 1e-6:
                self._draw_text_3d((x0 - tick_len * 2.3, wy, 0), f"{gy:g}", fill=t["ROOM_TICK"], font=("Helvetica", 8))

        # 部屋の外枠（壁ライン）
        corners = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]
        for i in range(4):
            self._draw_line_3d(corners[i], corners[(i + 1) % 4], fill=t["ROOM_WALL"], width=2)

        # 部屋全体の寸法ラベル
        self._draw_text_3d(
            ((x0 + x1) / 2.0, y0 - tick_len * 3.8, 0),
            f"X: {w:g} m", fill=t["FG_MAIN"], font=("Helvetica", 9, "bold")
        )
        self._draw_text_3d(
            (x0 - tick_len * 4.2, (y0 + y1) / 2.0, 0),
            f"Y: {d:g} m", fill=t["FG_MAIN"], font=("Helvetica", 9, "bold")
        )

        # 開始点（原点 0,0,0）マーカー
        px0, py0, z0 = self.camera.project(0, 0, 0)
        if z0 > 0.2:
            self.canvas.create_oval(px0 - 4, py0 - 4, px0 + 4, py0 + 4, fill=t["ACCENT"], outline="#ffffff", width=1.5)

    def _world_to_2d_canvas(self, x, y):
        """世界座標 (x, y) を 2D キャンバスのピクセル座標へ変換（セル (r, c) の中心が (c, r)）"""
        px = self.grid_pad_l + (x - self.disp_min_c + 0.5) * self.cell_w
        py = self.grid_pad_t + (y - self.disp_min_r + 0.5) * self.cell_h
        return px, py

    def draw_room_guide_2d(self):
        """2Dグリッド上に部屋の外枠・定規目盛り・開始点マーカーを重ねて描画"""
        t = self.THEME
        x0, x1, y0, y1, w, d, step = self._get_room_bounds()

        rx0, ry0 = self._world_to_2d_canvas(x0, y0)
        rx1, ry1 = self._world_to_2d_canvas(x1, y1)

        x_ticks = self._build_ruler_ticks(w, step)
        y_ticks = self._build_ruler_ticks(d, step)

        # 部屋内の補助グリッド線＆上辺のX目盛り
        for gx in x_ticks:
            px, _ = self._world_to_2d_canvas(x0 + gx, y0)
            if 1e-6 < gx < w - 1e-6:
                self.canvas.create_line(px, ry0, px, ry1, fill=t["ROOM_GRID"], dash=(2, 2))
            self.canvas.create_line(px, ry0, px, ry0 - 5, fill=t["ROOM_WALL"], width=1.5)
            self.canvas.create_text(px, ry0 - 12, text=f"{gx:g}", fill=t["FG_MAIN"], font=("Helvetica", 8))

        # 部屋内の補助グリッド線＆左辺のY目盛り
        for gy in y_ticks:
            _, py = self._world_to_2d_canvas(x0, y0 + gy)
            if 1e-6 < gy < d - 1e-6:
                self.canvas.create_line(rx0, py, rx1, py, fill=t["ROOM_GRID"], dash=(2, 2))
            self.canvas.create_line(rx0, py, rx0 - 5, py, fill=t["ROOM_WALL"], width=1.5)
            if gy > 1e-6:
                self.canvas.create_text(rx0 - 8, py, text=f"{gy:g}", anchor="e", fill=t["FG_MAIN"], font=("Helvetica", 8))

        # 部屋の外枠
        self.canvas.create_rectangle(rx0, ry0, rx1, ry1, outline=t["ROOM_WALL"], width=2.5)

        # 寸法ラベル
        self.canvas.create_text((rx0 + rx1) / 2.0, ry1 + 12, text=f"部屋 X: {w:g} m × Y: {d:g} m", fill=t["FG_MAIN"], font=("Helvetica", 8, "bold"))

        # 開始点（原点 0,0）マーカー
        ox_px, oy_px = self._world_to_2d_canvas(0.0, 0.0)
        self.canvas.create_oval(ox_px - 4, oy_px - 4, ox_px + 4, oy_px + 4, fill=t["ACCENT"], outline="#ffffff", width=1.5)

    def draw_2d_grid(self):
        self.canvas.delete("all")
        t = self.THEME
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w <= 1 or h <= 1:
            return
        if not self.measuring_data_2d and not self.show_room_guide_var.get():
            return

        # 部屋ガイドON時は部屋全体＋測定セルが収まる表示範囲を計算
        if self.measuring_data_2d:
            d_min_r, d_max_r = self.min_r, self.max_r
            d_min_c, d_max_c = self.min_c, self.max_c
        else:
            d_min_r, d_max_r = 0, 0
            d_min_c, d_max_c = 0, 0

        if self.show_room_guide_var.get():
            x0, x1, y0, y1, _, _, _ = self._get_room_bounds()
            d_min_c = min(d_min_c, int(math.floor(x0)))
            d_max_c = max(d_max_c, int(math.ceil(x1)))
            d_min_r = min(d_min_r, int(math.floor(y0)))
            d_max_r = max(d_max_r, int(math.ceil(y1)))

        self.disp_min_r = d_min_r
        self.disp_min_c = d_min_c
        self.disp_rows = max(1, d_max_r - d_min_r + 1)
        self.disp_cols = max(1, d_max_c - d_min_c + 1)

        usable_w = max(20.0, w - self.grid_pad_l - self.grid_pad_r)
        usable_h = max(20.0, h - self.grid_pad_t - self.grid_pad_b)
        self.cell_w = usable_w / self.disp_cols
        self.cell_h = usable_h / self.disp_rows

        for r_idx in range(self.disp_rows):
            r = r_idx + self.disp_min_r
            for c_idx in range(self.disp_cols):
                c = c_idx + self.disp_min_c
                x1 = self.grid_pad_l + c_idx * self.cell_w
                y1 = self.grid_pad_t + r_idx * self.cell_h
                x2 = x1 + self.cell_w
                y2 = y1 + self.cell_h

                fill_col = t["BG_INPUT"]
                if (r, c) in self.measuring_data_2d:
                    fill_col = self.get_color(self.measuring_data_2d[(r, c)]["b_total"])

                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill_col, outline=t["GRID_BORDER"])

                if self.text_show_2d_var.get() and (r, c) in self.measuring_data_2d:
                    d = self.measuring_data_2d[(r, c)]
                    self.canvas.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=f"{d['b_total']:.1f}", font=("Helvetica", 8, "bold"), fill="#11111b")

                if self.vector_show_2d_var.get() and (r, c) in self.measuring_data_2d:
                    d = self.measuring_data_2d[(r, c)]
                    b_horiz = math.sqrt(d["bx"]**2 + d["by"]**2)
                    if b_horiz > 1e-4:
                        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                        arrow_len = max(5.0, min(1.0, b_horiz / 100.0) * min(self.cell_w, self.cell_h) * 0.4)
                        self.canvas.create_line(
                            cx, cy,
                            cx + (d["bx"] / b_horiz) * arrow_len,
                            cy - (d["by"] / b_horiz) * arrow_len,
                            arrow=tk.LAST, fill="#ffffff", width=2
                        )

        if self.show_room_guide_var.get():
            self.draw_room_guide_2d()

        if self.measuring_data_2d:
            r, c = self.selected_cell
            r_idx, c_idx = r - self.disp_min_r, c - self.disp_min_c
            if 0 <= r_idx < self.disp_rows and 0 <= c_idx < self.disp_cols:
                sx1 = self.grid_pad_l + c_idx * self.cell_w + 2
                sy1 = self.grid_pad_t + r_idx * self.cell_h + 2
                sx2 = self.grid_pad_l + (c_idx + 1) * self.cell_w - 2
                sy2 = self.grid_pad_t + (r_idx + 1) * self.cell_h - 2
                self.canvas.create_rectangle(sx1, sy1, sx2, sy2, outline=t["SELECTION"], width=3)

    def draw_3d_scene(self):
        self.canvas.delete("all")
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w <= 1 or h <= 1:
            return
        if not self.measuring_data_3d and not self.show_room_guide_var.get():
            return

        self.camera.center_x, self.camera.center_y = w / 2, h / 2

        # 部屋ガイドを背景レイヤーとして先に描画
        if self.show_room_guide_var.get():
            self.draw_room_guide_3d()

        render_list = []

        if self.show_axes_3d_var.get():
            px0, py0, z0 = self.camera.project(0, 0, 0)
            if self.show_room_guide_var.get():
                x0, x1, y0, y1, room_w, room_d, _ = self._get_room_bounds()
                ax_len_x = max(1.0, x1) if x1 > 0.5 else max(2.0, room_w * 0.5)
                ax_len_y = max(1.0, y1) if y1 > 0.5 else max(2.0, room_d * 0.5)
                ax_len_z = max(2.0, min(room_w, room_d) * 0.6)
            else:
                ax_len_x = ax_len_y = ax_len_z = 5.0

            for ax, ay, az, col, lbl in [
                (ax_len_x, 0, 0, "#ff3b30", "X"),
                (0, ax_len_y, 0, "#34c759", "Y"),
                (0, 0, ax_len_z, "#007aff", "Z"),
            ]:
                px, py, z1 = self.camera.project(ax, ay, az)
                render_list.append({
                    'type': 'axis', 'depth': (z0 + z1) / 2,
                    'x1': px0, 'y1': py0, 'x2': px, 'y2': py, 'color': col, 'label': lbl
                })

        scale = self.vector_scale_3d_var.get()
        for i, d in enumerate(self.measuring_data_3d):
            px1, py1, z1 = self.camera.project(d['x'], d['y'], d['z'])
            px2, py2, z2 = self.camera.project(
                d['x'] + d['bx'] * scale, d['y'] + d['by'] * scale, d['z'] + d['bz'] * scale
            )
            render_list.append({
                'type': 'vector', 'depth': (z1 + z2) / 2,
                'x1': px1, 'y1': py1, 'x2': px2, 'y2': py2,
                'color': self.get_color(d['b_total']), 'b_total': d['b_total'],
                'is_selected': (i == self.selected_3d_index)
            })

        render_list.sort(key=lambda item: item['depth'], reverse=True)

        min_v = self._safe_float(self.min_ut_var, 20.0)
        max_v = self._safe_float(self.max_ut_var, 100.0)

        for item in render_list:
            if item['depth'] <= 0.2:
                continue
            if item['type'] == 'axis':
                self.canvas.create_line(
                    item['x1'], item['y1'], item['x2'], item['y2'],
                    fill=item['color'], width=2, arrow=tk.LAST, dash=(4, 4)
                )
                self.canvas.create_text(
                    item['x2'] + 8, item['y2'] - 6, text=item['label'],
                    fill=item['color'], font=("Helvetica", 9, "bold")
                )
            elif item['type'] == 'vector':
                mag_ratio = max(0.4, min(2.5, 0.4 + 1.6 * ((item['b_total'] - min_v) / (max_v - min_v)) if max_v > min_v else 1.0))
                depth_scale = max(0.5, min(4.0, 30.0 / item['depth']))
                thickness = max(1.0, 2.0 * depth_scale * mag_ratio)

                self.canvas.create_line(
                    item['x1'], item['y1'], item['x2'], item['y2'],
                    fill=item['color'], width=thickness, arrow=tk.LAST,
                    arrowshape=(int(10 * depth_scale * mag_ratio), int(12 * depth_scale * mag_ratio), int(4 * depth_scale * mag_ratio))
                )
                r = thickness * 1.5
                self.canvas.create_oval(item['x1'] - r, item['y1'] - r, item['x1'] + r, item['y1'] + r, fill=item['color'], outline="")

                if item.get('is_selected'):
                    r_h = r + 4
                    self.canvas.create_oval(
                        item['x1'] - r_h, item['y1'] - r_h, item['x1'] + r_h, item['y1'] + r_h,
                        outline=self.THEME["HIGHLIGHT"], width=2
                    )

    def on_mouse_press(self, event):
        self.is_dragging = False
        if self.mode_var.get() == "2D":
            if not self.measuring_data_2d:
                return
            c_idx = int(math.floor((event.x - self.grid_pad_l) / self.cell_w))
            r_idx = int(math.floor((event.y - self.grid_pad_t) / self.cell_h))
            if 0 <= c_idx < self.disp_cols and 0 <= r_idx < self.disp_rows:
                self.selected_cell = (r_idx + self.disp_min_r, c_idx + self.disp_min_c)
                self.redraw()
                self.update_selection_info()
        else:
            self.last_mouse_x, self.last_mouse_y = event.x, event.y
            if not self.measuring_data_3d:
                return

            min_dist_sq, best_idx = 225, -1
            for i, d in enumerate(self.measuring_data_3d):
                px, py, z = self.camera.project(d['x'], d['y'], d['z'])
                if z <= 0.2:
                    continue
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
        if self.is_dragging:
            return
        self.canvas.delete("tooltip")

        target_val = None
        if self.mode_var.get() == "2D" and self.measuring_data_2d:
            c_idx = int(math.floor((event.x - self.grid_pad_l) / self.cell_w))
            r_idx = int(math.floor((event.y - self.grid_pad_t) / self.cell_h))
            key = (r_idx + self.disp_min_r, c_idx + self.disp_min_c)
            if key in self.measuring_data_2d:
                target_val = self.measuring_data_2d[key]['b_total']
        elif self.mode_var.get() == "3D" and self.measuring_data_3d:
            for d in self.measuring_data_3d:
                px, py, z = self.camera.project(d['x'], d['y'], d['z'])
                if z > 0.2 and (event.x - px)**2 + (event.y - py)**2 < 100:
                    target_val = d['b_total']
                    break

        if target_val is not None:
            tx, ty = event.x + 15, event.y + 15
            txt = self.canvas.create_text(
                tx + 5, ty + 10, text=f"{target_val:.1f} uT", anchor="w",
                font=("Helvetica", 9, "bold"), fill=self.THEME["FG_MAIN"], tags="tooltip"
            )
            bbox = self.canvas.bbox(txt)
            bg = self.canvas.create_rectangle(
                bbox[0] - 4, bbox[1] - 2, bbox[2] + 4, bbox[3] + 2,
                fill="#ffffff", outline=self.THEME["GRID_BORDER"], tags="tooltip"
            )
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
            if d.get("count", 1) > 1:
                pos_text += f"（{d['count']}点平均）"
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

        h = 78
        center_x = 150
        max_val = max(abs(bx), abs(by), abs(bz), 1.0)
        scale = 100 / max_val

        labels = [("Bx", bx, "#ff3b30"), ("By", by, "#34c759"), ("Bz", bz, "#007aff")]
        for i, (name, val, color) in enumerate(labels):
            y = 14 + i * 22
            c.create_text(18, y, text=name, anchor="w", font=("Helvetica", 9, "bold"), fill=self.THEME["FG_MAIN"])
            c.create_text(44, y, text=f"{val:6.1f}", anchor="w", font=("Consolas", 9), fill=self.THEME["FG_MUTED"])

            bar_len = abs(val) * scale
            if val >= 0:
                c.create_rectangle(center_x, y - 6, center_x + bar_len, y + 6, fill=color, outline="")
            else:
                c.create_rectangle(center_x - bar_len, y - 6, center_x, y + 6, fill=color, outline="")

        c.create_line(center_x, 5, center_x, h - 5, fill=self.THEME["GRID_BORDER"], dash=(2, 2))

    def _load_file(self, file_path):
        try:
            self._parse_csv(file_path)
            self.file_label.configure(text=os.path.basename(file_path))
            self.selected_cell = (0, 0)
            self.selected_3d_index = None
            self.update_control_states()
            self.redraw()
        except Exception as e:
            messagebox.showerror("エラー", f"読込失敗: {e}")

    def load_csv_dialog(self):
        p = filedialog.askopenfilename(filetypes=[("CSV", "*.csv")])
        if p:
            self._load_file(p)


if __name__ == "__main__":
    app = UnifiedMagneticVisualizer()
    app.plot_field_lines()