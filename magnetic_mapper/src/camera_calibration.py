"""横撮影の校正。長さはm、奥行きの観測値はマーカー辺長の逆数 [1/px]。"""
import json
import math
import os


def fit_depth(near, far, origin, first, last):
    if not 0 < near < far or origin < 0 or not 0 < first < last:
        raise ValueError("近点・遠点の順とマーカーの向きを確認してください。")
    if last < first * 1.01:
        raise ValueError("辺長の変化が小さすぎます。近点と遠点を離してください。")
    scale = (far - near) / (last - first)
    return [scale, near - origin - scale * first]


def fit_plane(center, right, up, width, height):
    """実測した右・上の基底を逆変換し、倍率と画面内の傾きを補正する。"""
    x, z, depth = center
    if min(width, height) <= 0:
        raise ValueError("移動距離は正の値で指定してください。")
    if any(abs(point[2] / depth - 1) > 0.08 for point in (right, up)):
        raise ValueError("奥行きまたは傾きが変化しています。3点を同じ平面で測ってください。")
    a, b = right[0] - x, right[1] - z
    c, d = up[0] - x, up[1] - z
    det = a*d - b*c
    if a < 0.001 or d < 0.001 or det < 0.5 * math.hypot(a, b) * math.hypot(c, d):
        raise ValueError("原点から右、原点から上の順に十分離して測ってください。")
    return [x, z, width*d/det, -width*c/det, -height*b/det, height*a/det]


def apply_profile(profile, x, y, z, inverse_px):
    if 'depth' in profile:
        scale, offset = profile['depth']
        y = scale * inverse_px + offset
    if 'plane' in profile:
        x0, z0, a, b, c, d = profile['plane']
        dx, dz = x - x0, z - z0
        x, z = a*dx + b*dz, c*dx + d*dz
    return x, y, z


def load_profile(path, setup):
    if not os.path.isfile(path):
        return {}
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict) or data.get("setup") != setup:
        raise ValueError("保存時とカメラ・マーカー設定が異なります。再校正してください。")
    for key, size in (("depth", 2), ("plane", 6)):
        if key in data:
            values = data[key]
            if not (isinstance(values, list) and len(values) == size and
                    all(isinstance(v, (float, int)) and math.isfinite(v) for v in values)):
                raise ValueError(f"校正ファイルの {key} が不正です。")
    return data


def save_profile(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, allow_nan=False)
    os.replace(tmp, path)
