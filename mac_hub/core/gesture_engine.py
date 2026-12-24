"""
智能魔棒手势识别引擎（纯 Python 标准库，兼容 Python 3.9+）

包含两套识别方式：
1. 规则识别 (classify_rule_gesture)：无需训练，开箱即用识别 6 种基础挥动：
   SWIPE_RIGHT, SWIPE_LEFT, FLICK_UP, FLICK_DOWN, TWIST_CW, TWIST_CCW
2. 自定义咒语匹配 (DTWSpellEngine)：使用带 Sakoe-Chiba 带宽限制的 DTW 算法，
   只需挥动录制 3~5 次就能学会“画圆”、“闪电”、“三角形”等自定义咒语，
   并支持一键导出为 Edge Impulse 标准 CSV 数据集用于端侧 AI 训练。
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

G_TO_MS2 = 9.80665
RESAMPLE_LEN = 32
DTW_WINDOW = 6
DEFAULT_DTW_THRESHOLD = 1.0

RULE_GESTURES = [
    "SWIPE_RIGHT",
    "SWIPE_LEFT",
    "FLICK_UP",
    "FLICK_DOWN",
    "TWIST_CW",
    "TWIST_CCW",
]

GESTURE_LABELS_ZH = {
    "SWIPE_RIGHT": "向右挥 (SWIPE_RIGHT)",
    "SWIPE_LEFT": "向左挥 (SWIPE_LEFT)",
    "FLICK_UP": "向上挑 (FLICK_UP)",
    "FLICK_DOWN": "向下压 (FLICK_DOWN)",
    "TWIST_CW": "顺时针转腕 (TWIST_CW)",
    "TWIST_CCW": "逆时针转腕 (TWIST_CCW)",
    "COMBO_CROSS": "双手交叉大招 (COMBO_CROSS)",
    "COMBO_SPREAD": "双手拉开大招 (COMBO_SPREAD)",
    "COMBO_RAISE": "双手上举大招 (COMBO_RAISE)",
    "COMBO_DUAL": "双手组合技 (COMBO_DUAL)",
    "UNKNOWN": "未识别动作 (UNKNOWN)",
}


def detect_dual_combo(g_left: str, g_right: str) -> Optional[str]:
    """判定两根魔棒几乎同时（<= 850ms）挥出的双手组合大招。"""
    if not g_left or not g_right or g_left == "UNKNOWN" or g_right == "UNKNOWN":
        return None
    if g_left == "SWIPE_RIGHT" and g_right == "SWIPE_LEFT":
        return "COMBO_CROSS"
    if g_left == "SWIPE_LEFT" and g_right == "SWIPE_RIGHT":
        return "COMBO_SPREAD"
    if g_left == "FLICK_UP" and g_right == "FLICK_UP":
        return "COMBO_RAISE"
    return None


def _safe_float(val: Any, default: float = 0.0) -> float:
    try:
        v = float(val)
        return v if math.isfinite(v) else default
    except (TypeError, ValueError):
        return default


def _normalize_frame(frame: Dict[str, Any], idx: int) -> Dict[str, float]:
    return {
        "t_ms": _safe_float(frame.get("t_ms"), idx * 20.0),
        "ax": _safe_float(frame.get("ax"), 0.0),
        "ay": _safe_float(frame.get("ay"), 0.0),
        "az": _safe_float(frame.get("az"), 0.0),
        "gx": _safe_float(frame.get("gx"), 0.0),
        "gy": _safe_float(frame.get("gy"), 0.0),
        "gz": _safe_float(frame.get("gz"), 0.0),
    }


def classify_rule_gesture(raw_frames: List[Dict[str, Any]]) -> Dict[str, Any]:
    """根据按住按钮期间的角速度积分判断 6 种基础挥动方向。"""
    if len(raw_frames) < 5:
        return {
            "gesture": "UNKNOWN",
            "label": GESTURE_LABELS_ZH["UNKNOWN"],
            "method": "rule",
            "confidence": 0.0,
            "reason": "轨迹帧数太少（请按住按钮挥动至少 0.15 秒）",
            "stats": {},
        }

    frames = [_normalize_frame(f, i) for i, f in enumerate(raw_frames)]

    peak_gyro = 0.0
    int_gx = 0.0
    int_gy = 0.0
    int_gz = 0.0

    for i, f in enumerate(frames):
        mag = math.sqrt(f["gx"] ** 2 + f["gy"] ** 2 + f["gz"] ** 2)
        if mag > peak_gyro:
            peak_gyro = mag

        if i == 0:
            dt = 0.02
        else:
            dt = (f["t_ms"] - frames[i - 1]["t_ms"]) / 1000.0
            if dt <= 0.001 or dt > 0.2:
                dt = 0.02

        int_gx += f["gx"] * dt
        int_gy += f["gy"] * dt
        int_gz += f["gz"] * dt

    stats = {
        "frames": len(frames),
        "peak_gyro": round(peak_gyro, 1),
        "int_gx": round(int_gx, 1),
        "int_gy": round(int_gy, 1),
        "int_gz": round(int_gz, 1),
    }

    if peak_gyro < 65.0:
        return {
            "gesture": "UNKNOWN",
            "label": GESTURE_LABELS_ZH["UNKNOWN"],
            "method": "rule",
            "confidence": 0.0,
            "reason": "挥动幅度太小（峰值角速度 < 65°/s）",
            "stats": stats,
        }

    # 主轴选取：Z 轴=左右偏航挥动，Y 轴=上下俯仰挑压，X 轴=手腕旋转
    abs_x, abs_y, abs_z = abs(int_gx), abs(int_gy), abs(int_gz)
    total = abs_x + abs_y + abs_z + 1e-6
    dominant = max(abs_x, abs_y, abs_z)

    if dominant < 12.0:
        return {
            "gesture": "UNKNOWN",
            "label": GESTURE_LABELS_ZH["UNKNOWN"],
            "method": "rule",
            "confidence": 0.0,
            "reason": "净转动角度过小，无法区分方向",
            "stats": stats,
        }

    confidence = round(min(0.99, max(0.35, dominant / total)), 2)

    if abs_z >= abs_y and abs_z >= abs_x:
        gesture = "SWIPE_LEFT" if int_gz > 0 else "SWIPE_RIGHT"
    elif abs_y >= abs_x and abs_y >= abs_z:
        gesture = "FLICK_DOWN" if int_gy > 0 else "FLICK_UP"
    else:
        gesture = "TWIST_CW" if int_gx > 0 else "TWIST_CCW"

    return {
        "gesture": gesture,
        "label": GESTURE_LABELS_ZH[gesture],
        "method": "rule",
        "confidence": confidence,
        "stats": stats,
    }


def _resample_and_normalize(raw_frames: List[Dict[str, Any]], target_len: int = RESAMPLE_LEN) -> List[List[float]]:
    """将变长轨迹重采样为固定长度的 6 维归一化特征向量。"""
    frames = [_normalize_frame(f, i) for i, f in enumerate(raw_frames)]
    if not frames:
        return []

    raw_vecs = [
        [f["ax"], f["ay"], f["az"], f["gx"] / 250.0, f["gy"] / 250.0, f["gz"] / 250.0]
        for f in frames
    ]

    # 线性插值重采样到 target_len
    n = len(raw_vecs)
    if n == 1:
        resampled = [list(raw_vecs[0]) for _ in range(target_len)]
    else:
        resampled = []
        for i in range(target_len):
            pos = (i * (n - 1)) / (target_len - 1)
            lo = int(math.floor(pos))
            hi = min(n - 1, lo + 1)
            alpha = pos - lo
            vec = [
                raw_vecs[lo][d] * (1.0 - alpha) + raw_vecs[hi][d] * alpha
                for d in range(6)
            ]
            resampled.append(vec)

    # 逐维度去均值 + 整体范数归一化（增强对轻重/快慢变化的鲁棒性）
    means = [sum(v[d] for v in resampled) / target_len for d in range(6)]
    centered = [[v[d] - means[d] for d in range(6)] for v in resampled]
    var_sum = sum(val * val for v in centered for val in v)
    scale = math.sqrt(var_sum / max(1, target_len * 6))
    if scale < 1e-4:
        scale = 1.0

    return [[round(val / scale, 4) for val in v] for v in centered]


def _vec_dist(a: List[float], b: List[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def _dtw_distance(seq_a: List[List[float]], seq_b: List[List[float]], window: int = DTW_WINDOW) -> float:
    """带 Sakoe-Chiba 带宽限制的 DTW，返回每步平均欧氏距离。"""
    n = len(seq_a)
    m = len(seq_b)
    if n == 0 or m == 0:
        return float("inf")

    w = max(window, abs(n - m))
    inf = float("inf")
    dp = [[inf] * (m + 1) for _ in range(n + 1)]
    dp[0][0] = 0.0

    for i in range(1, n + 1):
        j_start = max(1, i - w)
        j_end = min(m, i + w)
        ai = seq_a[i - 1]
        for j in range(j_start, j_end + 1):
            cost = _vec_dist(ai, seq_b[j - 1])
            best_prev = min(dp[i - 1][j], dp[i][j - 1], dp[i - 1][j - 1])
            dp[i][j] = cost + best_prev

    return dp[n][m] / max(1, (n + m) * 0.5)


def _motion_energy(raw_frames: List[Dict[str, Any]]) -> float:
    peak = 0.0
    for i, f in enumerate(raw_frames):
        nf = _normalize_frame(f, i)
        mag = math.sqrt(nf["gx"] ** 2 + nf["gy"] ** 2 + nf["gz"] ** 2)
        if mag > peak:
            peak = mag
    return peak


def _safe_filename(name: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_\-\u4e00-\u9fa5]+", "_", name.strip())
    return cleaned.strip("_") or "spell"


class DTWSpellEngine:
    """管理自定义魔棒咒语模板（持久化到 spells.json）并执行 DTW 匹配。"""

    def __init__(self, spells_path: Path):
        self.spells_path = Path(spells_path)
        self._lock = threading.RLock()
        self.data: Dict[str, Any] = {"spells": {}}
        self.load()

    def load(self) -> None:
        with self._lock:
            if not self.spells_path.exists():
                self.data = {"spells": {}}
                self.save()
                return
            try:
                with self.spells_path.open("r", encoding="utf-8") as fh:
                    loaded = json.load(fh)
                if isinstance(loaded, dict) and isinstance(loaded.get("spells"), dict):
                    self.data = loaded
                else:
                    self.data = {"spells": {}}
            except (OSError, json.JSONDecodeError):
                self.data = {"spells": {}}

    def save(self) -> None:
        with self._lock:
            self.spells_path.parent.mkdir(parents=True, exist_ok=True)
            with self.spells_path.open("w", encoding="utf-8") as fh:
                json.dump(self.data, fh, ensure_ascii=False, indent=2)

    def add_sample(self, spell_name: str, raw_frames: List[Dict[str, Any]]) -> Tuple[bool, str, int]:
        name = spell_name.strip()
        if not name:
            return False, "咒语名称不能为空", 0
        if len(raw_frames) < 5:
            return False, "动作帧数太少（请按住按钮完整挥动）", 0
        if _motion_energy(raw_frames) < 50.0:
            return False, "挥动幅度太小，未保存样本", 0

        normalized_raw = [_normalize_frame(f, i) for i, f in enumerate(raw_frames)]
        feature_vec = _resample_and_normalize(normalized_raw)

        with self._lock:
            spells = self.data.setdefault("spells", {})
            samples = spells.setdefault(name, [])
            samples.append({"features": feature_vec, "raw": normalized_raw})
            self.save()
            count = len(samples)
        return True, f"已保存咒语「{name}」的第 {count} 个样本", count

    def delete_spell(self, spell_name: str) -> bool:
        with self._lock:
            spells = self.data.get("spells", {})
            if spell_name in spells:
                del spells[spell_name]
                self.save()
                return True
            return False

    def summary(self) -> List[Dict[str, Any]]:
        with self._lock:
            spells = self.data.get("spells", {})
            return [
                {"name": name, "samples": len(samples)}
                for name, samples in sorted(spells.items())
            ]

    def match(
        self,
        raw_frames: List[Dict[str, Any]],
        threshold: float = DEFAULT_DTW_THRESHOLD,
    ) -> Optional[Dict[str, Any]]:
        if len(raw_frames) < 5:
            return None
        if _motion_energy(raw_frames) < 60.0:
            return None

        with self._lock:
            spells = self.data.get("spells", {})
            if not spells:
                return None
            templates: List[Tuple[str, List[List[float]]]] = []
            for name, samples in spells.items():
                for sample in samples:
                    template = sample.get("features")
                    if template:
                        templates.append((name, template))

        if not templates:
            return None

        query_vec = _resample_and_normalize(raw_frames)
        best_name: Optional[str] = None
        best_dist = float("inf")

        for name, template in templates:
            dist = _dtw_distance(query_vec, template)
            if dist < best_dist:
                best_dist = dist
                best_name = name

        if best_name is not None and best_dist < threshold:
            confidence = round(max(0.35, min(0.99, 1.0 - (best_dist / (threshold * 2.2)))), 2)
            return {
                "gesture": best_name,
                "label": f"咒语：{best_name}",
                "method": "dtw",
                "distance": round(best_dist, 3),
                "confidence": confidence,
                "stats": {"frames": len(raw_frames), "dtw_distance": round(best_dist, 3)},
            }

        return None

    def recognize(
        self,
        raw_frames: List[Dict[str, Any]],
        threshold: float = DEFAULT_DTW_THRESHOLD,
    ) -> Dict[str, Any]:
        """优先尝试 DTW 自定义咒语匹配，否则回退到 6 种基础规则手势。"""
        dtw_hit = self.match(raw_frames, threshold=threshold)
        if dtw_hit is not None:
            return dtw_hit
        return classify_rule_gesture(raw_frames)

    def export_edge_impulse_csv(self, export_dir: Path) -> Dict[str, Any]:
        """导出为 Edge Impulse 上传格式 CSV (timestamp,accX,accY,accZ,gyroX,gyroY,gyroZ)。"""
        out_dir = Path(export_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        exported_files: List[str] = []

        with self._lock:
            # 清理旧的 CSV 导出文件，防止已删除的咒语残留
            for old_csv in out_dir.glob("*.csv"):
                try:
                    old_csv.unlink()
                except OSError:
                    pass

            for spell_name, samples in sorted(self.data.get("spells", {}).items()):
                safe_label = _safe_filename(spell_name)
                for idx, sample in enumerate(samples, start=1):
                    raw_frames = sample.get("raw") or []
                    if not raw_frames:
                        continue
                    file_path = out_dir / f"{safe_label}.{idx:02d}.csv"
                    t0 = _safe_float(raw_frames[0].get("t_ms"), 0.0)
                    with file_path.open("w", encoding="utf-8", newline="") as fh:
                        writer = csv.writer(fh)
                        writer.writerow(["timestamp", "accX", "accY", "accZ", "gyroX", "gyroY", "gyroZ"])
                        for i, f in enumerate(raw_frames):
                            t_ms = max(0, int(round(_safe_float(f.get("t_ms"), t0 + i * 20.0) - t0)))
                            ax = round(_safe_float(f.get("ax"), 0.0) * G_TO_MS2, 4)
                            ay = round(_safe_float(f.get("ay"), 0.0) * G_TO_MS2, 4)
                            az = round(_safe_float(f.get("az"), 0.0) * G_TO_MS2, 4)
                            gx = round(_safe_float(f.get("gx"), 0.0), 3)
                            gy = round(_safe_float(f.get("gy"), 0.0), 3)
                            gz = round(_safe_float(f.get("gz"), 0.0), 3)
                            writer.writerow([t_ms, ax, ay, az, gx, gy, gz])
                    exported_files.append(os.path.relpath(file_path, out_dir.parent.parent))

        count = len(exported_files)
        message = (
            "暂无已录制的自定义咒语，请先录制至少一个咒语样本再导出。"
            if count == 0
            else f"已导出 {count} 个 CSV 文件到 mac_hub/exports/edge_impulse/"
        )
        return {
            "count": count,
            "message": message,
            "export_dir": str(out_dir),
            "files": exported_files,
        }
