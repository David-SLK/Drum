"""
Mac 动作执行器（纯 Python 标准库，兼容 Python 3.9+）

支持的动作类型：
  - mac_volume_up / mac_volume_down / mac_mute  (macOS 音量控制)
  - media_play_pause / media_next / media_prev  (控制 Music / Spotify 播放，无打开时退回空格键)
  - ppt_next / ppt_prev                         (左右方向键翻页，适用于 Keynote / PPT / PDF)
  - mac_shortcut                                (调用 macOS 快捷指令: shortcuts run <name>)
  - open_app                                    (打开指定 App: open -a <name>)
  - open_url                                    (打开网址: open <url>)
  - http_webhook                                (发送 HTTP 请求，适配 Home Assistant / 智能家居网关)
  - none                                        (仅记录日志，不执行动作)

安全说明：所有系统命令均采用 list 参数 + shell=False 调用，并带 4 秒超时。
"""

from __future__ import annotations

import json
import subprocess
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, List

DEFAULT_ACTIONS: Dict[str, Dict[str, Any]] = {
    "SWIPE_RIGHT": {
        "type": "ppt_next",
        "label": "PPT 下一页 / 右方向键",
        "target": "",
    },
    "SWIPE_LEFT": {
        "type": "ppt_prev",
        "label": "PPT 上一页 / 左方向键",
        "target": "",
    },
    "FLICK_UP": {
        "type": "mac_volume_up",
        "label": "Mac 音量 +10",
        "step": 10,
    },
    "FLICK_DOWN": {
        "type": "mac_volume_down",
        "label": "Mac 音量 -10",
        "step": 10,
    },
    "TWIST_CW": {
        "type": "media_play_pause",
        "label": "播放 / 暂停音乐",
        "target": "",
    },
    "TWIST_CCW": {
        "type": "mac_mute",
        "label": "静音 / 取消静音",
        "target": "",
    },
    "COMBO_CROSS": {
        "type": "mac_mute",
        "label": "双手交叉大招：一键静音",
        "target": "",
    },
    "COMBO_SPREAD": {
        "type": "media_play_pause",
        "label": "双手拉开大招：播放/暂停",
        "target": "",
    },
    "COMBO_RAISE": {
        "type": "mac_volume_up",
        "label": "双手上举大招：音量 +15",
        "step": 15,
    },
}

VALID_ACTION_TYPES = {
    "mac_volume_up",
    "mac_volume_down",
    "mac_mute",
    "media_play_pause",
    "media_next",
    "media_prev",
    "ppt_next",
    "ppt_prev",
    "mac_shortcut",
    "open_app",
    "open_url",
    "http_webhook",
    "none",
}


class ActionRunner:
    def __init__(self, config_path: Path, dry_run: bool = False):
        self.config_path = Path(config_path)
        self._lock = threading.RLock()
        self.dry_run = bool(dry_run)
        self._last_knob_exec = 0.0
        self.actions: Dict[str, Dict[str, Any]] = {}
        self.load()

    def is_dry_run(self) -> bool:
        with self._lock:
            return self.dry_run

    def set_dry_run(self, dry_run: bool) -> None:
        with self._lock:
            self.dry_run = bool(dry_run)

    def get_actions_copy(self) -> Dict[str, Dict[str, Any]]:
        with self._lock:
            return json.loads(json.dumps(self.actions))

    def load(self) -> None:
        with self._lock:
            if not self.config_path.exists():
                self.actions = json.loads(json.dumps(DEFAULT_ACTIONS))
                self.save()
                return
            try:
                with self.config_path.open("r", encoding="utf-8") as fh:
                    loaded = json.load(fh)
                if isinstance(loaded, dict):
                    self.actions = loaded
                else:
                    self.actions = json.loads(json.dumps(DEFAULT_ACTIONS))
            except (OSError, json.JSONDecodeError):
                self.actions = json.loads(json.dumps(DEFAULT_ACTIONS))

    def save(self) -> None:
        with self._lock:
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            with self.config_path.open("w", encoding="utf-8") as fh:
                json.dump(self.actions, fh, ensure_ascii=False, indent=2)

    def update_actions(self, new_actions: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
        cleaned: Dict[str, Dict[str, Any]] = {}
        for gesture, cfg in new_actions.items():
            g = str(gesture).strip()
            if not g or not isinstance(cfg, dict):
                continue
            atype = str(cfg.get("type", "none")).strip()
            if atype not in VALID_ACTION_TYPES:
                atype = "none"
            entry: Dict[str, Any] = {
                "type": atype,
                "label": str(cfg.get("label", "")).strip() or atype,
            }
            if "target" in cfg:
                entry["target"] = str(cfg.get("target", "")).strip()
            if "step" in cfg:
                try:
                    entry["step"] = max(1, min(50, int(cfg["step"])))
                except (TypeError, ValueError):
                    entry["step"] = 10
            if atype == "http_webhook":
                entry["url"] = str(cfg.get("url", "")).strip()
                method = str(cfg.get("method", "POST")).upper().strip()
                entry["method"] = method if method in {"GET", "POST", "PUT"} else "POST"
                headers = cfg.get("headers")
                entry["headers"] = headers if isinstance(headers, dict) else {}
                entry["body"] = cfg.get("body", {})
            cleaned[g] = entry

        with self._lock:
            self.actions = cleaned
            self.save()
            return json.loads(json.dumps(self.actions))

    def _is_app_running(self, app_name: str) -> bool:
        try:
            proc = subprocess.run(
                ["pgrep", "-x", app_name],
                shell=False,
                capture_output=True,
                timeout=2,
            )
            return proc.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def _run_cmd(self, args: List[str], desc: str, dry_run: bool) -> Dict[str, Any]:
        if dry_run:
            return {
                "ok": True,
                "dry_run": True,
                "command": args,
                "message": f"[演练模式] 将执行：{desc}",
            }
        try:
            proc = subprocess.run(
                args,
                shell=False,
                capture_output=True,
                text=True,
                timeout=4,
            )
            if proc.returncode == 0:
                return {"ok": True, "dry_run": False, "message": f"已执行：{desc}"}
            err = (proc.stderr or proc.stdout or "").strip()
            hint = ""
            if "1002" in err or "not allowed to send keystrokes" in err.lower():
                hint = "（请到 系统设置 -> 隐私与安全性 -> 辅助功能 中授权终端/VS Code）"
            return {"ok": False, "dry_run": False, "message": f"执行失败：{err}{hint}"}
        except subprocess.TimeoutExpired:
            return {"ok": False, "dry_run": False, "message": f"执行超时：{desc}"}
        except OSError as exc:
            return {"ok": False, "dry_run": False, "message": f"无法运行命令：{exc}"}

    def _run_media_cmd(self, app_cmd: str, fallback_script: str, desc: str, dry_run: bool) -> Dict[str, Any]:
        if dry_run:
            return {
                "ok": True,
                "dry_run": True,
                "message": f"[演练模式] 将执行：{desc}（优先 Spotify/Music，未打开时发送按键）",
            }
        if self._is_app_running("Spotify"):
            return self._run_cmd(["osascript", "-e", f'tell application "Spotify" to {app_cmd}'], f"Spotify {desc}", False)
        if self._is_app_running("Music"):
            return self._run_cmd(["osascript", "-e", f'tell application "Music" to {app_cmd}'], f"Music {desc}", False)
        return self._run_cmd(["osascript", "-e", fallback_script], f"{desc}（通用按键）", False)

    def _run_webhook(self, cfg: Dict[str, Any], dry_run: bool) -> Dict[str, Any]:
        url = str(cfg.get("url", "")).strip()
        method = str(cfg.get("method", "POST")).upper().strip() or "POST"
        if not (url.startswith("http://") or url.startswith("https://")):
            return {"ok": False, "dry_run": dry_run, "message": "Webhook URL 必须以 http:// 或 https:// 开头"}

        headers = {"Content-Type": "application/json"}
        raw_headers = cfg.get("headers")
        if isinstance(raw_headers, dict):
            for k, v in raw_headers.items():
                headers[str(k)] = str(v)

        body_obj = cfg.get("body")
        data_bytes = None
        if method in {"POST", "PUT"} and body_obj not in (None, ""):
            if isinstance(body_obj, str):
                data_bytes = body_obj.encode("utf-8")
            else:
                data_bytes = json.dumps(body_obj, ensure_ascii=False).encode("utf-8")

        if dry_run:
            return {
                "ok": True,
                "dry_run": True,
                "message": f"[演练模式] 将发送 HTTP {method} -> {url}",
            }

        req = urllib.request.Request(url=url, data=data_bytes, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=4) as resp:
                return {"ok": True, "dry_run": False, "message": f"Webhook 成功 (HTTP {resp.status}) -> {url}"}
        except urllib.error.HTTPError as exc:
            return {"ok": False, "dry_run": False, "message": f"Webhook HTTP 错误 {exc.code}: {exc.reason}"}
        except urllib.error.URLError as exc:
            return {"ok": False, "dry_run": False, "message": f"Webhook 无法连接: {exc.reason}"}

    def _volume_script(self, delta: int) -> str:
        return (
            "set curVol to output volume of (get volume settings)\n"
            'if curVol is missing value then error "当前音频设备不支持系统音量调节"\n'
            f"set newVol to curVol + ({delta})\n"
            "if newVol > 100 then set newVol to 100\n"
            "if newVol < 0 then set newVol to 0\n"
            "set volume output volume newVol"
        )

    def execute_gesture(self, gesture: str) -> Dict[str, Any]:
        with self._lock:
            raw_cfg = self.actions.get(gesture)
            cfg = json.loads(json.dumps(raw_cfg)) if raw_cfg else None
            dry_run = self.dry_run

        if not cfg:
            return {
                "ok": True,
                "skipped": True,
                "dry_run": dry_run,
                "action_type": "unmapped",
                "message": f"手势「{gesture}」尚未绑定动作，可在下方映射表中添加",
            }

        atype = str(cfg.get("type", "none"))
        target = str(cfg.get("target", "")).strip()
        try:
            step = max(1, min(50, int(cfg.get("step", 10) or 10)))
        except (TypeError, ValueError):
            step = 10

        if atype == "none":
            result = {"ok": True, "dry_run": dry_run, "message": "已识别（当前设为无动作）"}
        elif atype == "mac_volume_up":
            result = self._run_cmd(["osascript", "-e", self._volume_script(step)], f"音量 +{step}", dry_run)
        elif atype == "mac_volume_down":
            result = self._run_cmd(["osascript", "-e", self._volume_script(-step)], f"音量 -{step}", dry_run)
        elif atype == "mac_mute":
            script = "set volume output muted not (output muted of (get volume settings))"
            result = self._run_cmd(["osascript", "-e", script], "切换静音", dry_run)
        elif atype == "media_play_pause":
            result = self._run_media_cmd(
                "playpause",
                'tell application "System Events" to keystroke space',
                "播放 / 暂停媒体",
                dry_run,
            )
        elif atype == "media_next":
            result = self._run_media_cmd(
                "next track",
                'tell application "System Events" to key code 124',
                "下一首 / 右键",
                dry_run,
            )
        elif atype == "media_prev":
            result = self._run_media_cmd(
                "previous track",
                'tell application "System Events" to key code 123',
                "上一首 / 左键",
                dry_run,
            )
        elif atype == "ppt_next":
            result = self._run_cmd(
                ["osascript", "-e", 'tell application "System Events" to key code 124'],
                "PPT 下一页 (右方向键)",
                dry_run,
            )
        elif atype == "ppt_prev":
            result = self._run_cmd(
                ["osascript", "-e", 'tell application "System Events" to key code 123'],
                "PPT 上一页 (左方向键)",
                dry_run,
            )
        elif atype == "mac_shortcut":
            if not target:
                result = {"ok": False, "dry_run": dry_run, "message": "请先填写 Mac 快捷指令名称"}
            else:
                result = self._run_cmd(["shortcuts", "run", target], f"运行快捷指令「{target}」", dry_run)
        elif atype == "open_app":
            if not target:
                result = {"ok": False, "dry_run": dry_run, "message": "请先填写 App 名称（如 Safari / Calculator）"}
            else:
                result = self._run_cmd(["open", "-a", target], f"打开应用「{target}」", dry_run)
        elif atype == "open_url":
            if not (target.startswith("http://") or target.startswith("https://")):
                result = {"ok": False, "dry_run": dry_run, "message": "网址必须以 http:// 或 https:// 开头"}
            else:
                result = self._run_cmd(["open", target], f"打开网址 {target}", dry_run)
        elif atype == "http_webhook":
            result = self._run_webhook(cfg, dry_run)
        else:
            result = {"ok": False, "dry_run": dry_run, "message": f"未知动作类型: {atype}"}

        result["action_type"] = atype
        result["label"] = cfg.get("label", atype)
        return result

    def execute_knob(self, delta_steps: int, target: str = "mac_volume") -> Dict[str, Any]:
        """连续体感旋钮：带 120ms 节流，丝滑调节 Mac 音量。"""
        delta_vol = max(-25, min(25, int(delta_steps) * 3))
        if delta_vol == 0:
            return {"ok": True, "skipped": True, "message": "旋钮变化量为 0"}

        with self._lock:
            now = time.time()
            dry_run = self.dry_run
            if now - self._last_knob_exec < 0.12:
                return {"ok": True, "skipped": True, "dry_run": dry_run, "message": "旋钮节流合并"}
            self._last_knob_exec = now

        desc = f"体感旋钮音量 {'+' if delta_vol > 0 else ''}{delta_vol}"
        if target == "mac_volume":
            return self._run_cmd(["osascript", "-e", self._volume_script(delta_vol)], desc, dry_run)
        return {"ok": True, "dry_run": dry_run, "message": desc}
