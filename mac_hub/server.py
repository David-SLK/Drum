#!/usr/bin/env python3
"""
AirDrum + Smart Wand + Melody V2 Mac 控制台后端（纯 Python 标准库，零依赖，兼容 Python 3.9+）

启动方式：
  python3 mac_hub/server.py
  python3 mac_hub/server.py --dry-run   # 演练模式：只记录动作不真正控制 Mac
  python3 mac_hub/server.py --midi      # 启动时自动开启 macOS 虚拟 MIDI（直连库乐队）

默认端口：
  - 网页控制台：http://127.0.0.1:8765
  - ESP32 UDP：0.0.0.0:4210
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import queue
import signal
import socket
import sys
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple
from urllib.parse import urlparse

BASE_DIR = Path(__file__).resolve().parent
CONFIG_DIR = BASE_DIR / "config"
WEB_INDEX = BASE_DIR / "web" / "index.html"
WEB_HEALTH = BASE_DIR / "web" / "health.html"
EXPORT_DIR = BASE_DIR / "exports" / "edge_impulse"

if str(BASE_DIR) not in sys.path:
    sys.path.insert(0, str(BASE_DIR))

from core.action_runner import ActionRunner
from core.gesture_engine import DTWSpellEngine, GESTURE_LABELS_ZH, detect_dual_combo
from core.link_monitor import IcmpPinger, LinkStats, SeqTracker, awdl_active, default_gateway
from core.midi_bridge import CoreMidiBridge


def detect_lan_ip() -> str:
    """自动获取本机局域网 IPv4 地址（失败时回退 127.0.0.1）。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("192.0.2.1", 80))
        ip = sock.getsockname()[0]
        if ip and not ip.startswith("127."):
            return ip
    except OSError:
        pass
    finally:
        sock.close()

    try:
        hostname = socket.gethostname()
        ip = socket.gethostbyname(hostname)
        if ip and not ip.startswith("127."):
            return ip
    except OSError:
        pass
    return "127.0.0.1"


# macOS <sys/socket.h>
SO_NET_SERVICE_TYPE = 0x1116
NET_SERVICE_TYPE_VO = 4


def local_ip_towards(peer_ip: str) -> str:
    """本机发往 peer 时实际使用的 IP。每次现查，Mac 换 Wi-Fi 后不会再把旧地址告诉棒子。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect((peer_ip, 9))
        return sock.getsockname()[0]
    except OSError:
        return detect_lan_ip()
    finally:
        sock.close()


class SSEBroker:
    """线程安全的 Server-Sent Events 广播器。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._clients: List["queue.Queue[Optional[str]]"] = []

    def subscribe(self) -> "queue.Queue[Optional[str]]":
        q: "queue.Queue[Optional[str]]" = queue.Queue(maxsize=250)
        with self._lock:
            self._clients.append(q)
        return q

    def unsubscribe(self, q: "queue.Queue[Optional[str]]") -> None:
        with self._lock:
            if q in self._clients:
                self._clients.remove(q)

    def broadcast(self, event_name: str, payload: Dict[str, Any]) -> None:
        msg = f"event: {event_name}\ndata: {json.dumps(payload, ensure_ascii=False)}\n\n"
        with self._lock:
            dead: List["queue.Queue[Optional[str]]"] = []
            for q in self._clients:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                if q in self._clients:
                    self._clients.remove(q)

    def close_all(self) -> None:
        with self._lock:
            for q in self._clients:
                try:
                    q.put_nowait(None)
                except queue.Full:
                    pass
            self._clients.clear()


def _default_stick(side: str) -> Dict[str, Any]:
    return {
        "side": side,
        "mode": "drum",
        "last_seen": 0.0,
        "ip": "",
        "port": 0,
        "yaw": 0.0,
        "pitch": 0.0,
        "roll": 0.0,
        "mag": "NONE",
        "mag_cal": False,
        "use_mag": False,
        "temp": 0.0,
        "alt": 0.0,
        "cfg": {
            "hit_gyro": 220,
            "hit_jerk": 0.90,
            "cooldown": 110,
            "use_mag": 0,
            "swap_pr": 0,
            "invert_hit": 0,
        },
    }


class HubState:
    def __init__(self, udp_port: int, http_port: int, dry_run: bool, enable_midi: bool = False) -> None:
        self.udp_port = udp_port
        self.http_port = http_port
        self.lan_ip = detect_lan_ip()
        self.broker = SSEBroker()
        self.spells = DTWSpellEngine(CONFIG_DIR / "spells.json")
        self.actions = ActionRunner(CONFIG_DIR / "actions.json", dry_run=dry_run)
        self.midi = CoreMidiBridge()
        if enable_midi:
            self.midi.enable()
        self.executor = ThreadPoolExecutor(max_workers=4, thread_name_prefix="wand-worker")

        self._udp_sock: Optional[socket.socket] = None
        self.lock = threading.Lock()
        self.sticks: Dict[str, Dict[str, Any]] = {
            "L": _default_stick("L"),
            "R": _default_stick("R"),
        }
        self.wand_buffers: Dict[str, List[Dict[str, Any]]] = {"L": [], "R": []}
        self.wand_cursor: Dict[str, List[float]] = {"L": [0.5, 0.5], "R": [0.5, 0.5]}
        self.last_trace_emit: Dict[str, float] = {"L": 0.0, "R": 0.0}
        self.recent_single_wand: Dict[str, Tuple[str, float]] = {}
        self.recording: Dict[str, Any] = {"active": False, "spell_name": "", "added": 0}
        self.recent_wand_logs: List[Dict[str, Any]] = []

        # 网络健康
        self.started_at = time.time()
        self.net_events: Deque[Dict[str, Any]] = deque(maxlen=60)
        self.wifi_stats: Dict[str, LinkStats] = {"L": LinkStats(), "R": LinkStats()}
        self.seq: Dict[str, SeqTracker] = {"L": SeqTracker(), "R": SeqTracker()}
        self.net_info: Dict[str, Dict[str, Any]] = {"L": {}, "R": {}}
        self.last_wifi_rx: Dict[str, float] = {"L": 0.0, "R": 0.0}
        self.msg_times: Dict[str, Deque[float]] = {"L": deque(maxlen=2000), "R": deque(maxlen=2000)}
        self.link_up: Dict[str, bool] = {"L": False, "R": False}
        self.gateway: Optional[str] = None
        self.router = IcmpPinger(lambda: self.gateway)
        # 旧固件不会应答 UDP 心跳，用系统 ping 代替
        self.icmp = {s: IcmpPinger(lambda s=s: self._icmp_target(s)) for s in ("L", "R")}
        self.awdl = False
        self._stop = threading.Event()

    # ---------------- 网络健康 ----------------
    def start_monitoring(self) -> None:
        self.router.start()
        for p in self.icmp.values():
            p.start()
        threading.Thread(target=self._wifi_ping_loop, name="wifi-ping", daemon=True).start()
        threading.Thread(target=self._net_watch_loop, name="net-watch", daemon=True).start()

    def log_net_event(self, side: str, text: str, level: str) -> None:
        self.net_events.appendleft({"ts": time.time(), "s": side, "text": text, "level": level})

    def _new_firmware(self, side: str) -> bool:
        return bool(self.net_info[side])

    def _icmp_target(self, side: str) -> Optional[str]:
        if self._new_firmware(side) or time.time() - self.last_wifi_rx[side] > 30.0:
            return None
        return self.sticks[side]["ip"] or None

    def _wifi_ping_loop(self) -> None:
        while not self._stop.wait(0.2):
            sock = self._udp_sock
            for side in ("L", "R"):
                info = self.sticks[side]
                # 只 ping 会应答的 V2.2 固件；心跳同时告诉棒子“Hub 还在”
                if not sock or not info["ip"] or not self._new_firmware(side):
                    continue
                if time.time() - self.last_wifi_rx[side] > 30.0:
                    continue
                stats = self.wifi_stats[side]
                raw = json.dumps({"cmd": "ping", "n": stats.next_ping()}).encode("utf-8")
                try:
                    sock.sendto(raw, (info["ip"], info["port"]))
                except OSError:
                    pass
                stats.expire()

    def _net_watch_loop(self) -> None:
        tick = 0
        while not self._stop.is_set():
            if tick % 10 == 0:
                self.gateway = default_gateway()
                self.awdl = awdl_active()
                ip = detect_lan_ip()
                if ip != self.lan_ip:
                    self.log_net_event("", f"Mac 的 IP 变了：{self.lan_ip} → {ip}", "warn")
                    self.lan_ip = ip
            tick += 1
            for side in ("L", "R"):
                up = self.is_receiving(side)
                if up != self.link_up[side]:
                    self.link_up[side] = up
                    self.log_net_event(side, "已上线" if up else "连接丢失", "good" if up else "bad")
            self._stop.wait(0.5)

    def is_receiving(self, side: str) -> bool:
        return time.time() - self.last_wifi_rx[side] < 1.5

    def health(self) -> Dict[str, Any]:
        now = time.time()
        sticks: Dict[str, Any] = {}
        for side in ("L", "R"):
            new_fw = self._new_firmware(side)
            wifi = self.wifi_stats[side] if new_fw else self.icmp[side].stats
            times = list(self.msg_times[side])
            with self.lock:
                info = dict(self.sticks[side])
            sticks[side] = {
                "online": self.is_receiving(side),
                "last_seen_s": round(now - info["last_seen"], 2) if info["last_seen"] else None,
                "new_firmware": new_fw,
                "mode": info["mode"],
                "msg_rate": round(sum(t > now - 5.0 for t in times) / 5.0, 1),
                "msg_loss_pct": self.seq[side].loss_pct(),
                "reboots": self.seq[side].reboots,
                "net": dict(self.net_info[side]),
                "ip": info["ip"],
                "reachable": now - wifi.last_ok < 1.5,
                "stats": wifi.summary(),
                "history": wifi.history(now),
            }
        return {
            "now": now,
            "uptime_s": round(now - self.started_at),
            "lan_ip": self.lan_ip,
            "awdl": self.awdl,
            "router": {"ip": self.gateway, "stats": self.router.stats.summary(), "history": self.router.stats.history(now)},
            "sticks": sticks,
            "events": list(self.net_events)[:30],
        }

    def attach_udp_socket(self, sock: socket.socket) -> None:
        self._udp_sock = sock

    def close(self) -> None:
        self._stop.set()
        self.router.close()
        for p in self.icmp.values():
            p.close()
        self.broker.close_all()
        self.midi.close()
        self.executor.shutdown(wait=False)

    def send_to_stick(self, side: str, payload: Dict[str, Any]) -> List[str]:
        """向指定棒子 ('L' / 'R' / 'ALL') 下发 JSON 指令（UDP）。"""
        targets: List[Tuple[str, str, int]] = []
        side_up = side.upper()
        sides = [s for s in (["L", "R"] if side_up == "ALL" else [side_up]) if s in ("L", "R")]
        with self.lock:
            for s in sides:
                info = self.sticks.get(s)
                if info and info.get("ip") and info.get("port"):
                    targets.append((s, str(info["ip"]), int(info["port"])))

        sent_to: List[str] = []
        sock = self._udp_sock
        if not sock:
            return sent_to
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        for s, ip, port in targets:
            try:
                sock.sendto(raw, (ip, port))
                sent_to.append(s)
            except OSError:
                pass
        return sent_to

    def snapshot(self) -> Dict[str, Any]:
        now = time.time()
        with self.lock:
            sticks_out = {}
            for side, info in self.sticks.items():
                sticks_out[side] = {
                    **info,
                    "online": (now - info["last_seen"]) < 6.0 if info["last_seen"] > 0 else False,
                }
            rec = dict(self.recording)
            logs = list(self.recent_wand_logs[-25:])
        return {
            "lan_ip": self.lan_ip,
            "udp_port": self.udp_port,
            "http_port": self.http_port,
            "dry_run": self.actions.is_dry_run(),
            "midi": self.midi.status(),
            "sticks": sticks_out,
            "actions": self.actions.get_actions_copy(),
            "spells": self.spells.summary(),
            "recording": rec,
            "recent_wand_logs": logs,
        }

    def _touch_stick(
        self,
        side: str,
        addr_ip: str = "",
        addr_port: int = 0,
        mode: Optional[str] = None,
    ) -> None:
        if side not in ("L", "R"):
            return
        with self.lock:
            info = self.sticks[side]
            info["last_seen"] = time.time()
            if addr_ip:
                info["ip"] = addr_ip
            if addr_port > 0:
                info["port"] = addr_port
            if mode in ("drum", "wand", "melody"):
                info["mode"] = mode

    def _update_stick_telemetry(self, side: str, msg: Dict[str, Any]) -> None:
        with self.lock:
            info = self.sticks[side]
            if "mag" in msg:
                info["mag"] = str(msg["mag"])
            if "mag_cal" in msg:
                info["mag_cal"] = bool(msg["mag_cal"])
            if "use_mag" in msg:
                info["use_mag"] = bool(msg["use_mag"])
            if "temp" in msg:
                info["temp"] = msg["temp"]
            if "alt" in msg:
                info["alt"] = msg["alt"]
            if isinstance(msg.get("cfg"), dict):
                info["cfg"] = {**info.get("cfg", {}), **msg["cfg"]}

    def _append_wand_log(self, entry: Dict[str, Any]) -> None:
        with self.lock:
            self.recent_wand_logs.append(entry)
            if len(self.recent_wand_logs) > 50:
                self.recent_wand_logs = self.recent_wand_logs[-50:]

    def handle_udp_packet(self, msg: Dict[str, Any], addr: Tuple[str, int]) -> None:
        addr_ip, addr_port = addr
        t = msg.get("t")
        side = str(msg.get("s", "R")).upper()
        if side not in ("L", "R"):
            side = "R"

        if addr_ip:
            self.last_wifi_rx[side] = time.time()
        if t == "pong":
            self.wifi_stats[side].pong(int(msg.get("n", -1)))
            return
        if not self.seq[side].accept(msg):
            # 补发的重复包：只更新在线时间，不重复触发
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port)
            return
        self.msg_times[side].append(time.time())

        if t == "net":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port)
            prev = self.net_info[side]
            if prev and msg.get("drops", 0) > prev.get("drops", 0):
                self.log_net_event(side, f"棒子的 Wi-Fi 掉线过（原因码 {msg.get('reason')}），已重连", "warn")
            self.net_info[side] = {k: v for k, v in msg.items() if k not in ("t", "s", "q", "b")}
            return

        if t == "discover":
            mode = msg.get("m") if msg.get("m") in ("drum", "wand", "melody") else "drum"
            with self.lock:
                was_online = time.time() - self.sticks[side]["last_seen"] < 6.0
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode=mode)
            ack = {"t": "discover_ack", "ip": local_ip_towards(addr_ip), "port": self.udp_port}
            if self._udp_sock:
                try:
                    self._udp_sock.sendto(json.dumps(ack).encode("utf-8"), addr)
                except OSError:
                    pass
            if not was_online:
                self.broker.broadcast("hello", {"s": side, "m": mode, "ip": addr_ip, "fw": ""})

        elif t == "hello":
            mode = msg.get("m") if msg.get("m") in ("drum", "wand", "melody") else "drum"
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode=mode)
            self._update_stick_telemetry(side, msg)
            with self.lock:
                snap = dict(self.sticks[side])
            self.broker.broadcast("hello", {"s": side, "m": mode, "ip": addr_ip, "fw": msg.get("fw", ""), "stick": snap})

        elif t == "cfg_ack":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port)
            self._update_stick_telemetry(side, msg)
            with self.lock:
                cfg_out = dict(self.sticks[side].get("cfg", {}))
            self.broker.broadcast("stick_cfg", {"s": side, "cfg": cfg_out})

        elif t == "mag_cal":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port)
            self._update_stick_telemetry(side, msg)
            self.broker.broadcast(
                "mag_cal",
                {
                    "s": side,
                    "pct": int(msg.get("pct", 0)),
                    "done": bool(msg.get("done", 0)),
                    "mag_cal": bool(msg.get("mag_cal", 0)),
                },
            )

        elif t == "mode":
            mode = msg.get("m") if msg.get("m") in ("drum", "wand", "melody") else "drum"
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode=mode)
            self.broker.broadcast("mode", {"s": side, "m": mode})

        elif t == "cal":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port)
            self.broker.broadcast("cal", {"s": side})

        elif t == "pose":
            mode = msg.get("m") if msg.get("m") in ("drum", "wand", "melody") else None
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode=mode)
            self._update_stick_telemetry(side, msg)
            yaw = msg.get("yaw", 0.0)
            pitch = msg.get("pitch", 0.0)
            roll = msg.get("roll", 0.0)
            with self.lock:
                info = self.sticks[side]
                info["yaw"] = yaw
                info["pitch"] = pitch
                info["roll"] = roll
                resolved_mode = mode or info["mode"]
                pose_evt = {
                    "s": side,
                    "yaw": yaw,
                    "pitch": pitch,
                    "roll": roll,
                    "m": resolved_mode,
                    "temp": info.get("temp", 0.0),
                    "alt": info.get("alt", 0.0),
                    "mag": info.get("mag", "NONE"),
                    "mag_cal": info.get("mag_cal", False),
                    "use_mag": info.get("use_mag", False),
                }
            self.broker.broadcast("pose", pose_evt)

        elif t == "hit":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="drum")
            zone = str(msg.get("zone", "snare"))
            vel = max(1, min(127, int(msg.get("vel", 100))))
            hit_evt = {
                "s": side,
                "zone": zone,
                "vel": vel,
                "yaw": msg.get("yaw", 0.0),
                "pitch": msg.get("pitch", 0.0),
                "jerk": msg.get("jerk", 0.0),
                "ts": int(time.time() * 1000),
            }
            self.broker.broadcast("hit", hit_evt)
            if self.midi.status()["enabled"]:
                self.midi.send_drum_hit(zone, vel)

        elif t == "knob":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="wand")
            delta = int(msg.get("delta", 0))
            roll = float(msg.get("roll", 0.0))
            if delta != 0:
                self.broker.broadcast("knob", {"s": side, "delta": delta, "roll": roll})
                self.executor.submit(self._process_knob, side, delta)

        elif t == "mel":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="melody")
            self.broker.broadcast(
                "melody",
                {
                    "s": side,
                    "pitch": float(msg.get("pitch", 0.0)),
                    "roll": float(msg.get("roll", 0.0)),
                    "btn": int(msg.get("btn", 0)),
                    "alt": float(msg.get("alt", 0.0)),
                },
            )

        elif t == "ws":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="wand")
            with self.lock:
                self.wand_buffers[side] = []
                self.wand_cursor[side] = [0.5, 0.5]
            self.broker.broadcast("wand_start", {"s": side})

        elif t == "wc":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="wand")
            with self.lock:
                self.wand_buffers[side] = []
            self.broker.broadcast("wand_cancel", {"s": side})

        elif t == "wf":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="wand")
            emit_trace = None
            now_t = time.time()
            with self.lock:
                buf = self.wand_buffers[side]
                if len(buf) < 200:
                    buf.append(msg)
                # 生成实时发光轨迹坐标（约 25Hz 节流）
                try:
                    gz = float(msg.get("gz", 0.0))
                    gy = float(msg.get("gy", 0.0))
                except (TypeError, ValueError):
                    gz, gy = 0.0, 0.0
                cx, cy = self.wand_cursor[side]
                cx = max(0.05, min(0.95, cx - gz * 0.00018))
                cy = max(0.05, min(0.95, cy + gy * 0.00018))
                self.wand_cursor[side] = [cx, cy]
                if now_t - self.last_trace_emit[side] >= 0.038:
                    self.last_trace_emit[side] = now_t
                    emit_trace = {"s": side, "x": round(cx, 3), "y": round(cy, 3)}
            if emit_trace:
                self.broker.broadcast("wand_trace", emit_trace)

        elif t == "we":
            self._touch_stick(side, addr_ip=addr_ip, addr_port=addr_port, mode="wand")
            with self.lock:
                frames = list(self.wand_buffers[side])
                self.wand_buffers[side] = []
                rec_active = self.recording["active"]
                rec_name = self.recording["spell_name"]

            if rec_active and rec_name:
                self.executor.submit(self._process_record_sample, side, rec_name, frames)
            else:
                self.executor.submit(self._process_wand_gesture, side, frames)

    def _process_knob(self, side: str, delta: int) -> None:
        res = self.actions.execute_knob(delta)
        if not res.get("skipped"):
            self.broker.broadcast("knob_result", {"s": side, "delta": delta, "action": res})

    def _process_record_sample(self, side: str, rec_name: str, frames: List[Dict[str, Any]]) -> None:
        ok, message, count = self.spells.add_sample(rec_name, frames)
        with self.lock:
            if ok and self.recording["active"] and self.recording["spell_name"] == rec_name:
                self.recording["added"] += 1
            added = self.recording["added"]
        payload = {
            "s": side,
            "ok": ok,
            "spell_name": rec_name,
            "samples": count,
            "added": added,
            "message": message,
            "spells": self.spells.summary(),
        }
        self.broker.broadcast("record_sample", payload)

    def _process_wand_gesture(self, side: str, frames: List[Dict[str, Any]]) -> None:
        result = self.spells.recognize(frames)
        gesture = result["gesture"]
        now_t = time.time()

        # 双手组合大招检测（左右棒 800ms 内相继完成手势）
        combo_name: Optional[str] = None
        if gesture != "UNKNOWN":
            other = "R" if side == "L" else "L"
            with self.lock:
                self.recent_single_wand[side] = (gesture, now_t)
                other_entry = self.recent_single_wand.get(other)
                if other_entry and (now_t - other_entry[1]) <= 0.85:
                    g_l = gesture if side == "L" else other_entry[0]
                    g_r = gesture if side == "R" else other_entry[0]
                    combo_name = detect_dual_combo(g_l, g_r)
                    if combo_name:
                        self.recent_single_wand.pop("L", None)
                        self.recent_single_wand.pop("R", None)

        if combo_name:
            action_res = self.actions.execute_gesture(combo_name)
            log_entry = {
                "s": "L+R",
                "ts": int(now_t * 1000),
                "gesture": combo_name,
                "label": GESTURE_LABELS_ZH.get(combo_name, combo_name),
                "method": "combo",
                "confidence": 0.99,
                "action": action_res,
            }
            self._append_wand_log(log_entry)
            self.broker.broadcast("wand_result", log_entry)
            return

        if gesture != "UNKNOWN":
            action_res = self.actions.execute_gesture(gesture)
        else:
            action_res = {"ok": False, "skipped": True, "message": result.get("reason", "未识别动作")}
        log_entry = {
            "s": side,
            "ts": int(now_t * 1000),
            **result,
            "action": action_res,
        }
        self._append_wand_log(log_entry)
        self.broker.broadcast("wand_result", log_entry)

    def trigger_simulated_gesture(self, gesture: str) -> Dict[str, Any]:
        action_res = self.actions.execute_gesture(gesture)
        log_entry = {
            "s": "SIM",
            "ts": int(time.time() * 1000),
            "gesture": gesture,
            "label": GESTURE_LABELS_ZH.get(gesture, f"模拟触发：{gesture}"),
            "method": "combo" if gesture.startswith("COMBO_") else "simulate",
            "confidence": 1.0,
            "action": action_res,
        }
        self._append_wand_log(log_entry)
        self.broker.broadcast("wand_result", log_entry)
        return log_entry


def make_handler(hub: HubState):
    class HubHTTPHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, data: Dict[str, Any], status: int = HTTPStatus.OK) -> None:
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> Dict[str, Any]:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = 0
            if length <= 0 or length > 2_000_000:
                return {}
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw.decode("utf-8"))
                return data if isinstance(data, dict) else {}
            except (UnicodeDecodeError, json.JSONDecodeError):
                return {}

        def do_GET(self) -> None:
            path = urlparse(self.path).path

            if path in ("/", "/index.html", "/health"):
                page = WEB_HEALTH if path == "/health" else WEB_INDEX
                if not page.exists():
                    self._send_json({"error": f"web/{page.name} not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                html = page.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return

            if path == "/api/health":
                self._send_json(hub.health())
                return

            if path == "/api/state":
                self._send_json(hub.snapshot())
                return

            if path == "/events":
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()

                sub = hub.broker.subscribe()
                try:
                    init_msg = f"event: state\ndata: {json.dumps(hub.snapshot(), ensure_ascii=False)}\n\n"
                    self.wfile.write(init_msg.encode("utf-8"))
                    self.wfile.flush()

                    while True:
                        try:
                            chunk = sub.get(timeout=15.0)
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                            continue
                        if chunk is None:
                            break
                        self.wfile.write(chunk.encode("utf-8"))
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    hub.broker.unsubscribe(sub)
                return

            self._send_json({"error": "Not found"}, status=HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            body = self._read_json_body()

            if path == "/api/actions":
                raw_actions = body.get("actions")
                if not isinstance(raw_actions, dict):
                    self._send_json({"ok": False, "error": "actions 必须为对象"}, status=HTTPStatus.BAD_REQUEST)
                    return
                updated = hub.actions.update_actions(raw_actions)
                hub.broker.broadcast("actions_updated", {"actions": updated})
                self._send_json({"ok": True, "actions": updated})
                return

            if path == "/api/dry_run":
                dry = bool(body.get("dry_run", False))
                hub.actions.set_dry_run(dry)
                hub.broker.broadcast("dry_run", {"dry_run": dry})
                self._send_json({"ok": True, "dry_run": dry})
                return

            if path == "/api/midi":
                enabled = bool(body.get("enabled", False))
                st = hub.midi.enable() if enabled else hub.midi.disable()
                hub.broker.broadcast("midi_state", st)
                self._send_json({"ok": (st["enabled"] == enabled), "midi": st})
                return

            if path == "/api/midi/note":
                if "zone" in body:
                    ok = hub.midi.send_drum_hit(str(body.get("zone", "snare")), int(body.get("vel", 100)))
                    self._send_json({"ok": ok})
                elif "stop" in body and body["stop"]:
                    hub.midi.stop_melody_note()
                    self._send_json({"ok": True})
                else:
                    note = int(body.get("midi_note", 60))
                    vel = int(body.get("vel", 96))
                    ok = hub.midi.send_melody_note(note, vel)
                    self._send_json({"ok": ok})
                return

            if path == "/api/stick/config":
                side = str(body.get("side", "ALL")).upper()
                cfg = body.get("cfg")
                if not isinstance(cfg, dict):
                    self._send_json({"ok": False, "error": "cfg 必须为对象"}, status=HTTPStatus.BAD_REQUEST)
                    return
                payload = {"cmd": "cfg", **cfg}
                sent = hub.send_to_stick(side, payload)
                with hub.lock:
                    for s in (["L", "R"] if side == "ALL" else ([side] if side in ("L", "R") else [])):
                        hub.sticks[s]["cfg"] = {**hub.sticks[s].get("cfg", {}), **cfg}
                self._send_json({"ok": True, "sent_to": sent, "payload": payload})
                return

            if path == "/api/stick/command":
                side = str(body.get("side", "ALL")).upper()
                cmd = str(body.get("cmd", "")).strip()
                if cmd not in ("cal_yaw", "cal_mag", "mode"):
                    self._send_json({"ok": False, "error": "不支持的指令"}, status=HTTPStatus.BAD_REQUEST)
                    return
                payload: Dict[str, Any] = {"cmd": cmd}
                if cmd == "mode":
                    m = str(body.get("m", "drum"))
                    payload["m"] = m if m in ("drum", "wand", "melody") else "drum"
                sent = hub.send_to_stick(side, payload)
                self._send_json({"ok": True, "sent_to": sent, "payload": payload})
                return

            if path == "/api/record/start":
                spell_name = str(body.get("spell_name", "")).strip()
                if not spell_name:
                    self._send_json({"ok": False, "error": "请先输入咒语名称"}, status=HTTPStatus.BAD_REQUEST)
                    return
                with hub.lock:
                    hub.recording = {"active": True, "spell_name": spell_name, "added": 0}
                    rec = dict(hub.recording)
                hub.broker.broadcast("record_state", rec)
                self._send_json({"ok": True, "recording": rec})
                return

            if path == "/api/record/stop":
                with hub.lock:
                    hub.recording = {"active": False, "spell_name": "", "added": 0}
                    rec = dict(hub.recording)
                hub.broker.broadcast("record_state", rec)
                self._send_json({"ok": True, "recording": rec, "spells": hub.spells.summary()})
                return

            if path == "/api/spells/delete":
                spell_name = str(body.get("spell_name", "")).strip()
                deleted = hub.spells.delete_spell(spell_name)
                summary = hub.spells.summary()
                hub.broker.broadcast("spells_updated", {"spells": summary})
                self._send_json({"ok": deleted, "spells": summary})
                return

            if path == "/api/export/edge_impulse":
                res = hub.spells.export_edge_impulse_csv(EXPORT_DIR)
                self._send_json({"ok": True, **res})
                return

            if path == "/api/simulate/hit":
                zone = str(body.get("zone", "snare"))
                vel = max(1, min(127, int(body.get("vel", 105))))
                side = str(body.get("s", "R")).upper()
                evt = {
                    "s": side if side in ("L", "R") else "R",
                    "zone": zone,
                    "vel": vel,
                    "yaw": 0.0,
                    "pitch": 0.0,
                    "ts": int(time.time() * 1000),
                }
                hub.broker.broadcast("hit", evt)
                if hub.midi.status()["enabled"]:
                    hub.midi.send_drum_hit(zone, vel)
                self._send_json({"ok": True, "hit": evt})
                return

            if path == "/api/simulate/knob":
                delta = int(body.get("delta", 2))
                hub.broker.broadcast("knob", {"s": "SIM", "delta": delta, "roll": 0.0})
                res = hub.actions.execute_knob(delta)
                hub.broker.broadcast("knob_result", {"s": "SIM", "delta": delta, "action": res})
                self._send_json({"ok": True, "result": res})
                return

            if path == "/api/simulate/gesture":
                gesture = str(body.get("gesture", "")).strip()
                if not gesture:
                    self._send_json({"ok": False, "error": "缺少 gesture 参数"}, status=HTTPStatus.BAD_REQUEST)
                    return
                res = hub.trigger_simulated_gesture(gesture)
                self._send_json({"ok": True, "result": res})
                return

            self._send_json({"error": "Not found"}, status=HTTPStatus.NOT_FOUND)

    return HubHTTPHandler


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def udp_listener_loop(hub: HubState, stop_event: threading.Event, udp_port: int) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        # 语音级优先：让 Mac 和路由器优先发送给棒子的包
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xC0)
        sock.setsockopt(socket.SOL_SOCKET, SO_NET_SERVICE_TYPE, NET_SERVICE_TYPE_VO)
    except OSError:
        pass
    sock.bind(("0.0.0.0", udp_port))
    sock.settimeout(0.5)
    hub.attach_udp_socket(sock)
    try:
        while not stop_event.is_set():
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(msg, dict):
                hub.handle_udp_packet(msg, addr)
    finally:
        sock.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="AirDrum + Smart Wand + Melody V2 Mac 控制台")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP 监听地址 (默认 127.0.0.1)")
    parser.add_argument("--http-port", type=int, default=8765, help="网页控制台端口 (默认 8765)")
    parser.add_argument("--udp-port", type=int, default=4210, help="ESP32 UDP 接收端口 (默认 4210)")
    parser.add_argument("--dry-run", action="store_true", help="演练模式：只记录动作不真正控制 Mac")
    parser.add_argument("--midi", action="store_true", help="启动时自动开启库乐队虚拟 MIDI 端口")
    args = parser.parse_args()

    hub = HubState(
        udp_port=args.udp_port,
        http_port=args.http_port,
        dry_run=args.dry_run,
        enable_midi=args.midi,
    )
    stop_event = threading.Event()
    sys.setswitchinterval(0.0005)  # 默认 5ms 的线程切换间隔会给心跳/击打带来额外延迟

    udp_thread = threading.Thread(
        target=udp_listener_loop,
        args=(hub, stop_event, args.udp_port),
        daemon=True,
    )
    udp_thread.start()
    hub.start_monitoring()

    httpd = ReusableThreadingHTTPServer((args.host, args.http_port), make_handler(hub))

    def _shutdown(signum: int, frame: Any) -> None:
        if not stop_event.is_set():
            print("\n正在优雅关闭 Mac Hub...")
            stop_event.set()
            hub.close()
            threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    midi_st = hub.midi.status()
    print("============================================================")
    print("  AirDrum + Smart Wand + Melody V2 Mac 控制台已启动！")
    print(f"  网页控制台 : http://{args.host}:{args.http_port}")
    print(f"  网络健康   : http://{args.host}:{args.http_port}/health")
    print(f"  本机局域网IP: {hub.lan_ip}   （V2 固件会自动发现，无需手填！）")
    print(f"  UDP 监听   : 0.0.0.0:{args.udp_port}")
    print(f"  虚拟 MIDI  : {'已开启 (' + midi_st['port_name'] + ')' if midi_st['enabled'] else '未开启 (可在网页右上角一键开关)'}")
    print(f"  演练模式   : {'开启 (不会真实修改音量/按键)' if args.dry_run else '关闭 (真实控制 Mac)'}")
    print("  按 Ctrl+C 退出")
    print("============================================================")

    try:
        httpd.serve_forever()
    finally:
        stop_event.set()
        hub.close()
        httpd.server_close()


if __name__ == "__main__":
    main()
