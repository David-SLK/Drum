"""Wi-Fi 网络健康统计。纯标准库，按 macOS 的命令行工具编写。

- LinkStats   : 到一个目标的心跳往返延迟、丢包、按秒历史
- SeqTracker  : 按序号去重（Wi-Fi 下关键事件会补发），并统计真实数据丢包
- IcmpPinger  : 系统 ping，用于路由器，以及还没刷 V2.2 固件的棒子
"""

from __future__ import annotations

import re
import subprocess
import threading
import time
from collections import OrderedDict, deque
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

PING_TIMEOUT_S = 1.0
HISTORY_S = 120


def _pct(sorted_vals: List[float], p: float) -> float:
    return sorted_vals[min(len(sorted_vals) - 1, int(len(sorted_vals) * p))]


class LinkStats:
    """心跳往返延迟（毫秒）。每个心跳的结果要么是 RTT，要么是 None（超时 = 丢失）。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pending: "OrderedDict[int, float]" = OrderedDict()
        self._results: Deque[Tuple[float, Optional[float]]] = deque(maxlen=HISTORY_S * 12)
        self._seq = 0
        self.last_ok = 0.0

    def next_ping(self) -> int:
        with self._lock:
            self._seq = (self._seq + 1) % 1_000_000
            self._pending[self._seq] = time.perf_counter()
            return self._seq

    def pong(self, n: int) -> None:
        t = time.perf_counter()
        with self._lock:
            sent = self._pending.pop(n, None)
            if sent is not None:
                self._add((t - sent) * 1000.0)

    def add_result(self, rtt_ms: Optional[float]) -> None:
        with self._lock:
            self._add(rtt_ms)

    def _add(self, rtt_ms: Optional[float]) -> None:
        now = time.time()
        self._results.append((now, rtt_ms))
        if rtt_ms is not None:
            self.last_ok = now

    def expire(self) -> None:
        limit = time.perf_counter() - PING_TIMEOUT_S
        with self._lock:
            while self._pending:
                n, sent = next(iter(self._pending.items()))
                if sent > limit:
                    break
                del self._pending[n]
                self._add(None)

    def summary(self, window_s: float = 10.0) -> Optional[Dict[str, Any]]:
        self.expire()
        since = time.time() - window_s
        with self._lock:
            vals = [r for t, r in self._results if t >= since]
        if not vals:
            return None
        ok = sorted(v for v in vals if v is not None)
        out: Dict[str, Any] = {"n": len(vals), "loss_pct": round(100.0 * (len(vals) - len(ok)) / len(vals), 1)}
        if ok:
            out.update(
                median=round(_pct(ok, 0.5), 3),
                mean=round(sum(ok) / len(ok), 3),
                p95=round(_pct(ok, 0.95), 3),
                max=round(ok[-1], 3),
            )
        return out

    def history(self, now: float) -> List[Optional[Dict[str, Any]]]:
        """最近 HISTORY_S 秒，每秒一格：{med, max, lost}；没有探测的秒为 None。"""
        buckets: List[List[Optional[float]]] = [[] for _ in range(HISTORY_S)]
        end = int(now)
        with self._lock:
            for t, r in self._results:
                i = HISTORY_S - (end - int(t))
                if 0 <= i < HISTORY_S:
                    buckets[i].append(r)
        out: List[Optional[Dict[str, Any]]] = []
        for b in buckets:
            if not b:
                out.append(None)
                continue
            ok = sorted(v for v in b if v is not None)
            out.append({
                "med": round(_pct(ok, 0.5), 3) if ok else None,
                "max": round(ok[-1], 3) if ok else None,
                "lost": len(b) - len(ok),
            })
        return out


class SeqTracker:
    """V2.2 固件给每条消息带序号 q 和开机编号 b。"""

    def __init__(self) -> None:
        self._boot: Any = None
        self._seen: "OrderedDict[int, float]" = OrderedDict()
        self.reboots = 0

    def accept(self, msg: Dict[str, Any]) -> bool:
        q, b = msg.get("q"), msg.get("b")
        if not isinstance(q, int):
            return True  # 旧固件没有序号
        if b != self._boot:
            if self._boot is not None:
                self.reboots += 1
            self._boot = b
            self._seen.clear()
        if q in self._seen:
            return False
        self._seen[q] = time.time()
        while len(self._seen) > 2000:
            self._seen.popitem(last=False)
        return True

    def loss_pct(self, window_s: float = 10.0) -> Optional[float]:
        # 留 0.1s 给 40ms 后的补发包
        now = time.time()
        qs = [q for q, t in list(self._seen.items()) if now - window_s <= t <= now - 0.1]
        if len(qs) < 5:
            return None
        expected = max(qs) - min(qs) + 1
        return round(100.0 * max(0, expected - len(qs)) / expected, 1)


class IcmpPinger:
    """持续 ping 一个可变目标。target() 返回 None 时暂停。"""

    def __init__(self, target: Callable[[], Optional[str]], interval_s: float = 0.5) -> None:
        self._target = target
        self._interval = interval_s
        self._stop = threading.Event()
        self.stats = LinkStats()

    def start(self) -> None:
        threading.Thread(target=self._loop, name="icmp-ping", daemon=True).start()

    def close(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.is_set():
            ip = self._target()
            if ip:
                try:
                    out = subprocess.run(
                        ["/sbin/ping", "-n", "-c", "1", "-W", "1000", ip],
                        capture_output=True, text=True, timeout=3,
                    ).stdout
                except (OSError, subprocess.SubprocessError):
                    out = ""
                m = re.search(r"time=([\d.]+) ms", out)
                self.stats.add_result(float(m.group(1)) if m else None)
            self._stop.wait(self._interval)


def default_gateway() -> Optional[str]:
    try:
        out = subprocess.run(["/sbin/route", "-n", "get", "default"], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r"gateway: ([\d.]+)", out)
    return m.group(1) if m else None


def awdl_active() -> bool:
    """AirDrop/隔空播放使用的 awdl0 是否开着。开着时它会周期性占用 Mac 的 Wi-Fi 射频，造成延迟尖峰。"""
    try:
        out = subprocess.run(["/sbin/ifconfig", "awdl0"], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    return "status: active" in out
