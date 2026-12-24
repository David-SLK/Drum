#!/usr/bin/env python3
"""
双棒 UDP 模拟器 V2（没有硬件也能完整体验全部 V2 新玩法！）

使用示例：
  python3 mac_hub/tools/simulate_sticks.py --demo
  python3 mac_hub/tools/simulate_sticks.py --discover
  python3 mac_hub/tools/simulate_sticks.py --beat
  python3 mac_hub/tools/simulate_sticks.py --knob
  python3 mac_hub/tools/simulate_sticks.py --combo cross
  python3 mac_hub/tools/simulate_sticks.py --melody
  python3 mac_hub/tools/simulate_sticks.py --spell circle
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import time
from typing import Dict, List


def send_packet(sock: socket.socket, addr: tuple, payload: Dict) -> None:
    sock.sendto(json.dumps(payload).encode("utf-8"), addr)


def make_spell_frames(spell: str, side: str = "R") -> List[Dict]:
    frames: List[Dict] = []
    n = 30
    for i in range(n):
        t = i / (n - 1)
        t_ms = i * 20
        ax, ay, az = 0.0, 0.0, 1.0
        gx, gy, gz = 0.0, 0.0, 0.0

        if spell == "swipe_right":
            gz = -280.0 * math.sin(math.pi * t)
            ax = 1.2 * math.sin(math.pi * t)
        elif spell == "swipe_left":
            gz = 280.0 * math.sin(math.pi * t)
            ax = -1.2 * math.sin(math.pi * t)
        elif spell == "flick_up":
            gy = -260.0 * math.sin(math.pi * t)
            az = 1.0 + 1.5 * math.sin(math.pi * t)
        elif spell == "flick_down":
            gy = 260.0 * math.sin(math.pi * t)
            az = 1.0 - 1.3 * math.sin(math.pi * t)
        elif spell == "twist_cw":
            gx = 310.0 * math.sin(math.pi * t)
            ay = 0.7 * math.sin(2 * math.pi * t)
        elif spell == "twist_ccw":
            gx = -310.0 * math.sin(math.pi * t)
            ay = -0.7 * math.sin(2 * math.pi * t)
        elif spell == "circle":
            angle = 2.0 * math.pi * t
            gy = 220.0 * math.cos(angle)
            gz = 220.0 * math.sin(angle)
            ax = 0.9 * math.sin(angle)
            ay = 0.9 * math.cos(angle)
        elif spell == "lightning":
            if t < 0.33:
                gz, gy = -240.0, 140.0
            elif t < 0.66:
                gz, gy = 280.0, 60.0
            else:
                gz, gy = -240.0, 260.0
            ax = 1.4 * math.sin(3 * math.pi * t)
        else:
            raise ValueError(f"不支持的模拟动作: {spell}")

        frames.append({
            "t": "wf",
            "s": side,
            "t_ms": t_ms,
            "ax": round(ax, 3),
            "ay": round(ay, 3),
            "az": round(az, 3),
            "gx": round(gx, 1),
            "gy": round(gy, 1),
            "gz": round(gz, 1),
        })
    return frames


def send_spell(sock: socket.socket, addr: tuple, spell: str, side: str = "R") -> None:
    send_packet(sock, addr, {"t": "ws", "s": side})
    for f in make_spell_frames(spell, side=side):
        send_packet(sock, addr, f)
        time.sleep(0.01)
    send_packet(sock, addr, {"t": "we", "s": side, "n": 30})
    time.sleep(0.15)


def send_combo(sock: socket.socket, addr: tuple, combo: str) -> None:
    if combo == "cross":
        left_sp, right_sp = "swipe_right", "swipe_left"
    elif combo == "spread":
        left_sp, right_sp = "swipe_left", "swipe_right"
    else:
        left_sp, right_sp = "flick_up", "flick_up"

    send_packet(sock, addr, {"t": "mode", "s": "L", "m": "wand"})
    send_packet(sock, addr, {"t": "mode", "s": "R", "m": "wand"})
    send_packet(sock, addr, {"t": "ws", "s": "L"})
    send_packet(sock, addr, {"t": "ws", "s": "R"})
    for fl, fr in zip(make_spell_frames(left_sp, "L"), make_spell_frames(right_sp, "R")):
        send_packet(sock, addr, fl)
        send_packet(sock, addr, fr)
        time.sleep(0.008)
    send_packet(sock, addr, {"t": "we", "s": "L", "n": 30})
    send_packet(sock, addr, {"t": "we", "s": "R", "n": 30})
    time.sleep(0.25)


def send_knob_demo(sock: socket.socket, addr: tuple) -> None:
    send_packet(sock, addr, {"t": "mode", "s": "L", "m": "wand"})
    for delta in (2, 2, 1, -2, -1):
        send_packet(sock, addr, {"t": "knob", "s": "L", "delta": delta, "roll": delta * 12.0})
        time.sleep(0.16)


def send_melody_demo(sock: socket.socket, addr: tuple) -> None:
    send_packet(sock, addr, {"t": "mode", "s": "R", "m": "melody"})
    send_packet(sock, addr, {"t": "mel", "s": "L", "pitch": 0.0, "roll": 30.0, "btn": 0, "alt": 0.0})
    for pitch in (-25, -10, 5, 20, 35, 20, 5):
        send_packet(sock, addr, {"t": "mel", "s": "R", "pitch": float(pitch), "roll": 0.0, "btn": 1, "alt": 0.1})
        time.sleep(0.2)
    send_packet(sock, addr, {"t": "mel", "s": "R", "pitch": 0.0, "roll": 0.0, "btn": 0, "alt": 0.0})


def send_beat(sock: socket.socket, addr: tuple) -> None:
    groove = [
        ("R", "kick", 118, 0.0, 0.0),
        ("L", "hihat_closed", 85, 0.0, 5.0),
        ("L", "hihat_closed", 80, 2.0, 6.0),
        ("R", "snare", 110, 0.0, -4.0),
        ("L", "hihat_open", 92, 26.0, 5.0),
        ("R", "tom_high", 96, -12.0, 0.0),
        ("R", "tom_floor", 104, -32.0, -2.0),
        ("L", "crash", 122, 10.0, 35.0),
        ("R", "ride", 102, 5.0, 34.0),
    ]
    for side, zone, vel, yaw, pitch in groove:
        send_packet(sock, addr, {
            "t": "pose", "s": side, "yaw": yaw, "pitch": pitch, "roll": 0.0, "m": "drum",
            "temp": 24.5, "alt": 0.05, "mag": "QMC5883L", "mag_cal": 0, "use_mag": 0,
        })
        send_packet(sock, addr, {"t": "hit", "s": side, "zone": zone, "vel": vel, "yaw": yaw, "pitch": pitch, "jerk": 1.4})
        time.sleep(0.18)


def main() -> None:
    parser = argparse.ArgumentParser(description="AirDrum + Smart Wand + Melody V2 UDP 模拟器")
    parser.add_argument("--host", default="127.0.0.1", help="Mac Hub IP (默认 127.0.0.1)")
    parser.add_argument("--port", type=int, default=4210, help="UDP 端口 (默认 4210)")
    parser.add_argument("--demo", action="store_true", help="演示 V2 全部流程")
    parser.add_argument("--discover", action="store_true", help="测试 UDP 自动发现握手")
    parser.add_argument("--beat", action="store_true", help="只发送双手鼓点")
    parser.add_argument("--knob", action="store_true", help="模拟左手拧手腕旋钮")
    parser.add_argument("--melody", action="store_true", help="模拟右手挥棒演奏五声音阶")
    parser.add_argument("--combo", choices=["cross", "spread", "raise"], help="模拟双手组合大招")
    parser.add_argument(
        "--spell",
        choices=["swipe_right", "swipe_left", "flick_up", "flick_down", "twist_cw", "twist_ccw", "circle", "lightning"],
        help="发送指定魔棒手势轨迹",
    )
    args = parser.parse_args()

    addr = (args.host, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(1.5)

    try:
        if args.discover:
            send_packet(sock, addr, {"t": "discover", "s": "R", "m": "drum"})
            data, from_addr = sock.recvfrom(1024)
            print("自动发现回复:", data.decode("utf-8"), "来自", from_addr)
            return

        for s in ("L", "R"):
            send_packet(sock, addr, {
                "t": "hello", "s": s, "m": "drum", "fw": "2.0-sim",
                "mag": "QMC5883L", "mag_cal": 0, "use_mag": 0, "temp": 24.5, "alt": 0.0,
                "cfg": {"hit_gyro": 220, "hit_jerk": 0.9, "cooldown": 110, "use_mag": 0, "swap_pr": 0, "invert_hit": 0},
            })
        time.sleep(0.05)

        if args.spell:
            send_packet(sock, addr, {"t": "mode", "s": "R", "m": "wand"})
            time.sleep(0.05)
            send_spell(sock, addr, args.spell)
        elif args.combo:
            print(f"发送双手组合大招: {args.combo}")
            send_combo(sock, addr, args.combo)
        elif args.knob:
            print("发送拧手腕连续旋钮模拟")
            send_knob_demo(sock, addr)
        elif args.melody:
            print("发送空气旋律五声音阶滑音模拟")
            send_melody_demo(sock, addr)
        elif args.beat:
            print("发送双手鼓点")
            send_beat(sock, addr)
        else:
            print(f"运行 V2 完整演示 -> {addr}")
            send_beat(sock, addr)
            send_packet(sock, addr, {"t": "mode", "s": "R", "m": "wand"})
            for sp in ("swipe_right", "flick_up", "twist_cw"):
                print(f"  -> 魔棒手势: {sp}")
                send_spell(sock, addr, sp)
            print("  -> 左手拧手腕旋钮")
            send_knob_demo(sock, addr)
            print("  -> 双手交叉大招 (COMBO_CROSS)")
            send_combo(sock, addr, "cross")
            print("  -> 空气旋律演奏")
            send_melody_demo(sock, addr)
            print("V2 演示完成！请打开网页控制台各个标签页查看效果。")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
