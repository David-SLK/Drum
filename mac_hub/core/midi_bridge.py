"""
macOS 原生虚拟 MIDI 桥接器（纯 Python 标准库 ctypes -> CoreMIDI.framework，零第三方依赖）

启用后，会在 macOS 中创建一个名为 "AirDrum Virtual MIDI" 的虚拟 MIDI 输入源，
打开「库乐队 GarageBand / Logic Pro / FL Studio」即可直接接收 Wi-Fi 双棒发来的鼓点与旋律音符，
无需重新烧录蓝牙固件！
"""

from __future__ import annotations

import ctypes
import sys
import threading
from typing import Any, Dict, Optional

PORT_NAME = "AirDrum Virtual MIDI"
CLIENT_NAME = "AirDrumHub"
K_CF_STRING_ENCODING_UTF8 = 0x08000100

DRUM_NOTES: Dict[str, int] = {
    "kick": 36,
    "snare": 38,
    "hihat_closed": 42,
    "hihat_open": 46,
    "tom_high": 48,
    "tom_floor": 43,
    "crash": 49,
    "ride": 51,
}


class CoreMidiBridge:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._cf: Any = None
        self._cm: Any = None
        self._client = ctypes.c_uint32(0)
        self._source = ctypes.c_uint32(0)
        self._enabled = False
        self._available = sys.platform == "darwin"
        self._error = "" if self._available else "仅 macOS 支持原生 CoreMIDI 虚拟端口"
        self._active_melody_note: Optional[int] = None

    def _load_frameworks(self) -> bool:
        if self._cf is not None and self._cm is not None:
            return True
        if sys.platform != "darwin":
            self._available = False
            self._error = "仅 macOS 支持原生 CoreMIDI 虚拟端口"
            return False
        try:
            cf = ctypes.cdll.LoadLibrary("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
            cm = ctypes.cdll.LoadLibrary("/System/Library/Frameworks/CoreMIDI.framework/CoreMIDI")

            cf.CFStringCreateWithCString.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
            cf.CFStringCreateWithCString.restype = ctypes.c_void_p
            cf.CFRelease.argtypes = [ctypes.c_void_p]

            cm.MIDIClientCreate.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
            cm.MIDIClientCreate.restype = ctypes.c_int32
            cm.MIDISourceCreate.argtypes = [ctypes.c_uint32, ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
            cm.MIDISourceCreate.restype = ctypes.c_int32
            cm.MIDIPacketListInit.argtypes = [ctypes.c_void_p]
            cm.MIDIPacketListInit.restype = ctypes.c_void_p
            cm.MIDIPacketListAdd.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_uint64, ctypes.c_size_t, ctypes.c_void_p]
            cm.MIDIPacketListAdd.restype = ctypes.c_void_p
            cm.MIDIReceived.argtypes = [ctypes.c_uint32, ctypes.c_void_p]
            cm.MIDIReceived.restype = ctypes.c_int32
            cm.MIDIEndpointDispose.argtypes = [ctypes.c_uint32]
            cm.MIDIClientDispose.argtypes = [ctypes.c_uint32]

            self._cf = cf
            self._cm = cm
            self._available = True
            return True
        except OSError as exc:
            self._available = False
            self._error = f"无法加载 CoreMIDI: {exc}"
            return False

    def enable(self) -> Dict[str, Any]:
        with self._lock:
            if self._enabled:
                return self.status()
            if not self._load_frameworks():
                return self.status()

            c_name = self._cf.CFStringCreateWithCString(None, CLIENT_NAME.encode("utf-8"), K_CF_STRING_ENCODING_UTF8)
            p_name = self._cf.CFStringCreateWithCString(None, PORT_NAME.encode("utf-8"), K_CF_STRING_ENCODING_UTF8)
            try:
                client = ctypes.c_uint32(0)
                rc = self._cm.MIDIClientCreate(c_name, None, None, ctypes.byref(client))
                if rc != 0:
                    self._error = f"创建 MIDI 客户端失败 (OSStatus={rc})"
                    return self.status()
                src = ctypes.c_uint32(0)
                rc2 = self._cm.MIDISourceCreate(client, p_name, ctypes.byref(src))
                if rc2 != 0:
                    self._cm.MIDIClientDispose(client)
                    self._error = f"创建虚拟 MIDI 端口失败 (OSStatus={rc2})"
                    return self.status()
                self._client = client
                self._source = src
                self._enabled = True
                self._error = ""
            finally:
                if c_name:
                    self._cf.CFRelease(c_name)
                if p_name:
                    self._cf.CFRelease(p_name)
            return self.status()

    def disable(self) -> Dict[str, Any]:
        with self._lock:
            if self._enabled:
                self._stop_melody_locked(channel=0)
                try:
                    if self._source.value:
                        self._cm.MIDIEndpointDispose(self._source)
                    if self._client.value:
                        self._cm.MIDIClientDispose(self._client)
                except Exception:
                    pass
                self._source = ctypes.c_uint32(0)
                self._client = ctypes.c_uint32(0)
                self._enabled = False
            return self.status()

    def close(self) -> None:
        self.disable()

    def status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._enabled,
                "available": self._available,
                "port_name": PORT_NAME,
                "error": self._error,
            }

    def _send_bytes_locked(self, b0: int, b1: int, b2: int) -> bool:
        if not self._enabled or not self._source.value:
            return False
        buf = ctypes.create_string_buffer(256)
        pkt = self._cm.MIDIPacketListInit(buf)
        data = (ctypes.c_ubyte * 3)(b0 & 0xFF, b1 & 0x7F, b2 & 0x7F)
        added = self._cm.MIDIPacketListAdd(buf, 256, pkt, 0, 3, data)
        if not added:
            return False
        rc = self._cm.MIDIReceived(self._source, buf)
        return rc == 0

    def send_drum_hit(self, zone: str, velocity: int = 100) -> bool:
        note = DRUM_NOTES.get(zone, 38)
        vel = max(1, min(127, int(velocity)))
        with self._lock:
            if not self._enabled:
                return False
            ok = self._send_bytes_locked(0x99, note, vel)  # Channel 10 Note On

        if ok:
            timer = threading.Timer(0.05, self._send_note_off_safe, args=(0x89, note))
            timer.daemon = True
            timer.start()
        return ok

    def _send_note_off_safe(self, status_byte: int, note: int) -> None:
        with self._lock:
            self._send_bytes_locked(status_byte, note, 0)

    def send_melody_note(self, midi_note: int, velocity: int = 96, channel: int = 0) -> bool:
        note = max(0, min(127, int(midi_note)))
        vel = max(1, min(127, int(velocity)))
        ch = max(0, min(15, int(channel)))
        with self._lock:
            if not self._enabled:
                return False
            if self._active_melody_note == note:
                return True
            if self._active_melody_note is not None:
                self._send_bytes_locked(0x80 | ch, self._active_melody_note, 0)
            ok = self._send_bytes_locked(0x90 | ch, note, vel)
            if ok:
                self._active_melody_note = note
            return ok

    def _stop_melody_locked(self, channel: int = 0) -> None:
        if self._active_melody_note is not None:
            ch = max(0, min(15, int(channel)))
            self._send_bytes_locked(0x80 | ch, self._active_melody_note, 0)
            self._active_melody_note = None

    def stop_melody_note(self, channel: int = 0) -> None:
        with self._lock:
            self._stop_melody_locked(channel=channel)
