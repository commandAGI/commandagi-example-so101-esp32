"""Control a physical SO-101 (LeRobot) arm from your computer, through CommandAGI.

Plug the SO-101's USB servo-bus driver into your computer, run this script, and your
computer becomes the command proxy: it registers the arm as a robot on CommandAGI,
streams a webcam view, and writes every control action it receives straight to the
Feetech servo bus. Anyone with the session link — you in the web UI, an agent, or
another developer's SDK client — then sees the arm and drives it in real time.

    pip install -r requirements.txt
    export COMMANDAGI_API_KEY=cagi_...        # create one in your CommandAGI dashboard
    python so101_arm.py                       # auto-detects the SO-101 USB driver

The SO-101 ships with a Feetech USB bus-servo adapter (a CH343-class USB-serial
bridge). This talks to it directly at 1 Mbps — the same path LeRobot uses — so no
microcontroller or extra firmware is involved. The six STS3215 servos are the
follower joints shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll,
gripper at IDs 1..6.

Safety: the arm boots de-energized. Torque is enabled only when the first motion
command arrives, and released on exit. Goals are always clamped to per-joint limits
— run the LeRobot calibration for your build and tighten JOINTS before trusting it.

MIT licensed.
"""
from __future__ import annotations

import glob
import io
import os
import sys
import threading
import time
from typing import Optional

import serial  # pyserial

from commandagi import CommandAGI

# --------------------------------------------------------------------------------------
# Feetech STS/SMS serial-bus protocol (STS3215). Little-endian register words.
# --------------------------------------------------------------------------------------
BROADCAST = 0xFE
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03

ADDR_TORQUE_ENABLE = 0x28  # 40, 1 byte
ADDR_GOAL_POSITION = 0x2A  # 42, 2 bytes
ADDR_GOAL_SPEED = 0x2E     # 46, 2 bytes
ADDR_PRESENT_POSITION = 0x38  # 56, 2 bytes

POS_RANGE = 4096  # 0..4095 over 360°


def _checksum(body: list[int]) -> int:
    return (~sum(body)) & 0xFF


class STSBus:
    """Minimal Feetech STS bus master over a serial port (the SO-101 USB driver)."""

    def __init__(self, port: str, baud: int = 1_000_000, timeout: float = 0.05):
        self.ser = serial.Serial(port, baud, timeout=timeout)

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass

    def _txn(self, sid: int, inst: int, params: list[int], want: int = 0) -> Optional[bytes]:
        length = len(params) + 2
        body = [sid, length, inst] + params
        pkt = bytes([0xFF, 0xFF] + body + [_checksum(body)])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        if want < 0:
            return None
        # Response: FF FF <id> <len> <err> <params...> <chk>. Scan past any TX echo.
        data = self.ser.read(64)
        for i in range(len(data) - (5 + want)):
            if data[i] == 0xFF and data[i + 1] == 0xFF and data[i + 2] == sid and data[i + 4] != inst:
                return data[i + 5 : i + 5 + want] if want else b""
        return None

    def ping(self, sid: int) -> bool:
        return self._txn(sid, INST_PING, [], want=0) is not None

    def read_position(self, sid: int) -> Optional[int]:
        r = self._txn(sid, INST_READ, [ADDR_PRESENT_POSITION, 2], want=2)
        return (r[0] | (r[1] << 8)) if r and len(r) == 2 else None

    def torque(self, sid: int, on: bool) -> None:
        self._txn(sid, INST_WRITE, [ADDR_TORQUE_ENABLE, 1 if on else 0], want=-1)

    def write_position(self, sid: int, pos: int, speed: int = 0) -> None:
        pos &= 0xFFFF
        self._txn(sid, INST_WRITE, [ADDR_GOAL_SPEED, speed & 0xFF, (speed >> 8) & 0xFF], want=-1)
        self._txn(sid, INST_WRITE, [ADDR_GOAL_POSITION, pos & 0xFF, (pos >> 8) & 0xFF], want=-1)


# --------------------------------------------------------------------------------------
# SO-101 joint model. Conservative defaults — CALIBRATE before trusting under torque.
# --------------------------------------------------------------------------------------
# name -> (servo id, min, max, home)  in raw servo units (0..4095)
JOINTS = {
    "shoulder_pan":  (1,  700, 3400, 2048),
    "shoulder_lift": (2,  700, 3400, 2400),
    "elbow_flex":    (3,  700, 3400, 2048),
    "wrist_flex":    (4,  700, 3400, 2048),
    "wrist_roll":    (5,  100, 3995, 2048),
    "gripper":       (6, 1700, 2700, 2400),  # 0=closed .. 1=open
}
MOVE_SPEED = 800  # 0 = max; modest keeps motion smooth + safe
JOG_STEP = 0.12   # normalized step per move/turn command


class SO101:
    def __init__(self, bus: STSBus):
        self.bus = bus
        # normalized targets: each joint in [-1,1] (gripper 0..1)
        self.norm = {n: (0.0 if n != "gripper" else 0.5) for n in JOINTS}
        self.torque_on = False

    # ---- conversions -------------------------------------------------------------
    def _to_units(self, name: str, value: float) -> int:
        sid, lo, hi, home = JOINTS[name]
        if name == "gripper":
            value = min(1.0, max(0.0, value))
            return int(lo + value * (hi - lo))
        value = min(1.0, max(-1.0, value))
        # map [-1,1] symmetrically around home, clamped to [lo,hi]
        span = min(home - lo, hi - home)
        return int(min(hi, max(lo, home + value * span)))

    # ---- actuation ---------------------------------------------------------------
    def _ensure_torque(self) -> None:
        if not self.torque_on:
            for sid, *_ in JOINTS.values():
                self.bus.torque(sid, True)
            self.torque_on = True

    def apply(self) -> None:
        self._ensure_torque()
        for name, (sid, *_rest) in JOINTS.items():
            self.bus.write_position(sid, self._to_units(name, self.norm[name]), MOVE_SPEED)

    def release(self) -> None:
        for sid, *_ in JOINTS.values():
            self.bus.torque(sid, False)
        self.torque_on = False

    def home(self) -> None:
        for n in JOINTS:
            self.norm[n] = 0.0 if n != "gripper" else 0.5
        self.apply()

    # ---- control vocabulary ------------------------------------------------------
    def on_action(self, action: str, payload: dict) -> None:
        try:
            if action == "joint":  # {name, value}  value in [-1,1] (gripper 0..1)
                name = payload.get("name")
                if name in JOINTS:
                    self.norm[name] = float(payload.get("value", self.norm[name]))
                    self.apply()
            elif action == "pose":  # {shoulder_pan: .., elbow_flex: .., ...}
                for name, v in payload.items():
                    if name in JOINTS:
                        self.norm[name] = float(v)
                self.apply()
            elif action == "gripper":  # {value} 0=closed 1=open
                self.norm["gripper"] = float(payload.get("value", self.norm["gripper"]))
                self.apply()
            elif action in ("home", "reset"):
                self.home()
            elif action == "stop":
                self.apply()  # hold current targets
            # default mobile-drive vocabulary, mapped to the most natural joints:
            elif action == "move":
                self.norm["shoulder_lift"] = min(1.0, self.norm["shoulder_lift"] + JOG_STEP * float(payload.get("speed", 0.6)))
                self.apply()
            elif action == "back":
                self.norm["shoulder_lift"] = max(-1.0, self.norm["shoulder_lift"] - JOG_STEP * float(payload.get("speed", 0.6)))
                self.apply()
            elif action == "turn":
                d = 1 if payload.get("dir", "left") == "left" else -1
                self.norm["shoulder_pan"] = min(1.0, max(-1.0, self.norm["shoulder_pan"] + d * JOG_STEP * float(payload.get("rate", 0.6))))
                self.apply()
        except (ValueError, TypeError):
            pass


# --------------------------------------------------------------------------------------
# Camera: a USB webcam if present, else a small generated placeholder frame.
# --------------------------------------------------------------------------------------
class Camera:
    def __init__(self) -> None:
        self.cap = None
        try:
            import cv2  # type: ignore
            self.cv2 = cv2
            cap = cv2.VideoCapture(int(os.environ.get("SO101_CAMERA", "0")))
            if cap.isOpened():
                self.cap = cap
        except Exception:
            self.cv2 = None

    def frame(self) -> bytes:
        if self.cap is not None:
            ok, img = self.cap.read()
            if ok:
                ok, buf = self.cv2.imencode(".jpg", img, [self.cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    return bytes(buf)
        return self._placeholder()

    def _placeholder(self) -> bytes:
        try:
            from PIL import Image, ImageDraw  # type: ignore
            img = Image.new("RGB", (640, 360), (24, 24, 28))
            ImageDraw.Draw(img).text((20, 20), "SO-101 arm online\n(no camera attached)", fill=(160, 220, 190))
            b = io.BytesIO(); img.save(b, "JPEG", quality=70); return b.getvalue()
        except Exception:
            return b""  # bridge skips empty frames


# --------------------------------------------------------------------------------------
def find_port() -> str:
    if os.environ.get("SO101_PORT"):
        return os.environ["SO101_PORT"]
    cands = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/tty.usb*"))
    if not cands:
        sys.exit("No serial port found. Plug in the SO-101 USB driver, or set SO101_PORT (e.g. COM5).")
    return cands[0]


def main() -> None:
    port = find_port()
    print(f"SO-101 driver on {port}")
    bus = STSBus(port)
    alive = [v[0] for v in JOINTS.values() if bus.ping(v[0])]
    print(f"Servos answering: {alive or 'none — check servo power + bus cable'}")

    arm = SO101(bus)
    cam = Camera()
    cagi = CommandAGI()  # reads COMMANDAGI_API_KEY (+ optional COMMANDAGI_BASE_URL)
    bridge = cagi.register_robot("so101-arm")
    print("Arm online. Watch + drive it at:", bridge.session_url)
    print("Press Ctrl-C to take it offline.")
    try:
        bridge.run(camera=cam.frame, on_action=arm.on_action, fps=10)
    finally:
        arm.release()  # de-energize on exit
        bus.close()


if __name__ == "__main__":
    main()
