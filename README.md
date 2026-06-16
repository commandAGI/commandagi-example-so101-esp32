# CommandAGI · SO-101 (LeRobot) arm from an ESP32

Put a **physical SO-101 follower arm** on [CommandAGI](https://commandagi.com): an ESP32 drives the
arm's six Feetech STS3215 serial-bus servos, and a small Python host bridge streams a webcam into a
CommandAGI session and applies the control actions it receives. Anyone with the session link — a
person in the web UI, an AI agent, or another developer's SDK client — then watches the camera and
drives the arm in real time.

This is the same **bring-your-own-robot** pattern as
[`commandagi-example-byo-robot`](https://github.com/commandAGI/commandagi-example-byo-robot)
(the virtual rover), pointed at real hardware via the recommended route: the `commandagi` Python SDK
(`cagi.register_robot(...)` → `bridge.run(camera, on_action)`).

## Two pieces (and why)

| Piece | Role |
|-------|------|
| **ESP32 firmware** (`firmware/`) | Real-time servo work: drives the 6× STS3215 over half-duplex TTL UART (Feetech protocol, SYNC_WRITE goals, present-position telemetry). Exposes a line-delimited JSON command protocol over USB serial. |
| **Python host bridge** (`bridge/so101_bridge.py`) | Uses the `commandagi` SDK to register the robot, streams a USB webcam as the camera, and translates CommandAGI control actions into SO-101 joint goals sent to the ESP32. |

This split is deliberate: the ESP32 does the deterministic real-time bus timing the servos need; the
host bridges to CommandAGI over the recommended SDK route. The bridge runs **physics-free** — it just
provides `camera()` and `on_action()` to `bridge.run()`.

## Wiring (summary)

ESP32 **UART2** (TX=GPIO17, RX=GPIO16, GND) → SO-ARM **bus servo driver board** → SO-101 servo chain
(IDs 1..6), at **1,000,000 baud**. Servos are powered from an **external 7.4–12 V supply** into the
driver board, **never** from the ESP32; share GND. USB to the host is **115200 baud** JSON. Full pin
table, power notes, and calibration in [`docs/WIRING.md`](docs/WIRING.md).

## Quickstart

**1. Flash the ESP32** (PlatformIO):

```bash
cd firmware
pio run -t upload        # build + flash esp32dev
pio device monitor       # optional: watch the JSON it emits
```

**2. Run the host bridge:**

```bash
cd bridge
pip install -r requirements.txt
export COMMANDAGI_API_KEY=cagi_...        # create one in your CommandAGI dashboard (operator scope)
export SO101_SERIAL_PORT=/dev/ttyUSB0     # optional; the ESP32's USB serial port
python so101_bridge.py
```

It prints a session URL — open it to watch the arm's camera and drive it. Press Ctrl-C to take it
offline. With no ESP32 or webcam attached, the bridge still runs **headless** (placeholder frame,
goals logged) so you can test the CommandAGI side before powering servos.

## How it works

```python
from commandagi import CommandAGI

cagi = CommandAGI()                         # COMMANDAGI_API_KEY from the environment
bridge = cagi.register_robot("so101-arm")   # registers a robot device, returns a bridge
print("watch + drive at:", bridge.session_url)

bridge.run(
    camera=arm.camera,                      # () -> JPEG bytes  (the webcam frame)
    on_action=arm.on_action,                # (action, payload) -> None  (drive the arm)
    fps=10,
)
```

`register_robot()` creates an agentless **machine** with a bring-your-own robot device; `bridge.run()`
publishes each `camera()` frame and calls `on_action()` for every control message the platform routes
to your robot.

## Control vocabulary

`on_action(action, payload)` keeps the six joints as normalized targets (`[-1, 1]`, gripper `0..1`),
clamps them, converts to servo units, and sends a `goal` packet to the ESP32 (which clamps again to
its hard safe limits and SYNC_WRITEs all six).

| Action | Payload | Effect |
|--------|---------|--------|
| `move` | `{speed}` | jog **shoulder_lift** up |
| `back` | `{speed}` | jog **shoulder_lift** down |
| `turn` | `{dir, rate}` | jog **shoulder_pan** left/right |
| `stop` | — | hold current pose |
| `reset` / `home` | — | go to the rest pose |
| `joint` | `{name, value}` | set one normalized joint (name ∈ the 6 joints) |
| `pose` | `{shoulder_pan, …}` | set many joints at once |
| `gripper` | `{value}` | `0` = closed, `1` = open |

The `move/back/turn/stop/reset` set makes the existing mobile **drive buttons** do something sensible;
`joint/pose/gripper/home` is the arm-native vocabulary preferred for agent control.

## Host ↔ ESP32 serial protocol

One JSON object per line, 115200 baud over USB.

**Host → ESP32:** `{"t":"goal","pos":[p1..p6]}` (servo units; ESP32 clamps + SYNC_WRITEs) ·
`{"t":"torque","on":true|false}` · `{"t":"home"}` · `{"t":"ping"}`

**ESP32 → Host:** `{"t":"ready","servos":[...]}` on boot · `{"t":"state","pos":[...]}` (~10 Hz present
positions) · `{"t":"ack"}` · `{"t":"err","msg":"..."}`

## Safety

Servos are real torque. Run the LeRobot SO-101 calibration and tighten the per-joint limits in
`firmware/src/main.cpp` for **your** build before trusting the arm. The firmware always clamps every
goal into `[JOINT_MIN, JOINT_MAX]`, torque-enables on connect, and starts at the home pose — but keep
a hand near the power and clear the workspace the first time you drive it.

## Learn more

- Robot developer API + Python SDK: <https://commandagi.com/docs/robots>
- BYO-robot pattern (virtual rover): <https://github.com/commandAGI/commandagi-example-byo-robot>
- SO-101 / LeRobot: <https://github.com/huggingface/lerobot>

MIT licensed.
