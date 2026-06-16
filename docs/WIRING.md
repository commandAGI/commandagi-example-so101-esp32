# Wiring — ESP32 ↔ SO-101 (SO-ARM100) servo bus

This firmware drives the SO-101's six Feetech **STS3215** serial-bus servos through the
**SO-ARM bus servo driver board** (Waveshare / Feetech "Bus Servo Adapter"). That board does the
half-duplex single-wire direction switching automatically, so the ESP32 only needs a plain
hardware UART.

```
  ESP32 (UART2)                 Bus driver board                SO-101 servo chain
  ┌──────────────┐             ┌────────────────┐             ┌────┬────┬────┐
  │ GPIO17 (TX) ─┼────────────▶│ RX             │             │ ID1│ ID2│ …  │  STS3215 x6
  │ GPIO16 (RX) ◀┼─────────────│ TX             │◀───3-pin───▶│    │    │    │  (daisy-chained)
  │ GND ─────────┼─────────────│ GND            │   bus cable └────┴────┴────┘
  │ 5V (USB) ────┼── logic ────│ VCC (logic)    │
  └──────────────┘             │ V+  ◀── 7.4–12V external servo PSU (NOT from ESP32) ──┐
                               └────────────────┘                                       │
        USB ▲ to host                                              power supply ────────┘
```

## Pin table

| ESP32 pin | Connects to        | Notes                                   |
|-----------|--------------------|-----------------------------------------|
| GPIO17    | driver board RX    | UART2 TX out                            |
| GPIO16    | driver board TX    | UART2 RX in                            |
| GND       | driver board GND   | common ground (required)                |
| 5V / USB  | driver board logic | logic-side power only                  |
| USB       | host PC            | 115200 JSON serial to `so101_bridge.py` |

## Power

- **Servos are powered from an external supply** (typically 7.4–12 V depending on your STS3215
  variant) into the driver board's `V+`, **never** from the ESP32. The STS3215 stall current is
  well beyond what USB can deliver.
- Share **GND** between the ESP32, the driver board, and the servo supply.
- Bring the servo supply up *before* enabling torque if you can; this firmware torque-enables on
  boot, so power the bus first.

## Baud / protocol

- Servo bus: **1,000,000 baud**, Feetech half-duplex TTL (default for STS3215).
- Host link: **115200 baud**, line-delimited JSON over USB.
- The ESP32 talks to the servos on **UART2** (GPIO16/17); the USB serial port is UART0.

## Servo IDs / calibration

- The six joints must be addressed as servo IDs **1..6**:
  `shoulder_pan(1) shoulder_lift(2) elbow_flex(3) wrist_flex(4) wrist_roll(5) gripper(6)`.
  Use the Feetech/LeRobot setup tool to assign IDs (each servo ships as ID 1) before chaining them.
- Position is **0..4095 over 360°, center 2048**. The per-joint `JOINT_MIN/MAX/HOME` arrays in
  `firmware/src/main.cpp` are conservative defaults — **run the LeRobot SO-101 calibration for your
  build and tighten them** before trusting the arm under torque. The firmware always clamps goals
  into `[JOINT_MIN, JOINT_MAX]`, so a bad host command can't drive a joint past its limit.
- The host bridge maps normalized joint values onto a soft span around each center; the firmware's
  hard limits are the real safety floor.
