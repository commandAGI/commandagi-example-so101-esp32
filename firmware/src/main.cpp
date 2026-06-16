// main.cpp — ESP32 firmware for the SO-101 (LeRobot) arm.
//
// Drives the SO-101's 6x Feetech STS3215 serial-bus servos over half-duplex
// TTL UART (UART2, TX=GPIO17 RX=GPIO16, 1,000,000 baud, through the SO-ARM bus
// driver board) and exposes a line-delimited JSON command protocol over the USB
// serial port (115200) to the host bridge.
//
// The host (bridge/so101_bridge.py) talks to CommandAGI via the Python SDK and
// translates control actions into joint goals; this firmware does the
// real-time servo bus work and reports present positions back.
//
// Host -> ESP32 (one JSON object per line):
//   {"t":"goal","pos":[p1,p2,p3,p4,p5,p6]}   // servo units 0..4095, clamped + sync-written
//   {"t":"torque","on":true|false}
//   {"t":"home"}
//   {"t":"ping"}
//
// ESP32 -> Host:
//   {"t":"ready","servos":[...]}             // on boot, IDs that answered PING
//   {"t":"state","pos":[...]}                // ~10Hz present positions
//   {"t":"ack"} / {"t":"err","msg":"..."}
//
// MIT licensed — see LICENSE.

#include <Arduino.h>
#include <ArduinoJson.h>
#include "sts_bus.h"

// ---- Servo bus wiring (ESP32 UART2) ----
static const int BUS_RX_PIN = 16;
static const int BUS_TX_PIN = 17;
static const uint32_t BUS_BAUD = 1000000;

// ---- SO-101 follower joints at servo IDs 1..6 ----
// shoulder_pan(1) shoulder_lift(2) elbow_flex(3) wrist_flex(4) wrist_roll(5) gripper(6)
static const uint8_t NUM_JOINTS = 6;
static const uint8_t SERVO_IDS[NUM_JOINTS] = {1, 2, 3, 4, 5, 6};

// Per-joint safe limits in servo units (0..4095). Conservative defaults — run
// the LeRobot calibration for your build and tighten these before trusting them
// under torque. Goals are ALWAYS clamped into [min,max] on this firmware.
static const uint16_t JOINT_MIN[NUM_JOINTS]    = { 700,  700,  700,  700,  100,  1700};
static const uint16_t JOINT_MAX[NUM_JOINTS]    = {3400, 3400, 3400, 3400, 3995, 2700};
// Rest / home pose (a safe, low-torque tucked posture).
static const uint16_t JOINT_HOME[NUM_JOINTS]   = {2048, 2400, 2048, 2048, 2048, 2400};
// Goal move speed (0 = max). Modest speed keeps motion smooth + safe.
static const uint16_t MOVE_SPEED = 800;

HardwareSerial BusSerial(2);
STSBus bus(BusSerial);

uint16_t goalPos[NUM_JOINTS];
bool torqueOn = false;

static uint16_t clampJoint(uint8_t i, long v) {
  if (v < JOINT_MIN[i]) v = JOINT_MIN[i];
  if (v > JOINT_MAX[i]) v = JOINT_MAX[i];
  return (uint16_t)v;
}

static void setTorque(bool on) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) bus.torqueEnable(SERVO_IDS[i], on);
  torqueOn = on;
}

static void writeGoals() {
  bus.syncWritePositions(SERVO_IDS, goalPos, NUM_JOINTS);
  // SYNC_WRITE sets positions; ensure a sane move speed per servo.
  for (uint8_t i = 0; i < NUM_JOINTS; i++) bus.writeWord(SERVO_IDS[i], STS_GOAL_SPEED, MOVE_SPEED);
}

static void goHome() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) goalPos[i] = JOINT_HOME[i];
  writeGoals();
}

static void sendAck() { Serial.println("{\"t\":\"ack\"}"); }

static void sendErr(const char* msg) {
  StaticJsonDocument<128> d;
  d["t"] = "err";
  d["msg"] = msg;
  serializeJson(d, Serial);
  Serial.println();
}

static void sendReady() {
  StaticJsonDocument<128> d;
  d["t"] = "ready";
  JsonArray arr = d.createNestedArray("servos");
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (bus.ping(SERVO_IDS[i])) arr.add(SERVO_IDS[i]);
  }
  serializeJson(d, Serial);
  Serial.println();
}

static void sendState() {
  StaticJsonDocument<160> d;
  d["t"] = "state";
  JsonArray arr = d.createNestedArray("pos");
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    int p = bus.readPosition(SERVO_IDS[i]);
    arr.add(p);  // -1 if the read failed
  }
  serializeJson(d, Serial);
  Serial.println();
}

static void handleLine(const String& line) {
  StaticJsonDocument<256> d;
  DeserializationError err = deserializeJson(d, line);
  if (err) { sendErr("bad json"); return; }

  const char* t = d["t"] | "";
  if (strcmp(t, "goal") == 0) {
    JsonArray pos = d["pos"].as<JsonArray>();
    if (pos.isNull() || pos.size() != NUM_JOINTS) { sendErr("goal needs 6 positions"); return; }
    uint8_t i = 0;
    for (JsonVariant v : pos) { goalPos[i] = clampJoint(i, v.as<long>()); i++; }
    if (!torqueOn) setTorque(true);
    writeGoals();
    sendAck();
  } else if (strcmp(t, "torque") == 0) {
    setTorque(d["on"] | false);
    sendAck();
  } else if (strcmp(t, "home") == 0) {
    if (!torqueOn) setTorque(true);
    goHome();
    sendAck();
  } else if (strcmp(t, "ping") == 0) {
    sendReady();
  } else {
    sendErr("unknown command");
  }
}

void setup() {
  Serial.begin(115200);
  bus.begin(BUS_BAUD, BUS_RX_PIN, BUS_TX_PIN);
  delay(200);

  // Initialize goal targets to the home pose but DO NOT energize the arm on boot:
  // torque stays OFF until the host explicitly sends a command (goal/home/torque).
  // This keeps the arm limp and motionless across every reset and re-flash — the
  // safe default once real servos are wired and powered.
  for (uint8_t i = 0; i < NUM_JOINTS; i++) goalPos[i] = JOINT_HOME[i];
  torqueOn = false;
  sendReady();
}

void loop() {
  // Read line-delimited JSON commands from the host.
  static String buf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      buf.trim();
      if (buf.length()) handleLine(buf);
      buf = "";
    } else if (c != '\r') {
      buf += c;
      if (buf.length() > 240) buf = "";  // guard against runaway input
    }
  }

  // Stream present-position telemetry at ~10Hz.
  static uint32_t lastState = 0;
  uint32_t now = millis();
  if (now - lastState >= 100) {
    lastState = now;
    sendState();
  }
}
