// AI Automotive Computer: your car's wiring. Edit this file to match your build.
//
// Every channel is one relay on the relay board. The names are what an AI or
// the web panel will see. Remove channels you didn't wire, add ones you did
// (up to 16). Roles tell the safety logic what a channel does in the car.
//
// IMPORTANT: the relays should switch the car's *signal* wires (the wire from
// the door-lock switch, the ignition relay's coil, the headlight switch), not
// the big loads themselves. See docs/wiring.md.
#pragma once
#include "logic.h"
#include "can_logic.h"

// Settings written by the connector builder (python -m aac.build), if you used it.
// Anything it defines wins over the defaults below.
#if __has_include("build_config.h")
#include "build_config.h"
#endif

// Most cheap relay boards switch ON when their input is pulled LOW.
#define RELAY_ACTIVE_LOW true

// Battery voltage: 12 V -> divider (100k top, 22k bottom) -> this ADC pin.
// 15 V in = 2.7 V at the pin, safe for the ESP32.
#define BATTERY_ADC_PIN 34
#define DIVIDER_TOP_OHMS 100000.0f
#define DIVIDER_BOTTOM_OHMS 22000.0f
#define BATTERY_CAL 1.00f  // multiply by (meter reading / reported reading) once you've measured

// Optional inputs. Set to -1 if not wired. Both are active LOW (pull to ground).
// RUN_SENSE: goes low when the engine runs (e.g. through an optocoupler from the
//   oil-pressure light or a tach signal conditioner). Without it, "running" is
//   battery voltage above runVolts.
// INHIBIT: a hidden switch or the hood pin. When low, the box refuses every
//   command except "off" and stop. Use it when a mechanic has the car.
#define RUN_SENSE_PIN -1
#define INHIBIT_PIN 27

static const Channel CHANNELS[] = {
  // name         pin  kind       maxMs  role               partner
  {"ignition",    16,  LATCH,         0, ROLE_IGNITION,     nullptr},
  {"starter",     17,  MOMENTARY,  3000, ROLE_STARTER,      nullptr},
  {"lock",        18,  MOMENTARY,   600, ROLE_LOCK,         "unlock"},
  {"unlock",      19,  MOMENTARY,   600, ROLE_UNLOCK,       "lock"},
  {"window_up",   21,  MOMENTARY,  8000, ROLE_WINDOW_UP,    "window_down"},
  {"window_down", 22,  MOMENTARY,  8000, ROLE_WINDOW_DOWN,  "window_up"},
  {"lights",      23,  LATCH,         0, ROLE_LIGHTS,       nullptr},
  {"wipers",      25,  LATCH,         0, ROLE_WIPERS,       nullptr},
  // {"horn",     26,  MOMENTARY,  1000, ROLE_HORN,         nullptr},
  // {"accessory",32,  LATCH,         0, ROLE_ACCESSORY,    nullptr},
};

static const Timing TIMING = {
  /* primeMs      */ 2000,
  /* crankMs      */ 1500,
  /* verifyMs     */ 4000,
  /* cooldownMs   */ 15000,
  /* runTimeoutMs */ 15UL * 60UL * 1000UL,  // 15 minutes, like a commercial remote starter
  /* stallMs      */ 5000,
  /* deadtimeMs   */ 80,
  /* runVolts     */ 13.2f,
};

// ---------------------------------------------------------------------------
// CAN bus (see docs/can.md)
//
// The ESP32 has a CAN controller built in (TWAI). Add a 3.3 V CAN transceiver
// (SN65HVD230 board, ~$3): its CTX to CAN_TX_PIN, CRX to CAN_RX_PIN, CANH/CANL to
// the car (OBD-II port pins 6 and 14 on most cars). No 120 ohm terminator: the
// car already has two, so remove or cut the one on the transceiver board.
//
// Start with CAN_TX_ENABLED false. The box then only listens: it can't send or
// even acknowledge a frame, so it can't disturb the car. Turn transmit on only
// once you know which frames you need.
// ---------------------------------------------------------------------------
#ifndef CAN_ENABLED
#define CAN_ENABLED true
#endif
#define CAN_TX_PIN 4
#define CAN_RX_PIN 13
#ifndef CAN_BITRATE
#define CAN_BITRATE 500000      // 500k for most cars' OBD-II bus; 125k/250k on some body buses
#endif

#ifndef CAN_TX_ENABLED
#define CAN_TX_ENABLED false    // false = listen-only. true = actions, raw frames and OBD requests
#endif
#ifndef CAN_OBD_ENABLED
#define CAN_OBD_ENABLED true    // OBD-II read requests (live data, codes, VIN); needs CAN_TX_ENABLED
#endif
#define CAN_MAX_FRAMES_PER_SEC 50

// Raw frames (can_send_frame) may only use these IDs. Empty = raw sending off.
static const uint32_t CAN_RAW_TX_ALLOW[] = {0};
static const int CAN_RAW_TX_ALLOW_COUNT = 0;

// Named commands. These replace relays for cars whose locks, windows and so on are
// CAN messages. The values below are PLACEHOLDERS: find your car's real frames
// with the capture/diff tools (docs/can.md) or its DBC file before enabling them.
// A role here takes over the shortcut tools (lock_doors uses the "lock" role).
//  name      role         id      ext    len  data                         repeat  ms
static const CanAction CAN_ACTIONS[] = {
  {"can_lock",   ROLE_LOCK,   0x000, false, 0, {0, 0, 0, 0, 0, 0, 0, 0}, 0, 0},
};
static const int CAN_ACTION_COUNT = 0;  // set to the number of real actions above

// Vehicle speed on the bus, from your car's DBC or an ECU connector. When set, the box
// itself refuses start / ignition commands while the car moves. id 0 = not configured.
// The builder sets this automatically for MegaSquirt, Haltech, Speeduino, rusEFI and Holley.
#ifdef AAC_BUILD_SPEED
static const SpeedSignal CAN_SPEED = AAC_BUILD_SPEED;
#else
//                       id     ext    byte n  bigEnd scale   offset kph
static const SpeedSignal CAN_SPEED = {0x000, false, 0, 2, true, 0.01f, 0.0f, true};
#endif
