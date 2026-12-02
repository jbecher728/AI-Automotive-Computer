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
