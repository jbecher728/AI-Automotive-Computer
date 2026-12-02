// AI Automotive Computer: glue between CanCore (can_logic.h) and the ESP32's
// built-in CAN controller (TWAI). Everything ESP32-specific about CAN is here.
#pragma once
#include "driver/twai.h"
#include "can_logic.h"
#include "config.h"

namespace canbus {

static bool running = false;
static bool listenOnly = true;
static uint32_t lastRecoveryMs = 0;

inline bool sendFrame(const CanFrame& f) {
  if (!running || listenOnly) return false;
  twai_message_t m = {};
  m.identifier = f.id;
  m.extd = f.ext ? 1 : 0;
  m.data_length_code = f.len;
  memcpy(m.data, f.data, f.len);
  return twai_transmit(&m, pdMS_TO_TICKS(5)) == ESP_OK;
}

inline twai_timing_config_t timing() {
  switch (CAN_BITRATE) {
    case 125000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS(); return t; }
    case 250000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS(); return t; }
    case 1000000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS(); return t; }
    default: { twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS(); return t; }
  }
}

inline bool begin() {
  if (!CAN_ENABLED) return false;
  listenOnly = !CAN_TX_ENABLED;
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN,
                                                        listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 16;
  twai_timing_config_t t = timing();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  running = twai_start() == ESP_OK;
  return running;
}

// Drain the receive queue into CanCore and recover from bus-off.
inline void poll(CanCore& core, uint32_t now) {
  if (!running) return;
  twai_message_t m;
  for (int i = 0; i < 64 && twai_receive(&m, 0) == ESP_OK; i++) {
    if (m.rtr) continue;
    CanFrame f;
    f.id = m.identifier;
    f.ext = m.extd;
    f.len = m.data_length_code > 8 ? 8 : m.data_length_code;
    memcpy(f.data, m.data, f.len);
    core.onFrame(f, now);
  }
  twai_status_info_t s;
  if (twai_get_status_info(&s) == ESP_OK) {
    if (s.state == TWAI_STATE_BUS_OFF && now - lastRecoveryMs > 1000) {
      lastRecoveryMs = now;
      twai_initiate_recovery();
    } else if (s.state == TWAI_STATE_STOPPED) {
      twai_start();
    }
  }
}

inline const char* stateName() {
  if (!CAN_ENABLED) return "disabled";
  if (!running) return "not started";
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return "unknown";
  switch (s.state) {
    case TWAI_STATE_RUNNING: return "running";
    case TWAI_STATE_BUS_OFF: return "bus_off";
    case TWAI_STATE_RECOVERING: return "recovering";
    default: return "stopped";
  }
}

inline void counters(uint32_t& txErr, uint32_t& rxErr, uint32_t& busErr, uint32_t& missed) {
  twai_status_info_t s = {};
  if (running) twai_get_status_info(&s);
  txErr = s.tx_error_counter;
  rxErr = s.rx_error_counter;
  busErr = s.bus_error_count;
  missed = s.rx_missed_count;
}

}  // namespace canbus
