#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"  // millis()
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome {
namespace ltc2481 {

// Linear Technology / Analog Devices LTC2481: 16-bit differential delta-sigma
// ADC with programmable gain (1..256), 50/60Hz rejection, integrated
// temperature sensor and on-chip oscillator, I2C interface.
//
// This component is itself the "voltage" sensor. It optionally drives a second
// sensor object for temperature, used when the input source is the internal
// PTAT sensor. Gain / source / sample-count are runtime-settable; a shared
// external timer (see the YAML) calls start_measurement() on each ADC.
class LTC2481 : public Component, public i2c::I2CDevice, public sensor::Sensor {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // --- configured once (from YAML) ---
  void set_vref(float vref) { this->vref_ = vref; }
  void set_temperature_slope(float slope_v_per_c) { this->temp_slope_ = slope_v_per_c; }
  void set_temperature_sensor(sensor::Sensor *s) { this->temperature_sensor_ = s; }

  // --- runtime-settable (from HA selects/switches via lambdas) ---
  void set_gain(int gain);             // 1, 4, 8, 16, 32, 64, 128, 256
  void set_samples(int n) { this->target_samples_ = (n >= 4) ? 4 : 1; }
  void set_use_temperature(bool use_temp) { this->use_temperature_ = use_temp; }

  // Kick off one (non-blocking) measurement cycle. Ignored if one is running.
  void start_measurement();

  // Milliseconds since the last successful conversion was published. Used by a
  // YAML stall-watchdog to detect a hung bus and reboot.
  uint32_t ms_since_ok() const { return millis() - this->last_ok_ms_; }

 protected:
  uint8_t config_byte_() const;
  void publish_result_(int32_t avg_code);
  void abort_(const char *why);

  float vref_{2.5f};
  float temp_slope_{0.00140f};
  sensor::Sensor *temperature_sensor_{nullptr};

  uint8_t gain_code_{0};        // 0..7 -> GS2:GS1:GS0
  uint16_t gain_{1};            // actual gain factor
  bool use_temperature_{false};

  uint8_t target_samples_{1};   // 1 or 4
  uint8_t samples_done_{0};
  int64_t accum_{0};

  enum class State { IDLE, WRITE_CFG, SAMPLE } state_{State::IDLE};
  uint32_t cycle_start_{0};
  uint32_t step_start_{0};
  uint32_t last_io_{0};
  uint32_t last_ok_ms_{0};       // millis() of last successful publish
};

}  // namespace ltc2481
}  // namespace esphome
