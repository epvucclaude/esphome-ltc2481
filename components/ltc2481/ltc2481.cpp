#include "ltc2481.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome {
namespace ltc2481 {

static const char *const TAG = "ltc2481";

// Per-conversion time in 50/60Hz simultaneous-rejection mode is ~147ms; give a
// generous per-step ceiling before we give up on a stuck bus / wrong address.
static const uint32_t STEP_TIMEOUT_MS = 1000;
// Poll the chip for "conversion done" at this cadence (it NACKs while busy).
static const uint32_t READ_POLL_MS = 20;

void LTC2481::setup() {
  // Nothing to initialise on the chip itself: at power-up it defaults to
  // external input / gain 1 / 50-60Hz rejection, and every measurement cycle
  // writes a fresh config byte anyway. Just probe that it's on the bus.
  uint8_t buf[3];
  if (this->read(buf, 3) != i2c::ERROR_OK) {
    ESP_LOGW(TAG, "LTC2481 @ 0x%02X not responding at setup (may just be mid-conversion)",
             this->address_);
  }
  // Seed the stall-watchdog clock from boot so it measures elapsed time sanely.
  this->last_ok_ms_ = millis();
}

void LTC2481::set_gain(int gain) {
  uint8_t code;
  switch (gain) {
    case 1: code = 0; break;
    case 4: code = 1; break;
    case 8: code = 2; break;
    case 16: code = 3; break;
    case 32: code = 4; break;
    case 64: code = 5; break;
    case 128: code = 6; break;
    case 256: code = 7; break;
    default:
      ESP_LOGW(TAG, "Invalid gain %d, using 1", gain);
      code = 0;
      gain = 1;
      break;
  }
  this->gain_code_ = code;
  this->gain_ = static_cast<uint16_t>(gain);

  // Report enough decimals to resolve one LSB at this gain, no more.
  // LSB = VREF / (gain * 2^16).
  double lsb = this->vref_ / (static_cast<double>(gain) * 65536.0);
  int decimals = static_cast<int>(std::ceil(-std::log10(lsb)));
  if (decimals < 0)
    decimals = 0;
  if (decimals > 9)
    decimals = 9;
  this->set_accuracy_decimals(static_cast<int8_t>(decimals));
}

// Config byte layout (MSB..LSB): GS2 GS1 GS0 | reserved(0) | IM FA FB SPD.
// External input, internal oscillator, 50/60Hz simultaneous rejection (FA=FB=0),
// slow/1x speed (SPD=0). Temperature mode sets IM=1 (gain is then forced to 1
// by the chip regardless of the GS bits).
uint8_t LTC2481::config_byte_() const {
  if (this->use_temperature_)
    return 0x08;  // IM=1, FA=FB=0, SPD=0
  return static_cast<uint8_t>(this->gain_code_ << 5);
}

void LTC2481::start_measurement() {
  if (this->state_ != State::IDLE) {
    ESP_LOGV(TAG, "0x%02X: measurement still in progress, skipping trigger", this->address_);
    return;
  }
  this->samples_done_ = 0;
  this->accum_ = 0;
  this->cycle_start_ = millis();
  this->step_start_ = this->cycle_start_;
  this->last_io_ = this->cycle_start_ - READ_POLL_MS;  // allow immediate write
  this->state_ = State::WRITE_CFG;
}

void LTC2481::loop() {
  const uint32_t now = millis();
  switch (this->state_) {
    case State::IDLE:
      return;

    case State::WRITE_CFG: {
      if (now - this->last_io_ < READ_POLL_MS)
        return;
      this->last_io_ = now;
      uint8_t cfg = this->config_byte_();
      // The chip only ACKs a write when it is between conversions (asleep).
      // Writing it starts a fresh conversion using this new config, so the
      // first read we take afterwards already reflects the new settings.
      if (this->write(&cfg, 1) == i2c::ERROR_OK) {
        this->step_start_ = now;
        this->state_ = State::SAMPLE;
      } else if (now - this->cycle_start_ > STEP_TIMEOUT_MS) {
        this->abort_("config write timed out (busy/no ACK)");
      }
      return;
    }

    case State::SAMPLE: {
      if (now - this->last_io_ < READ_POLL_MS)
        return;
      this->last_io_ = now;
      uint8_t b[3];
      // Read NACKs while a conversion is in progress; just keep polling.
      if (this->read(b, 3) == i2c::ERROR_OK) {
        // 24-bit output word: [SIG][MSB][16 data bits][6 config-readback bits].
        uint32_t w = (static_cast<uint32_t>(b[0]) << 16) |
                     (static_cast<uint32_t>(b[1]) << 8) | static_cast<uint32_t>(b[2]);
        // Left-justify into 32 bits (LTC2485-compatible), clear the 6 config
        // readback bits, then flip the sign bit to get two's complement.
        uint32_t lj = (w << 8) & 0xFFFFC0FFu;
        int32_t code = static_cast<int32_t>(lj ^ 0x80000000u);

        this->accum_ += code;
        this->samples_done_++;
        this->step_start_ = now;  // reading auto-started the next conversion

        if (this->samples_done_ >= this->target_samples_) {
          int32_t avg = static_cast<int32_t>(this->accum_ / static_cast<int64_t>(this->target_samples_));
          this->publish_result_(avg);
          this->state_ = State::IDLE;
        }
      } else if (now - this->step_start_ > STEP_TIMEOUT_MS) {
        this->abort_("conversion read timed out");
      }
      return;
    }
  }
}

void LTC2481::publish_result_(int32_t code) {
  // A reading reached this point, so the bus is alive: feed the stall-watchdog.
  this->last_ok_ms_ = millis();

  // FS = 0.5*VREF/GAIN. The left-justified, sign-corrected code spans +/-2^31
  // for +/-VREF at gain 1, so V_in = code/2^31 * VREF / GAIN.
  double frac = static_cast<double>(code) / 2147483648.0;  // / 2^31

  if (this->use_temperature_) {
    // Temperature mode runs single-ended at gain 1; the measured voltage is the
    // PTAT signal. T(K) = V_ptat / SLOPE  ->  T(C) = V_ptat / SLOPE - 273.
    double v_ptat = frac * this->vref_;
    double t_c = v_ptat / this->temp_slope_ - 273.0;
    if (this->temperature_sensor_ != nullptr) {
      this->temperature_sensor_->publish_state(t_c);
    } else {
      ESP_LOGW(TAG, "0x%02X: source=temperature but no temperature sensor configured", this->address_);
    }
  } else {
    double v = frac * this->vref_ / static_cast<double>(this->gain_);
    this->publish_state(v);
  }
}

void LTC2481::abort_(const char *why) {
  ESP_LOGW(TAG, "0x%02X: measurement aborted: %s", this->address_, why);
  this->state_ = State::IDLE;
}

void LTC2481::dump_config() {
  ESP_LOGCONFIG(TAG, "LTC2481:");
  LOG_I2C_DEVICE(this);
  ESP_LOGCONFIG(TAG, "  VREF: %.4f V", this->vref_);
  ESP_LOGCONFIG(TAG, "  Initial gain: %u", this->gain_);
  ESP_LOGCONFIG(TAG, "  Initial source: %s", this->use_temperature_ ? "temperature" : "external");
  ESP_LOGCONFIG(TAG, "  Samples/reading: %u", this->target_samples_);
  ESP_LOGCONFIG(TAG, "  Rejection: 50/60Hz simultaneous, internal oscillator, slow mode");
  LOG_SENSOR("  ", "Voltage", this);
  if (this->temperature_sensor_ != nullptr) {
    LOG_SENSOR("  ", "Temperature", this->temperature_sensor_);
    ESP_LOGCONFIG(TAG, "  Temp slope: %.5f V/degC", this->temp_slope_);
  }
}

}  // namespace ltc2481
}  // namespace esphome
