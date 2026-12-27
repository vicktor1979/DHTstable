#include "dht.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cmath>

namespace esphome::dht {

static const char *const TAG = "dht";

static const char *timeout_stage_str(DHTStable::TimeoutStage stage) {
  switch (stage) {
    case DHTStable::TimeoutStage::ACK_LOW: return "ack_low";
    case DHTStable::TimeoutStage::ACK_HIGH: return "ack_high";
    case DHTStable::TimeoutStage::BIT_LOW: return "bit_low";
    case DHTStable::TimeoutStage::BIT_HIGH: return "bit_high";
    default: return "none";
  }
}

void DHT::setup() {
  // Let ESPHome apply the configured GPIO flags first.
  this->t_pin_->digital_write(true);
  this->t_pin_->setup();
  this->t_pin_->digital_write(true);

  // Preserve ESPHome's pin pull-up setting inside DHTStable.
  const bool pullup = (this->t_pin_->get_flags() & gpio::FLAG_PULLUP) != 0;
  this->dht_stable_.setPullup(pullup);

  // IRQs are disabled only while clocking in the ACK and data bits
  // (not during the wakeup pulse), as in DHTNEW, so a WiFi interrupt
  // cannot make the reader miss an edge mid-frame.
  this->dht_stable_.setDisableIRQ(true);

  this->drive_data_idle_high_();
}

void DHT::drive_data_idle_high_() {
  // Hold DATA actively high between reads (as DHTNEW does) instead of
  // leaving it as a pulled-up input. On long or bundled cables a floating
  // line can pick up glitches that look like a start pulse to the sensor.
  // Only drive it when the line is already high: if a stuck sensor or a
  // short holds DATA low, do not fight it with the GPIO output stage.
  if (!this->t_pin_->digital_read())
    return;
  this->t_pin_->digital_write(true);
  this->t_pin_->pin_mode(gpio::FLAG_OUTPUT);
  this->t_pin_->digital_write(true);
}

void DHT::dump_config() {
  ESP_LOGCONFIG(TAG,
                "DHTStable:\n"
                "  %sModel: %s\n"
                "  Internal pull-up: %s\n"
                "  Attempts per cycle: 1\n"
                "  Offline after timeout cycles: %u",
                this->is_auto_detect_ ? LOG_STR_LITERAL("Auto-detected ") : "",
                this->model_ == DHT_MODEL_DHT11 ? LOG_STR_LITERAL("DHT11")
                                                : LOG_STR_LITERAL("DHT22 or equivalent"),
                ONOFF(this->t_pin_->get_flags() & gpio::FLAG_PULLUP),
                static_cast<unsigned>(OFFLINE_AFTER_TIMEOUT_CYCLES));

  LOG_PIN("  Pin: ", this->t_pin_);
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "Temperature", this->temperature_sensor_);
  LOG_SENSOR("  ", "Humidity", this->humidity_sensor_);
}

void DHT::update() {
  // Do not start another measurement cycle while one is already active.
  if (this->retry_in_progress_) {
    ESP_LOGD(TAG, "Read cycle already in progress, skipping scheduled update");
    return;
  }

  // For AUTO_DETECT, start by trying DHT22 timing.
  if (this->is_auto_detect_ && this->model_ == DHT_MODEL_AUTO_DETECT) {
    this->model_ = DHT_MODEL_DHT22;
  }

  this->retry_in_progress_ = true;
  this->read_attempt_(1);
}

void DHT::start_offline_revival_() {
  ESP_LOGI(TAG,
           "GPIO%u DHT offline revival: holding DATA low for %lu ms",
           static_cast<unsigned>(this->t_pin_->get_pin()),
           static_cast<unsigned long>(REVIVAL_HOLD_LOW_MS));

  this->t_pin_->digital_write(false);
  this->t_pin_->pin_mode(gpio::FLAG_OUTPUT);
  this->t_pin_->digital_write(false);

  this->set_timeout("dht_revival_release", REVIVAL_HOLD_LOW_MS, [this]() {
    // Release DATA back to the actively driven idle-high state.
    this->t_pin_->digital_write(true);
    this->t_pin_->pin_mode(gpio::FLAG_OUTPUT);
    this->t_pin_->digital_write(true);

    this->set_timeout("dht_revival_probe", REVIVAL_SETTLE_MS, [this]() {
      ESP_LOGI(TAG, "GPIO%u DHT offline revival: probing again",
               static_cast<unsigned>(this->t_pin_->get_pin()));
      this->read_attempt_(1);
    });
  });
}

void DHT::read_attempt_(uint8_t attempt) {
  float temperature = NAN;
  float humidity = NAN;

  // One attempt per cycle; detailed error logging only for offline probes,
  // the cycle log below carries the stage for normal failures.
  const bool report_errors = this->sensor_offline_;
  const ReadStatus status = this->read_sensor_(&temperature, &humidity, report_errors);

  // Whatever the outcome, return DATA to the actively driven idle state.
  this->drive_data_idle_high_();

  if (status == ReadStatus::OK) {
    this->publish_reading_(temperature, humidity, attempt);
    return;
  }

  if (this->sensor_offline_) {
    // One lightweight presence probe only. Keep the last known good value.
    if (status == ReadStatus::TIMEOUT) {
      ESP_LOGD(TAG, "GPIO%u DHT sensor still offline - keeping previous values", static_cast<unsigned>(this->t_pin_->get_pin()));
      this->status_set_warning();

      if (++this->offline_probe_count_ >= REVIVAL_EVERY_OFFLINE_PROBES) {
        this->offline_probe_count_ = 0;
        // retry_in_progress_ stays true during the revival sequence so
        // scheduled updates do not start a parallel read.
        this->start_offline_revival_();
      } else {
        this->retry_in_progress_ = false;
      }
    } else {
      // A non-timeout response means the device/data line is responding again.
      this->retry_in_progress_ = false;
      this->sensor_offline_ = false;
      this->consecutive_timeout_cycles_ = 0;
      this->offline_probe_count_ = 0;
      ESP_LOGI(TAG, "GPIO%u DHT sensor is responding again - leaving offline mode", static_cast<unsigned>(this->t_pin_->get_pin()));
      this->status_set_warning();
    }

    return;
  }

  this->finish_failed_cycle_(status, attempt);
}

void DHT::finish_failed_cycle_(ReadStatus status, uint8_t /*attempt*/) {
  this->retry_in_progress_ = false;

  if (status == ReadStatus::TIMEOUT) {
    if (this->consecutive_timeout_cycles_ < 255)
      this->consecutive_timeout_cycles_++;

    ESP_LOGW(TAG,
             "GPIO%u DHT timeout cycle %u/%u stage=%s bit=%u - keeping previous values",
             static_cast<unsigned>(this->t_pin_->get_pin()),
             static_cast<unsigned>(this->consecutive_timeout_cycles_),
             static_cast<unsigned>(OFFLINE_AFTER_TIMEOUT_CYCLES),
             timeout_stage_str(this->dht_stable_.getTimeoutStage()),
             static_cast<unsigned>(this->dht_stable_.getTimeoutBit()));

    if (this->consecutive_timeout_cycles_ >= OFFLINE_AFTER_TIMEOUT_CYCLES) {
      this->sensor_offline_ = true;
      ESP_LOGW(TAG,
               "GPIO%u DHT sensor appears offline - only one probe will be made per update interval",
               static_cast<unsigned>(this->t_pin_->get_pin()));
    }
  } else {
    // It did respond, so it is not considered physically absent.
    this->consecutive_timeout_cycles_ = 0;

    ESP_LOGW(TAG,
             "GPIO%u DHT read failed (%s) - keeping previous values",
             static_cast<unsigned>(this->t_pin_->get_pin()),
             status == ReadStatus::CHECKSUM ? "checksum" : "invalid value");
  }

  this->status_set_warning();

  // Preserve AUTO_DETECT behaviour: after a failed DHT22 cycle,
  // try DHT11 timing on the next regular polling cycle.
  if (this->is_auto_detect_ && this->model_ == DHT_MODEL_DHT22) {
    ESP_LOGW(TAG, "Auto-detect: switching to DHT11 timing for next update");
    this->model_ = DHT_MODEL_DHT11;
  }
}

void DHT::publish_reading_(float temperature, float humidity, uint8_t /*attempt*/) {
  this->retry_in_progress_ = false;

  if (this->sensor_offline_) {
    ESP_LOGI(TAG, "GPIO%u DHT sensor recovered", static_cast<unsigned>(this->t_pin_->get_pin()));
  }

  this->sensor_offline_ = false;
  this->consecutive_timeout_cycles_ = 0;
  this->offline_probe_count_ = 0;

  if (this->temperature_sensor_ != nullptr)
    this->temperature_sensor_->publish_state(temperature);

  if (this->humidity_sensor_ != nullptr)
    this->humidity_sensor_->publish_state(humidity);

  this->status_clear_warning();
}

void DHT::set_dht_model(DHTModel model) {
  this->model_ = model;
  this->is_auto_detect_ = model == DHT_MODEL_AUTO_DETECT;
}

DHT::ReadStatus DHT::read_sensor_(float *temperature, float *humidity, bool report_errors) {
  *temperature = NAN;
  *humidity = NAN;

  const uint8_t pin = this->t_pin_->get_pin();

  int result;
  switch (this->model_) {
    case DHT_MODEL_DHT11:
      result = this->dht_stable_.read11(pin);
      break;

    case DHT_MODEL_AM2302:
      result = this->dht_stable_.read2302(pin);
      break;

    case DHT_MODEL_DHT22:
    case DHT_MODEL_AM2120:
    case DHT_MODEL_RHT03:
    case DHT_MODEL_SI7021:
    case DHT_MODEL_DHT22_TYPE2:
    default:
      result = this->dht_stable_.read22(pin);
      break;
  }

  if (result != DHTLIB_OK) {
    if (result == DHTLIB_ERROR_TIMEOUT) {
      if (report_errors)
        ESP_LOGW(TAG,
                 "GPIO%u DHTStable timeout stage=%s bit=%u",
                 static_cast<unsigned>(pin),
                 timeout_stage_str(this->dht_stable_.getTimeoutStage()),
                 static_cast<unsigned>(this->dht_stable_.getTimeoutBit()));
      return ReadStatus::TIMEOUT;
    }

    if (result == DHTLIB_ERROR_CHECKSUM) {
      if (report_errors)
        ESP_LOGW(TAG, "GPIO%u DHTStable checksum error", static_cast<unsigned>(pin));
      return ReadStatus::CHECKSUM;
    }

    if (report_errors)
      ESP_LOGW(TAG, "GPIO%u DHTStable error: %d", static_cast<unsigned>(pin), result);

    return ReadStatus::OTHER_ERROR;
  }

  const float new_temperature = this->dht_stable_.getTemperature();
  const float new_humidity = this->dht_stable_.getHumidity();

  // Never publish NaN/Inf even if the library returned DHTLIB_OK.
  if (!std::isfinite(new_temperature) || !std::isfinite(new_humidity)) {
    if (report_errors)
      ESP_LOGW(TAG, "GPIO%u DHTStable returned non-finite value", static_cast<unsigned>(pin));
    return ReadStatus::INVALID_VALUE;
  }

  *temperature = new_temperature;
  *humidity = new_humidity;

  ESP_LOGV(TAG,
           "GPIO%u DHTStable read: %.2f °C, %.2f %%",
           static_cast<unsigned>(pin),
           *temperature,
           *humidity);

  return ReadStatus::OK;
}

}  // namespace esphome::dht
