#include "lora_link.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "esphome/core/log.h"

#ifdef USE_ESP32
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#endif

namespace esphome {
namespace lora_link {

static const char *const TAG = "lora_link";

static constexpr uint8_t OPCODE_SET_RX_DUTY_CYCLE = 0x94;
static constexpr uint8_t OPCODE_CLEAR_IRQ_STATUS = 0x02;
static constexpr uint8_t OPCODE_SET_DIO_IRQ_PARAMS = 0x08;
static constexpr uint8_t OPCODE_GET_IRQ_STATUS = 0x12;
static constexpr uint8_t OPCODE_GET_RSSI_INST = 0x15;
// Noise floor sampled once per re-arm in continuous RX, ~20 ms in total.
static constexpr uint32_t NOISE_SETTLE_MS = 8;
static constexpr int NOISE_SAMPLES = 16;
static constexpr uint32_t NOISE_INTERVAL_US = 750;
static constexpr uint16_t IRQ_RX_DONE = 1 << 1;
static constexpr uint16_t IRQ_PREAMBLE = 1 << 2;
static constexpr uint16_t IRQ_HEADER_VALID = 1 << 4;
static constexpr uint16_t IRQ_HEADER_ERR = 1 << 5;
static constexpr uint16_t IRQ_CRC_ERR = 1 << 6;
static constexpr uint16_t IRQ_TIMEOUT = 1 << 9;
static constexpr uint16_t IRQ_DIO1 = IRQ_RX_DONE | IRQ_HEADER_ERR | IRQ_CRC_ERR | IRQ_TIMEOUT;
static constexpr uint16_t IRQ_MASK = IRQ_DIO1 | IRQ_PREAMBLE | IRQ_HEADER_VALID;
static constexpr uint32_t BUSY_TIMEOUT_MS = 20;
static constexpr uint32_t REARM_INTERVAL_MS = 60000;
// VDD from the fob's 8-bit FVR (1.024 V) reading against VDD.
static constexpr float FVR_SCALE = 1.024f * 256.0f;

void LoraLink::add_device(const std::string &name, uint32_t id, const Key &key) {
  this->devices_.push_back(Device{name, id, key, 0, {}});
}

void LoraLink::setup() {
  if (this->radio_->is_failed()) {
    this->mark_failed(LOG_STR("sx126x failed"));
    return;
  }
  this->busy_pin_->setup();
  if (this->rxen_pin_ != nullptr)
    this->rxen_pin_->setup();
  for (auto &d : this->devices_) {
    char name[20];
    snprintf(name, sizeof name, "lora_link_%08" PRIx32, d.id);
    d.pref = global_preferences->make_preference<uint32_t>(fnv1_hash(name));
    if (!d.pref.load(&d.last))
      d.last = 0;
  }
  this->radio_->register_listener(this);

#ifdef USE_ESP32
  // Replace sx126x's rising-edge handler: the level wakeup below would retrigger it endlessly.
  this->dio1_gpio_ = this->dio1_pin_->get_pin();
  gpio_isr_handler_remove(static_cast<gpio_num_t>(this->dio1_gpio_));
  this->dio1_pin_->attach_interrupt(&LoraLink::dio1_isr_, this, gpio::INTERRUPT_ANY_EDGE);
  if (esp_sleep_enable_gpio_wakeup() != ESP_OK) {
    this->mark_failed(LOG_STR("GPIO wakeup unavailable"));
    return;
  }
#endif
  this->rearm();
}

#ifdef USE_ESP32
void IRAM_ATTR LoraLink::dio1_isr_(LoraLink *self) {
  gpio_ll_intr_disable(&GPIO, static_cast<gpio_num_t>(self->dio1_gpio_));
  self->enable_loop_soon_any_context();
}
#endif

void LoraLink::enable_wakeup_() {
#ifdef USE_ESP32
  auto gpio_num = static_cast<gpio_num_t>(this->dio1_gpio_);
  if (gpio_wakeup_enable(gpio_num, GPIO_INTR_HIGH_LEVEL) != ESP_OK || gpio_intr_enable(gpio_num) != ESP_OK)
    this->status_set_error(LOG_STR("DIO1 wakeup configuration failed"));
#endif
}

void LoraLink::wait_busy_() {
  uint32_t start = millis();
  while (this->busy_pin_->digital_read()) {
    if (millis() - start > BUSY_TIMEOUT_MS) {
      this->status_set_warning(LOG_STR("Radio busy timeout"));
      return;
    }
  }
}

void LoraLink::command_(uint8_t opcode, const uint8_t *data, size_t len) {
  this->radio_->enable();
  this->wait_busy_();
  this->radio_->transfer_byte(opcode);
  for (size_t i = 0; i < len; i++)
    this->radio_->transfer_byte(data[i]);
  this->radio_->disable();
}

void LoraLink::read_(uint8_t opcode, uint8_t *out, size_t len) {
  this->radio_->enable();
  this->wait_busy_();
  this->radio_->transfer_byte(opcode);
  this->radio_->transfer_byte(0x00);  // status
  for (size_t i = 0; i < len; i++)
    out[i] = this->radio_->transfer_byte(0x00);
  this->radio_->disable();
}

uint16_t LoraLink::irq_status_() {
  uint8_t buf[2];
  this->read_(OPCODE_GET_IRQ_STATUS, buf, sizeof buf);
  return (buf[0] << 8) | buf[1];
}

void LoraLink::log_noise_floor_() {
  this->radio_->set_mode_standby(sx126x::STDBY_RC);
  this->radio_->set_mode_rx();
  delay(NOISE_SETTLE_MS);
  float sum = 0, max = -200;
  for (int i = 0; i < NOISE_SAMPLES; i++) {
    uint8_t raw;
    this->read_(OPCODE_GET_RSSI_INST, &raw, 1);
    float dbm = raw / -2.0f;
    sum += dbm;
    max = std::max(max, dbm);
    delayMicroseconds(NOISE_INTERVAL_US);
  }
  ESP_LOGI(TAG, "Noise floor: avg %.1f dBm, max %.1f dBm", sum / NOISE_SAMPLES, max);
}

void LoraLink::rearm() {
  static const uint8_t CLEAR_ALL[2] = {0xFF, 0xFF};
  // Preamble/header flags are latched for diagnostics; DIO1 wakes on RxDone, header/CRC error and timeout.
  static const uint8_t IRQ_PARAMS[8] = {uint8_t(IRQ_MASK >> 8), uint8_t(IRQ_MASK), uint8_t(IRQ_DIO1 >> 8),
                                        uint8_t(IRQ_DIO1), 0, 0, 0, 0};
  this->radio_->set_mode_standby(sx126x::STDBY_RC);
  if (this->rxen_pin_ != nullptr)
    this->rxen_pin_->digital_write(true);
  this->command_(OPCODE_CLEAR_IRQ_STATUS, CLEAR_ALL, sizeof CLEAR_ALL);
  // Sets symbol timeout 0 and enters continuous RX.
  this->radio_->set_mode_rx();
  this->command_(OPCODE_SET_DIO_IRQ_PARAMS, IRQ_PARAMS, sizeof IRQ_PARAMS);
  if (this->sleep_ticks_ != 0) {
    this->radio_->set_mode_standby(sx126x::STDBY_RC);
    uint8_t buf[6] = {
        uint8_t(this->rx_ticks_ >> 16),    uint8_t(this->rx_ticks_ >> 8),    uint8_t(this->rx_ticks_),
        uint8_t(this->sleep_ticks_ >> 16), uint8_t(this->sleep_ticks_ >> 8), uint8_t(this->sleep_ticks_),
    };
    this->command_(OPCODE_SET_RX_DUTY_CYCLE, buf, sizeof buf);
  }
  this->last_arm_ = millis();
  this->enable_wakeup_();
}

void LoraLink::prepare_tx() {
  this->radio_->set_mode_standby(sx126x::STDBY_RC);
  if (this->rxen_pin_ != nullptr)
    this->rxen_pin_->digital_write(false);
}

void LoraLink::loop() {
  if (this->dio1_pin_->digital_read()) {
    uint16_t irq = this->irq_status_();
    ESP_LOGI(TAG, "DIO1: IRQ 0x%04X%s%s%s", irq, irq & IRQ_HEADER_ERR ? " header-error" : "",
             irq & IRQ_CRC_ERR ? " crc-error" : "", irq & IRQ_TIMEOUT ? " timeout" : "");
    // Reads and clears the IRQ, then calls on_packet() on RxDone; the radio is in STDBY_RC afterwards.
    this->radio_->loop();
    this->rearm();
    return;
  }
  if (millis() - this->last_arm_ > REARM_INTERVAL_MS) {
    uint16_t irq = this->irq_status_();
    if (irq & (IRQ_PREAMBLE | IRQ_HEADER_VALID))
      ESP_LOGW(TAG, "Preamble%s seen without a packet (IRQ 0x%04X)", irq & IRQ_HEADER_VALID ? " and header" : "", irq);
    this->log_noise_floor_();
    this->rearm();
    return;
  }
  this->enable_wakeup_();
}

void LoraLink::on_packet(const std::vector<uint8_t> &packet, float rssi, float snr) {
  Packet p;
  if (!parse(packet.data(), packet.size(), p)) {
    ESP_LOGW(TAG, "Dropped %u-byte packet (not protocol v%u)", unsigned(packet.size()), PROTOCOL_VERSION);
    return;
  }
  for (auto &d : this->devices_) {
    if (d.id != p.id)
      continue;
    if (!mac_valid(packet.data(), d.key)) {
      ESP_LOGW(TAG, "%s: bad MAC, dropped", d.name.c_str());
      return;
    }
    if (p.counter <= d.last) {
      ESP_LOGW(TAG, "%s: replayed counter %" PRIu32 " (last %" PRIu32 "), dropped", d.name.c_str(), p.counter, d.last);
      return;
    }
    d.last = p.counter;
    d.pref.save(&d.last);
    global_preferences->sync();
    float vdd = p.data ? FVR_SCALE / p.data : NAN;
    ESP_LOGI(TAG, "%s: command 0x%02X, counter %" PRIu32 ", VDD %.2f V, RSSI %.1f dBm, SNR %.1f dB", d.name.c_str(),
             p.command, p.counter, vdd, rssi, snr);
    this->command_callback_.call(d.name, p.command, vdd, rssi, snr);
    return;
  }
  ESP_LOGW(TAG, "Unknown device %08" PRIX32 ", dropped", p.id);
}

void LoraLink::dump_config() {
  ESP_LOGCONFIG(TAG, "LoRa link:");
  if (this->sleep_ticks_ == 0) {
    ESP_LOGCONFIG(TAG, "  Continuous RX");
  } else {
    ESP_LOGCONFIG(TAG, "  RX window: %.1f ms, sleep: %.1f ms", this->rx_ticks_ * 0.015625f,
                  this->sleep_ticks_ * 0.015625f);
  }
  LOG_PIN("  BUSY Pin: ", this->busy_pin_);
  LOG_PIN("  DIO1 Pin: ", this->dio1_pin_);
  LOG_PIN("  RXEN Pin: ", this->rxen_pin_);
  for (auto &d : this->devices_)
    ESP_LOGCONFIG(TAG, "  Device %s: id %08" PRIX32 ", last counter %" PRIu32, d.name.c_str(), d.id, d.last);
}

}  // namespace lora_link
}  // namespace esphome
