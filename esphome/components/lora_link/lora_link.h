#pragma once

#include <cinttypes>
#include <span>
#include <string>
#include <vector>

#include "esphome/components/spi/spi.h"
#include "esphome/components/sx126x/sx126x.h"
#include "esphome/components/sx126x/sx126x_spi_device.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

#include "lora_auth.h"

namespace esphome {
namespace lora_link {

// Duty-cycled SX1262 receiver for authenticated sender packets. The radio sniffs for a
// preamble on its own; DIO1 wakes the ESP from light sleep only when a packet arrived.
class LoraLink : public Component, public sx126x::SX126xListener {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  // After sx126x, which sets up SPI and resets the radio.
  float get_setup_priority() const override { return setup_priority::PROCESSOR - 1.0f; }

  void set_radio(sx126x::SX126x *radio) { this->radio_ = radio; }
  // SX126x keeps its SPI device private; raw commands go through a second device on the same CS.
  void set_spi_parent(spi::SPIComponent *parent) { this->bus_.set_spi_parent(parent); }
  void set_cs_pin(GPIOPin *pin) { this->bus_.set_cs_pin(pin); }
  void set_busy_pin(GPIOPin *pin) { this->bus_.set_busy_pin(pin); }
  void set_dio1_pin(InternalGPIOPin *pin) { this->dio1_pin_ = pin; }
  void set_rxen_pin(GPIOPin *pin) { this->rxen_pin_ = pin; }
  void set_periods(uint32_t rx_ticks, uint32_t sleep_ticks) {
    this->rx_ticks_ = rx_ticks;
    this->sleep_ticks_ = sleep_ticks;
  }
  void add_device(const std::string &name, uint32_t id, const Key &key);
  void add_on_command_callback(std::function<void(std::string, uint8_t, float, float, float)> &&cb) {
    this->command_callback_.add(std::move(cb));
  }

  // Restart duty-cycled RX, e.g. after transmitting with the sx126x component.
  void rearm();
  // Switch the antenna to the PA path before transmitting with the sx126x component.
  void prepare_tx();

  void on_packet(std::span<const uint8_t> packet, float rssi, float snr) override;

 protected:
  struct Device {
    std::string name;
    uint32_t id;
    Key key;
    uint32_t last;
    ESPPreferenceObject pref;
  };

  static void dio1_isr_(LoraLink *self);
  void enable_wakeup_();
  void command_(uint8_t opcode, const uint8_t *data, size_t len);
  void read_(uint8_t opcode, uint8_t *out, size_t len);
  uint16_t irq_status_();
  void log_noise_floor_();

  sx126x::SX126x *radio_{nullptr};
  sx126x::SX126xSpiDevice bus_;
  InternalGPIOPin *dio1_pin_{nullptr};
  GPIOPin *rxen_pin_{nullptr};
  uint8_t dio1_gpio_{0};
  uint32_t rx_ticks_{0};
  uint32_t sleep_ticks_{0};
  uint32_t last_arm_{0};
  // sx126x may read a packet in its own loop before ours; rearm either way.
  bool rearm_pending_{false};
  std::vector<Device> devices_;
  CallbackManager<void(std::string, uint8_t, float, float, float)> command_callback_;
};

class CommandTrigger : public Trigger<std::string, uint8_t, float, float, float> {
 public:
  explicit CommandTrigger(LoraLink *parent) {
    parent->add_on_command_callback([this](std::string device, uint8_t command, float vdd, float rssi, float snr) {
      this->trigger(device, command, vdd, rssi, snr);
    });
  }
};

}  // namespace lora_link
}  // namespace esphome
