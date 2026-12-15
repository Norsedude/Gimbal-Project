#pragma once

// MSPM0G3507 GPIO driver, implementing the lab1::output_pin and
// lab1::input_pin interfaces (hal/gpio.hpp) directly against registers.
// Carried over from lab 1. The gimbal uses only the output pin (the heartbeat
// LED); the input pin is here for lab 5, whose sensor board reads a button.
//
// Register names, offsets, and bit positions are from the MSPM0G350x TRM,
// chapter 10 (GPIO) and chapter 7 (IOMUX).

#include <cstddef>
#include <cstdint>

#include "../hal/gpio.hpp"

namespace mspm0 {

constexpr std::uintptr_t gpioa = 0x400A0000;
constexpr std::uintptr_t gpiob = 0x400A2000;

// Byte offsets of the GPIO registers this driver uses, taken directly from
// the TRM. Each offset is a fact you can check straight against the
// datasheet, instead of a struct whose correctness depends on summing every
// preceding reserved gap by hand.
namespace gpio_reg {
constexpr std::size_t power_enable = 0x800;
constexpr std::size_t data_out = 0x1280;
constexpr std::size_t data_out_set = 0x1290;
constexpr std::size_t data_out_clear = 0x12A0;
constexpr std::size_t output_enable = 0x12C0;
constexpr std::size_t data_in = 0x1380;
}  // namespace gpio_reg

inline std::uint32_t volatile& gpio_access(std::uintptr_t p_port,
                                           std::size_t p_reg)
{
  return *reinterpret_cast<std::uint32_t volatile*>(p_port + p_reg);
}

constexpr std::uintptr_t iomux_address = 0x40428000;

/// PINCMn is at IOMUX base + 4 * n.
inline std::uint32_t volatile& gpio_pin_mux(unsigned p_pincm)
{
  return *reinterpret_cast<std::uint32_t volatile*>(
    iomux_address + (p_pincm * sizeof(std::uint32_t)));
}

// PWREN register: a write must carry the unlock KEY in bits 31:24 or the
// write is ignored. ENABLE is bit 0.
constexpr std::uint32_t gpio_pwren_key = 0x26U << 24;
constexpr std::uint32_t gpio_pwren_enable = 1U << 0;
constexpr std::uint32_t gpio_power_on_value = gpio_pwren_key |
                                              gpio_pwren_enable;

/// PINCM.PF - pin function 1 selects plain GPIO.
constexpr std::uint32_t pin_function_gpio = 1U << 0;
/// PINCM.PC - connect the pin to the selected peripheral function.
constexpr std::uint32_t peripheral_connected = 1U << 7;

/**
 * @brief Digital output pin.
 *
 * The constructor performs the complete hardware setup - power the port, mux
 * the pin to GPIO, enable the output driver - so the pin is usable the moment
 * the object exists. There is no second initialization step.
 */
class output_pin final : public lab1::output_pin
{
public:
  /**
   * @param p_port - gpioa or gpiob
   * @param p_pin - pin number within that port
   * @param p_pincm - IOMUX slot for the physical pin
   */
  output_pin(std::uintptr_t p_port, unsigned p_pin, unsigned p_pincm)
    : m_port(p_port)
    , m_mask(1U << p_pin)
    , m_pincm(p_pincm)
  {
    driver_configure({});
  }

private:
  bool driver_configure(settings const&) override
  {
    gpio_access(m_port, gpio_reg::power_enable) = gpio_power_on_value;
    gpio_pin_mux(m_pincm) = pin_function_gpio | peripheral_connected;
    gpio_access(m_port, gpio_reg::output_enable) |= m_mask;
    return true;
  }

  void driver_level(bool p_high) override
  {
    // Separate set and clear registers, so changing one pin never
    // read-modify-writes the others.
    gpio_access(m_port,
                p_high ? gpio_reg::data_out_set : gpio_reg::data_out_clear) =
      m_mask;
  }

  [[nodiscard]] bool driver_level() override
  {
    return (gpio_access(m_port, gpio_reg::data_out) & m_mask) != 0;
  }

  std::uintptr_t m_port;
  std::uint32_t m_mask;
  unsigned m_pincm;
};

// PINCM bits that only an input pin needs: INENA enables the input buffer,
// and the two resistor bits select an internal pull-up or pull-down. A pin
// with neither floats, so a button needs one of them.
constexpr std::uint32_t input_enable = 1U << 18;
constexpr std::uint32_t pull_up_enable = 1U << 17;
constexpr std::uint32_t pull_down_enable = 1U << 16;

/**
 * @brief Digital input pin.
 *
 * Like output_pin, the constructor performs the complete setup - power the
 * port, mux the pin to GPIO, enable the input buffer, and select the resistor
 * - so the pin is readable as soon as the object exists.
 */
class input_pin final : public lab1::input_pin
{
public:
  /**
   * @param p_port - gpioa or gpiob
   * @param p_pin - pin number within that port
   * @param p_pincm - IOMUX slot for the physical pin
   * @param p_resistor - internal pull applied to the pin
   */
  input_pin(std::uintptr_t p_port,
            unsigned p_pin,
            unsigned p_pincm,
            lab1::pin_resistor p_resistor = lab1::pin_resistor::pull_up)
    : m_port(p_port)
    , m_mask(1U << p_pin)
    , m_pincm(p_pincm)
  {
    driver_configure({ .resistor = p_resistor });
  }

private:
  bool driver_configure(settings const& p_settings) override
  {
    auto value = pin_function_gpio | peripheral_connected | input_enable;

    if (p_settings.resistor == lab1::pin_resistor::pull_up) {
      value |= pull_up_enable;
    } else if (p_settings.resistor == lab1::pin_resistor::pull_down) {
      value |= pull_down_enable;
    }

    gpio_access(m_port, gpio_reg::power_enable) = gpio_power_on_value;
    gpio_pin_mux(m_pincm) = value;
    return true;
  }

  [[nodiscard]] bool driver_level() override
  {
    return (gpio_access(m_port, gpio_reg::data_in) & m_mask) != 0;
  }

  std::uintptr_t m_port;
  std::uint32_t m_mask;
  unsigned m_pincm;
};

}  // namespace mspm0
