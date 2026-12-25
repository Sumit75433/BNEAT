#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#if defined(BNEAT_TARGET_STM32H7)
  #include "stm32h7xx_hal.h"
  extern SPI_HandleTypeDef hspi1;                  // IMU (up to 24 MHz)
  extern SPI_HandleTypeDef hspi2;                  // Baro / LoRa (up to 10 MHz)
  extern ADC_HandleTypeDef hadc1;                  // Battery & pyro continuity ADC
  extern UART_HandleTypeDef huart2;                // u-blox MAX-M10S GNSS UART
  extern volatile uint16_t g_stm32_adc_dma_buf[16]; // 16-bit circular DMA buffer (3.3 V ref)
#elif defined(BNEAT_TARGET_TEENSY41)
  #include <Arduino.h>
  #include <SPI.h>
#endif

namespace bneat::hal {

enum class BusStatus : uint8_t {
    OK = 0,
    TIMEOUT,
    BUS_ERROR,
    CRC_MISMATCH,
    NOT_READY
};

struct GpioPin {
    uint8_t port{0}; // STM32: 0=A, 1=B, 2=C, 3=D, 4=E; Teensy: unused
    uint16_t pin{0}; // STM32: GPIO_PIN_x bitmask; Teensy: digital pin number
};

#if defined(BNEAT_TARGET_STM32H7)
inline GPIO_TypeDef* stm32_port(uint8_t p) noexcept {
    switch (p) {
        case 0:  return GPIOA;
        case 1:  return GPIOB;
        case 2:  return GPIOC;
        case 3:  return GPIOD;
        case 4:  return GPIOE;
        default: return GPIOA;
    }
}
#endif

struct PlatformHAL {
    static uint32_t micros_now() noexcept {
    #if defined(BNEAT_TARGET_TEENSY41)
        return ::micros();
    #elif defined(BNEAT_TARGET_STM32H7)
        return DWT->CYCCNT / (SystemCoreClock / 1'000'000U);
    #else
        return sitl_micros_;
    #endif
    }

    static BusStatus spi_transfer(uint8_t bus_id, GpioPin cs,
                                  std::span<const uint8_t> tx,
                                  std::span<uint8_t> rx,
                                  uint32_t freq_hz = 10'000'000U) noexcept {
        if (tx.size() != rx.size() || tx.empty()) return BusStatus::BUS_ERROR;
    #if defined(BNEAT_TARGET_TEENSY41)
        SPIClass& spi = (bus_id == 0) ? SPI : SPI1;
        ::digitalWriteFast(cs.pin, LOW);
        spi.beginTransaction(SPISettings(freq_hz, MSBFIRST, SPI_MODE0));
        for (size_t i = 0; i < tx.size(); ++i) rx[i] = spi.transfer(tx[i]);
        spi.endTransaction();
        ::digitalWriteFast(cs.pin, HIGH);
        return BusStatus::OK;
    #elif defined(BNEAT_TARGET_STM32H7)
        (void)freq_hz;
        SPI_HandleTypeDef* hspi = (bus_id == 0) ? &hspi1 : &hspi2;
        HAL_GPIO_WritePin(stm32_port(cs.port), cs.pin, GPIO_PIN_RESET);
        HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(
            hspi, const_cast<uint8_t*>(tx.data()), rx.data(),
            static_cast<uint16_t>(tx.size()), 2U
        );
        HAL_GPIO_WritePin(stm32_port(cs.port), cs.pin, GPIO_PIN_SET);
        return (st == HAL_OK) ? BusStatus::OK : BusStatus::TIMEOUT;
    #else
        (void)bus_id; (void)cs; (void)freq_hz;
        return sitl_spi_hook_ ? sitl_spi_hook_(bus_id, cs, tx, rx) : BusStatus::OK;
    #endif
    }

    static void gpio_write(GpioPin pin, bool high) noexcept {
    #if defined(BNEAT_TARGET_TEENSY41)
        ::digitalWriteFast(pin.pin, high ? HIGH : LOW);
    #elif defined(BNEAT_TARGET_STM32H7)
        HAL_GPIO_WritePin(stm32_port(pin.port), pin.pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    #else
        sitl_gpio_[pin.pin & 0x3F] = high;
    #endif
    }

    static uint16_t adc_read_mv(uint8_t adc_ch) noexcept {
    #if defined(BNEAT_TARGET_TEENSY41)
        return static_cast<uint16_t>((::analogRead(adc_ch) * 3300UL) / 4095UL);
    #elif defined(BNEAT_TARGET_STM32H7)
        const uint32_t raw = g_stm32_adc_dma_buf[adc_ch & 0x0FU];
        return static_cast<uint16_t>((raw * 3300UL) / 65535UL);
    #else
        return sitl_adc_mv_[adc_ch & 0x0F];
    #endif
    }

    static bool uart_read_byte(uint8_t uart_id, uint8_t& out) noexcept {
    #if defined(BNEAT_TARGET_TEENSY41)
        (void)uart_id;
        
