#pragma once

#if defined(UNIT_TEST) && !defined(ESP_PLATFORM)

#include <cstddef>
#include <cstdint>
#include <ports/ESP-IDF/ESPIDFCompatibility.hpp>

using i2c_master_bus_handle_t = void *;
using i2c_master_dev_handle_t = void *;

enum i2c_clock_source_t { I2C_CLK_SRC_DEFAULT };
enum i2c_addr_bit_len_t { I2C_ADDR_BIT_LEN_7 };

struct i2c_master_bus_config_t {
  int i2c_port;
  gpio_num_t sda_io_num;
  gpio_num_t scl_io_num;
  i2c_clock_source_t clk_source;
  uint8_t glitch_ignore_cnt;
  struct {
    bool enable_internal_pullup;
  } flags;
};

struct i2c_device_config_t {
  i2c_addr_bit_len_t dev_addr_length;
  uint16_t device_address;
  uint32_t scl_speed_hz;
};

#else

#include "driver/i2c_master.h"

#endif
