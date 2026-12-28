#pragma once

#include <cstddef>
#include <cstdint>
#include <ports/I2C/I2CMasterCompatibility.hpp>

/*
Seam for Espressif's official I2C master driver. Previous I2CPort interface and
classes were a seam for the library https://github.com/natanaeljr/esp32-I2Cbus
that used the legacy I2C driver. Based on experience, the previous two layers of
indirection are unnecessary and are simplified now.
*/

class I2CMasterPort {
public:
  virtual ~I2CMasterPort() = default;

  virtual esp_err_t newMasterBus(const i2c_master_bus_config_t &config,
                                 i2c_master_bus_handle_t *busHandle) = 0;
  virtual esp_err_t addDevice(i2c_master_bus_handle_t busHandle,
                              const i2c_device_config_t &config,
                              i2c_master_dev_handle_t *deviceHandle) = 0;
  virtual esp_err_t removeDevice(i2c_master_dev_handle_t deviceHandle) = 0;
  virtual esp_err_t deleteMasterBus(i2c_master_bus_handle_t busHandle) = 0;
  virtual esp_err_t transmitReceive(i2c_master_dev_handle_t deviceHandle,
                                    const uint8_t *writeBuffer,
                                    size_t writeSize, uint8_t *readBuffer,
                                    size_t readSize, int timeoutMs) = 0;
  virtual esp_err_t transmit(i2c_master_dev_handle_t deviceHandle,
                             const uint8_t *writeBuffer, size_t writeSize,
                             int timeoutMs) = 0;
};
