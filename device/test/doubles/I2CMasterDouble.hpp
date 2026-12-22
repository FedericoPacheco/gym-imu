#pragma once

#include <gmock/gmock.h>
#include <ports/I2C/I2CMasterPort.hpp>

class I2CMasterDouble : public I2CMasterPort {
public:
  MOCK_METHOD(esp_err_t, newMasterBus,
              (const i2c_master_bus_config_t &config,
               i2c_master_bus_handle_t *busHandle),
              (override));
  MOCK_METHOD(esp_err_t, addDevice,
              (i2c_master_bus_handle_t busHandle,
               const i2c_device_config_t &config,
               i2c_master_dev_handle_t *deviceHandle),
              (override));
  MOCK_METHOD(esp_err_t, removeDevice,
              (i2c_master_dev_handle_t deviceHandle), (override));
  MOCK_METHOD(esp_err_t, deleteMasterBus,
              (i2c_master_bus_handle_t busHandle), (override));
  MOCK_METHOD(esp_err_t, transmitReceive,
              (i2c_master_dev_handle_t deviceHandle,
               const uint8_t *writeBuffer, size_t writeSize,
               uint8_t *readBuffer, size_t readSize, int timeoutMs),
              (override));
  MOCK_METHOD(esp_err_t, transmit,
              (i2c_master_dev_handle_t deviceHandle,
               const uint8_t *writeBuffer, size_t writeSize, int timeoutMs),
              (override));
};
