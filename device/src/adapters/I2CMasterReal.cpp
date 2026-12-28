#include "I2CMasterReal.hpp"

esp_err_t I2CMasterReal::newMasterBus(
    const i2c_master_bus_config_t &config,
    i2c_master_bus_handle_t *busHandle) {
  return i2c_new_master_bus(&config, busHandle);
}

esp_err_t I2CMasterReal::addDevice(
    i2c_master_bus_handle_t busHandle, const i2c_device_config_t &config,
    i2c_master_dev_handle_t *deviceHandle) {
  return i2c_master_bus_add_device(busHandle, &config, deviceHandle);
}

esp_err_t I2CMasterReal::removeDevice(
    i2c_master_dev_handle_t deviceHandle) {
  return i2c_master_bus_rm_device(deviceHandle);
}

esp_err_t I2CMasterReal::deleteMasterBus(
    i2c_master_bus_handle_t busHandle) {
  return i2c_del_master_bus(busHandle);
}

esp_err_t I2CMasterReal::transmitReceive(
    i2c_master_dev_handle_t deviceHandle, const uint8_t *writeBuffer,
    size_t writeSize, uint8_t *readBuffer, size_t readSize, int timeoutMs) {
  return i2c_master_transmit_receive(deviceHandle, writeBuffer, writeSize,
                                      readBuffer, readSize, timeoutMs);
}

esp_err_t I2CMasterReal::transmit(i2c_master_dev_handle_t deviceHandle,
                                  const uint8_t *writeBuffer,
                                  size_t writeSize, int timeoutMs) {
  return i2c_master_transmit(deviceHandle, writeBuffer, writeSize, timeoutMs);
}
