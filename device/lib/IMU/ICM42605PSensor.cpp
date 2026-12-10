#include "ICM42605PSensor.hpp"
#include <cstdint>

ICM42605PSensor::ICM42605PSensor(LoggerPort *logger, gpio_num_t SCLPin,
                                 gpio_num_t SDAPin, gpio_num_t INTPin,
                                 uint32_t clockSpeedHz)
    : logger(logger), SCLPin(SCLPin), SDAPin(SDAPin), INTPin(INTPin),
      clockSpeedHz(clockSpeedHz), busHandle(nullptr), deviceHandle(nullptr) {}

ICM42605PSensor::~ICM42605PSensor() {
  this->logger->info("Shutting down ICM42605P sensor.");

  if (this->deviceHandle) {
    if (i2c_master_bus_rm_device(this->deviceHandle) != ESP_OK) {
      this->logger->error("Failed to remove sensor from I2C bus.");
    }
  }

  if (this->busHandle) {
    // Fine since the sensor is the only one using the bus
    if (i2c_del_master_bus(this->busHandle) != ESP_OK) {
      this->logger->error("Failed to free I2C bus.");
      return;
    }
  }

  this->logger->info("ICM42605P sensor shut down successfully.");
}

std::unique_ptr<ICM42605PSensor>
ICM42605PSensor::create(LoggerPort *logger, gpio_num_t SCLPin,
                        gpio_num_t SDAPin, gpio_num_t INTPin,
                        uint32_t clockSpeedHz) {

  if (!logger)
    return nullptr;

  std::unique_ptr<ICM42605PSensor> imu(new (std::nothrow) ICM42605PSensor(
      logger, SCLPin, SDAPin, INTPin, clockSpeedHz));
  if (!imu)
    return nullptr;

  if (!imu->initializeI2CBus())
    return nullptr;
  if (!imu->addSensorToI2CBus())
    return nullptr;
  if (!imu->testConnection())
    return nullptr;
  if (!imu->configureSensor())
    return nullptr;
  if (!imu->configurePowerMode())
    return nullptr;

  return imu;
}

bool ICM42605PSensor::initializeI2CBus() {
  this->logger->debug("Initializing I2C bus.");

  i2c_master_bus_config_t masterBusConfig{};
  masterBusConfig.i2c_port = -1; // Select automatically
  masterBusConfig.sda_io_num = this->SDAPin;
  masterBusConfig.scl_io_num = this->SCLPin;
  masterBusConfig.clk_source = I2C_CLK_SRC_DEFAULT;
  // Protection against short noisy spikes on the I2C lines. Any pulse
  // shorter than 7 * clockPeriod will be ignored.
  masterBusConfig.glitch_ignore_cnt = 7;
  masterBusConfig.flags.enable_internal_pullup = true;
  esp_err_t result = i2c_new_master_bus(&masterBusConfig, &this->busHandle);

  switch (result) {
  case ESP_OK:
    this->logger->info("I2C bus initialized successfully.");
    break;
  case ESP_ERR_INVALID_ARG:
    this->logger->error("Invalid argument provided for I2C bus.");
    return false;
  case ESP_ERR_NO_MEM:
    this->logger->error("Not enough memory for I2C bus.");
    return false;
  case ESP_ERR_NOT_FOUND:
    this->logger->error("No remaining I2C bus found.");
    return false;
  default:
    this->logger->error("Unknown error during I2C bus initialization.");
    return false;
  }
  return true;
}

bool ICM42605PSensor::addSensorToI2CBus() {
  this->logger->debug("Adding sensor to I2C bus.");

  i2c_device_config_t deviceConfig{};
  deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  deviceConfig.device_address = ICM42605PSensor::DEVICE_ADDRESS;
  deviceConfig.scl_speed_hz = this->clockSpeedHz;

  esp_err_t result = i2c_master_bus_add_device(this->busHandle, &deviceConfig,
                                               &this->deviceHandle);

  switch (result) {
  case ESP_OK:
    this->logger->info("Sensor added to I2C bus successfully.");
    break;
  case ESP_ERR_INVALID_ARG:
    this->logger->error(
        "Invalid argument provided for adding sensor to I2C bus.");
    return false;
  case ESP_ERR_NO_MEM:
    this->logger->error("Not enough memory to add sensor to I2C bus.");
    return false;
  default:
    this->logger->error("Unknown error during adding sensor to I2C bus.");
    return false;
  }
  return true;
}

bool ICM42605PSensor::testConnection() {
  this->logger->debug("Testing I2C connection with the sensor.");

  uint8_t whoAmIBuffer;
  bool readSucceeded = false;
  uint8_t attempts = 0;
  constexpr uint8_t MAX_CONNECTION_ATTEMPTS = 5;
  constexpr uint8_t WHO_AM_I_EXPECTED =
      0x42; // Reset value as specified in the datasheet
  do {
    readSucceeded =
        this->readRegister(ICM42605PSensor::Registers::WHO_AM_I, &whoAmIBuffer);
    attempts++;
    if (!readSucceeded)
      rtosTaskDelay(pdMS_TO_TICKS(1000));
  } while (!readSucceeded && attempts < MAX_CONNECTION_ATTEMPTS);

  if (!readSucceeded) {
    this->logger->error("I2C connection failed after %d attempts", attempts);
    return false;
  }
  if (whoAmIBuffer != WHO_AM_I_EXPECTED) {
    this->logger->error("Unexpected WHO_AM_I value: 0x%02X", whoAmIBuffer);
    return false;
  }
  this->logger->debug(
      "I2C connection with the sensor successful (WHO_AM_I(0x%02X) = 0x%02X).",
      ICM42605PSensor::Registers::WHO_AM_I, whoAmIBuffer);

  return true;
}

// TODO: implement
bool ICM42605PSensor::configureSensor() { return true; }
// TODO: implement
bool ICM42605PSensor::configurePowerMode() { return true; }
// TODO: implement
std::optional<IMUSample> ICM42605PSensor::readSync() { return std::nullopt; }
// TODO: implement
std::optional<IMUSample> ICM42605PSensor::readAsync() { return std::nullopt; }
// TODO: implement
void ICM42605PSensor::beginAsync() {}
// TODO: implement
void ICM42605PSensor::requestStopAsync() {}

bool ICM42605PSensor::readRegister(const uint8_t address,
                                   uint8_t *valueBuffer) {
  if (!valueBuffer) {
    return false;
  }

  uint8_t addressBuffer[1] = {address};
  esp_err_t result = i2c_master_transmit_receive(
      this->deviceHandle, addressBuffer, 1, valueBuffer, 1,
      ICM42605PSensor::TRANSACTION_TIMEOUT_MS);

  switch (result) {
  case ESP_OK:
    break;
  case ESP_ERR_INVALID_ARG:
    this->logger->error("Invalid argument provided for I2C transaction.");
    return false;
  case ESP_ERR_TIMEOUT:
    this->logger->error("I2C transaction timed out.");
    return false;
  default:
    this->logger->error("Unknown error during I2C transaction.");
    return false;
  }

  return true;
}