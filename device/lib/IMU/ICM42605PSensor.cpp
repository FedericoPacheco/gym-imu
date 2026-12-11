#include "ICM42605PSensor.hpp"
#include <array>
#include <cstddef>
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

  std::array<uint8_t, 1> whoAmIBuffer;
  bool readSucceeded = false;
  uint8_t attempts = 0;
  constexpr uint8_t MAX_CONNECTION_ATTEMPTS = 5;
  constexpr uint8_t WHO_AM_I_EXPECTED =
      0x42; // Reset value as specified in the datasheet
  do {
    readSucceeded =
        this->readRegisters(ICM42605PSensor::Registers::WHO_AM_I, whoAmIBuffer);
    attempts++;
    if (!readSucceeded)
      rtosTaskDelay(pdMS_TO_TICKS(1000));
  } while (!readSucceeded && attempts < MAX_CONNECTION_ATTEMPTS);

  if (!readSucceeded) {
    this->logger->error("I2C connection failed after %d attempts", attempts);
    return false;
  }
  if (whoAmIBuffer[0] != WHO_AM_I_EXPECTED) {
    this->logger->error("Unexpected WHO_AM_I value: 0x%02X", whoAmIBuffer[0]);
    return false;
  }
  this->logger->debug(
      "I2C connection with the sensor successful (WHO_AM_I(0x%02X) = 0x%02X).",
      ICM42605PSensor::Registers::WHO_AM_I, whoAmIBuffer[0]);

  return true;
}

bool ICM42605PSensor::configureSensor() {
  // See in datasheet: 12.6 Register values modification

  /*
  Summary: turn off sensors
  Bits:
  7,6: 00 (reserved)
  5:    1 (temperature sensor disabled)
  4:    0 (RC oscillator off when gyro/accel are off)
  3,2: 00 (gyro powered off)
  1,0: 00 (accel powered off)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::PWR_MGMT0, 0b00100000)) {
    this->logger->error("Failed to write to PWR_MGMT0 register.");
    return false;
  }

  /*
  Summary: configure gyro scale and "register refresh rate"
  Bits:
  7,6,5:    011 (gyro full-scale = ±250 dps)
  4:          0 (reserved)
  3,2,1,0: 0110 (output data rate (ODR) = 1kHz)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG0,
                           0b01100110)) {
    this->logger->error("Failed to write to GYRO_CONFIG0 register.");
    return false;
  }

  /*
  Summary: configure accel scale and "register refresh rate"
  Bits:
  7,6,5:    011 (accel full-scale = ±2 g)
  4:          0 (reserved)
  3,2,1,0: 0110 (output data rate = 1kHz)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0,
                           0b01100110)) {
    this->logger->error("Failed to write to ACCEL_CONFIG0 register.");
    return false;
  }

  /*
  Summary: turn on sensors in low noise mode
  Bits:
  7,6: 00 (reserved)
  5:    0 (temperature sensor enabled)
  4:    0 (RC oscillator off when gyro/accel are off)
  3,2: 11 (gyro in low noise mode)
  1,0: 11 (accel in low noise mode)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::PWR_MGMT0, 0b00001111)) {
    this->logger->error("Failed to write to PWR_MGMT0 register.");
    return false;
  }
  // Gyro needs to be turned on for at least 45ms, and
  // there should not be any register writes for 200 microseconds
  rtosTaskDelay(pdMS_TO_TICKS(2 * 45));

  return true;
}

std::optional<IMUSample> ICM42605PSensor::readSync() {
  /*
  Trick: The registers are contiguous, so perform one big burst read instead of
  performing sequential I2C transactions to read each temp/accel/gyro register.
  Problem: Risk of reading inconsistent data due to the sensor updating its
  registers in the middle. This issue is more likely if the clock speed is low
  and the ODR is high (BE CAREFUL!).
  */

  std::array<uint8_t, 12> imuSampleBuffer;
  if (!this->readRegisters(ICM42605PSensor::Registers::ACCEL_DATA_X1,
                           imuSampleBuffer)) {
    this->logger->error("Failed to read accel/gyro/timestamp registers.");
    return std::nullopt;
  }

  const auto rawAccelX = this->toInt16(imuSampleBuffer[0], imuSampleBuffer[1]);
  const auto rawAccelY = this->toInt16(imuSampleBuffer[2], imuSampleBuffer[3]);
  const auto rawAccelZ = this->toInt16(imuSampleBuffer[4], imuSampleBuffer[5]);
  const auto rawGyroRoll =
      this->toInt16(imuSampleBuffer[6], imuSampleBuffer[7]);
  const auto rawGyroPitch =
      this->toInt16(imuSampleBuffer[8], imuSampleBuffer[9]);
  const auto rawGyroYaw =
      this->toInt16(imuSampleBuffer[10], imuSampleBuffer[11]);

  /*
  Resolution: 16 bits
  Integer scale: from [-2**15, 2**15) = [-32768, 32768)
  Conversion: rawValue / 32768.0 * fullScale (e.g. 2g, 250 dps)
  */
  const float accelSlope = (2.0 * g) / 32768.0;
  const float gyroSlope = (250.0) / 32768.0;

  return IMUSample{.a{.x = rawAccelX * accelSlope,
                      .y = rawAccelY * accelSlope,
                      .z = rawAccelZ * accelSlope},
                   .w{.roll = rawGyroRoll * gyroSlope,
                      .pitch = rawGyroPitch * gyroSlope,
                      .yaw = rawGyroYaw * gyroSlope},
                   .seq = this->getNextSeq()};
}

// TODO: implement
std::optional<IMUSample> ICM42605PSensor::readAsync() { return std::nullopt; }
// TODO: implement
void ICM42605PSensor::beginAsync() {}
// TODO: implement
void ICM42605PSensor::requestStopAsync() {}

// When multiple registers are read, the sensor auto-increments the register
// address, allowing for a burst read.
template <std::size_t N>
bool ICM42605PSensor::readRegisters(const uint8_t startAddress,
                                    std::array<uint8_t, N> &outputBuffer) {
  if (outputBuffer.empty()) {
    return false;
  }

  const std::array<uint8_t, 1> addressBuffer = {startAddress};
  const esp_err_t result = i2c_master_transmit_receive(
      this->deviceHandle, addressBuffer.data(), addressBuffer.size(),
      outputBuffer.data(), outputBuffer.size(),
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
    this->logger->error("Unknown error during I2C transaction: %d", result);
    return false;
  }
  return true;
}

bool ICM42605PSensor::writeRegister(const uint8_t address,
                                    const uint8_t value) {
  const std::array<uint8_t, 2> data = {address, value};

  const esp_err_t result =
      i2c_master_transmit(this->deviceHandle, data.data(), data.size(),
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
    this->logger->error("Unknown error during I2C transaction: %d", result);
    return false;
  }
  return true;
}

inline int16_t ICM42605PSensor::toInt16(const uint8_t msb, const uint8_t lsb) {
  return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8) |
                              static_cast<uint16_t>(lsb));
}

inline uint32_t ICM42605PSensor::getNextSeq() {
  // Returns the value before the increment
  return this->nextSeq.fetch_add(1, std::memory_order_relaxed);
}
inline void ICM42605PSensor::resetNextSeq() {
  this->nextSeq.store(0, std::memory_order_relaxed);
}