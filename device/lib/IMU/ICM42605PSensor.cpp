#include "ICM42605PSensor.hpp"

// -----------------------------------------------------------------------------------
// Public methods

std::unique_ptr<ICM42605PSensor>
ICM42605PSensor::create(LoggerPort *logger,
                        std::unique_ptr<NotificationRunner> runner,
                        gpio_num_t SCLPin, gpio_num_t SDAPin, gpio_num_t INTPin,
                        uint32_t clockSpeedHz) {

  if (!logger)
    return nullptr;
  if (!runner)
    return nullptr;

  std::unique_ptr<ICM42605PSensor> imu(new (std::nothrow) ICM42605PSensor(
      logger, std::move(runner), SCLPin, SDAPin, INTPin, clockSpeedHz));
  if (!imu)
    return nullptr;

  if (!imu->initializeI2CBus())
    return nullptr;
  if (!imu->addSensorToI2CBus())
    return nullptr;
  if (!imu->testConnection())
    return nullptr;
  if (!imu->startTask())
    return nullptr;
  if (!imu->configureInterrupts())
    return nullptr;
  if (!imu->configureSensor())
    return nullptr;

  return imu;
}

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

  gpioIntrDisable(this->INTPin);

  if (this->runner) {
    this->runner->stop();
  }

  gpioRemoveISRHandler(this->INTPin);

  this->logger->info("ICM42605P sensor shut down successfully.");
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

  IMUSample sample{.a{.x = rawAccelX * accelSlope,
                      .y = rawAccelY * accelSlope,
                      .z = rawAccelZ * accelSlope},
                   .w{.roll = rawGyroRoll * gyroSlope,
                      .pitch = rawGyroPitch * gyroSlope,
                      .yaw = rawGyroYaw * gyroSlope},
                   .seq = this->getNextSeq()};

  this->logger->debug("Sync read: a=<%.3f, %.3f, %.3f> m/s2, "
                      "w=<%.3f, %.3f, %.3f> deg/s, seq=%lld",
                      sample.a.x, sample.a.y, sample.a.z, sample.w.roll,
                      sample.w.pitch, sample.w.yaw, sample.seq);

  return sample;
}

// TODO: implement
std::optional<IMUSample> ICM42605PSensor::readAsync() { return std::nullopt; }

void ICM42605PSensor::beginAsync() {
  this->logger->info("Starting async reading");
  gpioIntrEnable(this->INTPin);
  this->enableFIFO();
}

void ICM42605PSensor::requestStopAsync() {
  this->logger->info("Stopping async reading");
  this->disableFIFO();
  gpioIntrDisable(this->INTPin);
  this->runner->notify();
}

// -----------------------------------------------------------------------------------
// Private methods

ICM42605PSensor::ICM42605PSensor(LoggerPort *logger,
                                 std::unique_ptr<NotificationRunner> runner,
                                 gpio_num_t SCLPin, gpio_num_t SDAPin,
                                 gpio_num_t INTPin, uint32_t clockSpeedHz)
    : logger(logger), runner(std::move(runner)), SCLPin(SCLPin), SDAPin(SDAPin),
      INTPin(INTPin), clockSpeedHz(clockSpeedHz), busHandle(nullptr),
      deviceHandle(nullptr) {}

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

  RETURN_FALSE_ON_ESP_ERROR(
      i2c_new_master_bus(&masterBusConfig, &this->busHandle), this->logger,
      "Failed to initialize I2C bus");

  this->logger->debug("I2C bus initialized successfully.");

  return true;
}

bool ICM42605PSensor::addSensorToI2CBus() {
  this->logger->debug("Adding sensor to I2C bus.");

  i2c_device_config_t deviceConfig{};
  deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  deviceConfig.device_address = ICM42605PSensor::DEVICE_ADDRESS;
  deviceConfig.scl_speed_hz = this->clockSpeedHz;

  RETURN_FALSE_ON_ESP_ERROR(i2c_master_bus_add_device(this->busHandle,
                                                      &deviceConfig,
                                                      &this->deviceHandle),
                            this->logger, "Failed to add sensor to I2C bus");

  this->logger->debug("Sensor added to I2C bus successfully.");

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

bool ICM42605PSensor::startTask() {
  this->logger->debug("Setting up runner for async reading");

  bool didStart = this->runner->start(ICM42605PSensor::onReadTaskNotification,
                                      static_cast<void *>(this));
  if (!didStart) {
    this->logger->error("Failed to start read runner");
    return false;
  }
  return true;
}

bool ICM42605PSensor::configureInterrupts() {
  const gpio_config_t pinConfig{.pin_bit_mask = 1ULL << this->INTPin,
                                .mode = GPIO_MODE_INPUT,
                                .pull_up_en = GPIO_PULLUP_ENABLE,
                                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                .intr_type = GPIO_INTR_NEGEDGE};

  RETURN_FALSE_ON_ESP_ERROR(gpioSetConfig(&pinConfig), this->logger,
                            "GPIO config failed");

  RETURN_FALSE_ON_ESP_ERROR(
      gpioAddISRHandler(this->INTPin, ICM42605PSensor::isrHandler, this),
      this->logger, "ISR handler add failed");

  return true;
}

bool ICM42605PSensor::configureSensor() {
  /*
  See in datasheet:
    12.5. INT_ASYNC_RESET configuration
    12.6 Register values modification
  */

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
  Summary: configure gyro scale and output data rate ("register refresh rate")
  Bits:
    7,6,5:    011 (gyro full-scale = ±250 dps)
    4:          0 (reserved)
    3,2,1,0: 1000 (output data rate (ODR) = 100Hz)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG0,
                           0b01101000)) {
    this->logger->error("Failed to write to GYRO_CONFIG0 register.");
    return false;
  }

  /*
  Summary: configure accel scale and output data rate ("register refresh rate")
  Bits:
    7,6,5:    011 (accel full-scale = ±2 g)
    4:          0 (reserved)
    3,2,1,0: 1000 (output data rate = 100Hz)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0,
                           0b01101000)) {
    this->logger->error("Failed to write to ACCEL_CONFIG0 register.");
    return false;
  }

  /*
  INT_CONFIG defaults are fine for now:
  - Pulsed: interrupt is a brief spike rather than staying asserted
  - Open drain: the sensor can pull the pin low, but releases it when not
  asserting the interrupt instead of driving it high (requires pull-up resistor)
  - Active low: the interrupt is asserted when the pin is low
  */

  /*
  Summary: enable interrupts for FIFO events on INT1 pin
  Bits:
  7: 0 (reserved)
  6: 0 (disable frame syncronization interrupt)
  5: 0 (disable PLL (phase locked loop) ready interrupt i.e. interrupt when
  clock is stable)
  4: 0 (disable reset interrupt)
  3: 0 (disable data ready on registers interrupt)
  2: 1 (enable FIFO threshold interrupt)
  1: 1 (enable FIFO full interrupt)
  0: 0 (disable UI AGC (automatic gain control) ready interrupt i.e. interrupt
  when sensor begins producing good measurements)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::INT_SOURCE0,
                           0b00000110)) {
    this->logger->error("Failed to write to INT_SOURCE0 register.");
    return false;
  }

  /*
  Summary: define invalid sample value and fifo count format
  Bits:
    7:    0 (invalid sample value = -32768)
    6:    1 (fifo count reported in records/packets)
    5:    1 (default, big endian fifo count)
    4:    0 (default, big endian sensor data)
    3,2: 00 (reserved)
    1,0: 10 (disable SPI)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::INTF_CONFIG0,
                           0b01100010)) {
    this->logger->error("Failed to write to INTF_CONFIG0 register.");
    return false;
  }

  /*
  Summary: configure FIFO write behavior
  Bits:
    7,6:             01 (overwrite old packets if FIFO is full)
    5,4,3,2,1,0: 000000 (reserved)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG,
                           0b01000000)) {
    this->logger->error("Failed to write to FIFO_CONFIG register.");
    return false;
  }

  /*
  Summary: configure FIFO read behavior and watermark interrupt
  Bits:
    7:  0 (reserved)
    6:  1 (partial reads enabled)
    5:  1 (trigger interrupt when packetCount >= watermark)
    4:  0 (reserved)
    3:  0 (frame syncronization ("FSYNC") disabled)
    2:  0 (don't save temperature data)
    1:  0 (don't save gyro data)
    0:  0 (don't save accel data)
  Note: temperature/gyro/accel data storage in FIFO is enabled later by calling
  enableFIFO(). Despite streaming being enabled, data is not stored as indicated
  in the section 6.2. FIFO header: "Note at least HEADER_ACCEL or HEADER_GYRO
  must be set for a sensor data packet to be set."
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG1,
                           0b01100000)) {
    this->logger->error("Failed to write to FIFO_CONFIG1 register.");
    return false;
  }

  /*
  Summary: set upper and lower bytes of FIFO watermark
  Packet size: 16 bytes
  Queue capacity: (2048-16*2)/16 = 126 packets (1.26s of data at 100Hz sampling
  rate)
  Chosen value: ceil(1/3 * 126) = 42 (0x002a)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG2, 0x2a) ||
      !this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG3, 0x00)) {
    this->logger->error("Failed to write to FIFO watermark registers "
                        "(FIFO_CONFIG2/FIFO_CONFIG3).");
    return false;
  }

  /*
  Summary: allow INT1/INT2 operation
  Bits:
    7:          0 (reserved)
    6,5:       00 (default, longer pulse/de-assertion durations for ODR < 4kHz)
    4:          0 (proper pin operation)
    3,2,1,0: 0000 (reserved)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::INT_CONFIG1,
                           0b00000000)) {
    this->logger->error("Failed to write to INT_CONFIG1 register.");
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

void IRAM_ATTR ICM42605PSensor::isrHandler(void *arg) {
  ICM42605PSensor *self = static_cast<ICM42605PSensor *>(arg);
  if (self && self->runner)
    self->runner->notifyFromISR();
}

void ICM42605PSensor::onReadTaskNotification(void *arg,
                                             uint32_t notificationValue) {
  ICM42605PSensor *self = static_cast<ICM42605PSensor *>(arg);
  if (!self)
    return;

  self->logger->debug("Notification received!");
}

bool ICM42605PSensor::enableFIFO() {
  /*
  Summary: enable data storage in FIFO
  Bits:
    7,6,5,4,3: 01100 (previous config)
    2:             1 (save temperature data)
    1:             1 (save gyro data)
    0:             1 (save accel data)
  Note: FIFO config can be changed "on the fly" as indicated in the section 6.4.
  FIFO configuration registers: "The values of these bits may change while the
  FIFO is being filled without corruption of the FIFO"
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG1,
                           0b01100111)) {
    this->logger->error(
        "Failed to enable FIFO writes by writing to FIFO_CONFIG1 register.");
    return false;
  }
  return true;
}
bool ICM42605PSensor::disableFIFO() {
  /*
  Use same value as in configureSensor(). Remaining packets can still be read
  provided that FIFO is not in "bypass mode" (see FIFO_CONFIG) or the FIFO is
  flushed (see SIGNAL_PATH_RESET)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::FIFO_CONFIG1,
                           0b01100000)) {
    this->logger->error(
        "Failed to disable FIFO writes by writing to FIFO_CONFIG1 register.");
    return false;
  }
  return true;
}

inline uint32_t ICM42605PSensor::getNextSeq() {
  // Returns the value before the increment
  return this->nextSeq.fetch_add(1, std::memory_order_relaxed);
}
inline void ICM42605PSensor::resetNextSeq() {
  this->nextSeq.store(0, std::memory_order_relaxed);
}

template <std::size_t N>
bool ICM42605PSensor::readRegisters(const uint8_t startAddress,
                                    std::array<uint8_t, N> &outputBuffer) {

  // When multiple registers are read, the sensor auto-increments the register
  // address, allowing for a burst read.

  if (outputBuffer.empty())
    return false;

  const std::array<uint8_t, 1> addressBuffer = {startAddress};
  const esp_err_t result = i2c_master_transmit_receive(
      this->deviceHandle, addressBuffer.data(), addressBuffer.size(),
      outputBuffer.data(), outputBuffer.size(),
      ICM42605PSensor::TRANSACTION_TIMEOUT_MS);

  RETURN_FALSE_ON_ESP_ERROR(result, this->logger,
                            "I2C read transaction failed");
  return true;
}

bool ICM42605PSensor::writeRegister(const uint8_t address,
                                    const uint8_t value) {
  const std::array<uint8_t, 2> data = {address, value};

  const esp_err_t result =
      i2c_master_transmit(this->deviceHandle, data.data(), data.size(),
                          ICM42605PSensor::TRANSACTION_TIMEOUT_MS);

  RETURN_FALSE_ON_ESP_ERROR(result, this->logger,
                            "I2C write transaction failed");
  return true;
}

inline int16_t ICM42605PSensor::toInt16(const uint8_t msb, const uint8_t lsb) {
  return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8) |
                              static_cast<uint16_t>(lsb));
}
