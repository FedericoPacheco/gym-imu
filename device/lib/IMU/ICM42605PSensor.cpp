#include "ICM42605PSensor.hpp"

ICM42605PSensor::InstanceState ICM42605PSensor::instanceState = {};

// -----------------------------------------------------------------------------------
// Public methods

ICM42605PSensor *ICM42605PSensor::getInstance(
    LoggerPort *logger,
    std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
    TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
    std::unique_ptr<I2CMasterPort> i2c, gpio_num_t SCLPin, gpio_num_t SDAPin,
    gpio_num_t INTPin, uint32_t clockSpeedHz) {

  if (ICM42605PSensor::instanceState.semaphoreHandle == nullptr) {
    rtosTaskEnterCritical(&ICM42605PSensor::instanceState.mux);
    if (ICM42605PSensor::instanceState.semaphoreHandle == nullptr) {
      ICM42605PSensor::instanceState.semaphoreHandle = rtosCreateMutexStatic(
          &ICM42605PSensor::instanceState.semaphoreControlBlock);
    }
    const bool mutexCreationFailed =
        ICM42605PSensor::instanceState.semaphoreHandle == nullptr;
    rtosTaskExitCritical(&ICM42605PSensor::instanceState.mux);

    if (mutexCreationFailed) {
      if (logger)
        logger->error("Failed to create mutex for ICM42605PSensor instance");
      return nullptr;
    }
  }

  if (rtosSemaphoreTake(ICM42605PSensor::instanceState.semaphoreHandle,
                        portMAX_DELAY) != pdTRUE) {
    if (logger)
      logger->error("Failed to acquire mutex for ICM42605PSensor instance");
    return nullptr;
  }
  if (!ICM42605PSensor::instanceState.instance) {
    ICM42605PSensor::instanceState.instance = ICM42605PSensor::create(
        logger, outputPipe, coordinator, std::move(runner), std::move(i2c),
        SCLPin, SDAPin, INTPin, clockSpeedHz);
  }
  ICM42605PSensor *instance = ICM42605PSensor::instanceState.instance.get();
  rtosSemaphoreGive(ICM42605PSensor::instanceState.semaphoreHandle);

  return instance;
}

#if defined(UNIT_TEST) && !defined(ESP_PLATFORM)
void ICM42605PSensor::resetInstanceForTests() {
  ICM42605PSensor::instanceState.instance.reset();
  ICM42605PSensor::instanceState.semaphoreHandle = nullptr;
  ICM42605PSensor::instanceState.semaphoreControlBlock = {};
  ICM42605PSensor::instanceState.mux = portMUX_INITIALIZER_UNLOCKED;
}
#endif

ICM42605PSensor::~ICM42605PSensor() {
  this->logger->info("Shutting down ICM42605P sensor.");

  if (gpioIntrDisable(this->INTPin) != ESP_OK) {
    this->logger->error(
        "Failed to disable GPIO interrupt for ICM42605P sensor.");
  }
  if (gpioRemoveISRHandler(this->INTPin) != ESP_OK) {
    this->logger->error(
        "Failed to remove GPIO ISR handler for ICM42605P sensor.");
  }
  if (this->runner) {
    this->runner->stop();
  }
  if (this->deviceHandle) {
    if (this->i2c->removeDevice(this->deviceHandle) != ESP_OK) {
      this->logger->error("Failed to remove sensor from I2C bus.");
    }
  }
  if (this->busHandle) {
    // Fine since the sensor is the only one using the bus
    if (this->i2c->deleteMasterBus(this->busHandle) != ESP_OK) {
      this->logger->error("Failed to free I2C bus.");
      return;
    }
  }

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

  uint32_t rawTimestampTicks = 0;
  if (!this->readRegistersTimestamp(rawTimestampTicks)) {
    this->logger->error("Failed to latch timestamp for sync read.");
    return std::nullopt;
  }

  std::array<uint8_t, 14> buffer;
  if (!this->readRegisters(ICM42605PSensor::Registers::TEMP_DATA1, buffer)) {
    this->logger->error("Failed to read temp/accel/gyro registers.");
    return std::nullopt;
  }

  const auto rawTemp = this->toInt16(buffer[0], buffer[1]);
  if (rawTemp == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid temperature sample.");
    return std::nullopt;
  }
  const auto rawAccelX = this->toInt16(buffer[2], buffer[3]);
  if (rawAccelX == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid accel X sample.");
    return std::nullopt;
  }
  const auto rawAccelY = this->toInt16(buffer[4], buffer[5]);
  if (rawAccelY == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid accel Y sample.");
    return std::nullopt;
  }
  const auto rawAccelZ = this->toInt16(buffer[6], buffer[7]);
  if (rawAccelZ == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid accel Z sample.");
    return std::nullopt;
  }
  const auto rawGyroRollRate = this->toInt16(buffer[8], buffer[9]);
  if (rawGyroRollRate == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid gyro roll sample.");
    return std::nullopt;
  }
  const auto rawGyroPitchRate = this->toInt16(buffer[10], buffer[11]);
  if (rawGyroPitchRate == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid gyro pitch sample.");
    return std::nullopt;
  }
  const auto rawGyroYawRate = this->toInt16(buffer[12], buffer[13]);
  if (rawGyroYawRate == INVALID_SAMPLE_RAW_VALUE) {
    this->logger->error("Invalid gyro yaw sample.");
    return std::nullopt;
  }

  IMUSample sample{.a{.x = this->toAccelFloat(rawAccelX),
                      .y = this->toAccelFloat(rawAccelY),
                      .z = this->toAccelFloat(rawAccelZ)},
                   .w{.roll = this->toGyroFloat(rawGyroRollRate),
                      .pitch = this->toGyroFloat(rawGyroPitchRate),
                      .yaw = this->toGyroFloat(rawGyroYawRate)},
                   .seq = this->getNextSeq(),
                   .t = 16 * rawTimestampTicks,
                   .T = this->toRegistersTempFloat(rawTemp)};

  this->logger->debug("Sync read: final sample: seq=%u, t=%u us, T=%.2f C, "
                      "a=<%.3f, %.3f, %.3f> m/s2, w=<%.3f, %.3f, %.3f> deg/s",
                      sample.seq, sample.t, sample.T, sample.a.x, sample.a.y,
                      sample.a.z, sample.w.roll, sample.w.pitch, sample.w.yaw);

  return sample;
}

void ICM42605PSensor::beginAsync() {
  this->logger->info("Starting async reading");
  if (this->getState() == IMUSensorPort::State::IDLE) {
    this->resetNextSeq();
    // Applied by the read task, which owns the timestamp unwrapping state
    this->fifoTimestampResetRequested.store(true, std::memory_order_release);
    if (gpioIntrEnable(this->INTPin) != ESP_OK) {
      this->logger->error("Failed to enable GPIO interrupt.");
      return;
    }
    if (!this->resetFIFO()) {
      this->logger->error("Failed to reset FIFO.");
      return;
    }
    if (!this->enableFIFO()) {
      this->logger->error("Failed to enable FIFO.");
      return;
    }
    this->setState(IMUSensorPort::State::READING);
  }
}

void ICM42605PSensor::requestStopAsync() {
  this->logger->info("Stopping async reading");
  if (this->getState() == IMUSensorPort::State::READING) {
    if (!this->disableFIFO()) {
      this->logger->error("Failed to disable FIFO.");
      return;
    }
    if (gpioIntrDisable(this->INTPin) != ESP_OK) {
      this->logger->error("Failed to disable GPIO interrupt.");
      return;
    }
    this->setState(IMUSensorPort::State::STOPPING);
    this->runner->notify();
  }
}

// -----------------------------------------------------------------------------------
// Private methods

std::unique_ptr<ICM42605PSensor> ICM42605PSensor::create(
    LoggerPort *logger,
    std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
    TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
    std::unique_ptr<I2CMasterPort> i2c, gpio_num_t SCLPin, gpio_num_t SDAPin,
    gpio_num_t INTPin, uint32_t clockSpeedHz) {

  if (!logger || !outputPipe || !runner || !i2c || !coordinator)
    return nullptr;

  std::unique_ptr<ICM42605PSensor> imu(new (std::nothrow) ICM42605PSensor(
      logger, outputPipe, coordinator, std::move(runner), std::move(i2c),
      SCLPin, SDAPin, INTPin, clockSpeedHz));
  if (!imu)
    return nullptr;

  if (!imu->initializeI2CBus())
    return nullptr;
  if (!imu->addSensorToI2CBus())
    return nullptr;
  if (!imu->testConnection())
    return nullptr;
  imu->selfTest();
  if (!imu->startTask())
    return nullptr;
  if (!imu->configureInterrupts())
    return nullptr;
  if (!imu->configureSensor())
    return nullptr;

  return imu;
}

ICM42605PSensor::ICM42605PSensor(
    LoggerPort *logger,
    std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
    TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
    std::unique_ptr<I2CMasterPort> i2c, gpio_num_t SCLPin, gpio_num_t SDAPin,
    gpio_num_t INTPin, uint32_t clockSpeedHz)
    : logger(logger), outputPipe(outputPipe), coordinator(coordinator),
      runner(std::move(runner)), i2c(std::move(i2c)), SCLPin(SCLPin),
      SDAPin(SDAPin), INTPin(INTPin), clockSpeedHz(clockSpeedHz),
      busHandle(nullptr), deviceHandle(nullptr) {}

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
      this->i2c->newMasterBus(masterBusConfig, &this->busHandle), this->logger,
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

  RETURN_FALSE_ON_ESP_ERROR(
      this->i2c->addDevice(this->busHandle, deviceConfig, &this->deviceHandle),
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
  this->logger->debug("Configuring interrupts");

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

  this->logger->debug("Interrupts configured successfully");

  return true;
}

bool ICM42605PSensor::configureSensor() {
  this->logger->debug("Configuring sensor registers");
  /*
  See sections of datasheet:
    "12.5. INT_ASYNC_RESET configuration"
    "12.6 Register values modification"
  */

  /*
  Summary: reset sensor to bring to the known good, default state
  Bits:
    7,6,5: 0 (reserved)
    4:     0 (spi mode, irrelevant for I2C)
    3,2,1: 0 (reserved)
    0:     1 (enable reset)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::DEVICE_CONFIG,
                           0b00000001)) {
    this->logger->error("Failed to reset sensor.");
    return false;
  }
  rtosTaskDelay(
      pdMS_TO_TICKS(10)); // At least 1ms without any other register access

  /*
  Summary: turn off sensors
  Bits:
    7,6: 00 (reserved)
    5:    1 (temperature sensor disabled)
    4:    0 (RC oscillator off when gyro/accel are off)
    3,2: 00 (gyro powered off)
    1,0: 00 (accel powered off)
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::PWR_MGMT0, 0x00,
                                    0b00100000, 0b00111111)) {
    this->logger->error("Failed to configure PWR_MGMT0 register.");
    return false;
  }

  /*
  Summary: configure gyro scale and output data rate ("register refresh rate")
  Bits:
    7,6,5:    011 (gyro full-scale = ±250 dps)
    4:          0 (reserved)
    3,2,1,0: 1000 (output data rate (ODR) = 100Hz)
  */
  // if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::GYRO_CONFIG0,
  //                                   0x06, 0b01101000, 0b11101111)) {
  //   this->logger->error("Failed to configure GYRO_CONFIG0 register.");
  //   return false;
  // }

  // Temporary: 12.5hz ODR
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::GYRO_CONFIG0,
                                    0x06, 0b01101011, 0b11101111)) {
    this->logger->error("Failed to configure GYRO_CONFIG0 register.");
    return false;
  }

  /*
  Summary: configure accel scale and output data rate ("register refresh rate")
  Bits:
    7,6,5:    011 (accel full-scale = ±2 g)
    4:          0 (reserved)
    3,2,1,0: 1000 (output data rate = 100Hz)
  */
  // if
  // (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0,
  //                                   0x06, 0b01101000, 0b11101111)) {
  //   this->logger->error("Failed to configure ACCEL_CONFIG0 register.");
  //   return false;
  // }

  // Temporary: 12.5hz ODR
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0,
                                    0x06, 0b01101011, 0b11101111)) {
    this->logger->error("Failed to configure ACCEL_CONFIG0 register.");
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
  Summary: define invalid sample value and fifo count format
  Bits:
    7:    0 (invalid sample raw value = -32768)
    6:    1 (fifo count reported in records/packets)
    5:    1 (default, big endian fifo count)
    4:    1 (default, big endian sensor data)
    3,2: 00 (reserved)
    1,0: 10 (disable SPI)
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::INTF_CONFIG0,
                                    0x30, 0b01110010, 0b11110011)) {
    this->logger->error("Failed to configure INTF_CONFIG0 register.");
    return false;
  }

  /*
  Summary: configure FIFO write behavior
  Bits:
    7,6:             01 (overwrite old packets if FIFO is full)
    5,4,3,2,1,0: 000000 (reserved)
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::FIFO_CONFIG,
                                    0x00, 0b01000000, 0b11000000)) {
    this->logger->error("Failed to configure FIFO_CONFIG register.");
    return false;
  }

  /*
  Summary: set upper and lower bytes of FIFO watermark
  Packet size: 16 bytes
  Queue capacity: (2048-16*2)/16 = 126 packets (1.26s of data at 100Hz sampling
  rate)
  Chosen value: IMU_READ_TASK_MAX_BATCH = ceil(1/4*126) = 32 (0x0020)
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::FIFO_CONFIG2,
                                    0x00, 0x20, 0xff) ||
      !this->writeAndVerifyRegister(ICM42605PSensor::Registers::FIFO_CONFIG3,
                                    0x00, 0x00, 0x0f)) {
    this->logger->error("Failed to configure FIFO watermark registers "
                        "(FIFO_CONFIG2/FIFO_CONFIG3).");
    return false;
  }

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
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::INT_SOURCE0,
                                    0x10, 0b00000110, 0b01111111)) {
    this->logger->error("Failed to configure INT_SOURCE0 register.");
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
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::INT_CONFIG1,
                                    0x10, 0b00000000, 0b01110000)) {
    this->logger->error("Failed to configure INT_CONFIG1 register.");
    return false;
  }

  /*
  Summary: expose the timestamp counter value for sync reads
  Bits:
    7,6,5: 001 (reserved, default)
    4:       1 (timestamp register reads return the value instead of 0x000)
    3:       1 (time resolution = 16 us)
    2:       0 (use absolute time, not delta from ODR)
    1:       1 (FSYNC enable,default)
    0:       1 (enable timestamp register, default)
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::TMST_CONFIG,
                                    0x23, 0b00111011, 0b00011111)) {
    this->logger->error("Failed to configure TMST_CONFIG register.");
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
    this->logger->error("Failed to configure PWR_MGMT0 register.");
    return false;
  }
  // Gyro needs to be turned on for at least 45ms, and
  // there should not be any register writes for 200 microseconds
  rtosTaskDelay(pdMS_TO_TICKS(100));

  this->logger->debug("Sensor registers configured successfully");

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

  switch (self->getState()) {
  case IMUSensorPort::State::IDLE: {
    break;
  }
  case IMUSensorPort::State::READING: {
    // Drain one batch only. Hardware notifies when watermark is exceeded
    if (!self->batchReadFIFO(self->getFIFOSampleCount())) {
      self->logger->error("Read task: failed to batch read FIFO.");
    }

    break;
  }
  case IMUSensorPort::State::STOPPING: {
    self->logger->debug("Read task: draining remaining FIFO samples.");
    auto sampleCount = self->getFIFOSampleCount();
    while (sampleCount > 0) {
      if (!self->batchReadFIFO(sampleCount))
        break;
      sampleCount = self->getFIFOSampleCount();
    }

    const auto lostPacketCount = self->getFIFOLostPacketCount();
    if (lostPacketCount > 0) {
      self->logger->warn("Read task: packets lost count = %d", lostPacketCount);
    }
    self->logger->debug("Notifying coordinator that sampling has finished");
    self->setState(IMUSensorPort::State::IDLE);
    // Assumes the coordinator calls requestStopAsync() once per sampling cycle.
    rtosTaskNotify(self->coordinator, ICM42605PSensor::STOPPED_MASK, eSetBits);

    break;
  }
  default:
    break;
  }
}

bool ICM42605PSensor::enableFIFO() {
  /*
  Summary: enable writes to FIFO and watermark interrupt
  Bits:
    7:  0 (reserved)
    6:  0 (partial reads disabled)
    5:  1 (trigger interrupt when packetCount >= watermark)
    4:  0 (reserved)
    3:  0 (frame syncronization ("FSYNC") disabled)
    2:  1 (save temperature data)
    1:  1 (save gyro data)
    0:  1 (save accel data)

  Note 1: partial reads are disabled because they're error-prone. The FIFO_DATA
  pointer works at the byte level, not at the packet level. Any sort of error
  (such as partial reads filled with 0xFFs for the trailing bytes) may shift it
  and make parsing fail entirely for the latter packets, as a data byte is
  confused with a header. With partial reads disabled, after each batch read the
  pointer goes back to the beginning of the FIFO, which guarantees alignment.

  Note 2: FIFO config can be changed "on the fly" as indicated in the section
  "6.4. FIFO configuration registers": "The values of these bits may change
  while the FIFO is being filled without corruption of the FIFO"
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::FIFO_CONFIG1,
                                    0x00, 0b00100111, 0b01101111)) {
    this->logger->error(
        "Failed to enable FIFO writes by writing to FIFO_CONFIG1 register.");
    return false;
  }
  return true;
}
bool ICM42605PSensor::disableFIFO() {
  /*
  Summary: disable writes to FIFO
  Bits:
    7:  0 (reserved)
    6:  0 (partial reads disabled)
    5:  0 (disable trigger interrupt when packetCount >= watermark)
    4:  0 (reserved)
    3:  0 (frame syncronization ("FSYNC") disabled)
    2:  0 (don't save temperature data)
    1:  0 (don't save gyro data)
    0:  0 (don't save accel data)
  Notes:
  Remaining packets can still be read provided that FIFO is not in "bypass
  mode" (see FIFO_CONFIG) or the FIFO is flushed (see SIGNAL_PATH_RESET).
  The previous value from enableFIFO() is used as the "default value".
  */
  if (!this->writeAndVerifyRegister(ICM42605PSensor::Registers::FIFO_CONFIG1,
                                    0b00100111, 0x00, 0b01101111)) {
    this->logger->error(
        "Failed to disable FIFO writes by writing to FIFO_CONFIG1 register.");
    return false;
  }
  return true;
}
int32_t ICM42605PSensor::getFIFOSampleCount() {
  // Burst read since FIFO_COUNTH and FIFO_COUNTL registers are contiguous
  std::array<uint8_t, 2> fifoCountBuffer;
  if (!this->readRegisters(ICM42605PSensor::Registers::FIFO_COUNTH,
                           fifoCountBuffer)) {
    return -1;
  }
  // Allocate fifo count on the positive part of the int32_t range, and allow
  // negatives to indicate a read error
  return static_cast<int32_t>(
      this->toUInt16(fifoCountBuffer[0], fifoCountBuffer[1]));
}
bool ICM42605PSensor::resetFIFO() {
  // Flush FIFO buffer
  if (!this->writeRegister(ICM42605PSensor::Registers::SIGNAL_PATH_RESET,
                           0b00000010)) {
    this->logger->error(
        "Failed to reset FIFO by writing to SIGNAL_PATH_RESET register.");
    return false;
  }
  // Give short delay for the operation to be successful
  rtosTaskDelay(pdMS_TO_TICKS(1));
  return true;
}
int32_t ICM42605PSensor::getFIFOLostPacketCount() {
  // Burst read since FIFO_LOST_PKT0 and FIFO_LOST_PKT1 registers are contiguous
  std::array<uint8_t, 2> fifoLostPktBuffer;
  if (!this->readRegisters(ICM42605PSensor::Registers::FIFO_LOST_PKT0,
                           fifoLostPktBuffer)) {
    return -1;
  }
  //
  return static_cast<int32_t>(
      this->toUInt16(fifoLostPktBuffer[0], fifoLostPktBuffer[1]));
}
bool ICM42605PSensor::batchReadFIFO(int32_t sampleCount) {
  if (this->fifoTimestampResetRequested.exchange(false,
                                                 std::memory_order_acquire)) {
    this->hasFIFOTimestamp = false;
    this->lastFIFOTimestampRaw = 0;
    this->fifoTimestampUs = 0;
  }

  if (sampleCount < 0) {
    this->logger->error("Read task: invalid sample count.");
    return false;
  }
  if (sampleCount == 0) {
    this->logger->debug("Read task: no samples to read from FIFO.");
    return true;
  }

  this->logger->debug("Read task: reading %d samples batch from FIFO",
                      sampleCount);

  std::array<uint8_t, ICM42605PSensor::FIFO_BUFFER_SIZE_BYTES> fifoDataBuffer;
  const bool readResult = this->readRegisters(
      ICM42605PSensor::Registers::FIFO_DATA, fifoDataBuffer,
      sampleCount * ICM42605PSensor::FIFO_PACKET_SIZE_BYTES);
  if (!readResult) {
    this->logger->error("Read task: failed to read batch.");
    return false;
  }

  IMUSample sample{};
  for (int i = 0; i < sampleCount; i++) {
    if (!this->parseFIFOPacket(fifoDataBuffer,
                               i * ICM42605PSensor::FIFO_PACKET_SIZE_BYTES,
                               sample)) {
      this->logger->error("Read task: failed to parse FIFO packet at index %d.",
                          i);
      continue;
    }

    if (!this->outputPipe->push(sample))
      this->logger->warn("Read task: failed to push sample to output pipe");
  }

  return true;
}
bool ICM42605PSensor::parseFIFOPacket(
    const std::array<uint8_t, FIFO_BUFFER_SIZE_BYTES> &buffer,
    const uint32_t startIdx, IMUSample &sample) {

  /*
  The packet structure is assumed to be constant. From the section "6.1.
  Packet structure" of the datasheet, choosing the 3rd format:
      Header: 1 byte
      Accelerometer data (x, y, z): 6 bytes
      Gyroscope data (x, y, z): 6 bytes
      Temperature data: 1 byte
      Timestamp: 2 bytes
  With respect to the header, it's specified at the section "6.2. FIFO header":
  Bits:
    7: FIFO empty flag
    6: accel data flag
    5: gyro data flag
    4: reserved? (not specified)
    3,2: timestamp flag
    1,0: ignored for now
  */

  this->logger->debug(
      "Read task: raw packet: 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X "
      "0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X",
      buffer[startIdx], buffer[startIdx + 1], buffer[startIdx + 2],
      buffer[startIdx + 3], buffer[startIdx + 4], buffer[startIdx + 5],
      buffer[startIdx + 6], buffer[startIdx + 7], buffer[startIdx + 8],
      buffer[startIdx + 9], buffer[startIdx + 10], buffer[startIdx + 11],
      buffer[startIdx + 12], buffer[startIdx + 13], buffer[startIdx + 14],
      buffer[startIdx + 15]);

  const auto header = buffer[startIdx];
  const auto isFifoEmpty = (header & 0b10000000);
  const auto isAccelPresent = (header & 0b01000000);
  const auto isGyroPresent = (header & 0b00100000);
  const auto isTimestampPresent = (header & 0b00001100) == 0b00001000;

  if (isFifoEmpty) {
    this->logger->warn("Read task: FIFO packet is empty. Header: %s (0x%02X)",
                       std::bitset<8>(header).to_string().c_str(), header);
    return false;
  }

  // Advance timestamp every time it's possible to avoid wraparound issues
  uint32_t unwrappedTimestamp = 0;
  if (isTimestampPresent) {
    unwrappedTimestamp = this->unwrapFIFOTimestamp(
        this->toUInt16(buffer[startIdx + 14], buffer[startIdx + 15]));
  }

  uint32_t suspiciousBytesCount = 0;
  constexpr uint32_t SUSPICIOUS_BYTES_THRESHOLD = 7;
  for (uint32_t i = 0; i < FIFO_PACKET_SIZE_BYTES; ++i) {
    if (buffer[startIdx + i] == 0xFF)
      ++suspiciousBytesCount;
  }

  int16_t rawAccelX = 0, rawAccelY = 0, rawAccelZ = 0;
  if (isAccelPresent) {
    rawAccelX = this->toInt16(buffer[startIdx + 1], buffer[startIdx + 2]);
    if (rawAccelX == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid accel X sample.");
      return false;
    }

    rawAccelY = this->toInt16(buffer[startIdx + 3], buffer[startIdx + 4]);
    if (rawAccelY == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid accel Y sample.");
      return false;
    }

    rawAccelZ = this->toInt16(buffer[startIdx + 5], buffer[startIdx + 6]);
    if (rawAccelZ == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid accel Z sample.");
      return false;
    }
  }

  int16_t rawGyroRollRate = 0, rawGyroPitchRate = 0, rawGyroYawRate = 0;
  if (isGyroPresent) {
    rawGyroRollRate = this->toInt16(buffer[startIdx + 7], buffer[startIdx + 8]);
    if (rawGyroRollRate == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid gyro roll sample.");
      return false;
    }

    rawGyroPitchRate =
        this->toInt16(buffer[startIdx + 9], buffer[startIdx + 10]);
    if (rawGyroPitchRate == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid gyro pitch sample.");
      return false;
    }

    rawGyroYawRate =
        this->toInt16(buffer[startIdx + 11], buffer[startIdx + 12]);
    if (rawGyroYawRate == INVALID_SAMPLE_RAW_VALUE) {
      this->logger->error("Read task: invalid gyro yaw sample.");
      return false;
    }
  }

  const int16_t rawTemp = static_cast<int8_t>(buffer[startIdx + 13]);

  const auto isValid = !isFifoEmpty && isAccelPresent && isGyroPresent &&
                       isTimestampPresent &&
                       suspiciousBytesCount <= SUSPICIOUS_BYTES_THRESHOLD;
  if (!isValid) {
    this->logger->warn(
        "FIFO packet is empty, incomplete or suspicious. Header: %s (0x%02X), "
        "0xFF byte count: %u",
        std::bitset<8>(header).to_string().c_str(), header,
        suspiciousBytesCount);
  }

  // Warning! Don't use the values if the sample is invalid, but print them
  // nonetheless for debugging purposes
  sample.a.x = this->toAccelFloat(rawAccelX);
  sample.a.y = this->toAccelFloat(rawAccelY);
  sample.a.z = this->toAccelFloat(rawAccelZ);
  sample.w.roll = this->toGyroFloat(rawGyroRollRate);
  sample.w.pitch = this->toGyroFloat(rawGyroPitchRate);
  sample.w.yaw = this->toGyroFloat(rawGyroYawRate);
  sample.seq = this->getNextSeq();
  sample.t = unwrappedTimestamp;
  sample.T = this->toFIFOTempFloat(rawTemp);

  this->logger->debug("Read task: final sample: seq=%u, t=%u us, T=%.2f C, "
                      "a=<%.3f, %.3f, %.3f> m/s2, w=<%.3f, %.3f, %.3f> deg/s",
                      sample.seq, sample.t, sample.T, sample.a.x, sample.a.y,
                      sample.a.z, sample.w.roll, sample.w.pitch, sample.w.yaw);

  return isValid;
}

/*
The first sample of a session is considered to be at t = 0. The difference
between monotonic timestamp values gives the elapsed time, which can be added to
the running timestamp to obtain the absolute time of each sample.
FIFO timestamps have lower resolution than reading directly from registers: 2
bytes = 16 bits. Using a time resolution of 1 us gives a very short wrap
period of just 2^16 us = ~65.5 ms. For an ODR = 100Hz, packets are sampled every
~10 ms, giving a margin of about 6 lost/unread packets before time computation
becomes incorrect. For this reason, a resolution of 16 us is used, so that the
wrap period is increased to ~1.05 s. This gives more room for error while being
negligible for human movements and small compared to sampling frequency.
*/
uint32_t ICM42605PSensor::unwrapFIFOTimestamp(const uint16_t rawTimestamp) {
  if (!this->hasFIFOTimestamp) {
    this->fifoTimestampUs = 0;
    this->hasFIFOTimestamp = true;
  } else {
    this->fifoTimestampUs +=
        16 * static_cast<uint16_t>(rawTimestamp - this->lastFIFOTimestampRaw);
  }
  this->lastFIFOTimestampRaw = rawTimestamp;
  return this->fifoTimestampUs;
}

bool ICM42605PSensor::readRegistersTimestamp(uint32_t &timestampTicks) {
  /*
    Summary: make timestamp value available for reading
    Bits:
      7,6,5,4,3: 00000 (ignored, default values)
      2:             1 (latch timestamp counter into bank 1 TMSTVAL* registers)
      1,0:          00 (ignored, default values)
  */
  if (!this->writeRegister(ICM42605PSensor::Registers::SIGNAL_PATH_RESET,
                           0b00000100)) {
    this->logger->error("Failed to strobe timestamp counter.");
    return false;
  }
  if (!this->writeRegister(ICM42605PSensor::Registers::REG_BANK_SEL,
                           ICM42605PSensor::REG_BANK_1)) {
    this->logger->error("Failed to select bank 1 for timestamp read.");
    return false;
  }

  std::array<uint8_t, 3> timestampBuffer;
  const bool readSucceeded = this->readRegisters(
      ICM42605PSensor::Registers::TMSTVAL0, timestampBuffer);

  // Always return to bank 0, which holds the sensor data registers
  const bool bankRestored = this->writeRegister(
      ICM42605PSensor::Registers::REG_BANK_SEL, ICM42605PSensor::REG_BANK_0);
  if (!readSucceeded || !bankRestored) {
    this->logger->error("Failed to read timestamp registers.");
    return false;
  }

  // Wraps every 2^20 * 16us = 16777216 us = ~16.78 s.
  // Not directly comparable with FIFO timestamps
  timestampTicks = (static_cast<uint32_t>(timestampBuffer[2] & 0x0F) << 16) |
                   (static_cast<uint32_t>(timestampBuffer[1]) << 8) |
                   static_cast<uint32_t>(timestampBuffer[0]);
  return true;
}

/*
Resolution: 16 bits
Integer scale: from [-2**15, 2**15) = [-32768, 32768)
Conversion: rawValue / 32768.0 * fullScale (e.g. 2g, 250 dps)
Be careful! Keep ranges synced with configureSensor() settings
*/
inline float ICM42605PSensor::toAccelFloat(const int16_t rawAccel) {
  return rawAccel * (2.0 * g) / 32768.0; // m/s^2
}
inline float ICM42605PSensor::toGyroFloat(const int16_t rawGyro) {
  return rawGyro * (250.0) / 32768.0; // deg/s
}
/*
As mentioned in section "4.13. Digital output temperature sensor", temperature
conversion changes according to the source of measurements
*/
inline float ICM42605PSensor::toFIFOTempFloat(const int8_t rawTemp) {
  return 25 + rawTemp / 2.07; // °C
}
inline float ICM42605PSensor::toRegistersTempFloat(const int16_t rawTemp) {
  return 25 + rawTemp / 132.48; // °C
}
inline int16_t ICM42605PSensor::toInt16(const uint8_t msb, const uint8_t lsb) {
  return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8) |
                              static_cast<uint16_t>(lsb));
}
inline uint16_t ICM42605PSensor::toUInt16(const uint8_t msb,
                                          const uint8_t lsb) {
  return static_cast<uint16_t>((static_cast<uint16_t>(msb) << 8) |
                               static_cast<uint16_t>(lsb));
}

inline void ICM42605PSensor::setState(State state) {
  this->state.store(state, std::memory_order_relaxed);
}
inline ICM42605PSensor::State ICM42605PSensor::getState() {
  return this->state.load(std::memory_order_relaxed);
}
inline uint32_t ICM42605PSensor::getNextSeq() {
  // Returns the value before the increment
  return this->nextSeq.fetch_add(1, std::memory_order_relaxed);
}
inline void ICM42605PSensor::resetNextSeq() {
  this->nextSeq.store(0, std::memory_order_relaxed);
}

bool ICM42605PSensor::writeAndVerifyRegister(const uint8_t address,
                                             const uint8_t defaultValue,
                                             const uint8_t newValue,
                                             const uint8_t mask) {
  /*
  Purpose: detect communication errors or a damaged sensor digital front-end
  First, check that the register has the default value as specified in the
  datasheet. Then write the new value and verify that the register reflects the
  change. A mask is provided to specify which bits should be verified (reserved
  bits are ignored).
  Warning!: only use this function on read/write registers
  */
  std::array<uint8_t, 1> buffer;
  if (!this->readRegisters(address, buffer)) {
    this->logger->error("Failed to read register (default check): %02X",
                        address);
    return false;
  }
  if ((buffer[0] & mask) != (defaultValue & mask)) {
    this->logger->error(
        "Register: 0x%02X does not have the expected default value. "
        "Expected: 0x%02X, Read: 0x%02X",
        address, defaultValue, buffer[0]);
    return false;
  }
  if (!this->writeRegister(address, newValue)) {
    this->logger->error("Failed to write register: %02X", address);
    return false;
  }
  rtosTaskDelay(pdMS_TO_TICKS(
      5)); // Small delay to allow the register write to take effect
  if (!this->readRegisters(address, buffer)) {
    this->logger->error("Failed to read register (after write): %02X", address);
    return false;
  }
  if ((buffer[0] & mask) != (newValue & mask)) {
    this->logger->error(
        "Register: 0x%02X does not have the expected value after write. "
        "Expected: 0x%02X, Read: 0x%02X",
        address, newValue, buffer[0]);
    return false;
  }
  return true;
}

/*
Intent: perform a test of the mechanical and electrical integrity of the sensors
without physical movemement. To do it, call the function from create() with the
the sensor/board wired to the computer, lying stationary, with the z axis
facing upwards, and evaluate the results printed to the console after
completion.
Sources:
- Application note: "IAM-20680xx, IAM-20380xx, IAM-20381xx Accel and Gyro
Self-Test Implementation" (in docs/assets/datasheets)
- Reference implementation (limited reuse, Invensense copyright):
https://github.com/MicrochipTech/ml-samd21-iot-imu-data-logger/blob/main/firmware/Icm426xx/Icm426xxSelfTest.c
*/
void ICM42605PSensor::selfTest() {
  this->logger->debug("Starting self-test.");

  // 1. Configure sensors trying to match the configuration used during
  // the manufacturing self-test

  // Gyro: +-250dps, 1kHz ODR
  // Accel: +-2g, 1kHz ODR
  if (!this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG0,
                           0b01100110) ||
      !this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0,
                           0b01100110)) {
    this->logger->error("Self test: failed to configure scales and ODR.");
    return;
  }
  // Gyro: third order UI filter, 100Hz = max{400Hz,ODR} bandwidth
  // Accel: third order UI filter, 100Hz bandwidth
  if (!this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG1,
                           0b10101010) ||
      !this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG1,
                           0b00010101) ||
      !this->writeRegister(ICM42605PSensor::Registers::GYRO_ACCEL_CONFIG0,
                           0x44)) {
    this->logger->error("Self test: failed to configure UI filters.");
    return;
  }

  // 2. Turn on sensors in low noise mode and sample them on regular operation
  if (!this->writeRegister(ICM42605PSensor::Registers::PWR_MGMT0, 0b00001111)) {
    this->logger->error(
        "Self test: failed to turn on sensors in low noise mode.");
    return;
  }
  rtosTaskDelay(pdMS_TO_TICKS(
      100)); // At least 200 us without register writes and 45ms gyro turned on
  auto [samplingSucceeded, accelRegularMeans, gyroRegularMeans] =
      this->getMeanSensorValues();
  if (!samplingSucceeded) {
    this->logger->error("Self test: failed to sample regular sensor values.");
    return;
  }

  // 3. Enable self-test for both sensors (actuate internal spring-masses) and
  // sample them again
  if (!this->writeRegister(ICM42605PSensor::Registers::SELF_TEST_CONFIG,
                           0b01111111)) {
    this->logger->error("Self test: failed to enable self-test.");
    return;
  }
  rtosTaskDelay(pdMS_TO_TICKS(250));
  auto [samplingSucceededSelfTest, accelSelfTestMeans, gyroSelfTestMeans] =
      this->getMeanSensorValues();
  if (!samplingSucceededSelfTest) {
    this->logger->error("Self test: failed to sample self-test sensor values.");
    return;
  }

  // 4. Read self-test results generated during manufacturing
  std::array<uint8_t, 3> rawGyroFactorySelfTestResult;
  if (!this->writeRegister(ICM42605PSensor::Registers::REG_BANK_SEL,
                           ICM42605PSensor::REG_BANK_1) ||
      !this->readRegisters(ICM42605PSensor::Registers::XG_ST_DATA,
                           rawGyroFactorySelfTestResult)) {
    this->logger->error("Self test: failed to read gyro self-test results.");
    return;
  }
  std::array<uint8_t, 3> rawAccelFactorySelfTestResult;
  if (!this->writeRegister(ICM42605PSensor::Registers::REG_BANK_SEL,
                           ICM42605PSensor::REG_BANK_2) ||
      !this->readRegisters(ICM42605PSensor::Registers::XA_ST_DATA,
                           rawAccelFactorySelfTestResult)) {
    this->logger->error(
        "Self test: failed to read accelerometer accel self-test results.");
    return;
  }

  // 5. Compute results

  /*
  Almost the same formula on both sources listed earlier.
  Don't know exactly the rationale of the formula or why it works.
  LSB (least significant bit) in this context refers to the minimal
  increment/resolution that can be measured by an increment of 1 unit of the
  sensor digital output.
  */
  auto normalizeLSB = [](float rawFactoryResult,
                         uint32_t FS_SEL = 3 /* 250dps */) {
    return std::round(2620.0f / std::pow(2.0f, 3.0f - FS_SEL) *
                      std::pow(1.01f, rawFactoryResult - 1.0f));
  };

  /*
  If factory self-test results are non-zero, use a relative response with
  respect to those values to decide whether the test passes or not. As
  a fallback, use absolute response thresholds chosen from both sources listed
  earlier. Lastly, for gyro, evaluate offset response.
  */
  constexpr float MIN_RATIO_ACCEL = 0.5f;
  constexpr float MAX_RATIO_ACCEL = 1.5f;
  constexpr float MIN_ST_ACCEL_MG = 50;
  constexpr float MAX_ST_ACCEL_MG = 1200;
  auto getAccelSelfTestResult =
      [this, &normalizeLSB](float &response, uint8_t rawFactorySelfTestResult) {
        if (rawFactorySelfTestResult != 0) {
          response /= normalizeLSB(rawFactorySelfTestResult);
          return response > MIN_RATIO_ACCEL && response < MAX_RATIO_ACCEL;
        } else {
          float accelMiliG = this->toAccelFloat(response) / g * 1000;
          return accelMiliG >= MIN_ST_ACCEL_MG && accelMiliG <= MAX_ST_ACCEL_MG;
        }
      };

  constexpr float MIN_RATIO_GYRO = 0.5f;
  constexpr float MIN_ST_GYRO_DPS = 60;
  constexpr float MAX_ST_GYRO_OFFSET_DPS = 20;
  auto getGyroSelfTestResult = [this, &normalizeLSB](
                                   float &response, float regularMean,
                                   uint8_t rawFactorySelfTestResult) {
    bool result;
    if (rawFactorySelfTestResult != 0) {
      response /= normalizeLSB(rawFactorySelfTestResult);
      result = response > MIN_RATIO_GYRO;
    } else {
      result = this->toGyroFloat(response) >= MIN_ST_GYRO_DPS;
    }
    result = result && this->toGyroFloat(regularMean) <= MAX_ST_GYRO_OFFSET_DPS;
    return result;
  };

  std::array<float, 3> accelResponse = {
      std::abs(accelSelfTestMeans[0] - accelRegularMeans[0]),
      std::abs(accelSelfTestMeans[1] - accelRegularMeans[1]),
      std::abs(accelSelfTestMeans[2] - accelRegularMeans[2])};
  std::array<float, 3> gyroResponse = {
      std::abs(gyroSelfTestMeans[0] - gyroRegularMeans[0]),
      std::abs(gyroSelfTestMeans[1] - gyroRegularMeans[1]),
      std::abs(gyroSelfTestMeans[2] - gyroRegularMeans[2])};

  std::array<bool, 3> accelSelfTestPassed = {
      getAccelSelfTestResult(accelResponse[0],
                             rawAccelFactorySelfTestResult[0]),
      getAccelSelfTestResult(accelResponse[1],
                             rawAccelFactorySelfTestResult[1]),
      getAccelSelfTestResult(accelResponse[2],
                             rawAccelFactorySelfTestResult[2])};

  std::array<bool, 3> gyroSelfTestPassed = {
      getGyroSelfTestResult(gyroResponse[0], gyroRegularMeans[0],
                            rawGyroFactorySelfTestResult[0]),
      getGyroSelfTestResult(gyroResponse[1], gyroRegularMeans[1],
                            rawGyroFactorySelfTestResult[1]),
      getGyroSelfTestResult(gyroResponse[2], gyroRegularMeans[2],
                            rawGyroFactorySelfTestResult[2])};

  const std::array<const char *, 3> axes = {"X", "Y", "Z"};
  for (uint32_t i = 0; i < 3; i++) {
    if (accelSelfTestPassed[i])
      this->logger->debug("Accelerometer %s-axis self-test passed.", axes[i]);
    else
      this->logger->warn("Accelerometer %s-axis self-test failed.", axes[i]);
  }
  for (uint32_t i = 0; i < 3; i++) {
    if (gyroSelfTestPassed[i])
      this->logger->debug("Gyroscope %s-axis self-test passed.", axes[i]);
    else
      this->logger->warn("Gyroscope %s-axis self-test failed.", axes[i]);
  }

  this->logger->debug(
      "Self-test results:"
      "\nOnline accel = [%.6f, %.6f, %.6f]"
      "\nRaw factory accel = [%d, %d, %d]"
      "\nOnline gyro = [%.6f, %.6f, %.6f]"
      "\nRaw factory gyro = [%d, %d, %d]",
      accelResponse[0], accelResponse[1], accelResponse[2],
      rawAccelFactorySelfTestResult[0], rawAccelFactorySelfTestResult[1],
      rawAccelFactorySelfTestResult[2], gyroResponse[0], gyroResponse[1],
      gyroResponse[2], rawGyroFactorySelfTestResult[0],
      rawGyroFactorySelfTestResult[1], rawGyroFactorySelfTestResult[2]);

  // 6. Restore defaults where necessary. As configureSensor() is called later
  // and performs a reset (guarantee this!), switching back to bank 0 is
  // sufficient.
  this->writeRegister(ICM42605PSensor::Registers::REG_BANK_SEL,
                      ICM42605PSensor::REG_BANK_0);
  // this->writeRegister(ICM42605PSensor::Registers::SELF_TEST_CONFIG, 0x00);
  // this->writeRegister(ICM42605PSensor::Registers::GYRO_ACCEL_CONFIG0, 0x11);
  // this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG1, 0x16);
  // this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG1, 0x0d);
  // this->writeRegister(ICM42605PSensor::Registers::GYRO_CONFIG0, 0x06);
  // this->writeRegister(ICM42605PSensor::Registers::ACCEL_CONFIG0, 0x06);

  this->logger->debug("Self-test completed.");
}
std::tuple<bool, std::array<float, 3>, std::array<float, 3>>
ICM42605PSensor::getMeanSensorValues(uint32_t n) {
  constexpr float MAX_READ_FAILURES = 10;

  std::array<int32_t, 3> accelSum = {0, 0, 0};
  std::array<int32_t, 3> gyroSum = {0, 0, 0};
  std::array<uint8_t, 12> buffer;
  int16_t rawAccelX, rawAccelY, rawAccelZ, rawGyroRoll, rawGyroPitch,
      rawGyroYaw;
  uint32_t i = 0;
  uint32_t readFailures = 0;
  bool samplingSucceeded = true;
  while (i < n) {
    if (readFailures >= MAX_READ_FAILURES) {
      this->logger->error("Exceeded maximum read failures.");
      samplingSucceeded = false;
      break;
    }

    if (!this->readRegisters(ICM42605PSensor::Registers::ACCEL_DATA_X1,
                             buffer)) {
      readFailures++;
      continue;
    }

    rawAccelX = this->toInt16(buffer[0], buffer[1]);
    rawAccelY = this->toInt16(buffer[2], buffer[3]);
    rawAccelZ = this->toInt16(buffer[4], buffer[5]);
    rawGyroRoll = this->toInt16(buffer[6], buffer[7]);
    rawGyroPitch = this->toInt16(buffer[8], buffer[9]);
    rawGyroYaw = this->toInt16(buffer[10], buffer[11]);

    if (rawAccelX == INVALID_SAMPLE_RAW_VALUE ||
        rawAccelY == INVALID_SAMPLE_RAW_VALUE ||
        rawAccelZ == INVALID_SAMPLE_RAW_VALUE ||
        rawGyroRoll == INVALID_SAMPLE_RAW_VALUE ||
        rawGyroPitch == INVALID_SAMPLE_RAW_VALUE ||
        rawGyroYaw == INVALID_SAMPLE_RAW_VALUE) {
      readFailures++;
      continue;
    }

    accelSum[0] += rawAccelX;
    accelSum[1] += rawAccelY;
    accelSum[2] += rawAccelZ;
    gyroSum[0] += rawGyroRoll;
    gyroSum[1] += rawGyroPitch;
    gyroSum[2] += rawGyroYaw;

    i++;

    // At ODR = 1kHz, a fresh sample should be available every ~1ms.
    // Use a bigger delay to guarantee there are no repeated reads
    rtosTaskDelay(pdMS_TO_TICKS(10));
  }

  std::array<float, 3> accelMean = {0.0f, 0.0f, 0.0f};
  std::array<float, 3> gyroMean = {0.0f, 0.0f, 0.0f};
  for (uint32_t i = 0; i < 3; i++) {
    accelMean[i] = static_cast<float>(accelSum[i]) / n;
    gyroMean[i] = static_cast<float>(gyroSum[i]) / n;
  }

  return {samplingSucceeded, accelMean, gyroMean};
}

template <std::size_t N>
bool ICM42605PSensor::readRegisters(const uint8_t startAddress,
                                    std::array<uint8_t, N> &outputBuffer,
                                    const std::size_t n) {

  // Allow reads shorter than the outputBuffer size
  if (outputBuffer.empty())
    return false;
  std::size_t outputLength;
  if (n > 0)
    outputLength = std::min(n, outputBuffer.size());
  else
    outputLength = outputBuffer.size();

  // When multiple registers are read, the sensor auto-increments the register
  // address, allowing for a burst read
  const std::array<uint8_t, 1> addressBuffer = {startAddress};
  const esp_err_t result = this->i2c->transmitReceive(
      this->deviceHandle, addressBuffer.data(), addressBuffer.size(),
      outputBuffer.data(), outputLength,
      ICM42605PSensor::TRANSACTION_TIMEOUT_MS);

  RETURN_FALSE_ON_ESP_ERROR(result, this->logger,
                            "I2C read transaction failed");
  return true;
}
bool ICM42605PSensor::writeRegister(const uint8_t address,
                                    const uint8_t value) {
  const std::array<uint8_t, 2> data = {address, value};

  const esp_err_t result =
      this->i2c->transmit(this->deviceHandle, data.data(), data.size(),
                          ICM42605PSensor::TRANSACTION_TIMEOUT_MS);

  RETURN_FALSE_ON_ESP_ERROR(result, this->logger,
                            "I2C write transaction failed");
  return true;
}
