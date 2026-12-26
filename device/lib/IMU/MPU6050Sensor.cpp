#include <MPU6050Sensor.hpp>

MPU6050Sensor::InstanceState MPU6050Sensor::instanceState = {};

MPU6050Sensor::MPU6050Sensor(
    LoggerPort *logger,
    std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> pipe,
    TaskHandle_t coordinator, int samplingFrequencyHz, bool useHWLowPassFilter,
    std::unique_ptr<MPUPort> sensor, std::unique_ptr<I2CPort> i2c,
    std::unique_ptr<NotificationRunner> runner, gpio_num_t INTPin,
    gpio_num_t SDAPin, gpio_num_t SCLPin)
    : logger(logger), pipe(pipe), sensor(std::move(sensor)),
      bus(std::move(i2c)), runner(std::move(runner)), INTPin(INTPin),
      SDAPin(SDAPin), SCLPin(SCLPin), samplingFrequencyHz(samplingFrequencyHz),
      useHWLowPassFilter(useHWLowPassFilter), coordinator(coordinator) {}

std::unique_ptr<MPU6050Sensor>
MPU6050Sensor::create(LoggerPort *logger,
                      std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> pipe,
                      TaskHandle_t coordinator, int samplingFrequencyHz,
                      bool useHWLowPassFilter, std::unique_ptr<MPUPort> sensor,
                      std::unique_ptr<I2CPort> i2c,
                      std::unique_ptr<NotificationRunner> runner,
                      gpio_num_t INTPin, gpio_num_t SDAPin, gpio_num_t SCLPin) {

  if (!logger)
    return nullptr;

  if (!pipe) {
    logger->error("Pipe pointer is null");
    return nullptr;
  }
  if (!coordinator) {
    logger->error("Coordinator task handle is null");
    return nullptr;
  }
  if (!sensor) {
    logger->error("Sensor adapter pointer is null");
    return nullptr;
  }
  if (!i2c) {
    logger->error("I2C adapter pointer is null");
    return nullptr;
  }
  if (!runner) {
    logger->error("Runner pointer is null");
    return nullptr;
  }

  // nothrow: in case of failure, return nullptr instead of throwing
  std::unique_ptr<MPU6050Sensor> imu(new (std::nothrow) MPU6050Sensor(
      logger, pipe, coordinator, samplingFrequencyHz, useHWLowPassFilter,
      std::move(sensor), std::move(i2c), std::move(runner), INTPin, SDAPin,
      SCLPin));

  if (!imu) {
    logger->error("Failed to allocate MPU6050Sensor");
    return nullptr;
  }

  if (!imu->initializeI2CBus())
    return nullptr;
  // imu->resetSensor()
  // imu->performDiagnostics();
  if (!imu->testConnection())
    return nullptr;
  if (!imu->initializeSensor())
    return nullptr;
  if (!imu->configureSettings())
    return nullptr;
  if (!imu->setupDMPQueue())
    return nullptr;
  // Leave everything ready BEFORE enabling interrupts
  if (!imu->setupTask())
    return nullptr;
  if (!imu->configureInterrupts()) {
    imu->runner->stop();
    return nullptr;
  }

  logger->info("MPU6050 sensor initialized successfully");

  return imu;
}

MPU6050Sensor *MPU6050Sensor::getInstance(
    LoggerPort *logger,
    std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> pipe,
    TaskHandle_t coordinator, int samplingFrequencyHz, bool useHWLowPassFilter,
    std::unique_ptr<MPUPort> sensor, std::unique_ptr<I2CPort> i2c,
    std::unique_ptr<NotificationRunner> runner, gpio_num_t INTPin,
    gpio_num_t SDAPin, gpio_num_t SCLPin) {

  // Protect instance creation with a mutex to ensure thread safety
  if (MPU6050Sensor::instanceState.semaphoreHandle == nullptr) {
    rtosTaskEnterCritical(&MPU6050Sensor::instanceState.mux);
    MPU6050Sensor::instanceState.semaphoreHandle = rtosCreateMutexStatic(
        &MPU6050Sensor::instanceState.semaphoreControlBlock);
    if (MPU6050Sensor::instanceState.semaphoreHandle == nullptr) {
      logger->error("Failed to create mutex for MPU6050Sensor instance");
      rtosTaskExitCritical(&MPU6050Sensor::instanceState.mux);
      return nullptr;
    }
    rtosTaskExitCritical(&MPU6050Sensor::instanceState.mux);
  }

  if (rtosSemaphoreTake(MPU6050Sensor::instanceState.semaphoreHandle,
                        portMAX_DELAY) == pdTRUE) {
    if (!MPU6050Sensor::instanceState.instance)
      MPU6050Sensor::instanceState.instance = MPU6050Sensor::create(
          logger, pipe, coordinator, samplingFrequencyHz, useHWLowPassFilter,
          std::move(sensor), std::move(i2c), std::move(runner), INTPin, SDAPin,
          SCLPin);
    rtosSemaphoreGive(MPU6050Sensor::instanceState.semaphoreHandle);
  }
  return MPU6050Sensor::instanceState.instance.get();
}

#if defined(UNIT_TEST) && !defined(ESP_PLATFORM)
void MPU6050Sensor::resetInstanceForTests() {
  MPU6050Sensor::instanceState.instance.reset();
  MPU6050Sensor::instanceState.semaphoreHandle = nullptr;
  MPU6050Sensor::instanceState.semaphoreControlBlock = {};
  MPU6050Sensor::instanceState.mux = {};
}
#endif

bool MPU6050Sensor::initializeI2CBus() {
  this->logger->debug("Initializing I2C bus");

  RETURN_FALSE_ON_ESP_ERROR(
      this->bus->begin(this->SDAPin, this->SCLPin, GPIO_PULLUP_DISABLE,
                       GPIO_PULLUP_DISABLE, MPU6050Sensor::BUS_FREQUENCY_HZ),
      this->logger, "I2C bus initialization failed");

  this->sensor->setBus(*this->bus);
  RETURN_FALSE_ON_ESP_ERROR(this->sensor->lastError(), this->logger,
                            "Failed to set I2C bus for sensor");

  this->sensor->setAddr(mpud::MPU_I2CADDRESS_AD0_LOW);
  RETURN_FALSE_ON_ESP_ERROR(this->sensor->lastError(), this->logger,
                            "Failed to set I2C address for sensor");

  return true;
}

bool MPU6050Sensor::resetSensor() {
  this->logger->debug("Performing sensor reset");

  RETURN_FALSE_ON_ESP_ERROR(this->sensor->reset(), this->logger,
                            "Reset failed");
  rtosTaskDelay(pdMS_TO_TICKS(250));

  return true;
}

void MPU6050Sensor::performDiagnostics() {
  this->logger->debug("Scanning I2C bus for MPU6050 device");
  this->bus->scanner();

  uint8_t wai = this->sensor->whoAmI();
  this->logger->debug("Retrieved sensor's WHO_AM_I register: 0x%02X", wai);

  this->logger->debug("Retrieved sensor's register dump (0x00..0x1F):");
  this->sensor->registerDump(0x00, 0x1F);
  mpud::selftest_t selfTestResult = 0;
  esp_err_t serr = this->sensor->selfTest(&selfTestResult);
  this->logger->info("selfTest result: 0x%X err=%s", selfTestResult,
                     esp_err_to_name(serr));
}

bool MPU6050Sensor::testConnection() {
  this->logger->debug("Attempting I2C connection");

  uint8_t attempts = 0;
  uint8_t MAX_CONNECTION_ATTEMPTS = 5;
  esp_err_t err = this->sensor->testConnection();
  while (err != ESP_OK && attempts < MAX_CONNECTION_ATTEMPTS) {
    this->logger->error("I2C connection failed: %s (%#X)", esp_err_to_name(err),
                        err);
    rtosTaskDelay(pdMS_TO_TICKS(1000));
    err = this->sensor->testConnection();
    attempts++;
  }
  if (attempts == MAX_CONNECTION_ATTEMPTS) {
    this->logger->error("I2C connection failed after %d attempts", attempts);
    return false;
  }

  this->logger->debug("I2C connection successful");
  return true;
}

bool MPU6050Sensor::initializeSensor() {
  this->logger->debug("Initializing MPU6050 sensor");

  RETURN_FALSE_ON_ESP_ERROR(this->sensor->initialize(), this->logger,
                            "MPU initialization failed");

  return true;
}

bool MPU6050Sensor::configureSettings() {
  this->logger->debug("Configuring sensor settings");

  RETURN_FALSE_ON_ESP_ERROR(
      this->sensor->setSampleRate(this->samplingFrequencyHz), this->logger,
      "Failed to set sample rate");

  RETURN_FALSE_ON_ESP_ERROR(
      this->sensor->setAccelFullScale(MPU6050Sensor::ACCELEROMETER_SCALE),
      this->logger, "Failed to set accelerometer scale");

  RETURN_FALSE_ON_ESP_ERROR(
      this->sensor->setGyroFullScale(MPU6050Sensor::GYROSCOPE_SCALE),
      this->logger, "Failed to set gyroscope scale");

  if (this->useHWLowPassFilter) {
    RETURN_FALSE_ON_ESP_ERROR(
        this->sensor->setDigitalLowPassFilter(MPU6050Sensor::DLPF_CONFIG),
        this->logger, "Failed to set digital low pass filter");
  }

  return true;
}

bool MPU6050Sensor::setupDMPQueue() {
  this->logger->debug("Setting up DMP FIFO queue on sensor");

  RETURN_FALSE_ON_ESP_ERROR(
      this->sensor->setFIFOConfig(mpud::FIFO_CFG_ACCEL | mpud::FIFO_CFG_GYRO),
      this->logger, "Failed to configure FIFO");

  RETURN_FALSE_ON_ESP_ERROR(this->sensor->setFIFOEnabled(true), this->logger,
                            "Failed to enable FIFO");

  return true;
}

bool MPU6050Sensor::setupTask() {
  this->logger->debug("Setting up runner for async reading");

  bool didStart = this->runner->start(MPU6050Sensor::onReadTaskNotification,
                                      static_cast<void *>(this));
  if (!didStart) {
    this->logger->error("Failed to start read runner");
    return false;
  }

  return true;
}

bool MPU6050Sensor::configureInterrupts() {
  this->logger->debug("Configuring pin and interrupts");
  const gpio_config_t pinConfig{.pin_bit_mask = (uint64_t)0x1 << this->INTPin,
                                .mode = GPIO_MODE_INPUT,
                                .pull_up_en = GPIO_PULLUP_DISABLE,
                                .pull_down_en = GPIO_PULLDOWN_ENABLE,
                                .intr_type = GPIO_INTR_POSEDGE};

  RETURN_FALSE_ON_ESP_ERROR(gpioSetConfig(&pinConfig), this->logger,
                            "GPIO config failed");

  RETURN_FALSE_ON_ESP_ERROR(
      gpioAddISRHandler(this->INTPin, MPU6050Sensor::isrHandler, this),
      this->logger, "ISR handler add failed");
  const mpud::int_config_t intConfig{.level = mpud::INT_LVL_ACTIVE_HIGH,
                                     .drive = mpud::INT_DRV_PUSHPULL,
                                     .mode = mpud::INT_MODE_PULSE50US,
                                     .clear = mpud::INT_CLEAR_STATUS_REG};
  // gpio_install_isr_service() assumed to be called from app_main()

  RETURN_FALSE_ON_ESP_ERROR(this->sensor->setInterruptConfig(intConfig),
                            this->logger, "Interrupt config failed");

  RETURN_FALSE_ON_ESP_ERROR(
      this->sensor->setInterruptEnabled(mpud::INT_EN_RAWDATA_READY),
      this->logger, "Interrupt enable failed");
  return true;
}

MPU6050Sensor::~MPU6050Sensor() {
  this->logger->info("Shutting down MPU6050 sensor");

  gpioIntrDisable(this->INTPin);
  this->setState(IMUSensorPort::State::IDLE);

  this->logger->debug("Stopping async runner");
  if (this->runner) {
    this->runner->stop();
  }

  this->logger->debug("Removing ISR handler");
  gpioRemoveISRHandler(this->INTPin);

  this->logger->info("MPU6050 sensor shut down successfully");
}

inline void MPU6050Sensor::setState(State state) {
  this->state.store(state, std::memory_order_relaxed);
}
inline MPU6050Sensor::State MPU6050Sensor::getState() {
  return this->state.load(std::memory_order_relaxed);
}

void IRAM_ATTR MPU6050Sensor::isrHandler(void *arg) {
  MPU6050Sensor *self = static_cast<MPU6050Sensor *>(arg);
  if (self && self->runner)
    self->runner->notifyFromISR();
}

void MPU6050Sensor::onReadTaskNotification(void *arg,
                                           uint32_t notificationValue) {
  MPU6050Sensor *self = static_cast<MPU6050Sensor *>(arg);
  if (!self)
    return;

  if (self->getState() == IMUSensorPort::State::IDLE) {
    return;
  }

  if (notificationValue > 1) {
    self->logger->warn(
        "Read task: multiple notifications received (%d), processing backlog",
        notificationValue);
  }

  uint16_t initialFifoCount = self->sensor->getFIFOCount();
  bool wasCountReadError = self->sensor->lastError() != ESP_OK;
  bool isFifoMisaligned = false;
  if (wasCountReadError) {
    self->logger->warn("Read task: FIFO count read error");
    self->sensor->resetFIFO();
  } else {
    isFifoMisaligned = initialFifoCount % MPU6050Sensor::FIFO_PACKET_SIZE != 0;
    if (isFifoMisaligned) {
      self->logger->warn("Read task: FIFO misaligned (count=%d)",
                         initialFifoCount);
      self->sensor->resetFIFO();
    }
  }

  if (!wasCountReadError && !isFifoMisaligned)
    self->batchReadDMPQueue(initialFifoCount);

  // Allow remaining packets to be processed before notifying that sampling
  // finished. Assumes the coordinator calls requestStopAsync() once per
  // sampling cycle.
  if (self->getState() == IMUSensorPort::State::STOPPING) {
    self->logger->debug("Notifying coordinator that sampling has finished");
    self->setState(IMUSensorPort::State::IDLE);
    self->resetNextSeq();
    rtosTaskNotify(self->coordinator, MPU6050Sensor::STOPPED_MASK, eSetBits);
  }
}

void MPU6050Sensor::batchReadDMPQueue(uint16_t initialFifoCount) {
  bool areManyPacketsAvailable =
      initialFifoCount >= 2 * MPU6050Sensor::FIFO_PACKET_SIZE;
  if (areManyPacketsAvailable)
    this->logger->warn("Read task: many packets available (count=%d), "
                       "attempting to process backlog",
                       initialFifoCount);

  int packetsProcessed = 0;
  bool wasBufferReadError = false;
  int currentFifoCount = (int)initialFifoCount;
  uint8_t sensorBuffer[MPU6050Sensor::FIFO_PACKET_SIZE];

  // The FIFO packet has no temperature, so read it once per batch
  int16_t tempRaw = 0;
  if (this->sensor->temperature(&tempRaw) != ESP_OK)
    this->logger->warn("Read task: failed to read temperature register");

  while (currentFifoCount >= MPU6050Sensor::FIFO_PACKET_SIZE &&
         packetsProcessed < MPU6050Sensor::MAX_PACKET_BATCH) {

    wasBufferReadError = this->sensor->readFIFO(MPU6050Sensor::FIFO_PACKET_SIZE,
                                                sensorBuffer) != ESP_OK;
    if (wasBufferReadError) {
      this->logger->warn(
          "Read task: FIFO buffer read error during batch processing");
      this->sensor->resetFIFO();
      break; // Exit loop on error
    }

    auto [aRaw, wRaw] = this->parseSensorData(sensorBuffer);
    IMUSample sample = this->toIMUSample(aRaw, wRaw, tempRaw);
    this->logger->debug("Read task: processing packet %d: a=<%.3f, %.3f, "
                        "%.3f> m/s2, w=<%.3f, %.3f, %.3f> deg/s, T=%.2f C, "
                        "seq=%u",
                        packetsProcessed + 1, sample.a.x, sample.a.y,
                        sample.a.z, sample.w.roll, sample.w.pitch, sample.w.yaw,
                        sample.T, sample.seq);

    if (!this->pipe->push(sample)) {
      this->logger->warn("Read task: failed to push sample");
      // Sample is dropped, but continue processing FIFO
    }

    currentFifoCount -= MPU6050Sensor::FIFO_PACKET_SIZE;
    packetsProcessed++;
  }

  // Reset as fallback to avoid overflow
  areManyPacketsAvailable =
      currentFifoCount >= 2 * MPU6050Sensor::FIFO_PACKET_SIZE;
  if (areManyPacketsAvailable) {
    this->logger->warn("Read task: FIFO still overloaded after processing "
                       "(count=%d), resetting",
                       currentFifoCount);
    this->sensor->resetFIFO();
  }
}

std::tuple<mpud::raw_axes_t, mpud::raw_axes_t>
MPU6050Sensor::parseSensorData(const uint8_t *data) {
  mpud::raw_axes_t aRaw{}, wRaw{};

  // Explanation:
  // Sensor's buffer stores data in big-endian format (i.e. most significant
  // byte first). If its type is "uint8_t", it means each index is one byte.
  // Since each axis is 2 bytes long, we need to move the first byte left by
  // 1 byte = 8 bits with the bitwise shift left operator <<, and then
  // concatenate it with the second byte using the bitwise OR operator (|).
  // Recall that when shifting left a trail of zeros is left on the right,
  // and 0 OR x = x.
  aRaw.x = data[0] << 8 | data[1];
  aRaw.y = data[2] << 8 | data[3];
  aRaw.z = data[4] << 8 | data[5];
  wRaw.x = data[6] << 8 | data[7];
  wRaw.y = data[8] << 8 | data[9];
  wRaw.z = data[10] << 8 | data[11];

  return {aRaw, wRaw};
}

IMUSample MPU6050Sensor::toIMUSample(mpud::raw_axes_t aRaw,
                                     mpud::raw_axes_t wRaw, int16_t tempRaw) {
  mpud::float_axes_t aGravity =
      mpud::math::accelGravity(aRaw, MPU6050Sensor::ACCELEROMETER_SCALE);
  mpud::float_axes_t w =
      mpud::math::gyroDegPerSec(wRaw, MPU6050Sensor::GYROSCOPE_SCALE);

  /*
  Datasheet (MPU-6000/MPU-6050, register map): T[°C] = TEMP_OUT / 340 + 36.53
  The MPU6050 has no hardware timestamp, so t keeps its default value of 0.
  */
  IMUSample sample = {
      .a = {.x = aGravity.x * g, .y = aGravity.y * g, .z = aGravity.z * g},
      .w = {.roll = w.x, .pitch = w.y, .yaw = w.z},
      .seq = this->getNextSeq(),
      .t = 0,
      .T = tempRaw / 340.0f + 36.53f};
  this->setNextSeq();

  return sample;
}
inline void MPU6050Sensor::setNextSeq() {
  this->nextSeq.fetch_add(1, std::memory_order_relaxed);
}
inline uint32_t MPU6050Sensor::getNextSeq() {
  return this->nextSeq.load(std::memory_order_relaxed);
}
inline void MPU6050Sensor::resetNextSeq() {
  this->nextSeq.store(0, std::memory_order_relaxed);
}

std::optional<IMUSample> MPU6050Sensor::readSync() {
  mpud::raw_axes_t aRaw, wRaw;
  int16_t tempRaw = 0;
  sensor->acceleration(&aRaw);
  sensor->rotation(&wRaw);
  sensor->temperature(&tempRaw);
  IMUSample sample = this->toIMUSample(aRaw, wRaw, tempRaw);
  this->logger->info("Sync read: a=<%.3f, %.3f, %.3f> m/s2, "
                     "w=<%.3f, %.3f, %.3f> deg/s, T=%.2f C, seq=%lld",
                     sample.a.x, sample.a.y, sample.a.z, sample.w.roll,
                     sample.w.pitch, sample.w.yaw, sample.T, sample.seq);
  return sample;
}

void MPU6050Sensor::beginAsync() {
  this->logger->info("Starting async reading");
  if (this->getState() == IMUSensorPort::State::IDLE) {
    sensor->resetFIFO();
    gpioIntrEnable(this->INTPin);
    this->setState(IMUSensorPort::State::READING);
  }
}
void MPU6050Sensor::requestStopAsync() {
  this->logger->info("Stopping async reading");
  if (this->getState() == IMUSensorPort::State::READING) {
    this->setState(IMUSensorPort::State::STOPPING);
    gpioIntrDisable(this->INTPin);
    this->runner->notify();
  }
}
