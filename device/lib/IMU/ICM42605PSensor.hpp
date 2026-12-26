#pragma once
#include <Constants.hpp>
#include <ErrorMacros.hpp>
#include <IMUSensorPort.hpp>
#include <LoggerPort.hpp>
#include <NotificationRunner.hpp>
#include <Pipe.hpp>
#include <array>
#include <atomic>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <ports/ESP-IDF/ESPIDFPort.hpp>
#include <ports/FreeRTOS/FreeRTOSPort.hpp>
#include <ports/I2C/I2CMasterPort.hpp>

// TODO: tweak FIFO watermark for performance

/*
Overview:
A driver to interface with the ICM42605 IMU Sensor over I2C, with its general
structure and functionality inspired in the MPU6050Sensor class. Implemented
from scratch with the datasheet as a reference and direct writes to and reads
from sensor registers. Extensive notes are available on the implementation
file.

Development notes:
- Logic analyzer (24Mhz, 8-channel, Saleae clone):
  * How to wire:
    GND: GND,
    SCL: CH1,
    SDA: CH2,
    INT: CH3
  * Software configuration (PulseView):
    Add protocol decoder > Search "I2C" > Set the following parameters:
    SCL: D0,
    SDA: D1,
    Displayed slave address format: shifted
    Make sure that: analyzer sampling frequency >>> I2C clock frequency
- Relevant sections from datasheet (inside docs/assets/datasheets):
  * I2C communication: 9.3. I2C Interface, 9.4. I2C Communications Protocol
  * Filters (notch, anti-alias, low-pass): 5. Signal path
  * Data queue: 6. FIFO
  * Sensor operation: 12. User notes
  * Registers: 13. Register map
- I2C Espressif docs:
https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32s3/api-reference/peripherals/i2c.html
*/

class ICM42605PSensor : public IMUSensorPort {
public:
  /*
  Applies for both the accelerometer and gyroscope.
  The accelerometer also allows 6.25Hz, 3.125Hz, and 1.5625Hz, but they are not
  used because they are just too slow for this application as well getting out
  of sync with the gyroscope.
  Don't confuse ODR with sampling frequency. As indicated in section "5. Signal
  Path", the ADC samples at much higher rates internally but decimates it.
  */
  enum OutputDataRate : uint8_t {
    ODR_8_KHZ = 0x03,
    ODR_4_KHZ = 0x04,
    ODR_2_KHZ = 0x05,
    ODR_1_KHZ = 0x06,
    ODR_500_HZ = 0x0f,
    ODR_200_HZ = 0x07,
    ODR_100_HZ = 0x08,
    ODR_50_HZ = 0x09,
    ODR_25_HZ = 0x0a,
    ODR_12_5_HZ = 0x0b,
  };

  static ICM42605PSensor *getInstance(
      LoggerPort *logger,
      std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
      TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
      std::unique_ptr<I2CMasterPort> i2c,
      OutputDataRate odr = OutputDataRate::ODR_100_HZ, bool doSelfTest = false,
      gpio_num_t SCLPin = GPIO_NUM_6, gpio_num_t SDAPin = GPIO_NUM_5,
      gpio_num_t INTPin = GPIO_NUM_4, uint32_t busClockSpeedHz = 400000);

#if defined(UNIT_TEST) && !defined(ESP_PLATFORM)
  static void resetInstanceForTests();
#endif

  ~ICM42605PSensor() override;

  std::optional<IMUSample> readSync() override;
  void beginAsync() override;
  void requestStopAsync() override;

private:
  static constexpr uint8_t DEVICE_ADDRESS =
      0x68; // 110100 + 0 (slave address + AD0 low)
  static constexpr int32_t TRANSACTION_TIMEOUT_MS = 100;
  static constexpr uint32_t FIFO_PACKET_SIZE_BYTES = 16;
  static constexpr uint32_t FIFO_BUFFER_SIZE_BYTES = 2080;
  static constexpr int16_t INVALID_SAMPLE_RAW_VALUE = -32768;

  static constexpr uint8_t REG_BANK_0 = 0x00;
  static constexpr uint8_t REG_BANK_1 = 0x01;
  static constexpr uint8_t REG_BANK_2 = 0x02;
  enum Registers : uint8_t {
    // Accesible from all register banks:
    REG_BANK_SEL = 0x76,
    // Bank 0:
    WHO_AM_I = 0x75,
    DEVICE_CONFIG = 0x11,
    SIGNAL_PATH_RESET = 0x4b,
    PWR_MGMT0 = 0x4e,
    GYRO_CONFIG0 = 0x4f,
    GYRO_CONFIG1 = 0x51,
    ACCEL_CONFIG0 = 0x50,
    ACCEL_CONFIG1 = 0x53,
    GYRO_ACCEL_CONFIG0 = 0x52,
    INT_CONFIG = 0x14,
    INT_CONFIG1 = 0x64,
    INT_SOURCE0 = 0x65,
    INTF_CONFIG0 = 0x4c,
    TMST_CONFIG = 0x54,
    FIFO_CONFIG = 0x16,
    FIFO_CONFIG1 = 0x5f,
    FIFO_CONFIG2 = 0x60,
    FIFO_CONFIG3 = 0x61,
    SELF_TEST_CONFIG = 0x70,
    TEMP_DATA1 = 0x1d,
    TEMP_DATA0 = 0x1e,
    ACCEL_DATA_X1 = 0x1f,
    ACCEL_DATA_X0 = 0x20,
    ACCEL_DATA_Y1 = 0x21,
    ACCEL_DATA_Y0 = 0x22,
    ACCEL_DATA_Z1 = 0x23,
    ACCEL_DATA_Z0 = 0x24,
    GYRO_DATA_X1 = 0x25,
    GYRO_DATA_X0 = 0x26,
    GYRO_DATA_Y1 = 0x27,
    GYRO_DATA_Y0 = 0x28,
    GYRO_DATA_Z1 = 0x29,
    GYRO_DATA_Z0 = 0x2a,
    FIFO_COUNTH = 0x2e,
    FIFO_COUNTL = 0x2f,
    FIFO_DATA = 0x30,
    FIFO_LOST_PKT0 = 0x6c,
    FIFO_LOST_PKT1 = 0x6d,
    // Bank 1
    TMSTVAL0 = 0x62,
    XG_ST_DATA = 0x5f,
    YG_ST_DATA = 0x60,
    ZG_ST_DATA = 0x61,
    // Bank 2
    XA_ST_DATA = 0x3b,
    YA_ST_DATA = 0x3c,
    ZA_ST_DATA = 0x3d
  };

  ICM42605PSensor(
      LoggerPort *logger,
      std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
      TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
      std::unique_ptr<I2CMasterPort> i2c, OutputDataRate odr, gpio_num_t SCLPin,
      gpio_num_t SDAPin, gpio_num_t INTPin, uint32_t busClockSpeedHz);

  LoggerPort *logger;
  std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe;
  TaskHandle_t coordinator;
  std::unique_ptr<NotificationRunner> runner;
  std::unique_ptr<I2CMasterPort> i2c;

  OutputDataRate odr;
  gpio_num_t SCLPin, SDAPin, INTPin;
  uint32_t busClockSpeedHz;
  bool doSelfTest;
  i2c_master_bus_handle_t busHandle;
  i2c_master_dev_handle_t deviceHandle;
  std::atomic<State> state{State::IDLE};
  std::atomic<uint32_t> nextSeq{0};
  std::atomic<bool> fifoTimestampResetRequested{false};
  bool hasFIFOTimestamp = false;
  uint16_t lastFIFOTimestampRaw = 0;
  uint32_t fifoTimestampUs = 0;
  struct InstanceState {
    std::unique_ptr<ICM42605PSensor> instance;
    SemaphoreHandle_t semaphoreHandle;
    StaticSemaphore_t semaphoreControlBlock;
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  } static instanceState;

  // Initialization
  static std::unique_ptr<ICM42605PSensor>
  create(LoggerPort *logger,
         std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> outputPipe,
         TaskHandle_t coordinator, std::unique_ptr<NotificationRunner> runner,
         std::unique_ptr<I2CMasterPort> i2c, OutputDataRate odr,
         bool doSelfTest, gpio_num_t SCLPin, gpio_num_t SDAPin,
         gpio_num_t INTPin, uint32_t busClockSpeedHz);
  bool initializeI2CBus();
  bool addSensorToI2CBus();
  bool testConnection();
  bool startTask();
  bool configureInterrupts();
  bool configureSensor();

  // Async FIFO reads
  static void IRAM_ATTR isrHandler(void *arg);
  static void onReadTaskNotification(void *arg, uint32_t notificationValue);
  bool enableFIFO();
  bool disableFIFO();
  int32_t getFIFOSampleCount();
  bool resetFIFO();
  int32_t getFIFOLostPacketCount();
  bool batchReadFIFO(int32_t sampleCount);
  bool
  parseFIFOPacket(const std::array<uint8_t, FIFO_BUFFER_SIZE_BYTES> &buffer,
                  const uint32_t startIdx, IMUSample &sample);
  uint32_t unwrapFIFOTimestamp(const uint16_t rawTimestamp);

  // Sync reads
  bool readRegistersTimestamp(uint32_t &timestampTicks);

  // Conversion helpers
  float toAccelFloat(const int16_t rawAccel);
  float toGyroFloat(const int16_t rawGyro);
  float toFIFOTempFloat(const int8_t rawTemp);
  float toRegistersTempFloat(const int16_t rawTemp);
  int16_t toInt16(const uint8_t msb, const uint8_t lsb);
  uint16_t toUInt16(const uint8_t msb, const uint8_t lsb);

  // State helpers
  void setState(State state);
  State getState();
  uint32_t getNextSeq();
  void resetNextSeq();

  // Sensor integrity
  bool writeAndVerifyRegister(const uint8_t address, const uint8_t defaultValue,
                              const uint8_t newValue, const uint8_t mask);
  bool selfTest();
  bool getMeanSensorValues(uint32_t n, std::array<float, 3> &accelMean,
                           std::array<float, 3> &gyroMean);

  // Communication helpers
  template <std::size_t N>
  bool readRegisters(const uint8_t startAddress,
                     std::array<uint8_t, N> &outputBuffer,
                     const std::size_t n = -1);
  bool writeRegister(const uint8_t address, const uint8_t value);
};