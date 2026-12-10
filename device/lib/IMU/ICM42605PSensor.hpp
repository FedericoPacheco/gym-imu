#pragma once
#include "driver/i2c_master.h"
#include <IMUSensorPort.hpp>
#include <LoggerPort.hpp>
#include <memory>
#include <optional>
#include <ports/ESP-IDF/ESPIDFPort.hpp>
#include <ports/FreeRTOS/FreeRTOSPort.hpp>

/**
Wiring:
Sensor: Logic analyzer
GND: GND
SCL: CH1
SDA: CH2
INT: CH3

Software configuration (PulseView):
Add protocol decoder > Search "I2C" > Set the following parameters:
SCL: D0,
SDA: D1,
Displayed slave address format: shifted
Make sure that: analyzer sampling frequency >>> I2C clock frequency

Relevant sections from datasheet (inside docs/assets/datasheets):
* 9.3. I2C Interface, 9.4. I2C Communications Protocol
* 13. Register map
*/

class ICM42605PSensor : public IMUSensorPort {
public:
  static std::unique_ptr<ICM42605PSensor>
  create(LoggerPort *logger, gpio_num_t SCLPin = GPIO_NUM_6,
         gpio_num_t SDAPin = GPIO_NUM_5, gpio_num_t INTPin = GPIO_NUM_4,
         uint32_t clockSpeedHz = 100000);
  ~ICM42605PSensor() override;

  std::optional<IMUSample> readSync() override;
  std::optional<IMUSample> readAsync() override;
  void beginAsync() override;
  void requestStopAsync() override;

private:
  static constexpr uint8_t DEVICE_ADDRESS =
      0x68; // 110100 + 0 (slave address + AD0 low)
  static constexpr uint32_t TRANSACTION_TIMEOUT_MS = 100;

  enum Registers : uint8_t {
    WHO_AM_I = 0x75,
  };

  ICM42605PSensor(LoggerPort *logger, gpio_num_t SCLPin, gpio_num_t SDAPin,
                  gpio_num_t INTPin, uint32_t clockSpeedHz);

  LoggerPort *logger;
  gpio_num_t SCLPin, SDAPin, INTPin;
  uint32_t clockSpeedHz;
  i2c_master_bus_handle_t busHandle;
  i2c_master_dev_handle_t deviceHandle;

  bool initializeI2CBus();
  bool addSensorToI2CBus();
  bool testConnection();
  bool configureSensor();
  bool configurePowerMode();

  bool readRegister(const uint8_t address, uint8_t *valueBuffer);
};