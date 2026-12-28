#include "adapters/I2CReal.hpp"
#include "adapters/MPUReal.hpp"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include <1-Calibration/MPU6050AccelAffineCalibrator.hpp>
#include <2-NoiseReduction/MPU6050NoiseReducer.hpp>
#include <3-Orientation/IMUMahonyOrientationFinder.hpp>
#include <4-GravityRemoval/IMUQuaternionGravityRemover.hpp>
#include <5-Velocity/IMUIntegrationVelocityEstimator.hpp>
#include <BLE.hpp>
#include <Button.hpp>
#include <Constants.hpp>
#include <FreeRTOSLoopRunner.hpp>
#include <FreeRTOSNotificationRunner.hpp>
#include <IMUSignalProcessor.hpp>
#include <LED.hpp>
#include <Logger.hpp>
#include <MPU6050Sensor.hpp>
#include <QueuePipe.hpp>
#include <Types.hpp>
#include <VBTSystem.hpp>
#include <esp_system.h>
#include <memory>

/*
Old main file for ESP32 C3 + MPU6050. Preserved to still be able to compile,
flash and use my first prototype.

Useful commands:
Compile:                     pio run -e device1
Flash and monitor:           pio run -e device1 -t upload -t monitor
Configure firmware settings: pio run -t menuconfig -e device1
*/

#ifdef PROCESS_SIGNAL
using TransmittedSample = ProcessedSample;
#else
using TransmittedSample = IMUSample;
#endif

extern "C" void app_main() {
  gpio_install_isr_service(0);

  TaskHandle_t coordinator = xTaskGetCurrentTaskHandle();

  auto ledRunner = std::make_unique<FreeRTOSLoopRunner>(
      "ledTask", LED_TASK_STACK_SIZE, LED_TASK_PRIORITY, pdMS_TO_TICKS(100));
  UARTLogger ledLogger("LED", LogLevel::WARN);
  std::unique_ptr<LED> led =
      LED::create(std::move(ledRunner), &ledLogger, GPIO_NUM_9);
  if (led == nullptr) {
    ledLogger.error("Failed to initialize LED");
    return;
  }

  UARTLogger buttonLogger("Button", LogLevel::WARN);
  std::unique_ptr<Button> button = Button::create(&buttonLogger, GPIO_NUM_3);
  if (button == nullptr) {
    buttonLogger.error("Failed to initialize Button");
    return;
  }

  UARTLogger samplingPipeLogger("SamplingPipe", LogLevel::INFO);
  std::shared_ptr<Pipe<IMUSample, SAMPLING_PIPE_SIZE>> samplingPipe =
      QueuePipe<IMUSample, SAMPLING_PIPE_SIZE>::create(&samplingPipeLogger);
  if (!samplingPipe) {
    samplingPipeLogger.error("Failed to create sampling pipe");
    return;
  }

  UARTLogger imuLogger("IMU", LogLevel::DEBUG);
  auto imuMPUPort = std::make_unique<MPUReal>();
  auto imuI2CPort = std::make_unique<I2CReal>();
  auto imuRunner = std::make_unique<FreeRTOSNotificationRunner>(
      "readTask", IMU_READ_TASK_STACK_SIZE, IMU_READ_TASK_PRIORITY);
#ifdef PROCESS_SIGNAL
  const bool useHWLowPassFilter = true;
#else
  const bool useHWLowPassFilter = false;
#endif
  IMUSensorPort *imu = MPU6050Sensor::getInstance(
      &imuLogger, samplingPipe, coordinator, IMU_ODR_HZ, useHWLowPassFilter,
      std::move(imuMPUPort), std::move(imuI2CPort), std::move(imuRunner));
  if (imu == nullptr) {
    imuLogger.error("Failed to initialize MPU6050 sensor");
    return;
  }

#ifdef PROCESS_SIGNAL
  UARTLogger transmissionPipeLogger("TransmissionPipe", LogLevel::INFO);
  std::shared_ptr<Pipe<ProcessedSample, TRANSMISSION_PIPE_SIZE>>
      transmissionPipe =
          QueuePipe<ProcessedSample, TRANSMISSION_PIPE_SIZE>::create(
              &transmissionPipeLogger);
  if (!transmissionPipe) {
    transmissionPipeLogger.error("Failed to create transmission pipe");
    return;
  }

  UARTLogger processorLogger("Processor", LogLevel::DEBUG);
  auto processorRunner = std::make_unique<FreeRTOSLoopRunner>(
      "processTask", PROCESS_TASK_STACK_SIZE, PROCESS_TASK_PRIORITY,
      pdMS_TO_TICKS(10));
  std::unique_ptr<IMUCalibrator> calibrator =
      std::make_unique<MPU6050AccelAffineCalibrator>();
  std::unique_ptr<IMUNoiseReducer> noiseReducer =
      std::make_unique<MPU6050NoiseReducer>();
  std::unique_ptr<IMUOrientationFinder<Quaternion>> orientationFinder =
      std::make_unique<IMUMahonyOrientationFinder>(dt);
  std::unique_ptr<IMUGravityRemover<Quaternion>> gravityRemover =
      std::make_unique<IMUQuaternionGravityRemover>();
  std::unique_ptr<IMUVelocityEstimator> velocityEstimator =
      std::make_unique<IMUIntegrationVelocityEstimator>(dt);
  IMUSignalProcessor *processor = IMUSignalProcessor::getInstance(
      samplingPipe, transmissionPipe, std::move(processorRunner),
      &processorLogger, std::move(calibrator), std::move(noiseReducer),
      std::move(orientationFinder), std::move(gravityRemover),
      std::move(velocityEstimator), INITIALIZATION_SAMPLES_COUNT, coordinator);
  if (processor == nullptr) {
    processorLogger.error("Failed to initialize IMU signal processor");
    return;
  }

  UARTLogger bleLogger("BLE", LogLevel::DEBUG);
  auto bleLoopRunner = std::make_unique<FreeRTOSLoopRunner>(
      "transmitTask", TRANSMIT_TASK_STACK_SIZE, TRANSMIT_TASK_PRIORITY,
      pdMS_TO_TICKS(50));
  BLE<ProcessedSample> *ble = BLE<ProcessedSample>::getInstance(
      &bleLogger, transmissionPipe, std::move(bleLoopRunner), coordinator);
  if (ble == nullptr) {
    bleLogger.error("Failed to initialize BLE");
    return;
  }
#else
  UARTLogger bleLogger("BLE", LogLevel::DEBUG);
  auto bleLoopRunner = std::make_unique<FreeRTOSLoopRunner>(
      "transmitTask", TRANSMIT_TASK_STACK_SIZE, TRANSMIT_TASK_PRIORITY,
      pdMS_TO_TICKS(50));
  BLE<TransmittedSample> *ble = BLE<TransmittedSample>::getInstance(
      &bleLogger, samplingPipe, std::move(bleLoopRunner), coordinator);
  if (ble == nullptr) {
    bleLogger.error("Failed to initialize BLE");
    return;
  }
#endif

  UARTLogger systemLogger("VBTSystem", LogLevel::INFO);
  VBTSystem::Dependencies dependencies{
      .imu = imu,
      .ble = ble,
#ifdef PROCESS_SIGNAL
      .processor = processor,
#else
      .processor = nullptr,
#endif
      .button = button.get(),
      .led = led.get(),
      .samplingPipe = samplingPipe.get(),
#ifdef PROCESS_SIGNAL
      .transmissionPipe = transmissionPipe.get(),
#else
      .transmissionPipe = nullptr,
#endif
      .logger = &systemLogger,
      .samplingPipeLogger = &samplingPipeLogger,
#ifdef PROCESS_SIGNAL
      .transmissionPipeLogger = &transmissionPipeLogger,
#else
      .transmissionPipeLogger = nullptr,
#endif
#ifdef PROCESS_SIGNAL
      .signalProcessingEnabled = true,
#else
      .signalProcessingEnabled = false,
#endif
  };
  VBTSystem *system = VBTSystem::getInstance(dependencies);
  if (system == nullptr) {
    imuLogger.error("Failed to create VBTSystem");
    return;
  }
  system->run();
}