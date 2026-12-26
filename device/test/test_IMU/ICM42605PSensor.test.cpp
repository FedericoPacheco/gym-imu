#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "doubles/ESPIDFDouble.hpp"
#include "doubles/FreeRTOSDouble.hpp"
#include "doubles/I2CMasterDouble.hpp"
#include "doubles/LoggerDouble.hpp"
#include "doubles/PipesDoubles.hpp"
#include <Constants.hpp>
#include <DeterministicNotificationRunner.hpp>
#include <ICM42605PSensor.hpp>
#include <array>

namespace {

LoggerDouble logger;

// Register addresses are private in ICM42605PSensor
constexpr uint8_t FIFO_COUNTH = 0x2e;
constexpr uint8_t FIFO_COUNTL = 0x2f;
constexpr uint8_t FIFO_DATA = 0x30;

using ::testing::_;
using ::testing::AnyNumber;
using ::testing::DoAll;
using ::testing::Eq;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::Pointee;
using ::testing::Return;
using ::testing::SetArrayArgument;
using ::testing::WithArg;

// ----------------------------------------------------------------------------------------------------
// Helpers for setting up tests
struct ICM42605PSensorDependencies {
  std::shared_ptr<NiceMock<PipeDouble>> outputPipe;
  std::unique_ptr<NiceMock<I2CMasterDouble>> i2c;
  std::unique_ptr<NotificationRunner> runner;
  TaskHandle_t coordinator;
};
ICM42605PSensorDependencies buildDefaultDependencies() {
  ICM42605PSensor::resetInstanceForTests();

  // Initialization
  resetFreeRTOSPortFakes();
  rtosCreateMutexStatic_fake.return_val =
      reinterpret_cast<SemaphoreHandle_t>(0x1);
  rtosSemaphoreTake_fake.return_val = pdTRUE;
  rtosSemaphoreGive_fake.return_val = pdTRUE;

  resetESPIDFPortFakes();
  gpioSetConfig_fake.return_val = ESP_OK;
  gpioAddISRHandler_fake.return_val = ESP_OK;

  ICM42605PSensorDependencies deps;
  deps.outputPipe = std::make_shared<NiceMock<PipeDouble>>();
  deps.i2c = std::make_unique<NiceMock<I2CMasterDouble>>();
  deps.runner = std::make_unique<DeterministicNotificationRunner>();

  ON_CALL(*deps.outputPipe, pop(_)).WillByDefault(Return(std::nullopt));
  ON_CALL(*deps.outputPipe, push(_)).WillByDefault(Return(true));

  ON_CALL(*deps.i2c, newMasterBus(_, _)).WillByDefault(Return(ESP_OK));
  ON_CALL(*deps.i2c, addDevice(_, _, _)).WillByDefault(Return(ESP_OK));
  ON_CALL(*deps.i2c, removeDevice(_)).WillByDefault(Return(ESP_OK));
  ON_CALL(*deps.i2c, deleteMasterBus(_)).WillByDefault(Return(ESP_OK));

  /*
  Simulate createSensor() register reads and writes.
  On transmitReceive(), advance the address with respect to the initial one
  and copy the register values to the output buffer.
  On transmit(), update the register values on fake register array.
  */
  auto registers = std::make_shared<std::array<uint8_t, 256>>();
  const auto resetRegisters = [registers]() {
    registers->fill(0);
    (*registers)[0x75] = 0x42;
    (*registers)[0x4f] = 0x06;
    (*registers)[0x50] = 0x06;
    (*registers)[0x4c] = 0x30;
    (*registers)[0x65] = 0x10;
    (*registers)[0x64] = 0x10;
    (*registers)[0x54] = 0x23;
  };
  resetRegisters();
  ON_CALL(*deps.i2c, transmitReceive(_, _, _, _, _, _))
      .WillByDefault(
          Invoke([registers](i2c_master_dev_handle_t,
                             const uint8_t *writeBuffer, size_t writeSize,
                             uint8_t *readBuffer, size_t readSize, int) {
            if (!writeBuffer || writeSize != 1 || !readBuffer)
              return ESP_FAIL;

            for (size_t i = 0; i < readSize; ++i) {
              const auto address = static_cast<uint8_t>(writeBuffer[0] + i);
              readBuffer[i] = (*registers)[address];
            }
            return ESP_OK;
          }));
  ON_CALL(*deps.i2c, transmit(_, _, _, _))
      .WillByDefault(
          Invoke([registers, resetRegisters](i2c_master_dev_handle_t,
                                             const uint8_t *writeBuffer,
                                             size_t writeSize, int) {
            if (!writeBuffer || writeSize != 2)
              return ESP_FAIL;

            if (writeBuffer[0] == 0x11 && writeBuffer[1] == 0x01)
              resetRegisters();
            else
              (*registers)[writeBuffer[0]] = writeBuffer[1];
            return ESP_OK;
          }));

  return deps;
}

ICM42605PSensor *getInstanceWith(ICM42605PSensorDependencies &&deps) {
  return ICM42605PSensor::getInstance(&logger, deps.outputPipe,
                                      &deps.coordinator, std::move(deps.runner),
                                      std::move(deps.i2c));
}

// ----------------------------------------------------------------------------------------------------
// Sensor sampling tests

TEST(ICM42605PSensor_onReadTaskNotification,
     ParsePacketOnReadingStateCorrectlyAndPushesToOutputPipe) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _))
      .Times(::testing::AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));

  std::array<uint8_t, 16> packet = {0x68, 0x00, 0x00, 0x00, 0x00, 0x40,
                                    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x80, 0x00, 0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));

  std::vector<IMUSample> pushed;
  EXPECT_CALL(*outputPipe, push(_))
      .Times(1)
      .WillRepeatedly(Invoke([&pushed](const IMUSample &sample) {
        pushed.push_back(sample);
        return true;
      }));

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();

  ASSERT_EQ(pushed.size(), 1);
  // Board on flat-surface with a very slight right-hand rotation at warm
  // ambient temperature
  EXPECT_NEAR(pushed[0].a.x, 0.0f, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].a.y, 0.0f, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].a.z, g, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].w.roll, 0.0f, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].w.pitch, 0.0f, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].w.yaw, 0.9765625, A_TEST_TOLERANCE);
  EXPECT_NEAR(pushed[0].T, 25.0f, T_TEST_TOLERANCE);
  EXPECT_EQ(pushed[0].t, 0);
}

TEST(ICM42605PSensor_onReadTaskNotification,
     ConvertsFIFOTimestampsToMicrosecondsAcrossTimestampWraparound) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  constexpr size_t fifoPacketSize = 16;
  constexpr std::array<uint16_t, 3> fifoTimestamps = {0xFFFA, 0x0004, 0x000A};
  std::array<uint8_t, fifoPacketSize * fifoTimestamps.size()> fifoData{};
  for (size_t i = 0; i < fifoTimestamps.size(); ++i) {
    const size_t packetOffset = i * fifoPacketSize;
    fifoData[packetOffset] = 0b01101000;
    fifoData[packetOffset + 14] = static_cast<uint8_t>(fifoTimestamps[i] >> 8);
    fifoData[packetOffset + 15] =
        static_cast<uint8_t>(fifoTimestamps[i] & 0xFF);
  }

  std::array<uint8_t, 2> fifoCount = {0x00, 0x03};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _,
                                    fifoData.size(), _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoData.begin(), fifoData.end()),
                      Return(ESP_OK)));

  std::vector<IMUSample> pushed;
  EXPECT_CALL(*outputPipe, push(_))
      .Times(fifoTimestamps.size())
      .WillRepeatedly(Invoke([&pushed](const IMUSample &sample) {
        pushed.push_back(sample);
        return true;
      }));

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();

  ASSERT_EQ(pushed.size(), fifoTimestamps.size());
  EXPECT_EQ(pushed[0].t, 0);
  EXPECT_EQ(pushed[1].t, 160);
  EXPECT_EQ(pushed[2].t, 256);
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSamplesBeforeAsyncReadingBegins) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .Times(0);
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, _, _))
      .Times(0);
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  runner->notify();
  runner->runOneStep();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenFIFOCountReadFails) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(Return(ESP_FAIL));
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .Times(0);
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenFIFODataReadFails) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(Return(ESP_FAIL));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenFIFOEmptyBitIsSet) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  std::array<uint8_t, 16> packet = {0b11101000, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenAccelBitIsClear) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  std::array<uint8_t, 16> packet = {0b00101000, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenGyroBitIsClear) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  std::array<uint8_t, 16> packet = {0b01001000, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSampleWhenTimestampBitIsClear) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  std::array<uint8_t, 16> packet = {0b01100000, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00,       0x00, 0x00, 0x00};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DoesNotPushSamplesWhenAnyRawSensorValueIsInvalid) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  constexpr size_t fifoPacketSize = 16;
  constexpr size_t invalidSampleCount =
      6; // Timestamp and temperature are ommited
  constexpr std::array<size_t, invalidSampleCount> invalidValueOffsets = {
      1, 3, 5, 7, 9, 11};
  std::array<uint8_t, fifoPacketSize * invalidSampleCount> fifoData{};
  for (size_t i = 0; i < invalidSampleCount; ++i) {
    const size_t packetOffset = i * fifoPacketSize;
    fifoData[packetOffset] = 0b01101000; // Non-empty sample header
    // Invalid sample = -32768 = 0x8000 = 0b10000000 0b00000000
    fifoData[packetOffset + invalidValueOffsets[i]] = 0b10000000;
    fifoData[packetOffset + invalidValueOffsets[i] + 1] = 0b00000000;
  }

  std::array<uint8_t, 2> fifoCount = {0x00, 0x06};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _,
                                    fifoPacketSize * invalidSampleCount, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoData.begin(), fifoData.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605Sensor_onReadTaskNotification,
     DoesNotPushSuspiciousSamplesWithMany0xFFValues) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x01};
  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)));
  std::array<uint8_t, 16> packet = {0x68, 0x00, 0x00, 0x00, 0x00, 0x00,
                                    0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                    0xFF, 0xFF, 0xFF, 0xFF};
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(packet.begin(), packet.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(0);

  instance->beginAsync();
  runner->notify();
  runner->runOneStep();
  instance->requestStopAsync();
}

TEST(ICM42605PSensor_onReadTaskNotification,
     DrainsFIFOAndNotifiesCoordinatorWhenStopping) {
  auto deps = buildDefaultDependencies();
  auto *runner =
      static_cast<DeterministicNotificationRunner *>(deps.runner.get());
  auto *outputPipe = deps.outputPipe.get();
  auto *i2c = deps.i2c.get();
  TaskHandle_t coordinator = &deps.coordinator;
  ICM42605PSensor *instance = getInstanceWith(std::move(deps));
  ASSERT_NE(instance, nullptr);

  std::array<uint8_t, 2> fifoCount = {0x00, 0x21};
  std::array<uint8_t, 2> fifoCountEmpty = {0x00, 0x00};
  std::array<uint8_t, 33 * 16> fifoData{};
  for (size_t i = 0; i < 33; ++i)
    fifoData[i * 16] = 0b01101000;

  EXPECT_CALL(*i2c, transmitReceive(_, _, _, _, _, _)).Times(AnyNumber());
  EXPECT_CALL(*i2c, transmitReceive(_, Pointee(Eq(FIFO_COUNTH)), 1, _, 2, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCount.begin(), fifoCount.end()),
                      Return(ESP_OK)))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoCountEmpty.begin(),
                                          fifoCountEmpty.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*i2c,
              transmitReceive(_, Pointee(Eq(FIFO_DATA)), 1, _, 33 * 16, _))
      .WillOnce(DoAll(SetArrayArgument<3>(fifoData.begin(), fifoData.end()),
                      Return(ESP_OK)));
  EXPECT_CALL(*outputPipe, push(_)).Times(33).WillRepeatedly(Return(true));

  instance->beginAsync();
  instance->requestStopAsync();
  runner->runOneStep();

  EXPECT_EQ(rtosTaskNotify_fake.call_count, 1u);
  EXPECT_EQ(rtosTaskNotify_fake.arg0_val, coordinator);
  EXPECT_EQ(rtosTaskNotify_fake.arg1_val, IMUSensorPort::STOPPED_MASK);
  EXPECT_EQ(rtosTaskNotify_fake.arg2_val, eSetBits);
}

} // namespace