/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

// Schema (JSON) serialization of observation classes (MRPT issue #820).

#include <gtest/gtest.h>
#include <mrpt/containers/config.h>  // MRPT_HAS_FYAML
#include <mrpt/math/CMatrixD.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation6DFeatures.h>
#include <mrpt/obs/CObservationBatteryState.h>
#include <mrpt/obs/CObservationBeaconRanges.h>
#include <mrpt/obs/CObservationBearingRange.h>
#include <mrpt/obs/CObservationCANBusJ1939.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationGasSensors.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationRFID.h>
#include <mrpt/obs/CObservationRange.h>
#include <mrpt/obs/CObservationRawDAQ.h>
#include <mrpt/obs/CObservationReflectivity.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationSkeleton.h>
#include <mrpt/obs/CObservationWindSensor.h>
#include <mrpt/obs/CObservationWirelessPower.h>
#include <mrpt/serialization/CSchemeArchive.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>

#if MRPT_HAS_FYAML

namespace
{
using mrpt::obs::CObservationIMU;
using mrpt::obs::CObservationOdometry;

// A timestamp with sub-microsecond ticks, to check the exact round-trip:
const auto kStamp = mrpt::Clock::fromDouble(1700000000.0) + mrpt::Clock::duration(1234567);

CObservationIMU makeIMU()
{
  CObservationIMU o;
  o.sensorLabel = "imu_front";
  o.timestamp = kStamp;
  o.sensorPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.1, -0.2, 0.3, 0.5, -0.1, 0.05);
  o.set(mrpt::obs::IMU_X_ACC, 0.25);
  o.set(mrpt::obs::IMU_Y_ACC, -0.5);
  o.set(mrpt::obs::IMU_Z_ACC, 9.81);
  o.set(mrpt::obs::IMU_WZ, 0.0125);
  o.set(mrpt::obs::IMU_ORI_QUAT_W, 1.0);
  o.set(mrpt::obs::IMU_Z_ACC_GLOBAL, -9.80665);  // last enum entry
  return o;
}

void expectSamePose(const mrpt::poses::CPose3D& a, const mrpt::poses::CPose3D& b)
{
  EXPECT_NEAR(a.x(), b.x(), 1e-12);
  EXPECT_NEAR(a.y(), b.y(), 1e-12);
  EXPECT_NEAR(a.z(), b.z(), 1e-12);
  EXPECT_NEAR(a.yaw(), b.yaw(), 1e-9);
  EXPECT_NEAR(a.pitch(), b.pitch(), 1e-9);
  EXPECT_NEAR(a.roll(), b.roll(), 1e-9);
}

void expectSameIMU(const CObservationIMU& a, const CObservationIMU& b)
{
  EXPECT_EQ(a.sensorLabel, b.sensorLabel);
  EXPECT_EQ(a.timestamp, b.timestamp);
  expectSamePose(a.sensorPose, b.sensorPose);
  for (size_t i = 0; i < mrpt::obs::COUNT_IMU_DATA_FIELDS; i++)
  {
    const auto idx = static_cast<mrpt::obs::TIMUDataIndex>(i);
    EXPECT_EQ(a.has(idx), b.has(idx)) << "field index " << i;
    if (a.has(idx) && b.has(idx))
    {
      EXPECT_EQ(a.get(idx), b.get(idx)) << "field index " << i;
    }
  }
}

std::string toJSONText(const mrpt::serialization::CSerializable& obj)
{
  auto arch = mrpt::serialization::archiveJSON();
  arch = obj;
  std::stringstream ss;
  ss << arch;
  return ss.str();
}

template <typename T>
T fromJSONText(const std::string& txt)
{
  auto arch = mrpt::serialization::archiveJSON();
  std::stringstream ss(txt);
  ss >> arch;
  T out;
  arch.readTo(out);
  return out;
}
}  // namespace

TEST(CObservationIMU, SchemaRoundTrip)
{
  const auto src = makeIMU();

  auto arch = mrpt::serialization::archiveJSON();
  arch = src;
  CObservationIMU dst;
  arch.readTo(dst);

  expectSameIMU(src, dst);
}

TEST(CObservationIMU, SchemaRoundTripThroughText)
{
  const auto src = makeIMU();
  const std::string txt = toJSONText(src);

  // Fields are written by name, and only if present:
  EXPECT_NE(txt.find("\"IMU_X_ACC\""), std::string::npos) << txt;
  EXPECT_NE(txt.find("\"IMU_YAW_VEL\""), std::string::npos) << txt;
  EXPECT_NE(txt.find("\"IMU_Z_ACC_GLOBAL\""), std::string::npos) << txt;
  EXPECT_EQ(txt.find("\"IMU_X_VEL\""), std::string::npos) << txt;
  EXPECT_NE(txt.find("\"imu_front\""), std::string::npos) << txt;
  EXPECT_EQ(txt.find("_count"), std::string::npos) << txt;

  expectSameIMU(src, fromJSONText<CObservationIMU>(txt));
}

TEST(CObservationIMU, SchemaNoMeasurements)
{
  CObservationIMU src;
  src.sensorLabel = "empty";
  src.timestamp = kStamp;

  // Start from a non-empty object to check that stale data gets cleared:
  auto dst = makeIMU();
  auto arch = mrpt::serialization::archiveJSON();
  arch = src;
  arch.readTo(dst);

  expectSameIMU(src, dst);
}

TEST(CObservationIMU, SchemaUnknownFieldThrows)
{
  auto arch = mrpt::serialization::archiveJSON();
  arch = makeIMU();
  arch["measurements"][static_cast<size_t>(0)]["field"] = std::string("IMU_NOT_A_FIELD");

  CObservationIMU dst;
  EXPECT_ANY_THROW(arch.readTo(dst));
}

TEST(CObservationOdometry, SchemaRoundTripFull)
{
  CObservationOdometry src;
  src.sensorLabel = "odom";
  src.timestamp = kStamp;
  src.odometry = mrpt::poses::CPose2D(1.5, -2.25, 0.75);
  src.hasEncodersInfo = true;
  src.encoderLeftTicks = -1200;
  src.encoderRightTicks = 3400;
  src.hasVelocities = true;
  src.velocityLocal = mrpt::math::TTwist2D(0.5, -0.05, 0.2);

  const auto dst = fromJSONText<CObservationOdometry>(toJSONText(src));

  EXPECT_EQ(dst.sensorLabel, src.sensorLabel);
  EXPECT_EQ(dst.timestamp, src.timestamp);
  EXPECT_NEAR(dst.odometry.x(), 1.5, 1e-12);
  EXPECT_NEAR(dst.odometry.y(), -2.25, 1e-12);
  EXPECT_NEAR(dst.odometry.phi(), 0.75, 1e-12);
  EXPECT_TRUE(dst.hasEncodersInfo);
  EXPECT_EQ(dst.encoderLeftTicks, -1200);
  EXPECT_EQ(dst.encoderRightTicks, 3400);
  EXPECT_TRUE(dst.hasVelocities);
  EXPECT_EQ(dst.velocityLocal.vx, 0.5);
  EXPECT_EQ(dst.velocityLocal.vy, -0.05);
  EXPECT_EQ(dst.velocityLocal.omega, 0.2);
}

TEST(CObservationOdometry, SchemaRoundTripPoseOnly)
{
  CObservationOdometry src;
  src.timestamp = kStamp;
  src.odometry = mrpt::poses::CPose2D(-3.0, 4.0, -1.0);

  // Pre-filled destination: optional data must be reset, not kept.
  CObservationOdometry dst;
  dst.hasEncodersInfo = true;
  dst.encoderLeftTicks = 7;
  dst.hasVelocities = true;
  dst.velocityLocal = mrpt::math::TTwist2D(1.0, 1.0, 1.0);

  auto arch = mrpt::serialization::archiveJSON();
  arch = src;
  arch.readTo(dst);

  EXPECT_EQ(dst.timestamp, src.timestamp);
  EXPECT_NEAR(dst.odometry.x(), -3.0, 1e-12);
  EXPECT_NEAR(dst.odometry.phi(), -1.0, 1e-12);
  EXPECT_FALSE(dst.hasEncodersInfo);
  EXPECT_EQ(dst.encoderLeftTicks, 0);
  EXPECT_FALSE(dst.hasVelocities);
  EXPECT_EQ(dst.velocityLocal.vx, 0.0);
  EXPECT_EQ(dst.velocityLocal.omega, 0.0);
}

TEST(CObservationOdometry, SchemaReadingIMUDocumentThrows)
{
  auto arch = mrpt::serialization::archiveJSON();
  arch = makeIMU();

  CObservationOdometry dst;
  EXPECT_ANY_THROW(arch.readTo(dst));
}

namespace
{
const auto kPose = mrpt::poses::CPose3D::FromXYZYawPitchRoll(0.4, -0.1, 0.25, 1.2, 0.05, -0.3);

void expectSameCommon(const mrpt::obs::CObservation& a, const mrpt::obs::CObservation& b)
{
  EXPECT_EQ(a.sensorLabel, b.sensorLabel);
  EXPECT_EQ(a.timestamp, b.timestamp);
}

/** Round trip into a destination object that already holds other data, to
 * check that list contents are replaced, not appended to. */
template <typename T>
T roundTripInto(const T& src, T dst)
{
  auto arch = mrpt::serialization::archiveJSON();
  std::stringstream ss(toJSONText(src));
  ss >> arch;
  arch.readTo(dst);
  return dst;
}
}  // namespace

TEST(CObservationRange, SchemaRoundTrip)
{
  mrpt::obs::CObservationRange src;
  src.sensorLabel = "sonars";
  src.timestamp = kStamp;
  src.minSensorDistance = 0.05f;
  src.maxSensorDistance = 7.5f;
  src.sensorConeAperture = 0.3f;
  for (const uint16_t id : std::array<uint16_t, 2>{3, 65535})
  {
    mrpt::obs::CObservationRange::TMeasurement m;
    m.sensorID = id;
    m.sensorPose = mrpt::math::TPose3D(0.1 * id, -0.2, 0.05, 0.3, -0.1, 0.2);
    m.sensedDistance = 1.25f + id;
    m.sensorNoiseStdDeviation = 0.02f;
    src.sensedData.push_back(m);
  }

  mrpt::obs::CObservationRange stale;
  stale.sensedData.resize(5);
  const auto dst = roundTripInto(src, stale);

  expectSameCommon(src, dst);
  EXPECT_EQ(dst.minSensorDistance, src.minSensorDistance);
  EXPECT_EQ(dst.maxSensorDistance, src.maxSensorDistance);
  EXPECT_EQ(dst.sensorConeAperture, src.sensorConeAperture);
  ASSERT_EQ(dst.sensedData.size(), 2U);
  for (size_t i = 0; i < 2; i++)
  {
    const auto& a = src.sensedData[i];
    const auto& b = dst.sensedData[i];
    EXPECT_EQ(a.sensorID, b.sensorID);
    expectSamePose(mrpt::poses::CPose3D(a.sensorPose), mrpt::poses::CPose3D(b.sensorPose));
    EXPECT_EQ(a.sensedDistance, b.sensedDistance);
    EXPECT_EQ(a.sensorNoiseStdDeviation, b.sensorNoiseStdDeviation);
  }

  // Empty measurement list, still written as such:
  src.sensedData.clear();
  const std::string txt = toJSONText(src);
  EXPECT_NE(txt.find("\"sensedData\": []"), std::string::npos) << txt;
  EXPECT_TRUE(roundTripInto(src, stale).sensedData.empty());
}

TEST(CObservationRange, SchemaSensorIDOutOfRangeThrows)
{
  mrpt::obs::CObservationRange src;
  src.sensedData.resize(1);
  auto arch = mrpt::serialization::archiveJSON();
  arch = src;
  arch["sensedData"][static_cast<size_t>(0)]["sensorID"] = static_cast<uint32_t>(65536);

  mrpt::obs::CObservationRange dst;
  EXPECT_ANY_THROW(arch.readTo(dst));

  // Values that do not even fit in 32 bits must not wrap around (to 1, here):
  arch["sensedData"][static_cast<size_t>(0)]["sensorID"] = static_cast<uint64_t>(4294967297ULL);
  EXPECT_ANY_THROW(arch.readTo(dst));
}

TEST(CObservationBatteryState, SchemaRoundTrip)
{
  mrpt::obs::CObservationBatteryState src;
  src.sensorLabel = "battery";
  src.timestamp = kStamp;
  src.voltageMainRobotBattery = 22.2;
  src.voltageMainRobotComputer = 12.05;
  src.voltageMainRobotBatteryIsValid = true;
  src.voltageMainRobotComputerIsValid = false;
  src.voltageOtherBatteries.resize(3);
  src.voltageOtherBatteries[0] = 3.7;
  src.voltageOtherBatteries[1] = 3.65;
  src.voltageOtherBatteries[2] = 0.0;
  src.voltageOtherBatteriesValid = {true, true, false};

  mrpt::obs::CObservationBatteryState stale;
  stale.voltageOtherBatteries.resize(8);
  stale.voltageOtherBatteriesValid.assign(8, true);
  const auto dst = roundTripInto(src, stale);

  expectSameCommon(src, dst);
  EXPECT_EQ(dst.voltageMainRobotBattery, src.voltageMainRobotBattery);
  EXPECT_EQ(dst.voltageMainRobotComputer, src.voltageMainRobotComputer);
  EXPECT_TRUE(dst.voltageMainRobotBatteryIsValid);
  EXPECT_FALSE(dst.voltageMainRobotComputerIsValid);
  ASSERT_EQ(dst.voltageOtherBatteries.size(), 3);
  for (int i = 0; i < 3; i++)
  {
    EXPECT_EQ(dst.voltageOtherBatteries[i], src.voltageOtherBatteries[i]);
  }
  EXPECT_EQ(dst.voltageOtherBatteriesValid, src.voltageOtherBatteriesValid);
}

TEST(CObservationComment, SchemaRoundTrip)
{
  mrpt::obs::CObservationComment src;
  src.sensorLabel = "notes";
  src.timestamp = kStamp;
  src.text = "Line 1: \"quoted\", tab\tand unicode \xC3\xB1\nLine 2";

  const auto dst = roundTripInto(src, mrpt::obs::CObservationComment());
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.text, src.text);
}

TEST(CObservationWindSensor, SchemaRoundTrip)
{
  mrpt::obs::CObservationWindSensor src;
  src.sensorLabel = "anemometer";
  src.timestamp = kStamp;
  src.speed = 6.75;
  src.direction = 247.5;
  src.sensorPoseOnRobot = kPose;

  const auto dst = roundTripInto(src, mrpt::obs::CObservationWindSensor());
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.speed, src.speed);
  EXPECT_EQ(dst.direction, src.direction);
  expectSamePose(dst.sensorPoseOnRobot, src.sensorPoseOnRobot);
}

TEST(CObservationWirelessPower, SchemaRoundTrip)
{
  mrpt::obs::CObservationWirelessPower src;
  src.sensorLabel = "wifi";
  src.timestamp = kStamp;
  src.power = -67.5;
  src.sensorPoseOnRobot = kPose;

  const auto dst = roundTripInto(src, mrpt::obs::CObservationWirelessPower());
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.power, src.power);
  expectSamePose(dst.sensorPoseOnRobot, src.sensorPoseOnRobot);
}

TEST(CObservationRFID, SchemaRoundTrip)
{
  mrpt::obs::CObservationRFID src;
  src.sensorLabel = "rfid";
  src.timestamp = kStamp;
  src.sensorPoseOnRobot = kPose;
  src.tag_readings.resize(2);
  src.tag_readings[0].power = -45.25;
  src.tag_readings[0].epc = "3000E2003412DC03011956118401";
  src.tag_readings[0].antennaPort = "1";
  src.tag_readings[1].power = -1000;
  src.tag_readings[1].epc = "";
  src.tag_readings[1].antennaPort = "ant-2";

  mrpt::obs::CObservationRFID stale;
  stale.tag_readings.resize(4);
  const auto dst = roundTripInto(src, stale);

  expectSameCommon(src, dst);
  expectSamePose(dst.sensorPoseOnRobot, src.sensorPoseOnRobot);
  ASSERT_EQ(dst.tag_readings.size(), 2U);
  for (size_t i = 0; i < 2; i++)
  {
    EXPECT_EQ(dst.tag_readings[i].power, src.tag_readings[i].power);
    EXPECT_EQ(dst.tag_readings[i].epc, src.tag_readings[i].epc);
    EXPECT_EQ(dst.tag_readings[i].antennaPort, src.tag_readings[i].antennaPort);
  }
}

TEST(CObservationBeaconRanges, SchemaRoundTrip)
{
  mrpt::obs::CObservationBeaconRanges src;
  src.sensorLabel = "uwb";
  src.timestamp = kStamp;
  src.minSensorDistance = 0.2f;
  src.maxSensorDistance = 50.0f;
  src.stdError = 0.05f;
  for (int32_t id : {7, -1})
  {
    mrpt::obs::CObservationBeaconRanges::TMeasurement m;
    m.sensorLocationOnRobot = mrpt::poses::CPoint3D(0.1, 0.2 * id, 0.3);
    m.sensedDistance = 3.5f + static_cast<float>(id);
    m.beaconID = id;
    src.sensedData.push_back(m);
  }
  src.auxEstimatePose = mrpt::poses::CPose2D(1.0, -2.0, 0.5);

  mrpt::obs::CObservationBeaconRanges stale;
  stale.sensedData.resize(3);
  const auto dst = roundTripInto(src, stale);

  expectSameCommon(src, dst);
  EXPECT_EQ(dst.minSensorDistance, src.minSensorDistance);
  EXPECT_EQ(dst.maxSensorDistance, src.maxSensorDistance);
  EXPECT_EQ(dst.stdError, src.stdError);
  ASSERT_EQ(dst.sensedData.size(), 2U);
  for (size_t i = 0; i < 2; i++)
  {
    const auto& a = src.sensedData[i];
    const auto& b = dst.sensedData[i];
    EXPECT_NEAR(a.sensorLocationOnRobot.x(), b.sensorLocationOnRobot.x(), 1e-12);
    EXPECT_NEAR(a.sensorLocationOnRobot.y(), b.sensorLocationOnRobot.y(), 1e-12);
    EXPECT_NEAR(a.sensorLocationOnRobot.z(), b.sensorLocationOnRobot.z(), 1e-12);
    EXPECT_EQ(a.sensedDistance, b.sensedDistance);
    EXPECT_EQ(a.beaconID, b.beaconID);
  }
  EXPECT_NEAR(dst.auxEstimatePose.x(), 1.0, 1e-12);
  EXPECT_NEAR(dst.auxEstimatePose.y(), -2.0, 1e-12);
  EXPECT_NEAR(dst.auxEstimatePose.phi(), 0.5, 1e-12);
}

// ---------------------------------------------------------------------------
// Batch 3: RobotPose, BearingRange
// ---------------------------------------------------------------------------
TEST(CObservationRobotPose, SchemaRoundTrip)
{
  mrpt::obs::CObservationRobotPose src;
  src.sensorLabel = "mocap";
  src.timestamp = kStamp;
  src.pose.mean = kPose;
  for (int r = 0; r < 6; r++)
  {
    for (int c = 0; c < 6; c++)
    {
      src.pose.cov(r, c) = (r == c) ? 1e-3 * (r + 1) : 1e-5 * (r + c);
    }
  }
  src.sensorPose = mrpt::poses::CPose3D(0.1, 0.0, 0.2, 0.0, 0.0, 0.0);

  const auto dst = roundTripInto(src, mrpt::obs::CObservationRobotPose());
  expectSameCommon(src, dst);
  expectSamePose(dst.pose.mean, src.pose.mean);
  for (int r = 0; r < 6; r++)
  {
    for (int c = 0; c < 6; c++)
    {
      EXPECT_NEAR(dst.pose.cov(r, c), src.pose.cov(r, c), 1e-15);
    }
  }
  expectSamePose(dst.sensorPose, src.sensorPose);
}

namespace
{
mrpt::obs::CObservationBearingRange makeBearingRange(bool validCovariances)
{
  mrpt::obs::CObservationBearingRange o;
  o.sensorLabel = "landmarks";
  o.timestamp = kStamp;
  o.minSensorDistance = 0.5f;
  o.maxSensorDistance = 30.0f;
  o.fieldOfView_yaw = 1.5f;
  o.fieldOfView_pitch = 0.75f;
  o.sensorLocationOnRobot = kPose;
  o.validCovariances = validCovariances;
  o.sensor_std_range = 0.1f;
  o.sensor_std_yaw = 0.02f;
  o.sensor_std_pitch = 0.03f;
  // Two unidentified landmarks (INVALID_LANDMARK_ID may repeat) and one with ID:
  for (int32_t id : {mrpt::obs::INVALID_LANDMARK_ID, 42, mrpt::obs::INVALID_LANDMARK_ID})
  {
    mrpt::obs::CObservationBearingRange::TMeasurement m;
    m.range = 4.5f + static_cast<float>(o.sensedData.size());
    m.yaw = -0.25f;
    m.pitch = 0.125f;
    m.landmarkID = id;
    m.covariance.setZero();
    for (int i = 0; i < 3; i++)
    {
      m.covariance(i, i) = 0.01 * (i + 1);
    }
    m.covariance(0, 1) = m.covariance(1, 0) = 0.002;
    o.sensedData.push_back(m);
  }
  return o;
}

void expectSameBearingRange(
    const mrpt::obs::CObservationBearingRange& a, const mrpt::obs::CObservationBearingRange& b)
{
  expectSameCommon(a, b);
  EXPECT_EQ(a.minSensorDistance, b.minSensorDistance);
  EXPECT_EQ(a.maxSensorDistance, b.maxSensorDistance);
  EXPECT_EQ(a.fieldOfView_yaw, b.fieldOfView_yaw);
  EXPECT_EQ(a.fieldOfView_pitch, b.fieldOfView_pitch);
  expectSamePose(a.sensorLocationOnRobot, b.sensorLocationOnRobot);
  EXPECT_EQ(a.validCovariances, b.validCovariances);
  ASSERT_EQ(a.sensedData.size(), b.sensedData.size());
  for (size_t i = 0; i < a.sensedData.size(); i++)
  {
    const auto& ma = a.sensedData[i];
    const auto& mb = b.sensedData[i];
    EXPECT_EQ(ma.range, mb.range);
    EXPECT_EQ(ma.yaw, mb.yaw);
    EXPECT_EQ(ma.pitch, mb.pitch);
    EXPECT_EQ(ma.landmarkID, mb.landmarkID);
    if (a.validCovariances)
    {
      for (int r = 0; r < 3; r++)
      {
        for (int c = 0; c < 3; c++)
        {
          EXPECT_NEAR(ma.covariance(r, c), mb.covariance(r, c), 1e-15);
        }
      }
    }
  }
}
}  // namespace

TEST(CObservationBearingRange, SchemaRoundTripWithCovariances)
{
  const auto src = makeBearingRange(true);
  auto stale = makeBearingRange(false);
  stale.sensedData.resize(7);
  expectSameBearingRange(src, roundTripInto(src, stale));
}

TEST(CObservationBearingRange, SchemaRoundTripWithSensorStd)
{
  const auto src = makeBearingRange(false);
  const auto dst = roundTripInto(src, mrpt::obs::CObservationBearingRange());
  expectSameBearingRange(src, dst);
  EXPECT_EQ(dst.sensor_std_range, src.sensor_std_range);
  EXPECT_EQ(dst.sensor_std_yaw, src.sensor_std_yaw);
  EXPECT_EQ(dst.sensor_std_pitch, src.sensor_std_pitch);

  // Covariances are not written in this mode, as in the CArchive format:
  EXPECT_EQ(toJSONText(src).find("\"covariance\""), std::string::npos);
}

TEST(CObservationBearingRange, SchemaDuplicateLandmarkIDsThrow)
{
  // Writing, as the CArchive format does:
  auto dup = makeBearingRange(true);
  dup.sensedData[0].landmarkID = 42;
  auto arch = mrpt::serialization::archiveJSON();
  EXPECT_ANY_THROW(arch = dup);

  // Reading a document with duplicate IDs:
  auto arch2 = mrpt::serialization::archiveJSON();
  arch2 = makeBearingRange(true);
  arch2["sensedData"][static_cast<size_t>(0)]["landmarkID"] = static_cast<int32_t>(42);
  mrpt::obs::CObservationBearingRange dst;
  EXPECT_ANY_THROW(arch2.readTo(dst));
}

// ---------------------------------------------------------------------------
// CObservation2DRangeScan: per-beam arrays as base64 blobs
// ---------------------------------------------------------------------------
namespace
{
mrpt::obs::CObservation2DRangeScan makeScan(size_t n, bool withIntensity)
{
  mrpt::obs::CObservation2DRangeScan o;
  o.sensorLabel = "lidar";
  o.timestamp = kStamp;
  o.aperture = 4.71238898f;  // 270 deg
  o.rightToLeft = false;
  o.maxRange = 30.0f;
  o.sensorPose = kPose;
  o.stdError = 0.02f;
  o.beamAperture = 0.004f;
  o.deltaPitch = 0.0125;
  o.sweepDuration = 0.025f;
  o.resizeScan(n);
  o.setScanHasIntensity(withIntensity);
  for (size_t i = 0; i < n; i++)
  {
    o.setScanRange(i, 0.1f + 0.0137f * static_cast<float>(i));
    o.setScanRangeValidity(i, i % 7 != 0);
    if (withIntensity)
    {
      o.setScanIntensity(i, static_cast<int32_t>(i * 37) - 1000);
    }
  }
  return o;
}

void expectSameScan(
    const mrpt::obs::CObservation2DRangeScan& a, const mrpt::obs::CObservation2DRangeScan& b)
{
  expectSameCommon(a, b);
  EXPECT_EQ(a.aperture, b.aperture);
  EXPECT_EQ(a.rightToLeft, b.rightToLeft);
  EXPECT_EQ(a.maxRange, b.maxRange);
  expectSamePose(a.sensorPose, b.sensorPose);
  EXPECT_EQ(a.stdError, b.stdError);
  EXPECT_EQ(a.beamAperture, b.beamAperture);
  EXPECT_EQ(a.deltaPitch, b.deltaPitch);
  EXPECT_EQ(a.sweepDuration, b.sweepDuration);
  ASSERT_EQ(a.getScanSize(), b.getScanSize());
  EXPECT_EQ(a.hasIntensity(), b.hasIntensity());
  for (size_t i = 0; i < a.getScanSize(); i++)
  {
    // Bitwise: the encoding must be exact, NaN and infinity included.
    const float ra = a.getScanRange(i);
    const float rb = b.getScanRange(i);
    EXPECT_EQ(0, std::memcmp(&ra, &rb, sizeof(float))) << "beam " << i;
    EXPECT_EQ(a.getScanRangeValidity(i), b.getScanRangeValidity(i)) << "beam " << i;
    if (a.hasIntensity())
    {
      EXPECT_EQ(a.getScanIntensity(i), b.getScanIntensity(i)) << "beam " << i;
    }
  }
}
}  // namespace

TEST(CObservation2DRangeScan, SchemaRoundTripWithIntensity)
{
  auto src = makeScan(1081, true);
  src.setScanRange(3, std::numeric_limits<float>::quiet_NaN());
  src.setScanRange(4, std::numeric_limits<float>::infinity());
  src.setScanRange(5, -0.0f);

  const auto dst = roundTripInto(src, makeScan(5, false));
  expectSameScan(src, dst);
}

TEST(CObservation2DRangeScan, SchemaRoundTripWithoutIntensity)
{
  const auto src = makeScan(361, false);
  const auto dst = roundTripInto(src, makeScan(10, true));
  expectSameScan(src, dst);
  EXPECT_FALSE(dst.hasIntensity());
  EXPECT_EQ(toJSONText(src).find("\"intensity\""), std::string::npos);
}

TEST(CObservation2DRangeScan, SchemaEmptyScan)
{
  const auto src = makeScan(0, true);
  const auto dst = roundTripInto(src, makeScan(20, true));
  expectSameScan(src, dst);
  EXPECT_EQ(dst.getScanSize(), 0U);
}

TEST(CObservation2DRangeScan, SchemaBase64Layout)
{
  // One range of 1.0f is the little-endian bytes 00 00 80 3F, i.e. "AACAPw==",
  // so other tools can decode it without MRPT (e.g. NumPy with dtype "<f4").
  auto src = makeScan(1, false);
  src.setScanRange(0, 1.0f);
  const auto txt = toJSONText(src);
  EXPECT_NE(txt.find("\"<f4\""), std::string::npos) << txt;
  EXPECT_NE(txt.find("\"AACAPw==\""), std::string::npos) << txt;
  EXPECT_NE(txt.find("\"u1\""), std::string::npos) << txt;

  // And the arrays are blobs, not one JSON number per beam:
  const auto big = toJSONText(makeScan(1081, true));
  EXPECT_LT(big.size(), 20000U);
}

TEST(CObservation2DRangeScan, SchemaInvalidArraysThrow)
{
  const auto good = makeScan(8, true);

  {  // dtype mismatch
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["scan"]["dtype"] = std::string("<f8");
    mrpt::obs::CObservation2DRangeScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // not a whole number of floats (5 bytes)
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["scan"]["base64"] = std::string("AAAAAAA=");
    mrpt::obs::CObservation2DRangeScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // validRange length does not match the ranges
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["validRange"]["base64"] = std::string("AQEB");  // 3 bytes
    mrpt::obs::CObservation2DRangeScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // intensity length does not match the ranges
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["intensity"]["base64"] = std::string("AAAAAA==");  // one int32
    mrpt::obs::CObservation2DRangeScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
}

// ---------------------------------------------------------------------------
// Batch 4: Reflectivity, Skeleton, 6DFeatures, GasSensors, CANBusJ1939, RawDAQ,
// RotatingScan
// ---------------------------------------------------------------------------
TEST(CObservationReflectivity, SchemaRoundTrip)
{
  mrpt::obs::CObservationReflectivity src;
  src.sensorLabel = "floor";
  src.timestamp = kStamp;
  src.reflectivityLevel = 0.375f;
  src.channel = -2;
  src.sensorPose = kPose;

  const auto dst = roundTripInto(src, mrpt::obs::CObservationReflectivity());
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.reflectivityLevel, src.reflectivityLevel);
  EXPECT_EQ(dst.channel, src.channel);
  expectSamePose(dst.sensorPose, src.sensorPose);

  {  // channel out of int16_t range
    auto arch = mrpt::serialization::archiveJSON();
    arch = src;
    arch["channel"] = static_cast<int32_t>(40000);
    mrpt::obs::CObservationReflectivity bad;
    EXPECT_ANY_THROW(arch.readTo(bad));
  }
}

TEST(CObservationSkeleton, SchemaRoundTrip)
{
  mrpt::obs::CObservationSkeleton src;
  src.sensorLabel = "kinect";
  src.timestamp = kStamp;
  src.sensorPose = kPose;
  std::vector<mrpt::obs::CObservationSkeleton::TSkeletonJoint*> joints = {
      &src.head,        &src.neck,       &src.torso,     &src.left_shoulder, &src.left_elbow,
      &src.left_hand,   &src.left_hip,   &src.left_knee, &src.left_foot,     &src.right_shoulder,
      &src.right_elbow, &src.right_hand, &src.right_hip, &src.right_knee,    &src.right_foot};
  for (size_t i = 0; i < joints.size(); i++)
  {
    joints[i]->x = 0.1 * static_cast<double>(i);
    joints[i]->y = -0.2 * static_cast<double>(i);
    joints[i]->z = 1.0 + 0.05 * static_cast<double>(i);
    joints[i]->conf = 0.5 + 0.01 * static_cast<double>(i);
  }

  auto dst = roundTripInto(src, mrpt::obs::CObservationSkeleton());
  expectSameCommon(src, dst);
  expectSamePose(dst.sensorPose, src.sensorPose);
  const std::vector<const mrpt::obs::CObservationSkeleton::TSkeletonJoint*> dstJoints = {
      &dst.head,        &dst.neck,       &dst.torso,     &dst.left_shoulder, &dst.left_elbow,
      &dst.left_hand,   &dst.left_hip,   &dst.left_knee, &dst.left_foot,     &dst.right_shoulder,
      &dst.right_elbow, &dst.right_hand, &dst.right_hip, &dst.right_knee,    &dst.right_foot};
  for (size_t i = 0; i < joints.size(); i++)
  {
    EXPECT_EQ(dstJoints[i]->x, joints[i]->x) << "joint " << i;
    EXPECT_EQ(dstJoints[i]->y, joints[i]->y) << "joint " << i;
    EXPECT_EQ(dstJoints[i]->z, joints[i]->z) << "joint " << i;
    EXPECT_EQ(dstJoints[i]->conf, joints[i]->conf) << "joint " << i;
  }
}

TEST(CObservation6DFeatures, SchemaRoundTrip)
{
  mrpt::obs::CObservation6DFeatures src;
  src.sensorLabel = "markers";
  src.timestamp = kStamp;
  src.minSensorDistance = 0.1f;
  src.maxSensorDistance = 12.5f;
  src.sensorPose = kPose;
  for (int32_t id : {3, mrpt::obs::INVALID_LANDMARK_ID})
  {
    mrpt::obs::CObservation6DFeatures::TMeasurement m;
    m.pose = mrpt::poses::CPose3D(1.0 + id, 2.0, -0.5, 0.3, 0.1, -0.2);
    m.id = id;
    for (int r = 0; r < 6; r++)
    {
      for (int c = 0; c < 6; c++)
      {
        m.inf_matrix(r, c) = (r == c) ? 100.0 * (r + 1) : 0.5 * (r + c);
      }
    }
    src.sensedFeatures.push_back(m);
  }

  mrpt::obs::CObservation6DFeatures stale;
  stale.sensedFeatures.resize(5);
  const auto dst = roundTripInto(src, stale);
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.minSensorDistance, src.minSensorDistance);
  EXPECT_EQ(dst.maxSensorDistance, src.maxSensorDistance);
  expectSamePose(dst.sensorPose, src.sensorPose);
  ASSERT_EQ(dst.sensedFeatures.size(), 2U);
  for (size_t i = 0; i < 2; i++)
  {
    expectSamePose(dst.sensedFeatures[i].pose, src.sensedFeatures[i].pose);
    EXPECT_EQ(dst.sensedFeatures[i].id, src.sensedFeatures[i].id);
    for (int r = 0; r < 6; r++)
    {
      for (int c = 0; c < 6; c++)
      {
        EXPECT_NEAR(
            dst.sensedFeatures[i].inf_matrix(r, c), src.sensedFeatures[i].inf_matrix(r, c), 1e-12);
      }
    }
  }

  // A matrix of the wrong size must be rejected:
  auto arch = mrpt::serialization::archiveJSON();
  arch = src;
  arch["sensedFeatures"][static_cast<size_t>(0)]["inf_matrix"] = mrpt::math::CMatrixD(3, 3);
  mrpt::obs::CObservation6DFeatures bad;
  EXPECT_ANY_THROW(arch.readTo(bad));
}

TEST(CObservationGasSensors, SchemaRoundTrip)
{
  mrpt::obs::CObservationGasSensors src;
  src.sensorLabel = "enose";
  src.timestamp = kStamp;
  src.m_readings.resize(2);
  src.m_readings[0].eNosePoseOnTheRobot = mrpt::math::TPose3D(0.1, 0.2, 0.3, 0.4, 0.0, 0.0);
  src.m_readings[0].readingsVoltage = {0.25f, 1.5f, 3.125f};
  src.m_readings[0].sensorTypes = {0x2620, 0x2600, -1};
  src.m_readings[0].hasTemperature = true;
  src.m_readings[0].temperature = 23.5f;
  src.m_readings[1].readingsVoltage = {0.0f};
  src.m_readings[1].sensorTypes = {0x4161};
  src.m_readings[1].hasTemperature = false;

  mrpt::obs::CObservationGasSensors stale;
  stale.m_readings.resize(4);
  const auto dst = roundTripInto(src, stale);
  expectSameCommon(src, dst);
  ASSERT_EQ(dst.m_readings.size(), 2U);
  for (size_t i = 0; i < 2; i++)
  {
    const auto& a = src.m_readings[i];
    const auto& b = dst.m_readings[i];
    expectSamePose(
        mrpt::poses::CPose3D(a.eNosePoseOnTheRobot), mrpt::poses::CPose3D(b.eNosePoseOnTheRobot));
    EXPECT_EQ(b.readingsVoltage, a.readingsVoltage);
    EXPECT_EQ(b.sensorTypes, a.sensorTypes);
    EXPECT_EQ(b.hasTemperature, a.hasTemperature);
    EXPECT_EQ(b.temperature, a.hasTemperature ? a.temperature : 0.0f);
  }
}

TEST(CObservationCANBusJ1939, SchemaRoundTrip)
{
  mrpt::obs::CObservationCANBusJ1939 src;
  src.sensorLabel = "can0";
  src.timestamp = kStamp;
  src.m_pgn = 65265;
  src.m_src_address = 0xFE;
  src.m_priority = 6;
  src.m_pdu_format = 0xFE;
  src.m_pdu_spec = 0xF1;
  src.m_data_length = 8;
  src.m_data = {0x00, 0xFF, 0x7F, 0x80, 0x01, 0x10, 0xAB, 0xCD};
  src.m_raw_frame = {'1', '8', 'F', static_cast<char>(-1), static_cast<char>(0), 'z'};

  const auto dst = roundTripInto(src, mrpt::obs::CObservationCANBusJ1939());
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.m_pgn, src.m_pgn);
  EXPECT_EQ(dst.m_src_address, src.m_src_address);
  EXPECT_EQ(dst.m_priority, src.m_priority);
  EXPECT_EQ(dst.m_pdu_format, src.m_pdu_format);
  EXPECT_EQ(dst.m_pdu_spec, src.m_pdu_spec);
  EXPECT_EQ(dst.m_data_length, src.m_data_length);
  EXPECT_EQ(dst.m_data, src.m_data);
  EXPECT_EQ(dst.m_raw_frame, src.m_raw_frame);

  // Values that do not fit the field types must be rejected:
  {
    auto arch = mrpt::serialization::archiveJSON();
    arch = src;
    arch["pgn"] = static_cast<uint32_t>(70000);
    mrpt::obs::CObservationCANBusJ1939 bad;
    EXPECT_ANY_THROW(arch.readTo(bad));
  }
  {
    auto arch = mrpt::serialization::archiveJSON();
    arch = src;
    arch["priority"] = static_cast<uint32_t>(256);
    mrpt::obs::CObservationCANBusJ1939 bad;
    EXPECT_ANY_THROW(arch.readTo(bad));
  }
}

TEST(CObservationRawDAQ, SchemaRoundTrip)
{
  mrpt::obs::CObservationRawDAQ src;
  src.sensorLabel = "daq";
  src.timestamp = kStamp;
  src.sample_rate = 1000.0;
  src.AIN_channel_count = 3;
  src.AIN_interleaved = false;
  src.AIN_8bits = {0, 1, 255};
  src.AIN_16bits = {0, 65535, 1234, 42, 7, 9};
  src.AIN_32bits = {0xDEADBEEF, 0};
  src.AIN_float = {-1.5f, 3.25f, std::numeric_limits<float>::infinity()};
  src.AIN_double = {1e-300, -2.5, 3.0};
  // AOUT_8bits and AOUT_16bits left empty on purpose
  src.AOUT_float = {0.5f};
  src.AOUT_double = {0.125, 0.25};
  src.DIN = {0x0F, 0xF0};
  src.DOUT = {0xAA};
  src.CNTRIN_32bits = {123456789U};
  src.CNTRIN_double = {98765.4321};

  mrpt::obs::CObservationRawDAQ stale;
  stale.AOUT_8bits = {9, 9, 9};
  const auto dst = roundTripInto(src, stale);
  expectSameCommon(src, dst);
  EXPECT_EQ(dst.sample_rate, src.sample_rate);
  EXPECT_EQ(dst.AIN_channel_count, src.AIN_channel_count);
  EXPECT_EQ(dst.AIN_interleaved, src.AIN_interleaved);
  EXPECT_EQ(dst.AIN_8bits, src.AIN_8bits);
  EXPECT_EQ(dst.AIN_16bits, src.AIN_16bits);
  EXPECT_EQ(dst.AIN_32bits, src.AIN_32bits);
  EXPECT_EQ(dst.AIN_float, src.AIN_float);
  EXPECT_EQ(dst.AIN_double, src.AIN_double);
  EXPECT_TRUE(dst.AOUT_8bits.empty());
  EXPECT_TRUE(dst.AOUT_16bits.empty());
  EXPECT_EQ(dst.AOUT_float, src.AOUT_float);
  EXPECT_EQ(dst.AOUT_double, src.AOUT_double);
  EXPECT_EQ(dst.DIN, src.DIN);
  EXPECT_EQ(dst.DOUT, src.DOUT);
  EXPECT_EQ(dst.CNTRIN_32bits, src.CNTRIN_32bits);
  EXPECT_EQ(dst.CNTRIN_double, src.CNTRIN_double);

  const auto txt = toJSONText(src);
  EXPECT_NE(txt.find("\"<u4\""), std::string::npos);
  EXPECT_NE(txt.find("\"<f8\""), std::string::npos);
}

namespace
{
mrpt::obs::CObservationRotatingScan makeRotatingScan()
{
  mrpt::obs::CObservationRotatingScan o;
  o.sensorLabel = "ouster";
  o.timestamp = kStamp;
  o.rowCount = 16;
  o.columnCount = 64;
  o.rangeResolution = 0.002;
  o.startAzimuth = -3.1;
  o.azimuthSpan = 6.2;
  o.sweepDuration = 0.1;
  o.lidarModel = "OS1-16";
  o.minRange = 0.3;
  o.maxRange = 120.0;
  o.sensorPose = kPose;
  o.originalReceivedTimestamp = kStamp + std::chrono::milliseconds(3);
  o.has_satellite_timestamp = true;

  o.rangeImage.resize(o.rowCount, o.columnCount);
  o.intensityImage.resize(o.rowCount, o.columnCount);
  o.organizedPoints.resize(o.rowCount, o.columnCount);
  auto& second = o.rangeOtherLayers["second_return"];
  second.resize(o.rowCount, o.columnCount);
  for (int r = 0; r < o.rowCount; r++)
  {
    for (int c = 0; c < o.columnCount; c++)
    {
      o.rangeImage(r, c) = static_cast<uint16_t>((r * 997 + c * 31) % 65536);
      o.intensityImage(r, c) = static_cast<uint8_t>((r * 7 + c * 3) % 256);
      second(r, c) = static_cast<uint16_t>(65535 - o.rangeImage(r, c));
      o.organizedPoints(r, c) = mrpt::math::TPoint3Df(
          0.01f * static_cast<float>(c), -0.02f * static_cast<float>(r),
          0.5f + 0.001f * static_cast<float>(r * c));
    }
  }
  o.rangeOtherLayers["empty_layer"].setZero(o.rowCount, o.columnCount);
  return o;
}
}  // namespace

TEST(CObservationRotatingScan, SchemaRoundTrip)
{
  const auto src = makeRotatingScan();
  const auto dst = roundTripInto(src, mrpt::obs::CObservationRotatingScan());

  expectSameCommon(src, dst);
  EXPECT_EQ(dst.rowCount, src.rowCount);
  EXPECT_EQ(dst.columnCount, src.columnCount);
  EXPECT_EQ(dst.rangeResolution, src.rangeResolution);
  EXPECT_EQ(dst.startAzimuth, src.startAzimuth);
  EXPECT_EQ(dst.azimuthSpan, src.azimuthSpan);
  EXPECT_EQ(dst.sweepDuration, src.sweepDuration);
  EXPECT_EQ(dst.lidarModel, src.lidarModel);
  EXPECT_EQ(dst.minRange, src.minRange);
  EXPECT_EQ(dst.maxRange, src.maxRange);
  expectSamePose(dst.sensorPose, src.sensorPose);
  EXPECT_EQ(dst.originalReceivedTimestamp, src.originalReceivedTimestamp);
  EXPECT_EQ(dst.has_satellite_timestamp, src.has_satellite_timestamp);
  EXPECT_FALSE(dst.isExternallyStored());

  EXPECT_EQ(dst.rangeImage, src.rangeImage);
  EXPECT_EQ(dst.intensityImage, src.intensityImage);
  ASSERT_EQ(dst.rangeOtherLayers.size(), 2U);
  EXPECT_EQ(dst.rangeOtherLayers.at("second_return"), src.rangeOtherLayers.at("second_return"));
  EXPECT_EQ(dst.rangeOtherLayers.at("empty_layer"), src.rangeOtherLayers.at("empty_layer"));
  ASSERT_EQ(dst.organizedPoints.rows(), src.organizedPoints.rows());
  ASSERT_EQ(dst.organizedPoints.cols(), src.organizedPoints.cols());
  for (int r = 0; r < src.organizedPoints.rows(); r++)
  {
    for (int c = 0; c < src.organizedPoints.cols(); c++)
    {
      EXPECT_EQ(dst.organizedPoints(r, c), src.organizedPoints(r, c)) << r << "," << c;
    }
  }

  // Matrices are base64 blobs, not one JSON number per element:
  const auto txt = toJSONText(src);
  EXPECT_NE(txt.find("\"<u2\""), std::string::npos);
  EXPECT_LT(txt.size(), 30000U);
}

TEST(CObservationRotatingScan, SchemaExternallyStored)
{
  auto src = makeRotatingScan();
  src.setAsExternalStorage(
      "ouster_000123.bin",
      mrpt::obs::CObservationRotatingScan::ExternalStorageFormat::MRPT_Serialization);

  const auto txt = toJSONText(src);
  EXPECT_EQ(txt.find("\"rangeImage\""), std::string::npos);  // only the file name

  const auto dst = roundTripInto(src, makeRotatingScan());
  EXPECT_TRUE(dst.isExternallyStored());
  EXPECT_EQ(dst.getExternalStorageFile(), "ouster_000123.bin");
  EXPECT_EQ(dst.rangeImage.size(), 0);
  EXPECT_TRUE(dst.rangeOtherLayers.empty());
  EXPECT_EQ(dst.lidarModel, src.lidarModel);
}

TEST(CObservationRotatingScan, SchemaInvalidMatricesThrow)
{
  const auto good = makeRotatingScan();
  {  // rows*cols does not match the data
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["rangeImage"]["rows"] = static_cast<uint32_t>(17);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // an extra layer must match rowCount x columnCount
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["rangeOtherLayers"][0]["image"]["rows"] = static_cast<uint32_t>(8);
    arch["rangeOtherLayers"][0]["image"]["cols"] = static_cast<uint32_t>(128);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // organizedPoints: not rows*cols*3 floats
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["organizedPoints"]["cols"] = static_cast<uint32_t>(63);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // unknown external storage format
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["externalStorageFormat"] = static_cast<uint32_t>(99);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // same number of values, but not rowCount x columnCount
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["rangeImage"]["rows"] = static_cast<uint32_t>(8);
    arch["rangeImage"]["cols"] = static_cast<uint32_t>(128);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
  {  // the optional intensityImage and organizedPoints may be empty
    auto src = good;
    src.intensityImage.resize(0, 0);
    src.organizedPoints.resize(0, 0);
    const auto dst = roundTripInto(src, makeRotatingScan());
    EXPECT_EQ(dst.intensityImage.size(), 0);
    EXPECT_EQ(dst.organizedPoints.size(), 0);
    EXPECT_EQ(dst.rangeImage, src.rangeImage);
  }
  {  // rowCount out of uint16_t range
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    arch["rowCount"] = static_cast<uint32_t>(65536 + 16);
    mrpt::obs::CObservationRotatingScan dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  }
}

#endif  // MRPT_HAS_FYAML
