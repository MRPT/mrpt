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
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservationBatteryState.h>
#include <mrpt/obs/CObservationBeaconRanges.h>
#include <mrpt/obs/CObservationBearingRange.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationRFID.h>
#include <mrpt/obs/CObservationRange.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/CObservationWindSensor.h>
#include <mrpt/obs/CObservationWirelessPower.h>
#include <mrpt/serialization/CSchemeArchive.h>

#include <array>
#include <cmath>
#include <cstring>
#include <functional>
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
// CObservationGPS: NMEA messages as named fields, others as base64 binary
// ---------------------------------------------------------------------------
namespace
{
namespace gnss = mrpt::obs::gnss;

mrpt::obs::CObservationGPS makeGPS()
{
  mrpt::obs::CObservationGPS o;
  o.sensorLabel = "gps";
  o.timestamp = kStamp;
  o.originalReceivedTimestamp = kStamp + std::chrono::milliseconds(12);
  o.has_satellite_timestamp = true;
  o.sensorPose = kPose;
  mrpt::math::CMatrixDouble33 cov;
  cov.setZero();
  cov(0, 0) = 0.25;
  cov(1, 1) = 0.36;
  cov(2, 2) = 1.44;
  cov(0, 1) = cov(1, 0) = 0.01;
  o.covariance_enu = cov;
  o.fix_type = mrpt::obs::GnssFixType::RTK_FIXED;
  o.gnss_service_mask = static_cast<mrpt::obs::GnssService>(0x0001 | 0x0008);  // GPS|Galileo

  gnss::Message_NMEA_GGA gga;
  gga.fields.UTCTime.hour = 13;
  gga.fields.UTCTime.minute = 7;
  gga.fields.UTCTime.sec = 41.125;
  gga.fields.latitude_degrees = 7.20825;
  gga.fields.longitude_degrees = 79.83877;
  gga.fields.fix_quality = 4;
  gga.fields.altitude_meters = 12.5;
  gga.fields.geoidal_distance = -95.25;
  gga.fields.orthometric_altitude = 107.75;
  gga.fields.corrected_orthometric_altitude = 108.0;
  gga.fields.satellitesUsed = 17;
  gga.fields.thereis_HDOP = true;
  gga.fields.HDOP = 0.75f;
  o.setMsg(gga);

  gnss::Message_NMEA_GLL gll;
  gll.fields.UTCTime.hour = 1;
  gll.fields.latitude_degrees = -33.5;
  gll.fields.longitude_degrees = 151.25;
  gll.fields.validity_char = 'A';
  o.setMsg(gll);

  gnss::Message_NMEA_RMC rmc;
  rmc.fields.UTCTime.minute = 59;
  rmc.fields.validity_char = 'A';
  rmc.fields.latitude_degrees = 40.4;
  rmc.fields.longitude_degrees = -3.7;
  rmc.fields.speed_knots = 12.3;
  rmc.fields.direction_degrees = 271.5;
  rmc.fields.date_day = 2;
  rmc.fields.date_month = 12;
  rmc.fields.date_year = 26;
  rmc.fields.magnetic_dir = -1.25;
  rmc.fields.positioning_mode = 'D';
  o.setMsg(rmc);

  gnss::Message_NMEA_VTG vtg;
  vtg.fields.true_track = 45.0;
  vtg.fields.magnetic_track = 44.5;
  vtg.fields.ground_speed_knots = 3.25;
  vtg.fields.ground_speed_kmh = 6.019;
  o.setMsg(vtg);

  gnss::Message_NMEA_GSA gsa;
  gsa.fields.auto_selection_fix = 'A';
  gsa.fields.fix_2D_3D = '3';
  const char* prns[] = {"05", "12", "7", "29"};  // the rest stay empty
  for (int i = 0; i < 4; i++)
  {
    gsa.fields.PRNs[i][0] = prns[i][0];
    gsa.fields.PRNs[i][1] = prns[i][1];
  }
  gsa.fields.PDOP = 1.5;
  gsa.fields.HDOP = 0.9;
  gsa.fields.VDOP = 1.2;
  o.setMsg(gsa);

  gnss::Message_NMEA_ZDA zda;
  zda.fields.UTCTime.hour = 23;
  zda.fields.UTCTime.minute = 59;
  zda.fields.UTCTime.sec = 59.999;
  zda.fields.date_day = 31;
  zda.fields.date_month = 12;
  zda.fields.date_year = 2026;
  o.setMsg(zda);

  // Binary (base64) messages:
  gnss::Message_NV_OEM6_BESTPOS bestpos;
  bestpos.fields.lat = 7.2;
  bestpos.fields.lon = 79.8;
  bestpos.fields.hgt = 15.5;
  bestpos.fields.lat_sigma = 0.02f;
  bestpos.fields.num_sats_tracked = 21;
  bestpos.fields.base_station_id[0] = 'B';
  o.setMsg(bestpos);

  gnss::Message_TOPCON_PZS pzs;
  pzs.latitude_degrees = 36.7;
  pzs.longitude_degrees = -4.4;
  pzs.height_meters = 33.0;
  pzs.nId = 3;
  pzs.Fix = 2;
  o.setMsg(pzs);

  return o;
}

std::vector<uint8_t> messageBytes(const gnss::gnss_message& m)
{
  mrpt::io::CMemoryStream mem;
  auto arch = mrpt::serialization::archiveFrom(mem);
  m.writeToStream(arch);
  const auto* p = static_cast<const uint8_t*>(mem.getRawBufferData());
  return {p, p + mem.getTotalBytesCount()};
}
}  // namespace

TEST(CObservationGPS, SchemaRoundTrip)
{
  const auto src = makeGPS();
  mrpt::obs::CObservationGPS stale;
  stale.setMsg(gnss::Message_NMEA_GSA());
  const auto dst = roundTripInto(src, stale);

  expectSameCommon(src, dst);
  EXPECT_EQ(dst.originalReceivedTimestamp, src.originalReceivedTimestamp);
  EXPECT_EQ(dst.has_satellite_timestamp, src.has_satellite_timestamp);
  expectSamePose(dst.sensorPose, src.sensorPose);
  ASSERT_TRUE(dst.covariance_enu.has_value());
  for (int r = 0; r < 3; r++)
  {
    for (int c = 0; c < 3; c++)
    {
      EXPECT_NEAR((*dst.covariance_enu)(r, c), (*src.covariance_enu)(r, c), 1e-15);
    }
  }
  EXPECT_EQ(dst.fix_type, src.fix_type);
  EXPECT_EQ(dst.gnss_service_mask, src.gnss_service_mask);
  ASSERT_EQ(dst.messages.size(), src.messages.size());

  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_GGA>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_GGA>().fields;
    EXPECT_TRUE(a.UTCTime == b.UTCTime);
    EXPECT_EQ(a.latitude_degrees, b.latitude_degrees);
    EXPECT_EQ(a.longitude_degrees, b.longitude_degrees);
    EXPECT_EQ(a.fix_quality, b.fix_quality);
    EXPECT_EQ(a.altitude_meters, b.altitude_meters);
    EXPECT_EQ(a.geoidal_distance, b.geoidal_distance);
    EXPECT_EQ(a.orthometric_altitude, b.orthometric_altitude);
    EXPECT_EQ(a.corrected_orthometric_altitude, b.corrected_orthometric_altitude);
    EXPECT_EQ(a.satellitesUsed, b.satellitesUsed);
    EXPECT_EQ(a.thereis_HDOP, b.thereis_HDOP);
    EXPECT_EQ(a.HDOP, b.HDOP);
  }
  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_GLL>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_GLL>().fields;
    EXPECT_TRUE(a.UTCTime == b.UTCTime);
    EXPECT_EQ(a.latitude_degrees, b.latitude_degrees);
    EXPECT_EQ(a.longitude_degrees, b.longitude_degrees);
    EXPECT_EQ(a.validity_char, b.validity_char);
  }
  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_RMC>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_RMC>().fields;
    EXPECT_TRUE(a.UTCTime == b.UTCTime);
    EXPECT_EQ(a.validity_char, b.validity_char);
    EXPECT_EQ(a.latitude_degrees, b.latitude_degrees);
    EXPECT_EQ(a.longitude_degrees, b.longitude_degrees);
    EXPECT_EQ(a.speed_knots, b.speed_knots);
    EXPECT_EQ(a.direction_degrees, b.direction_degrees);
    EXPECT_EQ(a.date_day, b.date_day);
    EXPECT_EQ(a.date_month, b.date_month);
    EXPECT_EQ(a.date_year, b.date_year);
    EXPECT_EQ(a.magnetic_dir, b.magnetic_dir);
    EXPECT_EQ(a.positioning_mode, b.positioning_mode);
  }
  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_VTG>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_VTG>().fields;
    EXPECT_EQ(a.true_track, b.true_track);
    EXPECT_EQ(a.magnetic_track, b.magnetic_track);
    EXPECT_EQ(a.ground_speed_knots, b.ground_speed_knots);
    EXPECT_EQ(a.ground_speed_kmh, b.ground_speed_kmh);
  }
  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_GSA>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_GSA>().fields;
    EXPECT_EQ(a.auto_selection_fix, b.auto_selection_fix);
    EXPECT_EQ(a.fix_2D_3D, b.fix_2D_3D);
    for (int i = 0; i < 12; i++)
    {
      EXPECT_EQ(a.PRNs[i][0], b.PRNs[i][0]) << "PRN " << i;
      EXPECT_EQ(a.PRNs[i][1], b.PRNs[i][1]) << "PRN " << i;
    }
    EXPECT_EQ(a.PDOP, b.PDOP);
    EXPECT_EQ(a.HDOP, b.HDOP);
    EXPECT_EQ(a.VDOP, b.VDOP);
  }
  {
    const auto& a = src.getMsgByClass<gnss::Message_NMEA_ZDA>().fields;
    const auto& b = dst.getMsgByClass<gnss::Message_NMEA_ZDA>().fields;
    EXPECT_TRUE(a.UTCTime == b.UTCTime);
    EXPECT_EQ(a.date_day, b.date_day);
    EXPECT_EQ(a.date_month, b.date_month);
    EXPECT_EQ(a.date_year, b.date_year);
  }
  // Base64 messages: their binary serialization must be byte-for-byte equal.
  EXPECT_EQ(
      messageBytes(dst.getMsgByClass<gnss::Message_NV_OEM6_BESTPOS>()),
      messageBytes(src.getMsgByClass<gnss::Message_NV_OEM6_BESTPOS>()));
  EXPECT_EQ(
      messageBytes(dst.getMsgByClass<gnss::Message_TOPCON_PZS>()),
      messageBytes(src.getMsgByClass<gnss::Message_TOPCON_PZS>()));
  EXPECT_EQ(dst.getMsgByClass<gnss::Message_NV_OEM6_BESTPOS>().fields.lat, 7.2);

  // NMEA as readable fields, others as base64:
  const auto txt = toJSONText(src);
  EXPECT_NE(txt.find("\"NMEA_GGA\""), std::string::npos);
  EXPECT_NE(txt.find("\"latitude_degrees\""), std::string::npos);
  EXPECT_NE(txt.find("\"NV_OEM6_BESTPOS\""), std::string::npos);
  EXPECT_NE(txt.find("\"binary\""), std::string::npos);
}

TEST(CObservationGPS, SchemaWithoutCovarianceOrMessages)
{
  mrpt::obs::CObservationGPS src;
  src.sensorLabel = "gps0";
  src.timestamp = kStamp;
  const auto dst = roundTripInto(src, makeGPS());
  expectSameCommon(src, dst);
  EXPECT_FALSE(dst.covariance_enu.has_value());
  EXPECT_TRUE(dst.messages.empty());
  EXPECT_EQ(dst.fix_type, mrpt::obs::GnssFixType::UNKNOWN);
  EXPECT_EQ(toJSONText(src).find("\"covariance_enu\""), std::string::npos);
}

TEST(CObservationGPS, SchemaInvalidInputThrows)
{
  const auto good = makeGPS();
  const auto expectThrow =
      [&](const std::function<void(mrpt::serialization::CSchemeArchiveBase&)>& edit)
  {
    auto arch = mrpt::serialization::archiveJSON();
    arch = good;
    edit(arch);
    mrpt::obs::CObservationGPS dst;
    EXPECT_ANY_THROW(arch.readTo(dst));
  };
  // Message order is by type_id: [0] is NMEA_GGA, the last is NV_OEM6_BESTPOS.
  const size_t last = good.messages.size() - 1;
  expectThrow([](auto& a) { a["fix_type"] = static_cast<uint32_t>(99); });
  expectThrow([](auto& a)
              { a["messages"][static_cast<size_t>(0)]["type_id"] = static_cast<int32_t>(424242); });
  expectThrow([](auto& a)
              { a["messages"][static_cast<size_t>(0)]["type"] = std::string("NMEA_RMC"); });
  expectThrow(
      [](auto& a) {
        a["messages"][static_cast<size_t>(0)]["fields"]["fix_quality"] = static_cast<uint32_t>(300);
      });
  expectThrow(
      [&](auto& a)
      {
        // A binary block of another message type:
        a["messages"][last]["type_id"] = static_cast<int32_t>(gnss::TOPCON_PZS);
        a["messages"][last]["type"] = std::string("TOPCON_PZS");
      });
  expectThrow(
      [](auto& a)
      { a["messages"][static_cast<size_t>(1)]["type_id"] = static_cast<int32_t>(gnss::NMEA_GGA); });
}

#endif  // MRPT_HAS_FYAML
