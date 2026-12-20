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

// Black-box tests for the `rawlog-edit` CLI tool: they invoke the built
// executable as a subprocess and check its exit code and/or output, using
// the small sample datasets in mrpt_data/datasets/.

#include <gtest/gtest.h>
#include <mrpt/core/format.h>
#include <mrpt/img/CImage.h>
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/obs/CActionCollection.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationStereoImages.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/os.h>
#include <test_mrpt_common.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace
{
// Locates the `rawlog-edit` binary, either in the colcon build/install tree
// (next to this test's source tree) or in the PATH.
std::string findRawlogEditBinary()
{
#ifdef _WIN32
  const std::string exeName = "rawlog-edit.exe";
#else
  const std::string exeName = "rawlog-edit";
#endif

  const std::string base = mrpt::UNITTEST_BASEDIR();
  const std::vector<std::string> candidates = {
      base + "/../../install/mrpt_apps_cli/bin/" + exeName,
      base + "/../../build/mrpt_apps_cli/bin/" + exeName,
  };
  for (const auto& c : candidates)
  {
    if (mrpt::system::fileExists(c))
    {
      return c;
    }
  }

  // Fallback: search the PATH.
  std::string out;
#ifdef _WIN32
  const std::string findCmd = "where " + exeName;
#else
  const std::string findCmd = "command -v " + exeName;
#endif
  if (mrpt::system::executeCommand(findCmd, &out) == 0 && !out.empty())
  {
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r'))
    {
      out.pop_back();
    }
    if (!out.empty())
    {
      return out;
    }
  }
  return {};
}

struct CmdResult
{
  int exitCode = -1;
  std::string output;
};

}  // namespace

class RawlogEditCLITest : public ::testing::Test
{
 protected:
  void SetUp() override
  {
    m_bin = findRawlogEditBinary();
    if (m_bin.empty())
    {
      GTEST_SKIP() << "rawlog-edit binary not found, skipping CLI tests.";
    }

    m_tempDir = mrpt::system::getTempFileName() + "_rawlog_edit_test";
    ASSERT_(mrpt::system::createDirectory(m_tempDir));
  }

  void TearDown() override
  {
    if (!m_tempDir.empty())
    {
      mrpt::system::deleteFilesInDirectory(m_tempDir, true /*and the dir*/);
    }
  }

  // Copies a dataset file from mrpt_data/datasets/ into the (writable) temp
  // dir, and returns the path to the copy.
  [[nodiscard]] std::string datasetCopy(const std::string& name) const
  {
    const std::string src = mrpt::system::pathJoin({mrpt::mrpt_data_dir(), "datasets", name});
    ASSERT_FILE_EXISTS_(src);

    const std::string dst = mrpt::system::pathJoin({m_tempDir, name});
    ASSERT_(mrpt::system::copyFile(src, dst));
    return dst;
  }

  // Runs rawlog-edit with the given arguments, capturing stdout+stderr.
  // Runs the binary with the current working directory set to m_tempDir,
  // since some operations (--export-gps-all, --externalize, ...) write
  // additional output files relative to the current directory.
  //
  // On Windows, stderr is already merged into the captured stdout pipe by
  // executeCommand(), so "2>&1" (which would otherwise be passed as a
  // literal argument to the program, since there is no shell involved) is
  // only added on Unix.
  [[nodiscard]] CmdResult run(const std::vector<std::string>& args) const
  {
    std::string cmd = "\"" + m_bin + "\"";
    for (const auto& a : args)
    {
      cmd += " \"" + a + "\"";
    }
#ifndef _WIN32
    cmd += " 2>&1";
#endif

    CmdResult r;
    r.exitCode = mrpt::system::executeCommand(cmd, &r.output, "r", m_tempDir);
    return r;
  }

  std::string m_bin;
  std::string m_tempDir;
};

// ===========================================================================
// Generic CLI behavior
// ===========================================================================

TEST_F(RawlogEditCLITest, Help_PrintsUsage)
{
  const auto r = run({"--help"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_NE(r.output.find("rawlog-edit"), std::string::npos);
}

TEST_F(RawlogEditCLITest, Version_PrintsVersion)
{
  const auto r = run({"--version"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, NoOperationSelected_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"-i", in, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, TwoOperationsSelected_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"-i", in, "--info", "--describe", "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, MissingInputFile_Fails)
{
  const auto r = run({"--info", "-i", m_tempDir + "/does_not_exist.rawlog", "-q"});
  EXPECT_NE(r.exitCode, 0);
}

// ===========================================================================
// --info / --describe
// ===========================================================================

TEST_F(RawlogEditCLITest, Info_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--info", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_NE(r.output.find("Overall number of objects"), std::string::npos);
  EXPECT_NE(r.output.find("GPS_RTK_FRONT_L"), std::string::npos);
  EXPECT_NE(r.output.find("GPS_RTK_FRONT_R"), std::string::npos);
  EXPECT_NE(r.output.find("GPS_RTK_REAR"), std::string::npos);
}

TEST_F(RawlogEditCLITest, Info_RotScan2DWithParseWarning)
{
  // This small dataset triggers an internal "EOF?" parsing exception that
  // is caught and reported, but the overall command must still succeed.
  const auto in = datasetCopy("rot_scan_2d.rawlog");
  const auto r = run({"--info", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_NE(r.output.find("Physical file size"), std::string::npos);
}

TEST_F(RawlogEditCLITest, Info_CountsTrailingUnpairedObjects)
{
  // (action, SF), (action, SF), action:
  const auto in = m_tempDir + "/unpaired.rawlog";
  {
    mrpt::io::CCompressedOutputStream f(in);
    auto arch = mrpt::serialization::archiveFrom(f);
    const mrpt::obs::CActionCollection acts;
    const mrpt::obs::CSensoryFrame sf;
    arch << acts << sf << acts << sf << acts;
  }
  const auto r = run({"--info", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_NE(r.output.find("Overall number of objects         : 5"), std::string::npos) << r.output;
}

TEST_F(RawlogEditCLITest, Describe_LocalizationDemo)
{
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto r = run({"--describe", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_NE(r.output.find("CObservation2DRangeScan"), std::string::npos);
}

// ===========================================================================
// --list-* operations
// ===========================================================================

TEST_F(RawlogEditCLITest, ListTimestamps_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/timestamps.txt";
  const auto r = run({"--list-timestamps", "-i", in, "--text-file-output", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));

  std::ifstream f(out);
  ASSERT_TRUE(f.is_open());
  std::string line;
  size_t nLines = 0;
  while (std::getline(f, line))
  {
    nLines++;
  }
  EXPECT_GT(nLines, 1U);
}

TEST_F(RawlogEditCLITest, ListPoses_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/poses.txt";
  const auto r = run({"--list-poses", "-i", in, "--text-file-output", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

TEST_F(RawlogEditCLITest, ListImages_LocalizationDemo)
{
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto out = m_tempDir + "/images.txt";
  const auto r = run({"--list-images", "-i", in, "--text-file-output", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

TEST_F(RawlogEditCLITest, ListRangeBearing_KfSlamDemo)
{
  const auto in = datasetCopy("kf-slam_demo.rawlog");
  const auto out = m_tempDir + "/rangebearing.txt";
  const auto r = run({"--list-range-bearing", "-i", in, "--text-file-output", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));

  std::ifstream f(out);
  ASSERT_TRUE(f.is_open());
  std::string line;
  size_t nLines = 0;
  while (std::getline(f, line))
  {
    nLines++;
  }
  // Header (2 lines) + at least one data row:
  EXPECT_GT(nLines, 2U);
}

// ===========================================================================
// --cut
// ===========================================================================

TEST_F(RawlogEditCLITest, Cut_NoArgs_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/cut.rawlog";
  const auto r = run({"--cut", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, Cut_FromToIndex_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/cut.rawlog";
  const auto r =
      run({"--cut", "--from-index", "100", "--to-index", "200", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  ASSERT_TRUE(mrpt::system::fileExists(out));

  const auto info = run({"--info", "-i", out, "-q"});
  EXPECT_EQ(info.exitCode, 0);
  // 200 - 100 + 1 = 101 entries kept.
  EXPECT_NE(info.output.find("Overall number of objects         : 101"), std::string::npos);
}

// ===========================================================================
// --export-* operations
// ===========================================================================

TEST_F(RawlogEditCLITest, ExportTxt_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-txt", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, Export2DScansTxt_EmptyLabel_Fails)
{
  // localization_demo.rawlog has 2D range scans with an empty sensorLabel,
  // which the generic TXT exporter rejects.
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto r = run({"--export-2d-scans-txt", "-i", in, "-q"});
  EXPECT_NE(r.exitCode, 0);
  EXPECT_NE(r.output.find("non-empty sensorLabels"), std::string::npos);
}

TEST_F(RawlogEditCLITest, ExportGpsAll_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-gps-all", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(
      mrpt::system::fileExists(m_tempDir + "/test_rtk_path_GPS_RTK_FRONT_L_MSG_NMEA_GGA.txt"));
}

TEST_F(RawlogEditCLITest, ExportGpsKml_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-gps-kml", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(m_tempDir + "/test_rtk_path.kml"));
}

TEST_F(RawlogEditCLITest, ExportGpsGasKml_NoMatchingObservations)
{
  // No gas sensor present: must not fail, simply produce no output.
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-gps-gas-kml", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, ExportImuTxt_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-imu-txt", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, ExportAnemometerTxt_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-anemometer-txt", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, ExportEnoseTxt_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-enose-txt", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, ExportRawDaqTxt_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto r = run({"--export-rawdaq-txt", "-i", in, "-q"});
  EXPECT_EQ(r.exitCode, 0);
}

// ===========================================================================
// --remove-label / --keep-label
// ===========================================================================

TEST_F(RawlogEditCLITest, RemoveLabel_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/removed.rawlog";
  const auto r = run({"--remove-label", "GPS_RTK_FRONT_L", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);

  const auto info = run({"--info", "-i", out, "-q"});
  EXPECT_EQ(info.exitCode, 0);
  EXPECT_EQ(info.output.find("GPS_RTK_FRONT_L"), std::string::npos);
  EXPECT_NE(info.output.find("GPS_RTK_FRONT_R"), std::string::npos);
  EXPECT_NE(info.output.find("GPS_RTK_REAR"), std::string::npos);
}

TEST_F(RawlogEditCLITest, RemoveLabel_EmptyArg_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/removed.rawlog";
  const auto r = run({"--remove-label", "", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, KeepLabel_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/kept.rawlog";
  const auto r = run({"--keep-label", "GPS_RTK_REAR", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);

  const auto info = run({"--info", "-i", out, "-q"});
  EXPECT_EQ(info.exitCode, 0);
  EXPECT_EQ(info.output.find("GPS_RTK_FRONT_L"), std::string::npos);
  EXPECT_EQ(info.output.find("GPS_RTK_FRONT_R"), std::string::npos);
  EXPECT_NE(info.output.find("GPS_RTK_REAR"), std::string::npos);
  // Only the GPS_RTK_REAR observations (77) should remain.
  EXPECT_NE(info.output.find("Overall number of objects         : 77"), std::string::npos);
}

// ===========================================================================
// --remap-timestamps
// ===========================================================================

TEST_F(RawlogEditCLITest, RemapTimestamps_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/remapped.rawlog";
  const auto r = run({"--remap-timestamps", "1.0;1000000000", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);

  const auto info = run({"--info", "-i", out, "-q"});
  EXPECT_EQ(info.exitCode, 0);
  // Original earliest timestamp is 1226225355.0, so the new one must be
  // 1226225355.0 + 1e9 = 2226225355.0
  EXPECT_NE(info.output.find("Earliest timestamp                : 2226225355"), std::string::npos);
}

TEST_F(RawlogEditCLITest, RemapTimestamps_BadFormat_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/remapped.rawlog";
  const auto r = run({"--remap-timestamps", "not-a-valid-expression", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

// ===========================================================================
// --rename-externals
// ===========================================================================

TEST_F(RawlogEditCLITest, RenameExternals_NoExternalFiles)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/renamed.rawlog";
  const auto r = run({"--rename-externals", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

// ===========================================================================
// --sensors-pose
// ===========================================================================

TEST_F(RawlogEditCLITest, SensorsPose_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/sensorpose.rawlog";

  const auto iniFile = m_tempDir + "/sensor_poses.ini";
  {
    std::ofstream f(iniFile);
    ASSERT_TRUE(f.is_open());
    f << "[FRONT_L]\n"
      << "sensorLabel=GPS_RTK_FRONT_L\n"
      << "pose_x=1.0\n"
      << "pose_y=2.0\n"
      << "pose_z=0.5\n"
      << "pose_yaw=0\n"
      << "pose_pitch=0\n"
      << "pose_roll=0\n";
  }

  const auto r = run({"--sensors-pose", iniFile, "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

TEST_F(RawlogEditCLITest, SensorsPose_MissingFile_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/sensorpose.rawlog";
  const auto r =
      run({"--sensors-pose", m_tempDir + "/does_not_exist.ini", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

// ===========================================================================
// --recalc-odometry
// ===========================================================================

TEST_F(RawlogEditCLITest, RecalcOdometry_MissingArgs_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/recalc.rawlog";
  const auto r = run({"--recalc-odometry", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, RecalcOdometry_NoOdometryEntries)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/recalc.rawlog";
  const auto r = run(
      {"--recalc-odometry", "--odo-KL", "0.1", "--odo-KR", "0.1", "--odo-D", "0.4", "-i", in, "-o",
       out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

// ===========================================================================
// --camera-params
// ===========================================================================

TEST_F(RawlogEditCLITest, CameraParams_BadFormat_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/camparams.rawlog";
  const auto r = run({"--camera-params", "JustOneToken", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
}

TEST_F(RawlogEditCLITest, CameraParams_MissingFile_Fails)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/camparams.rawlog";
  const auto r = run(
      {"--camera-params", "SOME_LABEL," + m_tempDir + "/does_not_exist.ini", "-i", in, "-o", out,
       "-q"});
  EXPECT_NE(r.exitCode, 0);
}

// ===========================================================================
// --externalize / --de-externalize
// ===========================================================================

TEST_F(RawlogEditCLITest, Externalize_NoConvertibleObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/externalized.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
  EXPECT_TRUE(mrpt::system::directoryExists(m_tempDir + "/externalized_Images"));
}

namespace
{
// Writes a rawlog with one image observation, stored in the external file
// `extFile` (relative to the `<rawlog>_Images` directory), and creates that
// file unless `createFile` is false.
void writeRawlogWithExternalImage(
    const std::string& rawlogFile, const std::string& extFile, bool createFile)
{
  const std::string imgDir = rawlogFile.substr(0, rawlogFile.size() - 7) + "_Images";
  ASSERT_TRUE(mrpt::system::createDirectory(imgDir));
  if (createFile)
  {
    mrpt::img::CImage im(4, 3, mrpt::img::CH_RGB);
    im.filledRectangle({0, 0}, {3, 2}, mrpt::img::TColor(1, 2, 3));
    ASSERT_TRUE(im.saveToFile(imgDir + "/" + extFile));
  }
  auto obs = mrpt::obs::CObservationImage::Create();
  obs->sensorLabel = "CAM";
  obs->timestamp = mrpt::Clock::now();
  obs->image.setExternalStorage(extFile);

  mrpt::io::CCompressedOutputStream f(rawlogFile);
  auto arch = mrpt::serialization::archiveFrom(f);
  arch << obs;
}
}  // namespace

TEST_F(RawlogEditCLITest, Externalize_CopiesAlreadyExternalImages)
{
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlogWithExternalImage(in, "ext_img.png", true);

  const auto out = m_tempDir + "/ext_out.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;

  // The image is copied with the same name, so the output reference is valid:
  const auto outImgDir = m_tempDir + "/ext_out_Images";
  EXPECT_TRUE(mrpt::system::fileExists(outImgDir + "/ext_img.png"));

  mrpt::io::CCompressedInputStream f(out);
  mrpt::serialization::CSerializable::Ptr o;
  mrpt::serialization::archiveFrom(f) >> o;
  const auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o);
  ASSERT_TRUE(obs);
  ASSERT_TRUE(obs->image.isExternallyStored());
  EXPECT_EQ(obs->image.getExternalStorageFile(), "ext_img.png");
}

TEST_F(RawlogEditCLITest, Externalize_MissingExternalImage_Fails)
{
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlogWithExternalImage(in, "missing_img.png", false);

  const auto out = m_tempDir + "/ext_out.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r.exitCode, 0);
  EXPECT_NE(r.output.find("missing_img.png"), std::string::npos) << r.output;
}

namespace
{
// Saves a small RGB image into `file`:
void saveTestImage(const std::string& file, uint8_t level)
{
  mrpt::img::CImage im(4, 3, mrpt::img::CH_RGB);
  im.filledRectangle({0, 0}, {3, 2}, mrpt::img::TColor(level, 2, 3));
  ASSERT_TRUE(im.saveToFile(file));
}

mrpt::obs::CObservationImage::Ptr externalImageObs(const std::string& extFile)
{
  auto obs = mrpt::obs::CObservationImage::Create();
  obs->sensorLabel = "CAM";
  obs->timestamp = mrpt::Clock::now();
  obs->image.setExternalStorage(extFile);
  return obs;
}

void writeRawlog(
    const std::string& rawlogFile, const std::vector<mrpt::obs::CObservation::Ptr>& obs)
{
  mrpt::io::CCompressedOutputStream f(rawlogFile);
  auto arch = mrpt::serialization::archiveFrom(f);
  for (const auto& o : obs)
  {
    arch << o;
  }
}

std::vector<mrpt::serialization::CSerializable::Ptr> readRawlog(const std::string& rawlogFile)
{
  std::vector<mrpt::serialization::CSerializable::Ptr> objs;
  mrpt::io::CCompressedInputStream f(rawlogFile);
  auto arch = mrpt::serialization::archiveFrom(f);
  try
  {
    for (;;)
    {
      mrpt::serialization::CSerializable::Ptr o;
      arch >> o;
      objs.push_back(o);
    }
  }
  catch (const std::exception&)
  {
    // End of file
  }
  return objs;
}

std::string fileContents(const std::string& file)
{
  std::ifstream f(file, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}
}  // namespace

TEST_F(RawlogEditCLITest, Externalize_RejectsExternalFilesOutsideImagesDir)
{
  // The output images directory is one level deeper than the input one, so
  // "../secret.png" is a different file for each of them:
  saveTestImage(m_tempDir + "/secret.png", 1);
  ASSERT_TRUE(mrpt::system::createDirectory(m_tempDir + "/ext_in_Images"));
  ASSERT_TRUE(mrpt::system::createDirectory(m_tempDir + "/sub"));
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalImageObs("../secret.png")});

  const auto r = run({"--externalize", "-i", in, "-o", m_tempDir + "/sub/ext_out.rawlog", "-q"});
  EXPECT_NE(r.exitCode, 0) << r.output;
  EXPECT_NE(r.output.find("../secret.png"), std::string::npos) << r.output;
  EXPECT_FALSE(mrpt::system::fileExists(m_tempDir + "/sub/secret.png"));
}

#ifndef _WIN32
TEST_F(RawlogEditCLITest, Externalize_RejectsSymlinksOutsideImagesDir)
{
  saveTestImage(m_tempDir + "/secret.png", 1);
  ASSERT_TRUE(mrpt::system::createDirectory(m_tempDir + "/ext_in_Images"));
  std::filesystem::create_symlink(m_tempDir + "/secret.png", m_tempDir + "/ext_in_Images/link.png");
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalImageObs("link.png")});

  const auto r = run({"--externalize", "-i", in, "-o", m_tempDir + "/ext_out.rawlog", "-q"});
  EXPECT_NE(r.exitCode, 0) << r.output;
  EXPECT_FALSE(mrpt::system::fileExists(m_tempDir + "/ext_out_Images/link.png"));
}
#endif

TEST_F(RawlogEditCLITest, Externalize_KeepsAbsoluteExternalFiles)
{
  const auto absImg = m_tempDir + "/abs_img.png";
  saveTestImage(absImg, 1);
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalImageObs(absImg)});

  const auto out = m_tempDir + "/ext_out.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;

  // The reference remains valid as is: nothing to copy.
  const auto objs = readRawlog(out);
  ASSERT_EQ(objs.size(), 1U);
  const auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(objs.at(0));
  ASSERT_TRUE(obs);
  EXPECT_EQ(obs->image.getExternalStorageFile(), absImg);
  EXPECT_TRUE(std::filesystem::is_empty(m_tempDir + "/ext_out_Images"));
}

TEST_F(RawlogEditCLITest, Externalize_SameExternalFileWithDifferentNames)
{
  ASSERT_TRUE(mrpt::system::createDirectory(m_tempDir + "/ext_in_Images"));
  saveTestImage(m_tempDir + "/ext_in_Images/ext_img.png", 1);
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalImageObs("ext_img.png"), externalImageObs("./ext_img.png")});

  const auto out = m_tempDir + "/ext_out.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;
  EXPECT_TRUE(mrpt::system::fileExists(m_tempDir + "/ext_out_Images/ext_img.png"));

  // Each reference is kept as it was:
  const auto objs = readRawlog(out);
  ASSERT_EQ(objs.size(), 2U);
  const std::vector<std::string> expected = {"ext_img.png", "./ext_img.png"};
  for (size_t i = 0; i < objs.size(); i++)
  {
    const auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(objs[i]);
    ASSERT_TRUE(obs);
    EXPECT_EQ(obs->image.getExternalStorageFile(), expected[i]);
  }
}

// Copied files and files of observations converted to external storage never
// overwrite each other, whatever their order:
TEST_F(RawlogEditCLITest, Externalize_CopiedAndNewNamesCollision_Fails)
{
  const auto t = mrpt::Clock::fromDouble(1.5);
  // The name given to the image of the second observation:
  const std::string newName = mrpt::format("img_CAM_%.09f.png", mrpt::Clock::toDouble(t));

  for (const bool copiedFirst : {true, false})
  {
    const auto dir = m_tempDir + (copiedFirst ? "/a" : "/b");
    ASSERT_TRUE(mrpt::system::createDirectory(dir));
    ASSERT_TRUE(mrpt::system::createDirectory(dir + "/in_Images"));
    saveTestImage(dir + "/in_Images/" + newName, 1);

    auto embedded = mrpt::obs::CObservationImage::Create();
    embedded->sensorLabel = "CAM";
    embedded->timestamp = t;
    embedded->image = mrpt::img::CImage(4, 3, mrpt::img::CH_RGB);
    embedded->image.filledRectangle({0, 0}, {3, 2}, mrpt::img::TColor(200, 2, 3));

    const mrpt::obs::CObservation::Ptr external = externalImageObs(newName);
    writeRawlog(
        dir + "/in.rawlog", copiedFirst
                                ? std::vector<mrpt::obs::CObservation::Ptr>{external, embedded}
                                : std::vector<mrpt::obs::CObservation::Ptr>{embedded, external});

    const auto r =
        run({"--externalize", "-i", dir + "/in.rawlog", "-o", dir + "/out.rawlog", "-q"});
    EXPECT_NE(r.exitCode, 0) << r.output;
    if (copiedFirst)
    {
      // The copy was not overwritten:
      EXPECT_EQ(
          fileContents(dir + "/out_Images/" + newName),
          fileContents(dir + "/in_Images/" + newName));
    }
  }
}

TEST_F(RawlogEditCLITest, Externalize_SameLabelAndTimestamp_Fails)
{
  std::vector<mrpt::obs::CObservation::Ptr> obs;
  for (int i = 0; i < 2; i++)
  {
    auto o = mrpt::obs::CObservationImage::Create();
    o->sensorLabel = "CAM";
    o->timestamp = mrpt::Clock::fromDouble(1.5);
    o->image = mrpt::img::CImage(4, 3, mrpt::img::CH_RGB);
    obs.push_back(o);
  }
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, obs);

  const auto r = run({"--externalize", "-i", in, "-o", m_tempDir + "/ext_out.rawlog", "-q"});
  EXPECT_NE(r.exitCode, 0) << r.output;
}

namespace
{
// A stereo observation with all its images stored in external files:
mrpt::obs::CObservationStereoImages::Ptr externalStereoObs()
{
  auto obs = mrpt::obs::CObservationStereoImages::Create();
  obs->sensorLabel = "STEREO";
  obs->timestamp = mrpt::Clock::now();
  obs->imageLeft.setExternalStorage("st_left.png");
  obs->hasImageRight = true;
  obs->imageRight.setExternalStorage("st_right.png");
  obs->hasImageDisparity = true;
  obs->imageDisparity.setExternalStorage("st_disp.png");
  return obs;
}
}  // namespace

TEST_F(RawlogEditCLITest, Externalize_CopiesExternalStereoImages)
{
  const auto imgDir = m_tempDir + "/ext_in_Images";
  ASSERT_TRUE(mrpt::system::createDirectory(imgDir));
  for (const auto* f : {"st_left.png", "st_right.png", "st_disp.png"})
  {
    saveTestImage(imgDir + "/" + f, 1);
  }
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalStereoObs()});

  const auto r = run({"--externalize", "-i", in, "-o", m_tempDir + "/ext_out.rawlog", "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;
  for (const auto* f : {"st_left.png", "st_right.png", "st_disp.png"})
  {
    EXPECT_TRUE(mrpt::system::fileExists(m_tempDir + "/ext_out_Images/" + f)) << f;
  }
}

namespace
{
// A 3D scan, whose 4x8 range image (and an optional layer) is stored in
// external files:
mrpt::obs::CObservation3DRangeScan::Ptr externalRangeScanObs(
    const std::string& label, const std::string& imgDir, const std::string& file, bool withLayer)
{
  auto obs = mrpt::obs::CObservation3DRangeScan::Create();
  obs->sensorLabel = label;
  obs->timestamp = mrpt::Clock::now();
  obs->hasRangeImage = true;
  obs->rangeImage_setSize(4, 8);
  obs->rangeImage.fill(2500);
  if (withLayer)
  {
    obs->rangeImageOtherLayers["SECOND"].resize(4, 8);
    obs->rangeImageOtherLayers["SECOND"].fill(1000);
  }
  obs->rangeImage_convertToExternalStorage(file, imgDir);
  return obs;
}
}  // namespace

TEST_F(RawlogEditCLITest, Externalize_CopiesRangeImageLayersAndLegacyFiles)
{
  const auto imgDir = m_tempDir + "/ext_in_Images";
  ASSERT_TRUE(mrpt::system::createDirectory(imgDir));
  const auto withLayer = externalRangeScanObs("LAYERS", imgDir, "layers", true);
  const auto legacy = externalRangeScanObs("LEGACY", imgDir, "legacy", false);
  {
    // Range files of observations older than v9: a serialized CMatrixF, in meters.
    mrpt::math::CMatrixF ri(4, 8);
    ri.fill(1.25f);
    mrpt::io::CCompressedOutputStream fo(imgDir + "/legacy.bin");
    auto f = mrpt::serialization::archiveFrom(fo);
    f << ri;
  }
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {withLayer, legacy});

  const auto out = m_tempDir + "/ext_out.rawlog";
  const auto r = run({"--externalize", "-i", in, "-o", out, "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;
  const auto outImgDir = m_tempDir + "/ext_out_Images";
  for (const auto* f : {"layers.bin", "layers.layer_SECOND.bin", "legacy.bin"})
  {
    EXPECT_TRUE(mrpt::system::fileExists(outImgDir + "/" + f)) << f;
  }

  const auto objs = readRawlog(out);
  ASSERT_EQ(objs.size(), 2U);
  const auto outLayer = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(objs.at(0));
  const auto outLegacy = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(objs.at(1));
  ASSERT_TRUE(outLayer && outLegacy);

  const std::string savedDir = mrpt::img::CImage::getImagesPathBase();
  mrpt::img::CImage::setImagesPathBase(outImgDir);
  outLayer->rangeImageOtherLayers.at("SECOND").resize(0, 0);  // To load it from its file
  outLayer->load();
  outLegacy->load();
  mrpt::img::CImage::setImagesPathBase(savedDir);

  ASSERT_EQ(outLayer->rangeImage.rows(), 4);
  EXPECT_EQ(outLayer->rangeImage(3, 7), 2500);
  const auto& layer = outLayer->rangeImageOtherLayers.at("SECOND");
  ASSERT_EQ(layer.rows(), 4);
  ASSERT_EQ(layer.cols(), 8);
  EXPECT_EQ(layer(3, 7), 1000);
  ASSERT_EQ(outLegacy->rangeImage.rows(), 4);
  EXPECT_EQ(outLegacy->rangeImage(3, 7), 1250);
}

TEST_F(RawlogEditCLITest, Externalize_CopiedAndNewLayerNamesCollision_Fails)
{
  const auto t = mrpt::Clock::fromDouble(1.5);
  // The name given to the range image layer of the second observation:
  const std::string layerName =
      mrpt::format("3DCAM_SCAN_%.09f_RANGES.layer_SECOND.bin", mrpt::Clock::toDouble(t));
  ASSERT_TRUE(mrpt::system::createDirectory(m_tempDir + "/in_Images"));
  {
    std::ofstream f(m_tempDir + "/in_Images/" + layerName, std::ios::binary);
    f << "Not a range image";
  }

  auto embedded = mrpt::obs::CObservation3DRangeScan::Create();
  embedded->sensorLabel = "SCAN";
  embedded->timestamp = t;
  embedded->hasRangeImage = true;
  embedded->rangeImage_setSize(4, 8);
  embedded->rangeImage.fill(2500);
  embedded->rangeImageOtherLayers["SECOND"].resize(4, 8);
  embedded->rangeImageOtherLayers["SECOND"].fill(1000);
  writeRawlog(m_tempDir + "/in.rawlog", {externalImageObs(layerName), embedded});

  const auto r =
      run({"--externalize", "-i", m_tempDir + "/in.rawlog", "-o", m_tempDir + "/out.rawlog", "-q"});
  EXPECT_NE(r.exitCode, 0) << r.output;
  // The copy was not overwritten:
  EXPECT_EQ(
      fileContents(m_tempDir + "/out_Images/" + layerName),
      fileContents(m_tempDir + "/in_Images/" + layerName));
}

TEST_F(RawlogEditCLITest, DeExternalize_LoadsStereoImages)
{
  const auto imgDir = m_tempDir + "/ext_in_Images";
  ASSERT_TRUE(mrpt::system::createDirectory(imgDir));
  for (const auto* f : {"st_left.png", "st_right.png", "st_disp.png"})
  {
    saveTestImage(imgDir + "/" + f, 1);
  }
  const auto in = m_tempDir + "/ext_in.rawlog";
  writeRawlog(in, {externalStereoObs()});

  const auto out = m_tempDir + "/deext_out.rawlog";
  const auto r = run({"--de-externalize", "-i", in, "-o", out, "-q"});
  ASSERT_EQ(r.exitCode, 0) << r.output;

  const auto objs = readRawlog(out);
  ASSERT_EQ(objs.size(), 1U);
  const auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservationStereoImages>(objs.at(0));
  ASSERT_TRUE(obs);
  EXPECT_FALSE(obs->imageLeft.isExternallyStored());
  EXPECT_FALSE(obs->imageRight.isExternallyStored());
  EXPECT_FALSE(obs->imageDisparity.isExternallyStored());
  EXPECT_EQ(obs->imageDisparity.getWidth(), 4);
}

TEST_F(RawlogEditCLITest, DeExternalize_NoExternalReferences)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/deexternalized.rawlog";
  const auto r = run({"--de-externalize", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

// ===========================================================================
// --generate-3d-pointclouds / --undistort
// ===========================================================================

TEST_F(RawlogEditCLITest, GenerateThreeDPointClouds_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/pointclouds.rawlog";
  const auto r = run({"--generate-3d-pointclouds", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

TEST_F(RawlogEditCLITest, Undistort_NoMatchingObservations)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/undistorted.rawlog";
  const auto r = run({"--undistort", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out));
}

// ===========================================================================
// Output file overwrite protection
// ===========================================================================

TEST_F(RawlogEditCLITest, OutputOverwrite_RequiresFlag)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto out = m_tempDir + "/overwrite.rawlog";

  const auto r1 = run({"--cut", "--from-index", "0", "-i", in, "-o", out, "-q", "-w"});
  EXPECT_EQ(r1.exitCode, 0);
  ASSERT_TRUE(mrpt::system::fileExists(out));

  // Without -w/--overwrite, re-running must fail since the output exists.
  const auto r2 = run({"--cut", "--from-index", "0", "-i", in, "-o", out, "-q"});
  EXPECT_NE(r2.exitCode, 0);

  // With -w/--overwrite, it must succeed.
  const auto r3 = run({"--cut", "--from-index", "0", "-i", in, "-o", out, "-q", "-w"});
  EXPECT_EQ(r3.exitCode, 0);
}

// ===========================================================================
// Decimation, compaction and format conversions
// ===========================================================================

TEST_F(RawlogEditCLITest, Decimate_LocalizationDemo)
{
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto out = m_tempDir + "/dec.rawlog";
  const auto r = run({"--decimate", "4", "-i", in, "-o", out, "-q"});
  EXPECT_EQ(r.exitCode, 0);

  const auto info = run({"--info", "-i", out, "-q"});
  EXPECT_EQ(info.exitCode, 0);
  // 37 sensory frames, one out of each 4 kept, each with its action:
  EXPECT_NE(info.output.find("Overall number of objects         : 18"), std::string::npos);
}

TEST_F(RawlogEditCLITest, LosslessDecimateAndCompact_LocalizationDemo)
{
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto out1 = m_tempDir + "/ld.rawlog";
  EXPECT_EQ(run({"--lossless-decimate", "3", "-i", in, "-o", out1, "-q"}).exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out1));

  const auto out2 = m_tempDir + "/cp.rawlog";
  EXPECT_EQ(run({"--compact", "-i", in, "-o", out2, "-q"}).exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(out2));
}

TEST_F(RawlogEditCLITest, ObservationsOnlyRoundTrip_TestRtkPath)
{
  const auto in = datasetCopy("test_rtk_path.rawlog");
  const auto oo = m_tempDir + "/oo.rawlog";
  EXPECT_EQ(run({"--to-observations-only", "-i", in, "-o", oo, "-q"}).exitCode, 0);

  const auto st = m_tempDir + "/st.rawlog";
  EXPECT_EQ(run({"--sort-by-timestamp", "-i", oo, "-o", st, "-q"}).exitCode, 0);

  const auto sf = m_tempDir + "/sf.rawlog";
  EXPECT_EQ(run({"--to-sensory-frames", "0.2", "-i", st, "-o", sf, "-q"}).exitCode, 0);
  EXPECT_TRUE(mrpt::system::fileExists(sf));

  // Sensory-frame based input is rejected:
  EXPECT_NE(run({"--to-sensory-frames", "0.2", "-i", sf, "-o", oo, "-q", "-w"}).exitCode, 0);
}

TEST_F(RawlogEditCLITest, SortByTimestamp_NoTimestamps_Fails)
{
  // localization_demo.rawlog has no valid timestamps.
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto oo = m_tempDir + "/oo.rawlog";
  EXPECT_EQ(run({"--to-observations-only", "-i", in, "-o", oo, "-q"}).exitCode, 0);
  EXPECT_NE(
      run({"--sort-by-timestamp", "-i", oo, "-o", m_tempDir + "/st.rawlog", "-q"}).exitCode, 0);
}

TEST_F(RawlogEditCLITest, Decimate_MalformedValue_Fails)
{
  const auto in = datasetCopy("localization_demo.rawlog");
  const auto out = m_tempDir + "/dec.rawlog";
  EXPECT_NE(run({"--decimate", "-1", "-i", in, "-o", out, "-q"}).exitCode, 0);
  EXPECT_NE(run({"--decimate", "4abc", "-i", in, "-o", out, "-q", "-w"}).exitCode, 0);
}
