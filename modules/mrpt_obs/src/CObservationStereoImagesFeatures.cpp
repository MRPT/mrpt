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

#include <mrpt/obs/CObservationStereoImagesFeatures.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>
#include <mrpt/typemeta/TEnumType.h>

#include <fstream>

#include "schema_base64_array.h"

using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace mrpt::math;
using namespace mrpt::img;
using namespace std;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservationStereoImagesFeatures, CObservation, mrpt::obs)

CObservationStereoImagesFeatures::CObservationStereoImagesFeatures(
    const TCamera& cLeft,
    const TCamera& cRight,
    const CPose3DQuat& rCPose,
    const CPose3DQuat& cPORobot)
{
  cameraLeft = cLeft;
  cameraRight = cRight;

  rightCameraPose = rCPose;
  cameraPoseOnRobot = cPORobot;
}

void CObservationStereoImagesFeatures::saveFeaturesToTextFile(const std::string& filename)
{
  std::ofstream file(filename);
  ASSERT_(file.is_open());

  vector<TStereoImageFeatures>::iterator it;
  for (it = theFeatures.begin(); it != theFeatures.end(); ++it)
    file << mrpt::format(
        "%u %.2f %.2f %.2f %.2f\n", it->ID, it->pixels.first.x, it->pixels.first.y,
        it->pixels.second.x, it->pixels.second.y);
}

uint8_t CObservationStereoImagesFeatures::serializeGetVersion() const { return 0; }
void CObservationStereoImagesFeatures::serializeTo(mrpt::serialization::CArchive& out) const
{
  // The data
  out << cameraLeft;
  out << cameraRight;
  out << rightCameraPose << cameraPoseOnRobot;
  out << static_cast<uint32_t>(theFeatures.size());  // Write the number of items
  // within the feature list
  for (const auto& theFeature : theFeatures)
  {
    out << theFeature.pixels.first.x << theFeature.pixels.first.y;
    out << theFeature.pixels.second.x << theFeature.pixels.second.y;
    out << static_cast<uint32_t>(theFeature.ID);
  }
  out << sensorLabel << timestamp;
}

void CObservationStereoImagesFeatures::serializeFrom(
    mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    {
      uint32_t nL, nR;
      in >> cameraLeft;
      in >> cameraRight;
      in >> rightCameraPose >> cameraPoseOnRobot;
      in >> nL;
      theFeatures.resize(nL);
      for (auto& theFeature : theFeatures)
      {
        in >> theFeature.pixels.first.x >> theFeature.pixels.first.y;
        in >> theFeature.pixels.second.x >> theFeature.pixels.second.y;
        in >> nR;
        theFeature.ID = static_cast<unsigned int>(nR);
      }
      in >> sensorLabel >> timestamp;
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

namespace
{
// TCamera has no schema overload. Keep the same calibration fields as its binary archive,
// including all eight coefficients regardless of the active distortion model.
void writeCamera(mrpt::serialization::CSchemeArchiveBase out, const TCamera& cam)
{
  out["cameraName"] = cam.cameraName;
  out["ncols"] = cam.ncols;
  out["nrows"] = cam.nrows;
  out["fx"] = cam.fx();
  out["fy"] = cam.fy();
  out["cx"] = cam.cx();
  out["cy"] = cam.cy();
  out["focalLengthMeters"] = cam.focalLengthMeters;
  out["distortion"] = mrpt::typemeta::enum2str(cam.distortion);
  auto dist = out["dist"];
  dist.resize(cam.dist.size());
  for (size_t i = 0; i < cam.dist.size(); i++)
  {
    dist[i] = cam.dist[i];
  }
}

void readCamera(mrpt::serialization::CSchemeArchiveBase in, TCamera& cam)
{
  cam.cameraName = static_cast<std::string>(in["cameraName"]);
  cam.ncols = static_cast<uint32_t>(in["ncols"]);
  cam.nrows = static_cast<uint32_t>(in["nrows"]);
  cam.setIntrinsicParamsFromValues(
      static_cast<double>(in["fx"]), static_cast<double>(in["fy"]), static_cast<double>(in["cx"]),
      static_cast<double>(in["cy"]));
  cam.focalLengthMeters = static_cast<double>(in["focalLengthMeters"]);
  cam.distortion =
      mrpt::typemeta::str2enum<DistortionModel>(static_cast<std::string>(in["distortion"]));
  auto dist = in["dist"];
  ASSERT_EQUAL_(dist.size(), cam.dist.size());
  for (size_t i = 0; i < cam.dist.size(); i++)
  {
    // size() also counts map keys. Missing or null indices read as zero numerically,
    // but as an empty string, unlike a genuine zero coefficient.
    const auto coefficient = dist[i];
    ASSERTMSG_(
        !static_cast<std::string>(coefficient).empty(),
        mrpt::format(
            "CObservationStereoImagesFeatures: missing distortion coefficient at index %zu", i));
    cam.dist[i] = static_cast<double>(coefficient);
  }
}
}  // namespace

void CObservationStereoImagesFeatures::serializeTo(
    mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  writeCamera(out["cameraLeft"], cameraLeft);
  writeCamera(out["cameraRight"], cameraRight);
  out["rightCameraPose"] = rightCameraPose;
  out["cameraPoseOnRobot"] = cameraPoseOnRobot;

  // Separate arrays keep the full uint32 ID range and avoid struct padding.
  std::vector<uint32_t> ids;
  std::vector<float> pixels;
  ids.reserve(theFeatures.size());
  pixels.reserve(4 * theFeatures.size());
  for (const auto& f : theFeatures)
  {
    ids.push_back(f.ID);
    const auto& [left, right] = f.pixels;
    pixels.insert(pixels.end(), {left.x, left.y, right.x, right.y});
  }
  auto features = out["theFeatures"];
  mrpt::obs::internal::writeBase64Array(features["ids"], ids);
  mrpt::obs::internal::writeBase64Array(features["pixels"], pixels);
}

void CObservationStereoImagesFeatures::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      readCamera(in["cameraLeft"], cameraLeft);
      readCamera(in["cameraRight"], cameraRight);
      in["rightCameraPose"].readTo(rightCameraPose);
      in["cameraPoseOnRobot"].readTo(cameraPoseOnRobot);

      auto features = in["theFeatures"];
      std::vector<uint32_t> ids;
      std::vector<float> pixels;
      mrpt::obs::internal::readBase64Array(features["ids"], ids);
      mrpt::obs::internal::readBase64Array(features["pixels"], pixels);
      ASSERTMSG_(
          pixels.size() == 4 * static_cast<uint64_t>(ids.size()),
          "CObservationStereoImagesFeatures: expected four pixel coordinates per feature ID");
      theFeatures.resize(ids.size());
      for (size_t i = 0; i < ids.size(); i++)
      {
        auto& f = theFeatures[i];
        f.ID = ids[i];
        f.pixels.first = {pixels[4 * i], pixels[4 * i + 1]};
        f.pixels.second = {pixels[4 * i + 2], pixels[4 * i + 3]};
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}

void CObservationStereoImagesFeatures::getDescriptionAsText(std::ostream& o) const
{
  CObservation::getDescriptionAsText(o);

  o << "Homogeneous matrix for the sensor's 3D pose, relative to robot "
       "base:\n";
  o << cameraPoseOnRobot.getHomogeneousMatrixVal<CMatrixDouble44>() << "\n"
    << cameraPoseOnRobot << "\n";

  o << "Homogeneous matrix for the RIGHT camera's 3D pose, relative to LEFT "
       "camera reference system:\n";
  o << rightCameraPose.getHomogeneousMatrixVal<CMatrixDouble44>() << rightCameraPose << "\n";

  o << "Intrinsic parameters matrix for the LEFT camera:"
    << "\n";
  CMatrixDouble33 aux = cameraLeft.intrinsicParams;
  o << aux.inMatlabFormat() << endl << aux << "\n";

  o << "Distortion parameters vector for the LEFT camera:" << endl << "[ ";
  for (unsigned int i = 0; i < 5; ++i) o << cameraLeft.dist[i] << " ";
  o << "]"
    << "\n";

  o << "Intrinsic parameters matrix for the RIGHT camera:"
    << "\n";
  aux = cameraRight.intrinsicParams;
  o << aux.inMatlabFormat() << endl << aux << "\n";

  o << "Distortion parameters vector for the RIGHT camera:" << endl << "[ ";
  for (unsigned int i = 0; i < 5; ++i) o << cameraRight.dist[i] << " ";
  o << "]"
    << "\n";

  o << endl
    << mrpt::format(
           " Image size: %ux%u pixels\n", static_cast<unsigned int>(cameraLeft.ncols),
           static_cast<unsigned int>(cameraLeft.nrows));
  o << endl
    << mrpt::format(
           " Number of features in images: %u\n", static_cast<unsigned int>(theFeatures.size()));
}
