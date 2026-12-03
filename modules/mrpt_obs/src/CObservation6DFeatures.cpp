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

#include <mrpt/math/CMatrixD.h>
#include <mrpt/math/matrix_serialization.h>
#include <mrpt/obs/CObservation6DFeatures.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>
#include <mrpt/system/os.h>

using namespace mrpt::obs;
using namespace mrpt::poses;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservation6DFeatures, CObservation, mrpt::obs)

/** Default constructor */
CObservation6DFeatures::CObservation6DFeatures()

    = default;

CObservation6DFeatures::TMeasurement::TMeasurement() : id(INVALID_LANDMARK_ID) {}

uint8_t CObservation6DFeatures::serializeGetVersion() const { return 0; }
void CObservation6DFeatures::serializeTo(mrpt::serialization::CArchive& out) const
{
  out << minSensorDistance << maxSensorDistance << sensorPose;

  const uint32_t n = static_cast<uint32_t>(sensedFeatures.size());
  out << n;
  for (uint32_t i = 0; i < n; i++)
  {
    const TMeasurement& m = sensedFeatures[i];
    out << m.pose << m.id << m.inf_matrix;
  }

  out << sensorLabel << timestamp;
}

void CObservation6DFeatures::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    {
      in >> minSensorDistance >> maxSensorDistance >> sensorPose;

      uint32_t n;
      in >> n;
      sensedFeatures.clear();
      sensedFeatures.resize(n);
      for (uint32_t i = 0; i < n; i++)
      {
        TMeasurement& m = sensedFeatures[i];
        in >> m.pose >> m.id >> m.inf_matrix;
      }

      in >> sensorLabel >> timestamp;
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

mrpt::poses::CPose3D CObservation6DFeatures::getSensorPose() const { return sensorPose; }

void CObservation6DFeatures::setSensorPose(const CPose3D& newSensorPose)
{
  sensorPose = newSensorPose;
}

void CObservation6DFeatures::getDescriptionAsText(std::ostream& o) const
{
  using namespace std;
  CObservation::getDescriptionAsText(o);

  o << "Sensor pose: " << sensorPose << "\n";
  o << "Min range  : " << minSensorDistance << "\n";
  o << "Max range  : " << maxSensorDistance << endl << "\n";

  o << "Observation count : " << sensedFeatures.size() << endl << "\n";

  for (size_t k = 0; k < sensedFeatures.size(); k++)
  {
    const CObservation6DFeatures::TMeasurement& m = sensedFeatures[k];
    o << "#" << k << ": ID=" << m.id << "; value=" << m.pose
      << "; inf=" << m.inf_matrix.inMatlabFormat() << "\n";
  }
}

void CObservation6DFeatures::serializeTo(mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  out["minSensorDistance"] = minSensorDistance;
  out["maxSensorDistance"] = maxSensorDistance;
  out["sensorPose"] = sensorPose;
  auto list = out["sensedFeatures"];
  list.resize(sensedFeatures.size());
  for (size_t i = 0; i < sensedFeatures.size(); i++)
  {
    const auto& m = sensedFeatures[i];
    auto e = list[i];
    e["pose"] = m.pose;
    e["id"] = m.id;
    e["inf_matrix"] = mrpt::math::CMatrixD(m.inf_matrix);
  }
}

void CObservation6DFeatures::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      minSensorDistance = static_cast<float>(in["minSensorDistance"]);
      maxSensorDistance = static_cast<float>(in["maxSensorDistance"]);
      in["sensorPose"].readTo(sensorPose);
      auto list = in["sensedFeatures"];
      sensedFeatures.clear();
      sensedFeatures.resize(list.size());
      for (size_t i = 0; i < sensedFeatures.size(); i++)
      {
        auto& m = sensedFeatures[i];
        auto e = list[i];
        e["pose"].readTo(m.pose);
        m.id = static_cast<int32_t>(e["id"]);
        mrpt::math::CMatrixD inf;
        e["inf_matrix"].readTo(inf);
        ASSERTMSG_(
            inf.rows() == 6 && inf.cols() == 6,
            mrpt::format(
                "CObservation6DFeatures: expected a 6x6 inf_matrix, got %ux%u",
                static_cast<unsigned>(inf.rows()), static_cast<unsigned>(inf.cols())));
        m.inf_matrix = inf;
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
