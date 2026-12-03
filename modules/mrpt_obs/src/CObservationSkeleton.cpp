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

#include <mrpt/obs/CObservationSkeleton.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>

#include <iostream>

using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace std;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservationSkeleton, CObservation, mrpt::obs)

// Helpful macros for reading and writing joints to a stream
#define WRITE_JOINT(_J) out << (_J).x << (_J).y << (_J).z << (_J).conf;
#define READ_JOINT(_J)  in >> (_J).x >> (_J).y >> (_J).z >> (_J).conf;

uint8_t CObservationSkeleton::serializeGetVersion() const { return 2; }
void CObservationSkeleton::serializeTo(mrpt::serialization::CArchive& out) const
{
  WRITE_JOINT(head)
  WRITE_JOINT(neck)
  WRITE_JOINT(torso)

  WRITE_JOINT(left_shoulder)
  WRITE_JOINT(left_elbow)
  WRITE_JOINT(left_hand)
  WRITE_JOINT(left_hip)
  WRITE_JOINT(left_knee)
  WRITE_JOINT(left_foot)

  WRITE_JOINT(right_shoulder)
  WRITE_JOINT(right_elbow)
  WRITE_JOINT(right_hand)
  WRITE_JOINT(right_hip)
  WRITE_JOINT(right_knee)
  WRITE_JOINT(right_foot)

  out << sensorLabel << timestamp << sensorPose;
}

void CObservationSkeleton::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    case 1:
    case 2:
    {
      READ_JOINT(head)
      READ_JOINT(neck)
      READ_JOINT(torso)

      READ_JOINT(left_shoulder)
      READ_JOINT(left_elbow)
      READ_JOINT(left_hand)
      READ_JOINT(left_hip)
      READ_JOINT(left_knee)
      READ_JOINT(left_foot)

      READ_JOINT(right_shoulder)
      READ_JOINT(right_elbow)
      READ_JOINT(right_hand)
      READ_JOINT(right_hip)
      READ_JOINT(right_knee)
      READ_JOINT(right_foot)

      in >> sensorLabel;
      in >> timestamp;
      if (version >= 2)
      {
        in >> sensorPose;
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void CObservationSkeleton::getDescriptionAsText(std::ostream& o) const
{
  using namespace std;
  CObservation::getDescriptionAsText(o);

  o << "Sensor pose on the robot: " << sensorPose << "\n";

  // ----------------------------------------------------------------------
  //              CObservationSkeleton
  // ----------------------------------------------------------------------
  o << endl
    << "Joint Positions (x, y, z) [mm] -- confidence"
    << "\n";

#define PRINT_JOINT(_J)                                                                        \
  std::cout << "\t" << #_J << ":\t(" << this->_J.x << ", " << this->_J.y << ", " << this->_J.z \
            << ") -- " << this->_J.conf << "\n";

  PRINT_JOINT(head)
  PRINT_JOINT(neck)
  PRINT_JOINT(torso)

  PRINT_JOINT(left_shoulder)
  PRINT_JOINT(left_elbow)
  PRINT_JOINT(left_hand)
  PRINT_JOINT(left_hip)
  PRINT_JOINT(left_knee)
  PRINT_JOINT(left_foot)

  PRINT_JOINT(right_shoulder)
  PRINT_JOINT(right_elbow)
  PRINT_JOINT(right_hand)
  PRINT_JOINT(right_hip)
  PRINT_JOINT(right_knee)
  PRINT_JOINT(right_foot)
}

namespace
{
void writeJoint(
    mrpt::serialization::CSchemeArchiveBase e, const CObservationSkeleton::TSkeletonJoint& j)
{
  e["x"] = j.x;
  e["y"] = j.y;
  e["z"] = j.z;
  e["conf"] = j.conf;
}
void readJoint(mrpt::serialization::CSchemeArchiveBase e, CObservationSkeleton::TSkeletonJoint& j)
{
  j.x = static_cast<double>(e["x"]);
  j.y = static_cast<double>(e["y"]);
  j.z = static_cast<double>(e["z"]);
  j.conf = static_cast<double>(e["conf"]);
}
}  // namespace

void CObservationSkeleton::serializeTo(mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  writeJoint(out["head"], head);
  writeJoint(out["neck"], neck);
  writeJoint(out["torso"], torso);
  writeJoint(out["left_shoulder"], left_shoulder);
  writeJoint(out["left_elbow"], left_elbow);
  writeJoint(out["left_hand"], left_hand);
  writeJoint(out["left_hip"], left_hip);
  writeJoint(out["left_knee"], left_knee);
  writeJoint(out["left_foot"], left_foot);
  writeJoint(out["right_shoulder"], right_shoulder);
  writeJoint(out["right_elbow"], right_elbow);
  writeJoint(out["right_hand"], right_hand);
  writeJoint(out["right_hip"], right_hip);
  writeJoint(out["right_knee"], right_knee);
  writeJoint(out["right_foot"], right_foot);
  out["sensorPose"] = sensorPose;
}

void CObservationSkeleton::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      readJoint(in["head"], head);
      readJoint(in["neck"], neck);
      readJoint(in["torso"], torso);
      readJoint(in["left_shoulder"], left_shoulder);
      readJoint(in["left_elbow"], left_elbow);
      readJoint(in["left_hand"], left_hand);
      readJoint(in["left_hip"], left_hip);
      readJoint(in["left_knee"], left_knee);
      readJoint(in["left_foot"], left_foot);
      readJoint(in["right_shoulder"], right_shoulder);
      readJoint(in["right_elbow"], right_elbow);
      readJoint(in["right_hand"], right_hand);
      readJoint(in["right_hip"], right_hip);
      readJoint(in["right_knee"], right_knee);
      readJoint(in["right_foot"], right_foot);
      in["sensorPose"].readTo(sensorPose);
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
