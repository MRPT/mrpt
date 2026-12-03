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

#include <mrpt/obs/CObservationRawDAQ.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>

#include <iostream>

#include "schema_base64_array.h"

using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace std;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservationRawDAQ, CObservation, mrpt::obs)

uint8_t CObservationRawDAQ::serializeGetVersion() const { return 0; }
void CObservationRawDAQ::serializeTo(mrpt::serialization::CArchive& out) const
{
  out << sensorLabel << timestamp << sample_rate << AIN_8bits << AIN_16bits << AIN_32bits
      << AIN_float << AIN_double << AIN_channel_count << AIN_interleaved << AOUT_8bits
      << AOUT_16bits << AOUT_float << AOUT_double << DIN << DOUT << CNTRIN_32bits << CNTRIN_double;
}

void CObservationRawDAQ::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    {
      in >> sensorLabel >> timestamp >> sample_rate >> AIN_8bits >> AIN_16bits >> AIN_32bits >>
          AIN_float >> AIN_double >> AIN_channel_count >> AIN_interleaved >> AOUT_8bits >>
          AOUT_16bits >> AOUT_float >> AOUT_double >> DIN >> DOUT >> CNTRIN_32bits >> CNTRIN_double;
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void CObservationRawDAQ::getDescriptionAsText(std::ostream& o) const
{
  using namespace std;
  CObservation::getDescriptionAsText(o);

  o << "Sample rate             : " << sample_rate << " Hz"
    << "\n";
  o << "Analog IN Channel count : " << AIN_channel_count << "\n";
  o << "Analog IN interleaved?  : " << (AIN_interleaved ? "yes" : "no") << "\n";

#define RAWDAQ_SHOW_FIRSTS(_VEC)                                                   \
  o << "Raw data in " #_VEC " (" << (_VEC).size() << " entries): First values [";  \
  if (!(_VEC).empty())                                                             \
  {                                                                                \
    for (size_t i = 1; i <= std::min((_VEC).size(), static_cast<size_t>(10)); i++) \
      o << (_VEC)[i - 1] << " ";                                                   \
    o << " ... ";                                                                  \
  }                                                                                \
  o << "]\n";

  RAWDAQ_SHOW_FIRSTS(AIN_8bits)
  RAWDAQ_SHOW_FIRSTS(AIN_16bits)
  RAWDAQ_SHOW_FIRSTS(AIN_32bits)
  RAWDAQ_SHOW_FIRSTS(AIN_float)
  RAWDAQ_SHOW_FIRSTS(AIN_double)
  RAWDAQ_SHOW_FIRSTS(AOUT_8bits)
  RAWDAQ_SHOW_FIRSTS(AOUT_16bits)
  RAWDAQ_SHOW_FIRSTS(AOUT_float)
  RAWDAQ_SHOW_FIRSTS(AOUT_double)
  RAWDAQ_SHOW_FIRSTS(DIN)
  RAWDAQ_SHOW_FIRSTS(DOUT)
  RAWDAQ_SHOW_FIRSTS(CNTRIN_32bits)
  RAWDAQ_SHOW_FIRSTS(CNTRIN_double)

  o << "\n";
}

void CObservationRawDAQ::serializeTo(mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  out["sample_rate"] = sample_rate;
  out["AIN_channel_count"] = static_cast<uint32_t>(AIN_channel_count);
  out["AIN_interleaved"] = AIN_interleaved;
  // Sample arrays as base64 blobs (see schema_base64_array.h):
  internal::writeBase64Array(out["AIN_8bits"], AIN_8bits);
  internal::writeBase64Array(out["AIN_16bits"], AIN_16bits);
  internal::writeBase64Array(out["AIN_32bits"], AIN_32bits);
  internal::writeBase64Array(out["AIN_float"], AIN_float);
  internal::writeBase64Array(out["AIN_double"], AIN_double);
  internal::writeBase64Array(out["AOUT_8bits"], AOUT_8bits);
  internal::writeBase64Array(out["AOUT_16bits"], AOUT_16bits);
  internal::writeBase64Array(out["AOUT_float"], AOUT_float);
  internal::writeBase64Array(out["AOUT_double"], AOUT_double);
  internal::writeBase64Array(out["DIN"], DIN);
  internal::writeBase64Array(out["DOUT"], DOUT);
  internal::writeBase64Array(out["CNTRIN_32bits"], CNTRIN_32bits);
  internal::writeBase64Array(out["CNTRIN_double"], CNTRIN_double);
}

void CObservationRawDAQ::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      sample_rate = static_cast<double>(in["sample_rate"]);
      const auto nCh = static_cast<uint32_t>(in["AIN_channel_count"]);
      ASSERTMSG_(
          nCh <= 0xFFFF, mrpt::format("CObservationRawDAQ: AIN_channel_count=%u > 65535", nCh));
      AIN_channel_count = static_cast<uint16_t>(nCh);
      AIN_interleaved = static_cast<bool>(in["AIN_interleaved"]);
      internal::readBase64Array(in["AIN_8bits"], AIN_8bits);
      internal::readBase64Array(in["AIN_16bits"], AIN_16bits);
      internal::readBase64Array(in["AIN_32bits"], AIN_32bits);
      internal::readBase64Array(in["AIN_float"], AIN_float);
      internal::readBase64Array(in["AIN_double"], AIN_double);
      internal::readBase64Array(in["AOUT_8bits"], AOUT_8bits);
      internal::readBase64Array(in["AOUT_16bits"], AOUT_16bits);
      internal::readBase64Array(in["AOUT_float"], AOUT_float);
      internal::readBase64Array(in["AOUT_double"], AOUT_double);
      internal::readBase64Array(in["DIN"], DIN);
      internal::readBase64Array(in["DOUT"], DOUT);
      internal::readBase64Array(in["CNTRIN_32bits"], CNTRIN_32bits);
      internal::readBase64Array(in["CNTRIN_double"], CNTRIN_double);
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
