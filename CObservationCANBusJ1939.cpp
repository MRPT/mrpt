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

#include <mrpt/obs/CObservationCANBusJ1939.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>

#include <iostream>

#include "schema_base64_array.h"

using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace std;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservationCANBusJ1939, CObservation, mrpt::obs)

uint8_t CObservationCANBusJ1939::serializeGetVersion() const { return 1; }
void CObservationCANBusJ1939::serializeTo(mrpt::serialization::CArchive& out) const
{
  out << m_pgn << m_src_address << m_priority << m_pdu_format;
  out << m_pdu_spec << m_data_length;
  out.WriteAs<uint32_t>(m_data.size());
  if (!m_data.empty()) out.WriteBuffer(&m_data[0], m_data.size());
  out.WriteAs<uint32_t>(m_raw_frame.size());
  if (!m_raw_frame.empty()) out.WriteBuffer(&m_raw_frame[0], m_raw_frame.size());
  out << sensorLabel << timestamp;
}

void CObservationCANBusJ1939::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    case 1:
    {
      uint32_t i, n;

      m_data.clear();
      m_raw_frame.clear();

      in >> m_pgn;
      in >> m_src_address;
      in >> m_priority;
      in >> m_pdu_format;
      in >> m_pdu_spec;
      in >> m_data_length;

      in >> n;
      m_data.resize(n);
      for (i = 0; i < n; ++i) in >> m_data[i];

      in >> n;
      m_raw_frame.resize(n);
      uint8_t aux;
      for (i = 0; i < n; ++i)
      {
        in >> aux;
        m_raw_frame[i] = char(aux);
      }

      in >> sensorLabel;
      in >> timestamp;
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void CObservationCANBusJ1939::getDescriptionAsText(std::ostream& o) const
{
  CObservation::getDescriptionAsText(o);

  o << "Priority: " << mrpt::format("0x%02X", m_priority) << " [Dec: " << int(m_priority) << "]"
    << "\n";
  o << "Parameter Group Number (PGN): " << mrpt::format("0x%04X", m_pgn) << " [Dec: " << int(m_pgn)
    << "]"
    << "\n";
  o << "PDU Format: " << mrpt::format("0x%02X", m_pdu_format) << " [Dec: " << int(m_pdu_format)
    << "]"
    << "\n";
  o << "PDU Spec: " << mrpt::format("0x%02X", m_pdu_spec) << " [Dec: " << int(m_pdu_spec) << "]"
    << "\n";
  o << "Source address: " << mrpt::format("0x%02X", m_src_address)
    << " [Dec: " << int(m_src_address) << "]"
    << "\n";
  o << "Data length: " << mrpt::format("0x%02X", m_data_length) << " [Dec: " << int(m_data_length)
    << "]"
    << "\n";
  o << "Data: ";
  for (unsigned char k : m_data) o << mrpt::format("0x%02X", k) << " ";
  o << " [Dec: ";
  for (unsigned char k : m_data) o << int(k) << " ";
  o << "]"
    << "\n";

  o << "Raw frame: ";
  for (char k : m_raw_frame) o << k;
  o << "\n";
}

void CObservationCANBusJ1939::serializeTo(mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  out["pgn"] = static_cast<uint32_t>(m_pgn);
  out["src_address"] = static_cast<uint32_t>(m_src_address);
  out["priority"] = static_cast<uint32_t>(m_priority);
  out["pdu_format"] = static_cast<uint32_t>(m_pdu_format);
  out["pdu_spec"] = static_cast<uint32_t>(m_pdu_spec);
  out["data_length"] = static_cast<uint32_t>(m_data_length);
  internal::writeBase64Array(out["data"], m_data);
  internal::writeBase64Array(out["raw_frame"], m_raw_frame);
}

void CObservationCANBusJ1939::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      const auto u8 = [&](const char* name)
      {
        const auto v = static_cast<uint32_t>(in[name]);
        ASSERTMSG_(v <= 0xFF, mrpt::format("CObservationCANBusJ1939: %s=%u > 255", name, v));
        return static_cast<uint8_t>(v);
      };
      const auto pgn = static_cast<uint32_t>(in["pgn"]);
      ASSERTMSG_(pgn <= 0xFFFF, mrpt::format("CObservationCANBusJ1939: pgn=%u > 65535", pgn));
      m_pgn = static_cast<uint16_t>(pgn);
      m_src_address = u8("src_address");
      m_priority = u8("priority");
      m_pdu_format = u8("pdu_format");
      m_pdu_spec = u8("pdu_spec");
      m_data_length = u8("data_length");
      internal::readBase64Array(in["data"], m_data);
      internal::readBase64Array(in["raw_frame"], m_raw_frame);
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
