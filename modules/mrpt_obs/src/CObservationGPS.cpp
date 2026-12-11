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

#include <mrpt/io/CMemoryStream.h>
#include <mrpt/math/CMatrixD.h>
#include <mrpt/math/matrix_serialization.h>  // for << of matrices
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>
#include <mrpt/serialization/optional_serialization.h>

#include <iomanip>  // for setprecision(), etc.
#include <limits>

#include "schema_base64_array.h"

using namespace std;
using namespace mrpt;
using namespace mrpt::obs;
using namespace mrpt::math;

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CObservationGPS, CObservation, mrpt::obs)

uint8_t CObservationGPS::serializeGetVersion() const { return 13; }
void CObservationGPS::serializeTo(mrpt::serialization::CArchive& out) const
{
  out << timestamp << originalReceivedTimestamp << sensorLabel << sensorPose;
  out << has_satellite_timestamp;                   // v11
  out << covariance_enu;                            // v12
  out << static_cast<uint8_t>(fix_type);            // v13
  out << static_cast<uint16_t>(gnss_service_mask);  // v13

  const uint32_t nMsgs = static_cast<uint32_t>(messages.size());
  out << nMsgs;
  for (const auto& message : messages) message.second->writeToStream(out);
}

void CObservationGPS::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  this->clear();

  switch (version)
  {
    case 10:
    case 11:
    case 12:
    case 13:
    {
      in >> timestamp >> originalReceivedTimestamp >> sensorLabel >> sensorPose;
      if (version >= 11)
      {
        in >> has_satellite_timestamp;  // v11
      }
      else
      {
        has_satellite_timestamp = (this->timestamp != this->originalReceivedTimestamp);
      }

      if (version >= 12)
      {
        in >> covariance_enu;
      }

      if (version >= 13)
      {
        fix_type = static_cast<GnssFixType>(in.ReadAs<uint8_t>());
        gnss_service_mask = static_cast<GnssService>(in.ReadAs<uint16_t>());
      }
      // else: fix_type stays UNKNOWN, gnss_service_mask stays 0, as defaults

      uint32_t nMsgs;
      in >> nMsgs;
      for (unsigned i = 0; i < nMsgs; i++)
      {
        gnss::gnss_message* msg = gnss::gnss_message::readAndBuildFromStream(in);
        messages[msg->message_type] = gnss::gnss_message_ptr(msg);
      }
    };
    break;

    // OLD VERSIONS: Ensure we can load datasets from many years ago
    // ==========
    case 0:
    {
      bool has_GGA_datum_;
      in >> has_GGA_datum_;
      if (has_GGA_datum_)
      {
        auto* datum = new gnss::Message_NMEA_GGA();
        in.ReadBuffer(&datum->fields, sizeof(datum->fields));
        messages[gnss::NMEA_GGA] = gnss::gnss_message_ptr(datum);
      }

      bool has_RMC_datum_;
      in >> has_RMC_datum_;
      if (has_RMC_datum_)
      {
        auto* datum = new gnss::Message_NMEA_RMC();
        in.ReadBuffer(&datum->fields, sizeof(datum->fields));
        messages[gnss::NMEA_RMC] = gnss::gnss_message_ptr(datum);
      }
    }
    break;
    case 1:
    case 2:
    case 3:
    case 4:
    case 5:
    case 6:
    case 7:
    case 8:
    case 9:
    {
      if (version >= 3)
        in >> timestamp;
      else
        timestamp = INVALID_TIMESTAMP;

      bool has_GGA_datum_;
      in >> has_GGA_datum_;
      if (has_GGA_datum_)
      {
        gnss::Message_NMEA_GGA datum;
        gnss::Message_NMEA_GGA::content_t& GGA_datum = datum.fields;

        MRPT_READ_POD(in, GGA_datum.UTCTime.hour);
        MRPT_READ_POD(in, GGA_datum.UTCTime.minute);
        MRPT_READ_POD(in, GGA_datum.UTCTime.sec);
        MRPT_READ_POD(in, GGA_datum.latitude_degrees);
        MRPT_READ_POD(in, GGA_datum.longitude_degrees);
        MRPT_READ_POD(in, GGA_datum.fix_quality);
        MRPT_READ_POD(in, GGA_datum.altitude_meters);
        if (version >= 9)
        {
          MRPT_READ_POD(in, GGA_datum.geoidal_distance);
          MRPT_READ_POD(in, GGA_datum.orthometric_altitude);
          MRPT_READ_POD(in, GGA_datum.corrected_orthometric_altitude);
        }
        else
        {
          GGA_datum.geoidal_distance = 0.0f;
          GGA_datum.orthometric_altitude = 0.0f;
          GGA_datum.corrected_orthometric_altitude = 0.0f;
        }

        MRPT_READ_POD(in, GGA_datum.satellitesUsed);
        MRPT_READ_POD(in, GGA_datum.thereis_HDOP);
        MRPT_READ_POD(in, GGA_datum.HDOP);
        this->setMsg(datum);
      }

      bool has_RMC_datum_;
      in >> has_RMC_datum_;
      if (has_RMC_datum_)
      {
        gnss::Message_NMEA_RMC datum;
        gnss::Message_NMEA_RMC::content_t& RMC_datum = datum.fields;

        MRPT_READ_POD(in, RMC_datum.UTCTime.hour);
        MRPT_READ_POD(in, RMC_datum.UTCTime.minute);
        MRPT_READ_POD(in, RMC_datum.UTCTime.sec);
        MRPT_READ_POD(in, RMC_datum.validity_char);
        MRPT_READ_POD(in, RMC_datum.latitude_degrees);
        MRPT_READ_POD(in, RMC_datum.longitude_degrees);
        MRPT_READ_POD(in, RMC_datum.speed_knots);
        MRPT_READ_POD(in, RMC_datum.direction_degrees);
        this->setMsg(datum);
      }
      if (version > 1)
        in >> sensorLabel;
      else
        sensorLabel = "";
      if (version >= 4)
        in >> sensorPose;
      else
        sensorPose.setFromValues(0, 0, 0, 0, 0, 0);
      if (version >= 5)
      {
        bool has_PZS_datum_;
        in >> has_PZS_datum_;
        if (has_PZS_datum_)
        {
          auto* datum = new gnss::Message_TOPCON_PZS();
          messages[gnss::TOPCON_PZS] = gnss::gnss_message_ptr(datum);
          gnss::Message_TOPCON_PZS& PZS_datum = *datum;

          MRPT_READ_POD(in, PZS_datum.latitude_degrees);
          MRPT_READ_POD(in, PZS_datum.longitude_degrees);
          MRPT_READ_POD(in, PZS_datum.height_meters);
          MRPT_READ_POD(in, PZS_datum.RTK_height_meters);
          MRPT_READ_POD(in, PZS_datum.PSigma);
          MRPT_READ_POD(in, PZS_datum.angle_transmitter);
          MRPT_READ_POD(in, PZS_datum.nId);
          MRPT_READ_POD(in, PZS_datum.Fix);
          MRPT_READ_POD(in, PZS_datum.TXBattery);
          MRPT_READ_POD(in, PZS_datum.RXBattery);
          MRPT_READ_POD(in, PZS_datum.error);
          // extra data?
          if (version >= 6)
          {
            MRPT_READ_POD(in, PZS_datum.hasCartesianPosVel);
            MRPT_READ_POD(in, PZS_datum.cartesian_x);
            MRPT_READ_POD(in, PZS_datum.cartesian_y);
            MRPT_READ_POD(in, PZS_datum.cartesian_z);
            MRPT_READ_POD(in, PZS_datum.cartesian_vx);
            MRPT_READ_POD(in, PZS_datum.cartesian_vy);
            MRPT_READ_POD(in, PZS_datum.cartesian_vz);
            MRPT_READ_POD(in, PZS_datum.hasPosCov);
            in.ReadBufferFixEndianness(
                &PZS_datum.pos_covariance(0, 0), PZS_datum.pos_covariance.size());
            MRPT_READ_POD(in, PZS_datum.hasVelCov);
            in.ReadBufferFixEndianness(
                &PZS_datum.vel_covariance(0, 0), PZS_datum.vel_covariance.size());
            MRPT_READ_POD(in, PZS_datum.hasStats);
            MRPT_READ_POD(in, PZS_datum.stats_GPS_sats_used);
            MRPT_READ_POD(in, PZS_datum.stats_GLONASS_sats_used);
            if (version >= 8)
              MRPT_READ_POD(in, PZS_datum.stats_rtk_fix_progress);
            else
              PZS_datum.stats_rtk_fix_progress = 0;
          }
          else
          {
            PZS_datum.hasCartesianPosVel = PZS_datum.hasPosCov = PZS_datum.hasVelCov =
                PZS_datum.hasStats = false;
          }
        }
      }  // end version >=5

      // Added in V7:
      if (version >= 7)
      {
        auto* datum = new gnss::Message_TOPCON_SATS();
        messages[gnss::TOPCON_SATS] = gnss::gnss_message_ptr(datum);
        bool has_SATS_datum_;
        in >> has_SATS_datum_;
        if (has_SATS_datum_)
        {
          THROW_EXCEPTION(
              "Reading TOPCON_SATS is broken: non-trivial POD data "
              "read.");
          // was: MRPT_READ_POD(in, SATS_datum.USIs);
          // gnss::Message_TOPCON_SATS& SATS_datum = *datum;
        }
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };

  if (version < 10 && originalReceivedTimestamp == INVALID_TIMESTAMP)
    originalReceivedTimestamp = timestamp;
}

void CObservationGPS::dumpToStream(std::ostream& out) const
{
  // Fix type
  {
    static const char* fix_type_names[] = {"UNKNOWN", "NO_FIX",         "AUTONOMOUS", "SBAS",
                                           "GBAS",    "DGPS",           "RTK_FLOAT",  "RTK_FIXED",
                                           "PPP",     "DEAD_RECKONING", "SIMULATION"};
    const auto idx = static_cast<unsigned>(fix_type);
    out << "Fix type  : " << (idx < std::size(fix_type_names) ? fix_type_names[idx] : "?") << "\n";
  }

  if (gnss_service_mask != GnssService::NONE)
  {
    out << "GNSS mask : ";
    if (hasService(gnss_service_mask, GnssService::GPS))
    {
      out << "GPS ";
    }
    if (hasService(gnss_service_mask, GnssService::GLONASS))
    {
      out << "GLONASS ";
    }
    if (hasService(gnss_service_mask, GnssService::BEIDOU))
    {
      out << "BeiDou ";
    }
    if (hasService(gnss_service_mask, GnssService::GALILEO))
    {
      out << "Galileo ";
    }
    out << "\n";
  }

  if (covariance_enu)
  {
    out << "ENU covariance:\n" << *covariance_enu << "\n";
    // clang-format off
		out << "ENU sigmas:\n"
		   "std_x=" << std::sqrt((*covariance_enu)(0,0)) << "\n"
		   "std_y=" << std::sqrt((*covariance_enu)(1,1)) << "\n"
		   "std_z=" << std::sqrt((*covariance_enu)(2,2)) << "\n";
    // clang-format on
  }
  else
  {
    out << "ENU covariance: (none)\n";
  }

  out << "\n------------- [CObservationGPS] Dump of " << messages.size()
      << " messages --------------------\n";
  for (const auto& m : messages) m.second->dumpToStream(out);
  out << "-------------- [CObservationGPS] End of message dump "
         "-----------------\n\n";
}

void CObservationGPS::dumpToConsole(std::ostream& o) const { this->dumpToStream(o); }

mrpt::system::TTimeStamp CObservationGPS::getOriginalReceivedTimeStamp() const
{
  return originalReceivedTimestamp;
}

void CObservationGPS::clear() { *this = CObservationGPS(); }

void CObservationGPS::getDescriptionAsText(std::ostream& o) const
{
  using namespace mrpt::system;  // for the TTimeStamp << operator

  CObservation::getDescriptionAsText(o);

  o << "Timestamp (UTC) of reception at the computer: "
    << mrpt::system::dateTimeToString(originalReceivedTimestamp) << "\n";
  o << "  (as time_t): " << std::fixed << std::setprecision(5)
    << mrpt::Clock::toDouble(originalReceivedTimestamp) << "\n";
  o << "  (as TTimestamp): " << originalReceivedTimestamp << "\n";

  o << "Sensor position on the robot/vehicle: " << sensorPose << "\n";

  this->dumpToConsole(o);
}

bool CObservationGPS::hasMsgType(const gnss::gnss_message_type_t type_id) const
{
  return messages.find(type_id) != messages.end();
}

mrpt::obs::gnss::gnss_message* CObservationGPS::getMsgByType(
    const gnss::gnss_message_type_t type_id)
{
  auto it = messages.find(type_id);
  ASSERTMSG_(
      it != messages.end(), mrpt::format(
                                "[CObservationGPS::getMsgByType] Cannot find "
                                "any observation of type `%u`",
                                static_cast<unsigned int>(type_id)));
  return it->second.get();
}
/** \overload */
const mrpt::obs::gnss::gnss_message* CObservationGPS::getMsgByType(
    const gnss::gnss_message_type_t type_id) const
{
  auto it = messages.find(type_id);
  ASSERTMSG_(
      it != messages.end(), mrpt::format(
                                "[CObservationGPS::getMsgByType] Cannot find "
                                "any observation of type `%u`",
                                static_cast<unsigned int>(type_id)));
  return it->second.get();
}

// From: http://gnsstk.sourceforge.net/time__conversion_8c-source.html
#define TIMECONV_JULIAN_DATE_START_OF_GPS_TIME (2444244.5)  // [days]
bool TIMECONV_GetJulianDateFromGPSTime(
    const unsigned short gps_week,
    const double gps_tow,
    const unsigned int utc_offset,
    double* julian_date)
{
  if (gps_tow < 0.0 || gps_tow > 604800.0)
  {
    return false;
  }
  // GPS time is ahead of UTC time and Julian time by the UTC offset
  *julian_date =
      (gps_week + (gps_tow - utc_offset) / 604800.0) * 7.0 + TIMECONV_JULIAN_DATE_START_OF_GPS_TIME;
  return true;
}

bool TIMECONV_IsALeapYear(const unsigned short year)
{
  bool is_a_leap_year = false;
  if ((year % 4) == 0)
  {
    is_a_leap_year = true;
    if ((year % 100) == 0)
    {
      if ((year % 400) == 0)
        is_a_leap_year = true;
      else
        is_a_leap_year = false;
    }
  }
  return is_a_leap_year;
}

bool TIMECONV_GetNumberOfDaysInMonth(
    /** Universal Time Coordinated    [year] */
    const unsigned short year,
    /** Universal Time Coordinated    [1-12 months]  */
    const unsigned char month,
    /** Days in the specified month   [1-28|29|30|31 days] */
    unsigned char* days_in_month)
{
  unsigned char utmp = 0;
  bool is_a_leapyear = TIMECONV_IsALeapYear(year);

  switch (month)
  {
    case 1:
      utmp = 31;
      break;
    case 2:
      if (is_a_leapyear)
      {
        utmp = 29;
      }
      else
      {
        utmp = 28;
      }
      break;
    case 3:
      utmp = 31;
      break;
    case 4:
      utmp = 30;
      break;
    case 5:
      utmp = 31;
      break;
    case 6:
      utmp = 30;
      break;
    case 7:
      utmp = 31;
      break;
    case 8:
      utmp = 31;
      break;
    case 9:
      utmp = 30;
      break;
    case 10:
      utmp = 31;
      break;
    case 11:
      utmp = 30;
      break;
    case 12:
      utmp = 31;
      break;
    default:
      return false;
      break;
  }
  *days_in_month = utmp;
  return true;
}
/** Number of days since noon Universal Time Jan 1, 4713 BCE (Julian calendar)
 * [days] */
bool TIMECONV_GetUTCTimeFromJulianDate(const double julian_date, mrpt::system::TTimeParts& utc)
{
  int a, b, c, d, e;  // temporary values

  unsigned short year;
  unsigned char month;
  unsigned char day;
  unsigned char hour;
  unsigned char minute;
  unsigned char days_in_month = 0;
  double td;  // temporary double
  double seconds;
  bool result;

  // Check the input.
  if (julian_date < 0.0)
  {
    return false;
  }

  a = static_cast<int>(lround(julian_date));
  b = a + 1537;
  c = static_cast<int>((static_cast<double>(b) - 122.1) / 365.25);
  d = static_cast<int>(365.25 * c);
  e = static_cast<int>((static_cast<double>(b - d)) / 30.6001);

  td = b - d - static_cast<int>(30.6001 * e) + fmod(julian_date + 0.5, 1.0);  // [days]
  day = static_cast<unsigned char>(td);
  td -= day;
  td *= 24.0;  // [hours]
  hour = static_cast<unsigned char>(td);
  td -= hour;
  td *= 60.0;  // [minutes]
  minute = static_cast<unsigned char>(td);
  td -= minute;
  td *= 60.0;  // [s]
  seconds = td;
  month = static_cast<unsigned char>(e - 1 - 12 * static_cast<int>(e / 14));
  year = static_cast<unsigned short>(
      c - 4715 - static_cast<int>((7.0 + static_cast<double>(month)) / 10.0));
  // check for rollover issues
  if (seconds >= 60.0)
  {
    seconds -= 60.0;
    minute++;
    if (minute >= 60)
    {
      minute -= 60;
      hour++;
      if (hour >= 24)
      {
        hour -= 24;
        day++;
        result = TIMECONV_GetNumberOfDaysInMonth(year, month, &days_in_month);
        if (result == false)
        {
          return false;
        }
        if (day > days_in_month)
        {
          day = 1;
          month++;
          if (month > 12)
          {
            month = 1;
            year++;
          }
        }
      }
    }
  }

  utc.year = year;
  utc.month = month;
  utc.day = day;
  utc.hour = hour;
  utc.minute = minute;
  utc.second = seconds;
  return true;
}

bool CObservationGPS::GPS_time_to_UTC(
    uint16_t gps_week,
    double gps_sec,
    const int leap_seconds_count,
    mrpt::system::TTimeStamp& utc_out)
{
  mrpt::system::TTimeParts tim;
  if (!GPS_time_to_UTC(gps_week, gps_sec, leap_seconds_count, tim))
  {
    return false;
  }
  utc_out = mrpt::system::buildTimestampFromParts(tim);
  return true;
}

bool CObservationGPS::GPS_time_to_UTC(
    uint16_t gps_week,
    double gps_sec,
    const int leap_seconds_count,
    mrpt::system::TTimeParts& utc_out)
{
  double julian_date = 0.0;
  if (gps_sec < 0.0 || gps_sec > 604800.0)
  {
    return false;
  }
  if (!TIMECONV_GetJulianDateFromGPSTime(gps_week, gps_sec, leap_seconds_count, &julian_date))
    return false;
  if (!TIMECONV_GetUTCTimeFromJulianDate(julian_date, utc_out))
  {
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Schema (JSON) serialization
// ---------------------------------------------------------------------------
namespace
{
using mrpt::serialization::CSchemeArchiveBase;
namespace gnss = mrpt::obs::gnss;

/** NMEA messages are written as named fields; all others as base64 blobs. */
bool hasNamedSchemaFields(gnss::gnss_message_type_t t)
{
  switch (t)
  {
    case gnss::NMEA_GGA:
    case gnss::NMEA_GLL:
    case gnss::NMEA_RMC:
    case gnss::NMEA_VTG:
    case gnss::NMEA_GSA:
    case gnss::NMEA_ZDA:
      return true;
    default:
      return false;
  }
}

// One-character NMEA fields as strings ("" for '\0'):
std::string charToStr(char c) { return c == '\0' ? std::string() : std::string(1, c); }
char strToChar(const std::string& s, const char* name)
{
  ASSERTMSG_(s.size() <= 1, mrpt::format("CObservationGPS: `%s` must be 0 or 1 characters", name));
  return s.empty() ? '\0' : s[0];
}

template <typename T>
T readUInt(CSchemeArchiveBase& e, const char* name)
{
  const auto v = static_cast<uint32_t>(e[name]);
  ASSERTMSG_(
      v <= std::numeric_limits<T>::max(),
      mrpt::format("CObservationGPS: `%s`=%u out of range", name, v));
  return static_cast<T>(v);
}

void writeUTC(CSchemeArchiveBase e, const gnss::UTC_time& t)
{
  e["hour"] = static_cast<uint32_t>(t.hour);
  e["minute"] = static_cast<uint32_t>(t.minute);
  e["sec"] = t.sec;
}
void readUTC(CSchemeArchiveBase e, gnss::UTC_time& t)
{
  t.hour = readUInt<uint8_t>(e, "hour");
  t.minute = readUInt<uint8_t>(e, "minute");
  t.sec = static_cast<double>(e["sec"]);
}

void writeNmeaFields(CSchemeArchiveBase f, const gnss::gnss_message& msg)
{
  switch (msg.message_type)
  {
    case gnss::NMEA_GGA:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_GGA&>(msg).fields;
      writeUTC(f["UTCTime"], x.UTCTime);
      f["latitude_degrees"] = x.latitude_degrees;
      f["longitude_degrees"] = x.longitude_degrees;
      f["fix_quality"] = static_cast<uint32_t>(x.fix_quality);
      f["altitude_meters"] = x.altitude_meters;
      f["geoidal_distance"] = x.geoidal_distance;
      f["orthometric_altitude"] = x.orthometric_altitude;
      f["corrected_orthometric_altitude"] = x.corrected_orthometric_altitude;
      f["satellitesUsed"] = x.satellitesUsed;
      f["thereis_HDOP"] = x.thereis_HDOP;
      f["HDOP"] = x.HDOP;
    }
    break;
    case gnss::NMEA_GLL:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_GLL&>(msg).fields;
      writeUTC(f["UTCTime"], x.UTCTime);
      f["latitude_degrees"] = x.latitude_degrees;
      f["longitude_degrees"] = x.longitude_degrees;
      f["validity_char"] = charToStr(static_cast<char>(x.validity_char));
    }
    break;
    case gnss::NMEA_RMC:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_RMC&>(msg).fields;
      writeUTC(f["UTCTime"], x.UTCTime);
      f["validity_char"] = charToStr(static_cast<char>(x.validity_char));
      f["latitude_degrees"] = x.latitude_degrees;
      f["longitude_degrees"] = x.longitude_degrees;
      f["speed_knots"] = x.speed_knots;
      f["direction_degrees"] = x.direction_degrees;
      f["date_day"] = static_cast<uint32_t>(x.date_day);
      f["date_month"] = static_cast<uint32_t>(x.date_month);
      f["date_year"] = static_cast<uint32_t>(x.date_year);
      f["magnetic_dir"] = x.magnetic_dir;
      f["positioning_mode"] = charToStr(x.positioning_mode);
    }
    break;
    case gnss::NMEA_VTG:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_VTG&>(msg).fields;
      f["true_track"] = x.true_track;
      f["magnetic_track"] = x.magnetic_track;
      f["ground_speed_knots"] = x.ground_speed_knots;
      f["ground_speed_kmh"] = x.ground_speed_kmh;
    }
    break;
    case gnss::NMEA_GSA:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_GSA&>(msg).fields;
      f["auto_selection_fix"] = charToStr(x.auto_selection_fix);
      f["fix_2D_3D"] = charToStr(x.fix_2D_3D);
      // 12 satellite IDs of up to 2 characters each:
      auto prns = f["PRNs"];
      prns.resize(12);
      for (size_t i = 0; i < 12; i++)
      {
        const char* prn = x.PRNs[i];
        prns[i] = std::string(prn, prn[0] == '\0' ? 0U : (prn[1] == '\0' ? 1U : 2U));
      }
      f["PDOP"] = x.PDOP;
      f["HDOP"] = x.HDOP;
      f["VDOP"] = x.VDOP;
    }
    break;
    case gnss::NMEA_ZDA:
    {
      const auto& x = dynamic_cast<const gnss::Message_NMEA_ZDA&>(msg).fields;
      writeUTC(f["UTCTime"], x.UTCTime);
      f["date_day"] = static_cast<uint32_t>(x.date_day);
      f["date_month"] = static_cast<uint32_t>(x.date_month);
      f["date_year"] = static_cast<uint32_t>(x.date_year);
    }
    break;
    default:
      THROW_EXCEPTION("Unexpected message type");
  }
}

void readNmeaFields(CSchemeArchiveBase f, gnss::gnss_message& msg)
{
  switch (msg.message_type)
  {
    case gnss::NMEA_GGA:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_GGA&>(msg).fields;
      readUTC(f["UTCTime"], x.UTCTime);
      x.latitude_degrees = static_cast<double>(f["latitude_degrees"]);
      x.longitude_degrees = static_cast<double>(f["longitude_degrees"]);
      x.fix_quality = readUInt<uint8_t>(f, "fix_quality");
      x.altitude_meters = static_cast<double>(f["altitude_meters"]);
      x.geoidal_distance = static_cast<double>(f["geoidal_distance"]);
      x.orthometric_altitude = static_cast<double>(f["orthometric_altitude"]);
      x.corrected_orthometric_altitude = static_cast<double>(f["corrected_orthometric_altitude"]);
      x.satellitesUsed = static_cast<uint32_t>(f["satellitesUsed"]);
      x.thereis_HDOP = static_cast<bool>(f["thereis_HDOP"]);
      x.HDOP = static_cast<float>(f["HDOP"]);
    }
    break;
    case gnss::NMEA_GLL:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_GLL&>(msg).fields;
      readUTC(f["UTCTime"], x.UTCTime);
      x.latitude_degrees = static_cast<double>(f["latitude_degrees"]);
      x.longitude_degrees = static_cast<double>(f["longitude_degrees"]);
      x.validity_char = static_cast<int8_t>(
          strToChar(static_cast<std::string>(f["validity_char"]), "validity_char"));
    }
    break;
    case gnss::NMEA_RMC:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_RMC&>(msg).fields;
      readUTC(f["UTCTime"], x.UTCTime);
      x.validity_char = static_cast<int8_t>(
          strToChar(static_cast<std::string>(f["validity_char"]), "validity_char"));
      x.latitude_degrees = static_cast<double>(f["latitude_degrees"]);
      x.longitude_degrees = static_cast<double>(f["longitude_degrees"]);
      x.speed_knots = static_cast<double>(f["speed_knots"]);
      x.direction_degrees = static_cast<double>(f["direction_degrees"]);
      x.date_day = readUInt<uint8_t>(f, "date_day");
      x.date_month = readUInt<uint8_t>(f, "date_month");
      x.date_year = readUInt<uint8_t>(f, "date_year");
      x.magnetic_dir = static_cast<double>(f["magnetic_dir"]);
      x.positioning_mode =
          strToChar(static_cast<std::string>(f["positioning_mode"]), "positioning_mode");
    }
    break;
    case gnss::NMEA_VTG:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_VTG&>(msg).fields;
      x.true_track = static_cast<double>(f["true_track"]);
      x.magnetic_track = static_cast<double>(f["magnetic_track"]);
      x.ground_speed_knots = static_cast<double>(f["ground_speed_knots"]);
      x.ground_speed_kmh = static_cast<double>(f["ground_speed_kmh"]);
    }
    break;
    case gnss::NMEA_GSA:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_GSA&>(msg).fields;
      x.auto_selection_fix =
          strToChar(static_cast<std::string>(f["auto_selection_fix"]), "auto_selection_fix");
      x.fix_2D_3D = strToChar(static_cast<std::string>(f["fix_2D_3D"]), "fix_2D_3D");
      auto prns = f["PRNs"];
      ASSERTMSG_(prns.size() == 12, "CObservationGPS: NMEA_GSA `PRNs` must have 12 entries");
      for (size_t i = 0; i < 12; i++)
      {
        const auto prn = static_cast<std::string>(prns[i]);
        ASSERTMSG_(prn.size() <= 2, "CObservationGPS: NMEA_GSA PRNs are up to 2 characters");
        x.PRNs[i][0] = prn.size() > 0 ? prn[0] : '\0';
        x.PRNs[i][1] = prn.size() > 1 ? prn[1] : '\0';
      }
      x.PDOP = static_cast<double>(f["PDOP"]);
      x.HDOP = static_cast<double>(f["HDOP"]);
      x.VDOP = static_cast<double>(f["VDOP"]);
    }
    break;
    case gnss::NMEA_ZDA:
    {
      auto& x = dynamic_cast<gnss::Message_NMEA_ZDA&>(msg).fields;
      readUTC(f["UTCTime"], x.UTCTime);
      x.date_day = readUInt<uint8_t>(f, "date_day");
      x.date_month = readUInt<uint8_t>(f, "date_month");
      x.date_year = readUInt<uint16_t>(f, "date_year");
    }
    break;
    default:
      THROW_EXCEPTION("Unexpected message type");
  }
}
}  // namespace

void CObservationGPS::serializeTo(mrpt::serialization::CSchemeArchiveBase& out) const
{
  SCHEMA_SERIALIZE_DATATYPE_VERSION(1);
  schemaSerializeCommon(out);
  out["originalReceivedTimestamp"] =
      static_cast<int64_t>(originalReceivedTimestamp.time_since_epoch().count());
  out["sensorPose"] = sensorPose;
  out["has_satellite_timestamp"] = has_satellite_timestamp;
  out["has_covariance_enu"] = covariance_enu.has_value();
  if (covariance_enu)
  {
    out["covariance_enu"] = mrpt::math::CMatrixD(*covariance_enu);
  }
  out["fix_type"] = static_cast<uint32_t>(fix_type);
  out["gnss_service_mask"] = static_cast<uint32_t>(gnss_service_mask);

  // Messages: NMEA ones as named "fields", the rest (Novatel, Topcon) as
  // base64 of their CArchive binary block, under "binary":
  auto list = out["messages"];
  list.resize(messages.size());
  size_t i = 0;
  for (const auto& kv : messages)
  {
    const auto& msg = kv.second;
    ASSERT_(msg);
    auto e = list[i++];
    e["type"] = msg->getMessageTypeAsString();
    e["type_id"] = static_cast<int32_t>(msg->message_type);
    if (hasNamedSchemaFields(msg->message_type))
    {
      writeNmeaFields(e["fields"], *msg);
    }
    else
    {
      mrpt::io::CMemoryStream mem;
      auto arch = mrpt::serialization::archiveFrom(mem);
      msg->writeToStream(arch);
      const auto* p = static_cast<const uint8_t*>(mem.getRawBufferData());
      const std::vector<uint8_t> bytes(p, p + mem.getTotalBytesCount());
      internal::writeBase64Array(e["binary"], bytes);
    }
  }
}

void CObservationGPS::serializeFrom(mrpt::serialization::CSchemeArchiveBase& in)
{
  int version = 0;
  SCHEMA_DESERIALIZE_DATATYPE_VERSION();
  this->clear();
  switch (version)
  {
    case 1:
    {
      schemaDeserializeCommon(in);
      originalReceivedTimestamp = mrpt::Clock::time_point(
          mrpt::Clock::duration(static_cast<int64_t>(in["originalReceivedTimestamp"])));
      in["sensorPose"].readTo(sensorPose);
      has_satellite_timestamp = static_cast<bool>(in["has_satellite_timestamp"]);
      if (static_cast<bool>(in["has_covariance_enu"]))
      {
        mrpt::math::CMatrixD c;
        in["covariance_enu"].readTo(c);
        ASSERTMSG_(
            c.rows() == 3 && c.cols() == 3,
            mrpt::format(
                "CObservationGPS: expected a 3x3 covariance_enu, got %ux%u",
                static_cast<unsigned>(c.rows()), static_cast<unsigned>(c.cols())));
        mrpt::math::CMatrixDouble33 cov;
        cov = c;
        covariance_enu = cov;
      }
      else
      {
        covariance_enu.reset();
      }
      const auto fix = static_cast<uint32_t>(in["fix_type"]);
      ASSERTMSG_(
          fix <= static_cast<uint32_t>(GnssFixType::SIMULATION),
          mrpt::format("CObservationGPS: invalid fix_type=%u", fix));
      fix_type = static_cast<GnssFixType>(fix);
      const auto services = static_cast<uint32_t>(in["gnss_service_mask"]);
      ASSERTMSG_(
          services <= 0xFFFF,
          mrpt::format("CObservationGPS: invalid gnss_service_mask=%u", services));
      gnss_service_mask = static_cast<GnssService>(services);

      auto list = in["messages"];
      for (size_t i = 0; i < list.size(); i++)
      {
        auto e = list[i];
        const auto typeId =
            static_cast<gnss::gnss_message_type_t>(static_cast<int32_t>(e["type_id"]));
        ASSERTMSG_(
            gnss::gnss_message::FactoryKnowsMsgType(typeId),
            mrpt::format("CObservationGPS: unknown message type_id=%i", static_cast<int>(typeId)));
        ASSERTMSG_(
            messages.count(typeId) == 0,
            mrpt::format(
                "CObservationGPS: duplicated message type_id=%i", static_cast<int>(typeId)));

        gnss::gnss_message_ptr msg;
        if (hasNamedSchemaFields(typeId))
        {
          msg.reset(gnss::gnss_message::Factory(typeId));
          readNmeaFields(e["fields"], *msg);
        }
        else
        {
          std::vector<uint8_t> bytes;
          internal::readBase64Array(e["binary"], bytes);
          mrpt::io::CMemoryStream mem;
          mem.assignMemoryNotOwn(bytes.data(), bytes.size());
          auto arch = mrpt::serialization::archiveFrom(mem);
          msg.reset(gnss::gnss_message::readAndBuildFromStream(arch));
          ASSERTMSG_(
              mem.getPosition() == bytes.size(),
              mrpt::format(
                  "CObservationGPS: %zu trailing bytes in the binary block of type_id=%i",
                  bytes.size() - static_cast<size_t>(mem.getPosition()), static_cast<int>(typeId)));
          ASSERTMSG_(
              msg->message_type == typeId,
              mrpt::format(
                  "CObservationGPS: binary block holds type_id=%i, expected %i",
                  static_cast<int>(msg->message_type), static_cast<int>(typeId)));
        }
        const auto name = static_cast<std::string>(e["type"]);
        ASSERTMSG_(
            name == msg->getMessageTypeAsString(),
            mrpt::format(
                "CObservationGPS: message `type`=`%s` does not match type_id=%i (`%s`)",
                name.c_str(), static_cast<int>(typeId), msg->getMessageTypeAsString().c_str()));
        messages[typeId] = msg;
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}
