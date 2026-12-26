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
#pragma once

/** \file Clock_pybind11.h
 * pybind11 type caster for mrpt::Clock::time_point (mrpt::system::TTimeStamp),
 * used by the MRPT Python bindings. Include it in every binding source that
 * takes or returns time points, so they all convert the same way:
 *
 *  - To Python: a timezone-aware (UTC) `datetime.datetime`, with microsecond
 *    resolution. The invalid time point (INVALID_TIMESTAMP) becomes `None`.
 *  - From Python: a `datetime.datetime` (a naive one is local time, as in
 *    `datetime.timestamp()`), a number of seconds since the UNIX epoch (as
 *    mrpt::Clock::fromDouble()), or `None` for INVALID_TIMESTAMP.
 *
 * \ingroup mrpt_core_grp
 */

#include <mrpt/core/Clock.h>
#include <pybind11/pybind11.h>
// Python's datetime C API (after pybind11, which includes Python.h):
#include <datetime.h>

#include <cmath>
#include <cstdint>
#include <string>

namespace pybind11::detail
{
template <>
class type_caster<mrpt::Clock::time_point>
{
 public:
#if PYBIND11_VERSION_MAJOR >= 3
  // Different type hints for arguments and return values:
  PYBIND11_TYPE_CASTER(
      mrpt::Clock::time_point,
      io_name("datetime.datetime | float | None", "datetime.datetime | None"));
#else
  PYBIND11_TYPE_CASTER(mrpt::Clock::time_point, const_name("datetime.datetime | None"));
#endif

  bool load(handle src, bool convert)
  {
    if (src.is_none())
    {
      value = mrpt::Clock::time_point();
      return true;
    }
    importDateTimeApi();
    if (PyDateTime_Check(src.ptr()))
    {
      object utc;
      try
      {
        utc = src.attr("astimezone")(utcTimeZone());
      }
      catch (error_already_set& e)
      {
        // Times within a day of the range of datetime may not fit in UTC:
        if (e.matches(PyExc_OverflowError))
        {
          throw value_error("Timestamp out of range: " + pybind11::str(src).cast<std::string>());
        }
        throw;
      }
      const object delta =
          reinterpret_steal<object>(PyNumber_Subtract(utc.ptr(), clockEpoch().ptr()));
      if (!delta)
      {
        throw error_already_set();
      }
      const int64_t days = PyDateTime_DELTA_GET_DAYS(delta.ptr());
      const int64_t seconds = PyDateTime_DELTA_GET_SECONDS(delta.ptr());
      const int64_t microseconds = PyDateTime_DELTA_GET_MICROSECONDS(delta.ptr());
      const int64_t ticks =
          ((days * 86400 + seconds) * 1000000 + microseconds) * TICKS_PER_MICROSECOND;
      // Time 0 is INVALID_TIMESTAMP:
      if (ticks <= 0)
      {
        throw value_error("Timestamps must be later than 1601-01-01 00:00 UTC");
      }
      value = mrpt::Clock::time_point(mrpt::Clock::duration(ticks));
      return true;
    }
    // Any real number (numbers.Real, e.g. also NumPy scalars), but not bool:
    if (convert && !PyBool_Check(src.ptr()) &&
        isinstance(src, module_::import("numbers").attr("Real")))
    {
      const double t = PyFloat_AsDouble(src.ptr());
      if (t == -1.0 && PyErr_Occurred())
      {
        PyErr_Clear();
        return false;
      }
      value = fromUnixSeconds(t);
      return true;
    }
    return false;
  }

  /** Converts seconds since the UNIX epoch to a time point, as
   * mrpt::Clock::fromDouble(), but raises ValueError for values out of the
   * range of datetime (or of mrpt::Clock) instead of returning garbage. */
  static mrpt::Clock::time_point fromUnixSeconds(double t)
  {
    if (std::isfinite(t) && t > MIN_UNIX_SECONDS && t < MAX_UNIX_SECONDS)
    {
      const auto tp = mrpt::Clock::fromDouble(t);
      if (tp != mrpt::Clock::time_point())
      {
        return tp;
      }
    }
    throw value_error(
        "Timestamp out of range: " + pybind11::str(pybind11::float_(t)).cast<std::string>() + " s");
  }

  static handle cast(
      const mrpt::Clock::time_point& t, return_value_policy /*policy*/, handle /*parent*/)
  {
    if (t == mrpt::Clock::time_point())
    {
      return none().release();
    }
    importDateTimeApi();
    // Floor division: the datetime is never later than the time point.
    const int64_t ticks = t.time_since_epoch().count();
    int64_t microseconds = ticks / TICKS_PER_MICROSECOND;
    if (ticks % TICKS_PER_MICROSECOND < 0)
    {
      microseconds--;
    }
    constexpr int64_t MICROSECONDS_PER_DAY = INT64_C(86400000000);
    int64_t days = microseconds / MICROSECONDS_PER_DAY;
    int64_t dayMicroseconds = microseconds % MICROSECONDS_PER_DAY;
    if (dayMicroseconds < 0)
    {
      dayMicroseconds += MICROSECONDS_PER_DAY;
      days--;
    }
    const object delta = reinterpret_steal<object>(PyDelta_FromDSU(
        static_cast<int>(days), static_cast<int>(dayMicroseconds / 1000000),
        static_cast<int>(dayMicroseconds % 1000000)));
    if (!delta)
    {
      throw error_already_set();
    }
    PyObject* result = PyNumber_Add(clockEpoch().ptr(), delta.ptr());
    if (!result)
    {
      throw error_already_set();
    }
    return result;
  }

 private:
  static constexpr int64_t TICKS_PER_MICROSECOND = 10;
  // The range of time points datetime can represent, from the epoch of
  // mrpt::Clock (1601) to the year 10000, as seconds since the UNIX epoch:
  static constexpr double MIN_UNIX_SECONDS = -11644473600.0;
  static constexpr double MAX_UNIX_SECONDS = 253402300800.0;

  static void importDateTimeApi()
  {
    if (!PyDateTimeAPI)
    {
      PyDateTime_IMPORT;
    }
    if (!PyDateTimeAPI)
    {
      throw error_already_set();
    }
  }

  static object utcTimeZone() { return reinterpret_borrow<object>(PyDateTime_TimeZone_UTC); }

  /** 1601-01-01 00:00 UTC, the epoch of mrpt::Clock. */
  static object clockEpoch()
  {
    auto epoch = reinterpret_steal<object>(PyDateTimeAPI->DateTime_FromDateAndTime(
        1601, 1, 1, 0, 0, 0, 0, PyDateTime_TimeZone_UTC, PyDateTimeAPI->DateTimeType));
    if (!epoch)
    {
      throw error_already_set();
    }
    return epoch;
  }
};
}  // namespace pybind11::detail
