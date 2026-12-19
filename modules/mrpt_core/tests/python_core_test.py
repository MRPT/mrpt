#!/usr/bin/env python3
"""Smoke tests for mrpt.core Python bindings."""
import sys, math

try:
    from mrpt.core import deg2rad, rad2deg, abs_diff_double, reverse_bytes_u32
except ImportError as e:
    msg = str(e)
    if "_bindings" in msg and "No module named" in msg:
        print(f"SKIP: mrpt.core bindings not built ({e})", file=sys.stderr)
        sys.exit(0)
    print(f"FAIL: mrpt.core import error: {e}", file=sys.stderr)
    sys.exit(1)

PASS = FAIL = 0

def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        print(f"  PASS  {name}"); PASS += 1
    else:
        print(f"  FAIL  {name}" + (f": {detail}" if detail else "")); FAIL += 1

print("deg2rad / rad2deg")
check("deg2rad(180) == pi",  abs(deg2rad(180.0) - math.pi) < 1e-12)
check("rad2deg(pi)  == 180", abs(rad2deg(math.pi) - 180.0) < 1e-10)
check("round-trip",          abs(rad2deg(deg2rad(45.0)) - 45.0) < 1e-10)

print("abs_diff")
check("abs_diff_double",     abs(abs_diff_double(3.0, 5.0) - 2.0) < 1e-12)

print("reverse_bytes_u32")
check("reverse 0x01020304",  reverse_bytes_u32(0x01020304) == 0x04030201)

print("Clock: timestamps are UTC datetimes")
import datetime
from mrpt.core import Clock

UTC = datetime.timezone.utc
now = Clock.now()
check("now() is a datetime", isinstance(now, datetime.datetime))
check("now() is UTC", now.tzinfo is not None and now.utcoffset() == datetime.timedelta(0))
check("now() is current",
      abs((now - datetime.datetime.now(UTC)).total_seconds()) < 5.0, f"got {now}")
check("nowDouble() is UNIX time", abs(Clock.nowDouble() - now.timestamp()) < 5.0)

t = Clock.fromDouble(1700000000.25)
check("fromDouble()", t == datetime.datetime(2023, 11, 14, 22, 13, 20, 250000, tzinfo=UTC),
      f"got {t!r}")
check("toDouble(datetime)", Clock.toDouble(t) == 1700000000.25)
check("toDouble() equals datetime.timestamp()", Clock.toDouble(t) == t.timestamp())
check("toDouble(seconds)", Clock.toDouble(1700000000.25) == 1700000000.25)
check("toDouble(int seconds)", Clock.toDouble(100) == 100.0)
check("toDouble(None) is 0", Clock.toDouble(None) == 0.0)
check("before 1970", Clock.fromDouble(-1.5) ==
      datetime.datetime(1969, 12, 31, 23, 59, 58, 500000, tzinfo=UTC))
check("near the UNIX epoch", Clock.fromDouble(100.1) ==
      datetime.datetime(1970, 1, 1, 0, 1, 40, 100000, tzinfo=UTC))

# Any timezone, and naive datetimes as local time (as datetime.timestamp() does):
cet = datetime.timezone(datetime.timedelta(hours=1))
t_cet = datetime.datetime(2023, 11, 14, 23, 13, 20, 250000, tzinfo=cet)
check("aware datetime in another timezone", Clock.toDouble(t_cet) == 1700000000.25)
naive = datetime.datetime(2023, 11, 14, 22, 13, 20)
check("naive datetime is local time", Clock.toDouble(naive) == naive.timestamp())

# Microsecond resolution (floor), for times after and before 1970:
check("sub-microsecond floor", Clock.fromDouble(1700000000.0000017).microsecond == 1)
check("sub-microsecond floor before 1970",
      Clock.fromDouble(-0.0000015) == datetime.datetime(1969, 12, 31, 23, 59, 59, 999998,
                                                        tzinfo=UTC))
for bad in [float("nan"), float("inf"), 1e20, -2e10, -11644473600.0, 253402300800.0,
            datetime.datetime(1600, 12, 31, tzinfo=UTC), datetime.datetime(1601, 1, 1, tzinfo=UTC),
            datetime.datetime(9999, 12, 31, 23, 59, 59,
                              tzinfo=datetime.timezone(datetime.timedelta(hours=-1)))]:
    try:
        Clock.toDouble(bad)
        check(f"out of range: {bad!r}", False, "no exception")
    except ValueError:
        check(f"out of range: {bad!r}", True)
for bad in [float("nan"), float("inf"), 1e20, -11644473601.0, 253402300800.0]:
    try:
        Clock.fromDouble(bad)
        check(f"fromDouble() out of range: {bad!r}", False, "no exception")
    except ValueError:
        check(f"fromDouble() out of range: {bad!r}", True)
check("earliest timestamp", Clock.toDouble(datetime.datetime(1601, 1, 1, 0, 0, 1, tzinfo=UTC)) ==
      -11644473599.0)
# (double seconds have a resolution of tens of microseconds in that year)
check("latest timestamp", abs((Clock.fromDouble(253402300799.0) - datetime.datetime(
    9999, 12, 31, 23, 59, 59, tzinfo=UTC)).total_seconds()) < 1e-3)
try:
    import numpy as np
    check("NumPy scalars as seconds",
          Clock.toDouble(np.float32(2.5)) == 2.5 and Clock.toDouble(np.int64(7)) == 7.0)
    for bad in [np.bool_(True), np.complex64(1.0), np.datetime64("2023-11-14")]:
        try:
            Clock.toDouble(bad)
            check(f"rejects {bad!r}", False, "no exception")
        except TypeError:
            check(f"rejects {bad!r}", True)
except ImportError:
    pass
for bad in ["2023-11-14", datetime.date(2023, 11, 14), [1.0], True, 1j]:
    try:
        Clock.toDouble(bad)
        check(f"rejects {bad!r}", False, "no exception")
    except TypeError:
        check(f"rejects {bad!r}", True)

print(f"\nResults: {PASS} passed, {FAIL} failed")
sys.exit(1 if FAIL else 0)
