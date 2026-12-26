#!/usr/bin/env python3
"""Smoke tests for mrpt.obs Python bindings."""
import sys, math

try:
    from mrpt.obs import (
        CObservation2DRangeScan, CObservationOdometry,
        CObservationIMU, CActionCollection,
        CActionRobotMovement2D, CSensoryFrame,
    )
except ImportError as e:
    msg = str(e)
    if "_bindings" in msg and "No module named" in msg:
        print(f"SKIP: mrpt.obs bindings not built ({e})", file=sys.stderr)
        sys.exit(0)
    print(f"FAIL: mrpt.obs import error: {e}", file=sys.stderr)
    sys.exit(1)

import numpy as np

PASS = FAIL = 0

def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        print(f"  PASS  {name}"); PASS += 1
    else:
        print(f"  FAIL  {name}" + (f": {detail}" if detail else "")); FAIL += 1

print("CObservation2DRangeScan")
scan = CObservation2DRangeScan()
scan.aperture = math.pi
scan.maxRange = 80.0
N = 100
scan.resizeScan(N)
for i in range(N):
    scan.setScanRange(i, 1.0 + 4.0 * i / (N - 1))
    scan.setScanRangeValidity(i, True)
check("aperture",  abs(scan.aperture - math.pi) < 1e-6)
check("maxRange",  abs(scan.maxRange - 80.0) < 1e-9)
check("getScanSize", scan.getScanSize() == N)
back = scan.getScanRangesAsNumpy()
check("ranges shape",  back.shape == (N,), f"got {back.shape}")
check("ranges values", abs(float(back[0]) - 1.0) < 1e-4 and abs(float(back[-1]) - 5.0) < 1e-4)
new_ranges = np.linspace(0.5, 3.0, 7)
new_valid = np.array([True, False, True, True, False, True, True])
scan2 = CObservation2DRangeScan()
scan2.loadFromVectors(new_ranges, new_valid)
check("loadFromVectors size", scan2.getScanSize() == 7)
check("loadFromVectors ranges", np.allclose(scan2.getScanRangesAsNumpy(), new_ranges, atol=1e-6))
check("loadFromVectors validity", list(scan2.getValidRangesAsNumpy()) == list(new_valid))
check("loadFromVectors per ray", abs(scan2.getScanRange(6) - 3.0) < 1e-6 and
      not scan2.getScanRangeValidity(4))
scan2.loadFromVectors([1.0, 2.0], [True, True])
check("loadFromVectors from lists", scan2.getScanSize() == 2 and abs(scan2.getScanRange(1) - 2) < 1e-6)
scan2.loadFromVectors([], [])
check("loadFromVectors empty", scan2.getScanSize() == 0)
try:
    scan2.loadFromVectors([1.0, 2.0], [True])
    check("loadFromVectors length mismatch", False, "no exception")
except ValueError:
    check("loadFromVectors length mismatch", True)

print("CObservationOdometry")
odo = CObservationOdometry()
check("odometry created", odo is not None)

print("CSensoryFrame")
sf = CSensoryFrame()
sf.insert(scan)
check("SF size == 1", sf.size() == 1)

print("CActionCollection")
ac = CActionCollection()
check("action collection empty", ac.size() == 0)

import os, tempfile
from mrpt.obs import (
    CObservation3DRangeScan, T3DPointsProjectionParams, CObservationGPS, GnssFixType, gnss,
    CActionRobotMovement3D, CRawlog, CSimpleMap, TSetOfMetricMapInitializers,
)
from mrpt.poses import CPose2D, CPose3D, CPose3DPDFGaussian, CPosePDF

print("CObservation3DRangeScan")
o3d = CObservation3DRangeScan()
W, H = 8, 6
o3d.cameraParams.ncols = W
o3d.cameraParams.nrows = H
o3d.cameraParams.fx = 5.0
o3d.cameraParams.fy = 5.0
o3d.cameraParams.cx = (W - 1) / 2
o3d.cameraParams.cy = (H - 1) / 2
o3d.setRangeImageFromNumpy(np.full((H, W), 2.0, dtype=np.float32))
check("hasRangeImage", o3d.hasRangeImage)
ri = o3d.getRangeImageAsNumpy()
check("range image shape", ri.shape == (H, W), f"got {ri.shape}")
check("range image meters", np.allclose(ri, 2.0, atol=o3d.rangeUnits))
check("raw range image", o3d.getRangeImageRawAsNumpy().dtype == np.uint16)
o_nan = CObservation3DRangeScan()
bad = np.full((2, 3), 1.5, dtype=np.float32)
bad[0, 0] = np.nan
bad[1, 2] = np.inf
o_nan.setRangeImageFromNumpy(bad)
raw_nan = o_nan.getRangeImageRawAsNumpy()
check("NaN/inf ranges stored as 0", raw_nan[0, 0] == 0 and raw_nan[1, 2] == 0 and raw_nan[0, 1] > 0)
o3d.unprojectInto()
pts = o3d.getPoints3DAsNumpy()
check("unprojected point count", pts.shape == (W * H, 3), f"got {pts.shape}")
# MRPT camera frames look along +X: every point is at depth 2 m.
check("unprojected depth", np.allclose(pts[:, 0], 2.0, atol=1e-3), f"got {pts[:3]}")

print("CObservationGPS")
gps = CObservationGPS()
check("no GGA initially", not gps.hasGGA() and gps.getGGA() is None)
gga = gnss.Message_NMEA_GGA()
gga.fields.latitude_degrees = 36.8
gga.fields.longitude_degrees = -2.4
gga.fields.fix_quality = 4
gga.fields.satellitesUsed = 11
gps.setGGA(gga)
gps.fix_type = GnssFixType.RTK_FIXED
back_gga = gps.getGGA()
check("GGA round-trip", gps.hasGGA() and abs(back_gga.fields.latitude_degrees - 36.8) < 1e-12
      and back_gga.fields.satellitesUsed == 11)
check("fix type", gps.fix_type == GnssFixType.RTK_FIXED)
check("no ENU covariance by default", gps.covariance_enu is None)

print("CActionRobotMovement2D.computeFromOdometry")
act2d = CActionRobotMovement2D()
opts = CActionRobotMovement2D.TMotionModelOptions()
opts.modelSelection = CActionRobotMovement2D.mmGaussian
act2d.computeFromOdometry(CPose2D(1.0, 0.5, 0.1), opts)
pc = act2d.poseChange
check("poseChange is a CPosePDF", isinstance(pc, CPosePDF), f"got {type(pc)}")
check("poseChange mean", abs(pc.getMean().x - 1.0) < 1e-9 and abs(pc.getMean().y - 0.5) < 1e-9)
check("odometry stored", abs(act2d.rawOdometryIncrementReading.x - 1.0) < 1e-12)
sample = act2d.drawSingleSample()
check("motion model sample", abs(sample.x - 1.0) < 1.0)

print("CActionRobotMovement3D.computeFromOdometry")
act3d = CActionRobotMovement3D()
act3d.computeFromOdometry(CPose3D(1.5, 0.0, 0.0, 0.0, 0.0, 0.0),
                          CActionRobotMovement3D.TMotionModelOptions())
check("3D poseChange mean", abs(act3d.poseChange.mean.x - 1.5) < 0.01,
      f"got {act3d.poseChange.mean}")

print("CActionCollection.getBestMovementEstimation")
acts = CActionCollection()
check("no movement -> None", acts.getBestMovementEstimation() is None)
acts.insert(act2d)
best = acts.getBestMovementEstimation()
check("best movement", best is not None and abs(best.rawOdometryIncrementReading.x - 1.0) < 1e-12)

print("CRawlog")
rawlog = CRawlog()
for i in range(3):
    ac = CActionCollection()
    a = CActionRobotMovement2D()
    a.computeFromOdometry(CPose2D(0.1 * (i + 1), 0.0, 0.0), opts)
    ac.insert(a)
    frame = CSensoryFrame()
    frame.insert(scan)
    rawlog.insert(ac)
    rawlog.insert(frame)
check("rawlog size", len(rawlog) == 6, f"got {len(rawlog)}")
check("entry types", rawlog.getType(0) == CRawlog.etActionCollection
      and rawlog.getType(1) == CRawlog.etSensoryFrame)
check("getAsObservations", len(rawlog.getAsObservations(1)) == 1)
check("iteration", sum(1 for _ in rawlog) == 6)
with tempfile.TemporaryDirectory() as tmpdir:
    fname = os.path.join(tmpdir, "test.rawlog")
    check("saveToRawLogFile", rawlog.saveToRawLogFile(fname))
    loaded = CRawlog()
    check("loadFromRawLogFile", loaded.loadFromRawLogFile(fname) and len(loaded) == 6)
    check("loaded entries keep their class",
          isinstance(loaded[1], CSensoryFrame) and isinstance(loaded[0], CActionCollection))

    # Streamed reading, as used to process large datasets:
    import pathlib
    entries = list(CRawlog.iterateFile(pathlib.Path(fname)))
    check("iterateFile entries", len(entries) == 6, f"got {len(entries)}")
    check("iterateFile types",
          all(isinstance(e, CActionCollection) for e in entries[0::2]) and
          all(isinstance(e, CSensoryFrame) for e in entries[1::2]))
    check("iterateFile observations", isinstance(entries[1][0], CObservation2DRangeScan))
    try:
        next(CRawlog.iterateFile(os.path.join(tmpdir, "missing.rawlog")))
        check("iterateFile missing file", False, "no exception")
    except FileNotFoundError:
        check("iterateFile missing file", True)
    # Rawlogs of observations, and the whole-CRawlog-object format:
    from mrpt.io import CFileOutputStream
    from mrpt.serialization import archiveFrom
    odo_rawlog = CRawlog()
    for i in range(3):
        o = CObservationOdometry()
        o.odometry = CPose2D(float(i), 0.0, 0.0)
        odo_rawlog.insert(o)
    obs_fname = os.path.join(tmpdir, "obs.rawlog")
    check("save observations rawlog", odo_rawlog.saveToRawLogFile(obs_fname))
    odos = list(CRawlog.iterateFile(obs_fname))
    check("iterateFile rawlog of observations",
          [round(o.odometry.x) for o in odos] == [0, 1, 2] and
          all(isinstance(o, CObservationOdometry) for o in odos))
    whole_fname = os.path.join(tmpdir, "whole.rawlog")
    fout = CFileOutputStream(whole_fname)
    archiveFrom(fout).WriteObject(odo_rawlog)
    fout.close()
    check("iterateFile whole CRawlog object",
          [round(o.odometry.x) for o in CRawlog.iterateFile(whole_fname)] == [0, 1, 2])
    # A truncated (uncompressed) file is an error, not the end of the dataset:
    plain_fname = os.path.join(tmpdir, "plain.rawlog")
    fout = CFileOutputStream(plain_fname)
    for o in odo_rawlog:
        archiveFrom(fout).WriteObject(o)
    fout.close()
    with open(plain_fname, "rb") as fin:
        data = plain_data = fin.read()
    with open(plain_fname, "wb") as fout:
        fout.write(data[: len(data) - 10])
    n_read = 0
    try:
        for _ in CRawlog.iterateFile(plain_fname):
            n_read += 1
        check("iterateFile truncated file", False, "no exception")
    except EOFError:
        check("iterateFile truncated file", False, "EOFError")
    except RuntimeError:
        check("iterateFile truncated file", n_read == 2, f"{n_read} read")
    # Also within an object stored in another one, wherever the file ends:
    with open(whole_fname, "rb") as fin:
        data = fin.read()
    silent_cuts = []
    for cut in range(1, len(data)):
        with open(whole_fname, "wb") as fout:
            fout.write(data[:cut])
        try:
            list(CRawlog.iterateFile(whole_fname))
            silent_cuts.append(cut)
        except Exception:
            pass
    check("iterateFile truncated whole CRawlog", not silent_cuts, f"read silently: {silent_cuts}")
    # Compressed files whose compressed data is truncated, even at the end of an
    # object, are errors too:
    import gzip
    gz_data = gzip.compress(plain_data)
    gz_fname = os.path.join(tmpdir, "plain.rawlog.gz")
    for what, bad in [("only the gzip header", gz_data[:4]), ("no gzip trailer", gz_data[:-8])]:
        with open(gz_fname, "wb") as fout:
            fout.write(bad)
        try:
            n_read = sum(1 for _ in CRawlog.iterateFile(gz_fname))
            check(f"iterateFile with {what}", False, f"no exception, {n_read} read")
        except EOFError:
            check(f"iterateFile with {what}", False, "EOFError")
        except RuntimeError:
            check(f"iterateFile with {what}", True)
    with open(gz_fname, "wb") as fout:
        fout.write(gz_data)
    check("iterateFile gzip file", len(list(CRawlog.iterateFile(gz_fname))) == 3)

    from mrpt.io import CCompressedInputStream
    # EOF on generic object reading maps to EOFError:
    f2 = CCompressedInputStream(fname)
    arch2 = archiveFrom(f2)
    n_objs = 0
    try:
        while True:
            arch2.ReadObject()
            n_objs += 1
    except EOFError:
        pass
    f2.close()
    check("ReadObject until EOFError", n_objs == 6, f"got {n_objs}")

print("Timestamps of observations and actions")
import datetime
UTC = datetime.timezone.utc
o = CObservationOdometry()
check("default timestamp is a UTC datetime",
      isinstance(o.timestamp, datetime.datetime) and o.timestamp.tzinfo is not None)
check("default timestamp is now",
      abs((datetime.datetime.now(UTC) - o.timestamp).total_seconds()) < 60.0)
o.timestamp = 100.25
check("timestamp from UNIX seconds",
      o.timestamp == datetime.datetime(1970, 1, 1, 0, 1, 40, 250000, tzinfo=UTC))
check("timestamp().timestamp()", o.timestamp.timestamp() == 100.25)
t0 = datetime.datetime(2026, 5, 4, 3, 2, 1, 123456, tzinfo=UTC)
o.timestamp = t0
check("timestamp from datetime", o.timestamp == t0)
o.timestamp = None
check("invalid timestamp is None", o.timestamp is None)
o.timestamp = t0
act_ts = CActionRobotMovement2D()
act_ts.timestamp = t0 + datetime.timedelta(seconds=1)
check("action timestamp", act_ts.timestamp - o.timestamp == datetime.timedelta(seconds=1))
with tempfile.TemporaryDirectory() as tmpdir:
    fname = os.path.join(tmpdir, "ts.rawlog")
    rl = CRawlog()
    rl.insert(o)
    rl.saveToRawLogFile(fname)
    check("timestamp saved and loaded", next(CRawlog.iterateFile(fname)).timestamp == t0)
try:
    o.timestamp = "2026-05-04"
    check("timestamp rejects strings", False, "no exception")
except TypeError:
    check("timestamp rejects strings", True)

print("sensorPose of all observations")
from mrpt.obs import (CObservationImage, CObservationRobotPose, CObservationStereoImages,
                      CObservationRotatingScan, CObservationVelodyneScan)
p = CPose3D(0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
for cls in [CObservation2DRangeScan, CObservation3DRangeScan, CObservationIMU, CObservationGPS,
            CObservationImage, CObservationStereoImages, CObservationRobotPose,
            CObservationRotatingScan, CObservationVelodyneScan]:
    obs = cls()
    obs.sensorPose = p
    back = obs.sensorPose
    check(f"{cls.__name__}.sensorPose",
          isinstance(back, CPose3D) and np.allclose(np.asarray(back), np.asarray(p)), f"got {back}")
cam = CObservationImage()
cam.sensorPose = p
check("cameraPose is the sensorPose of cameras", cam.cameraPose.z == p.z)
check("odometry has an identity sensorPose", CObservationOdometry().sensorPose.x == 0.0)
imu_copy = CObservationIMU()
imu_copy.sensorPose.x = 9.0
check("sensorPose is a copy", imu_copy.sensorPose.x == 0.0)

print("CObservationIMU and TIMUDataIndex")
import enum
from mrpt.obs import TIMUDataIndex
imu = CObservationIMU()
check("TIMUDataIndex is an IntEnum", issubclass(TIMUDataIndex, enum.IntEnum))
check("IMU_WZ alias", TIMUDataIndex.IMU_WZ == TIMUDataIndex.IMU_YAW_VEL)
check("nothing set", not imu.has(TIMUDataIndex.IMU_WX))
gyro = [TIMUDataIndex.IMU_WX, TIMUDataIndex.IMU_WY, TIMUDataIndex.IMU_WZ]
for k, v in zip(gyro, [0.1, 0.2, 0.3]):
    imu.set(k, v)
check("has()", imu.has(TIMUDataIndex.IMU_WY) and not imu.has(TIMUDataIndex.IMU_X_ACC))
check("get()", imu.get(TIMUDataIndex.IMU_WZ) == 0.3)
raw = imu.getRawMeasurementsAsNumpy()
check("index with an enum", raw[TIMUDataIndex.IMU_WY] == 0.2)
check("index with a list of enums", np.allclose(raw[gyro], [0.1, 0.2, 0.3]))
check("get() by int", imu.get(int(TIMUDataIndex.IMU_WX)) == 0.1)
try:
    imu.get(TIMUDataIndex.IMU_X_ACC)
    check("get() of a value not set", False, "no exception")
except RuntimeError:
    check("get() of a value not set", True)
for bad in [-1, len(TIMUDataIndex)]:
    try:
        imu.set(bad, 1.0)
        check(f"invalid index {bad}", False, "no exception")
    except IndexError:
        check(f"invalid index {bad}", True)

print("CObservationStereoImages")
from mrpt.obs import CObservationStereoImages
from mrpt.img import CImage
st = CObservationStereoImages()
left = np.arange(48, dtype=np.uint8).reshape(6, 8)
st.imageLeft = CImage.from_numpy(left)
st.imageRight = CImage.from_numpy(255 - left)
st.hasImageRight = True
check("stereo left pixels", np.array_equal(np.asarray(st.imageLeft)[:, :, 0], left))
check("stereo right pixels", np.array_equal(np.asarray(st.imageRight)[:, :, 0], 255 - left))
check("stereo repr", "8x6" in repr(st) and "right=True" in repr(st), repr(st))
st.rightCameraPose = st.cameraPose
sp = st.getStereoCameraParams()
sp.leftCamera.fx = 321.5
st.setStereoCameraParams(sp)
check("stereo params roundtrip", st.leftCamera.fx == 321.5 and st.getStereoCameraParams().leftCamera.fx == 321.5)
check("stereo str", len(str(st)) > 0)
with tempfile.TemporaryDirectory() as tmpdir:
    fname = os.path.join(tmpdir, "stereo.rawlog")
    rl = CRawlog()
    rl.insert(st)
    check("stereo rawlog save", rl.saveToRawLogFile(fname))
    rl2 = CRawlog()
    check("stereo rawlog load", rl2.loadFromRawLogFile(fname) and len(rl2) == 1)
    st2 = rl2.getAsObservation(0)
    check("stereo rawlog class", isinstance(st2, CObservationStereoImages))
    check("stereo rawlog lossless", np.array_equal(np.asarray(st2.imageRight)[:, :, 0], 255 - left))

print("CObservationGPS NMEA messages")
from mrpt.obs import gnss
gps = CObservationGPS()
gsa = gnss.Message_NMEA_GSA()
gsa.fields.HDOP = 1.5
gps.setGSA(gsa)
vtg = gnss.Message_NMEA_VTG()
vtg.fields.ground_speed_kmh = 3.6
gps.setVTG(vtg)
check("hasGSA", gps.hasGSA() and not gps.hasGLL())
check("getGSA", abs(gps.getGSA().fields.HDOP - 1.5) < 1e-9)
check("getVTG", abs(gps.getVTG().fields.ground_speed_kmh - 3.6) < 1e-9)
check("getZDA none", gps.getZDA() is None)
check("GSA PRNs", gps.getGSA().fields.PRNs == [])
check("getMessageTypes", sorted(gps.getMessageTypes()) == ["NMEA_GSA", "NMEA_VTG"],
      str(gps.getMessageTypes()))
check("gps str", "GSA" in str(gps))

print("CObservationRotatingScan / CObservationVelodyneScan")
from mrpt.obs import (CObservationRotatingScan, CObservationVelodyneScan, VelodyneCalibration,
                      VelodyneGeneratePointCloudParameters)
rs = CObservationRotatingScan()
rs.rangeImage = np.full((4, 10), 7, dtype=np.uint16)
check("rangeImage roundtrip", rs.rangeImage.shape == (4, 10) and int(rs.rangeImage[3, 9]) == 7)
check("rangeImage sets dimensions", rs.rowCount == 4 and rs.columnCount == 10)
check("rotating repr", "4x10" in repr(rs), repr(rs))
check("rotating fromScan2D", (rs.fromScan2D(scan), rs.rowCount == 1)[1])
check("organizedPoints shape", rs.organizedPoints.shape[2] == 3)
velo = CObservationVelodyneScan()
check("velodyne packets", velo.packetCount() == 0)
calib = VelodyneCalibration.LoadDefaultCalibration("VLP16")
check("VLP16 default calibration", not calib.empty())
velo.calibration = calib
params = VelodyneGeneratePointCloudParameters()
params.generatePerPointTimestamp = True
velo.generatePointCloud(params)
check("velodyne empty cloud", velo.pointCount() == 0 and velo.pointCloudXYZ().shape == (0, 3))
check("velodyne timestamps", velo.pointCloudTimestamps().shape == (0,))

print("CSimpleMap")
smap = CSimpleMap()
for i in range(4):
    frame = CSensoryFrame()
    frame.insert(scan)
    smap.insert(CPose3DPDFGaussian(CPose3D(float(i), 0.0, 0.0, 0.0, 0.0, 0.0)), frame)
check("simplemap size", len(smap) == 4)
kf = smap[2]
check("keyframe pose", abs(kf.pose.getMean().x - 2.0) < 1e-12)
check("keyframe sf", len(kf.sf) == 1)
check("keyframe iteration", [round(k.pose.getMean().x) for k in smap] == [0, 1, 2, 3])
with tempfile.TemporaryDirectory() as tmpdir:
    fname = os.path.join(tmpdir, "test.simplemap")
    check("simplemap save", smap.saveToFile(fname))
    smap2 = CSimpleMap()
    check("simplemap load", smap2.loadFromFile(fname) and len(smap2) == 4)
smap.changeCoordinatesOrigin(CPose3D(10.0, 0.0, 0.0, 0.0, 0.0, 0.0))
check("changeCoordinatesOrigin", abs(smap[0].pose.getMean().x - 10.0) < 1e-9)

print("TSetOfMetricMapInitializers (empty)")
check("empty map set", len(TSetOfMetricMapInitializers()) == 0)

print("GetRuntimeClass of observations and actions")
import gc
from mrpt.obs import CActionRobotMovement3D
expected_names = {
    CObservation2DRangeScan: "mrpt::obs::CObservation2DRangeScan",
    CObservationOdometry: "mrpt::obs::CObservationOdometry",
    CActionRobotMovement2D: "mrpt::obs::CActionRobotMovement2D",
    CActionRobotMovement3D: "mrpt::obs::CActionRobotMovement3D",
}
names_ok = True
for _ in range(200):
    for cls, name in expected_names.items():
        rc = cls().GetRuntimeClass()  # a static object: Python must not free it
        names_ok = names_ok and rc.className == name
        del rc
    gc.collect()
check("GetRuntimeClass called many times", names_ok)
check("GetRuntimeClass returns the same static object",
      CObservation2DRangeScan().GetRuntimeClass().className ==
      CObservation2DRangeScan().GetRuntimeClass().className)

print(f"\nResults: {PASS} passed, {FAIL} failed")
sys.exit(1 if FAIL else 0)
