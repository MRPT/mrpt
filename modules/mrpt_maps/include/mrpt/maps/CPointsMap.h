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

#include <mrpt/config/CLoadableOptions.h>
#include <mrpt/config/OptionsCapable.h>
#include <mrpt/core/Stringifyable.h>
#include <mrpt/core/aligned_std_vector.h>
#include <mrpt/core/optional_ref.h>
#include <mrpt/core/safe_pointers.h>
#include <mrpt/img/color_maps.h>
#include <mrpt/maps/CMetricMap.h>
#include <mrpt/maps/NearestNeighborsCapable.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/KDTreeCapable.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CSinCosLookUpTableFor2DScans.h>
#include <mrpt/obs/obs_frwds.h>
#include <mrpt/serialization/CSerializable.h>
#include <mrpt/viz/PLY_import_export.h>
#include <mrpt/viz/pointcloud_adapters.h>

#include <atomic>
#include <iosfwd>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <utility>

namespace mrpt::maps
{
/** Output format for savePCDFile().
 * \sa CPointsMap::savePCDFile()
 * \ingroup mrpt_maps_grp
 */
enum class PCDFormat
{
  ASCII,  //!< Plain-text PCD file
  Binary  //!< Binary PCD file
};

/** \ingroup mrpt_maps_grp */
// Forward decls. needed to make its static methods friends of CPointsMap
namespace detail
{
template <class Derived>
struct loadFromRangeImpl;
template <class Derived>
struct pointmap_traits;
}  // namespace detail

/** A cloud of points in 2D or 3D, which can be built from a sequence of laser
 * scans or other sensors.
 *  This is a virtual class, thus only a derived class can be instantiated by
 * the user. The user most usually wants to use CSimplePointsMap.
 *
 *  This class implements generic version of
 * mrpt::maps::CMetric::insertObservation() accepting these types of sensory
 * data:
 *   - mrpt::obs::CObservation2DRangeScan: 2D range scans
 *   - mrpt::obs::CObservation3DRangeScan: 3D range scans (Kinect, etc...)
 *   - mrpt::obs::CObservationRange: IRs, Sonars, etc.
 *   - mrpt::obs::CObservationVelodyneScan
 *   - mrpt::obs::CObservationPointCloud
 *
 * Loading and saving in the standard LAS LiDAR point cloud format is supported
 * by installing `libLAS` and including the
 * header `<mrpt/maps/CPointsMaps_liblas.h>` in your program. Since MRPT 1.5.0
 * there is no need to build MRPT against libLAS to use this feature.
 * See LAS functions in \ref mrpt_maps_liblas_grp.
 *
 * \sa CMetricMap, CPoint, CSerializable
 * \ingroup mrpt_maps_grp
 */
class CPointsMap :
    public CMetricMap,
    public mrpt::math::KDTreeCapable<CPointsMap>,
    public mrpt::viz::PLY_Importer,
    public mrpt::viz::PLY_Exporter,
    public mrpt::maps::NearestNeighborsCapable,
    public mrpt::config::OptionsCapable
{
  DEFINE_VIRTUAL_SERIALIZABLE(CPointsMap, mrpt::maps)

 protected:
  /** Helper struct used for \a internal_loadFromRangeScan2D_prepareOneRange()
   */
  struct TLaserRange2DInsertContext
  {
    explicit TLaserRange2DInsertContext(const mrpt::obs::CObservation2DRangeScan& _rangeScan) :
        HM(mrpt::math::UNINITIALIZED_MATRIX), rangeScan(_rangeScan)
    {
    }
    /** Homog matrix of the local sensor pose within the robot */
    mrpt::math::CMatrixDouble44 HM;
    const mrpt::obs::CObservation2DRangeScan& rangeScan;
    /** Extra variables to be used as desired by the derived class. */
    std::vector<float> fVars;
    std::vector<unsigned int> uVars;
    std::vector<uint8_t> bVars;
  };

  /** Helper struct used for \a internal_loadFromRangeScan3D_prepareOneRange()
   */
  struct TLaserRange3DInsertContext
  {
    explicit TLaserRange3DInsertContext(const mrpt::obs::CObservation3DRangeScan& _rangeScan) :
        HM(mrpt::math::UNINITIALIZED_MATRIX), rangeScan(_rangeScan)
    {
    }
    /** Homog matrix of the local sensor pose within the robot */
    mrpt::math::CMatrixDouble44 HM;
    const mrpt::obs::CObservation3DRangeScan& rangeScan;
    /** In \a internal_loadFromRangeScan3D_prepareOneRange, these are the
     * local coordinates of the scan points being inserted right now. */
    float scan_x = 0, scan_y = 0, scan_z = 0;
    /** Extra variables to be used as desired by the derived class. */
    std::vector<float> fVars;
    std::vector<unsigned int> uVars;
    std::vector<uint8_t> bVars;
  };

 public:
  /** Ctor */
  CPointsMap();
  ~CPointsMap() = default;

  CPointsMap& operator=(const CPointsMap& o)
  {
    this->impl_copyFrom(o);
    return *this;
  }

  /** Don't define this one as we cannot call the virtual method
   * impl_copyFrom() during copy ctors. Redefine in derived classes as needed
   * instead. */
  CPointsMap(const CPointsMap& o) = delete;
  // deleted move ctor and assign operator:
  CPointsMap(CPointsMap&& o) = delete;
  CPointsMap& operator=(CPointsMap&& o) = delete;

  /** @name Pure virtual interfaces to be implemented by any class derived
   from CPointsMap
    @{ */

  /** Reserves memory for a given number of points: the size of the map does
   * not change, it only reserves the memory.
   *  This is useful for situations where it is approximately known the final
   * size of the map. This method is more
   *  efficient than constantly increasing the size of the buffers. Refer to
   * the STL C++ library's "reserve" methods.
   *  Implementations apply a growth factor, so the resulting capacity may
   * exceed `newLength`; subclasses that need the exact figure should use
   * resize() followed by shrink_to_fit()-style compacting instead.
   */
  virtual void reserve(size_t newLength) = 0;

  /** Resizes all point buffers so they can hold the given number of points:
   * newly created points are set to default values,
   *  and old contents are not changed.
   * \sa reserve, setPoint, setPointFast, setSize
   */
  virtual void resize(size_t newLength) = 0;

  /** Resizes all point buffers so they can hold the given number of points,
   * *erasing* all previous contents
   *  and leaving all points to default values.
   * \sa reserve, setPoint, setPointFast, setSize
   */
  virtual void setSize(size_t newLength) = 0;

  /** Changes the coordinates of the given point (0-based index), *without*
   * checking for out-of-bounds and *without* calling mark_as_modified().
   * Also, color, intensity, or other data is left unchanged. \sa setPoint */
  void setPointFast(size_t index, float x, float y, float z)
  {
    m_x[index] = x;
    m_y[index] = y;
    m_z[index] = z;
  }

  /** Low-level method for \a insertPoint() *without* calling  mark_as_modified().
   * Note that for derived classes having more per-point fields, you must ensure adding those fields
   * after this to keep the length of all vectors consistent.
   */
  void insertPointFast(float x, float y, float z)
  {
    m_x.push_back(x);
    m_y.push_back(y);
    m_z.push_back(z);
  }

  /** Get all the data fields for one point as a vector: depending on the
   * implementation class this can be [X Y Z] or [X Y Z R G B], etc...
   *  Unlike getPointAllFields(), this method does not check for index out of
   * bounds
   * \sa getPointAllFields, setPointAllFields, setPointAllFieldsFast
   */
  virtual void getPointAllFieldsFast(size_t index, std::vector<float>& point_data) const = 0;

  /** Set all the data fields for one point as a vector: depending on the
   * implementation class this can be [X Y Z] or [X Y Z R G B], etc...
   *  Unlike setPointAllFields(), this method does not check for index out of
   * bounds
   * \sa setPointAllFields, getPointAllFields, getPointAllFieldsFast
   */
  virtual void setPointAllFieldsFast(size_t index, const std::vector<float>& point_data) = 0;

  /** Loads from a Kitti dataset Velodyne scan binary file with an XYZI point cloud.
   * The file can be gzip or zstd compressed if the filename ends in ".gz" or
   * ".zst" (the extension is required for gzip, to prevent spurious false
   * autodetection of gzip files). zstd data is also detected regardless of
   * the extension.
   * \return true on success */
  [[nodiscard]] bool loadFromKittiVelodyneFile(const std::string& filename);

  /** Saves in a binary file compatible with the Kitti dataset, including XYZI fields.
   * The data is plain (uncompressed), unless the filename ends in ".gz"
   * (gzip) or ".zst" (zstd).
   * \return true on success */
  [[nodiscard]] bool saveToKittiVelodyneFile(const std::string& filename) const;

 protected:
  /** Virtual assignment operator, copies as much common data (XYZ, color,...)
   * as possible from the source map into this one. */
  virtual void impl_copyFrom(const CPointsMap& obj) final
  {
    const size_t N = obj.size();
    this->clear();
    this->reserve(N);
    this->registerPointFieldsFrom(obj);
    const auto ctx = this->prepareForInsertPointsFrom(obj);
    for (size_t i = 0; i < N; i++)
    {
      insertPointFrom(i, ctx);
    }
  }

 public:
  /** @} */
  // --------------------------------------------

  /** Returns the square distance from the 2D point (x0,y0) to the closest
   * correspondence in the map.
   */
  float squareDistanceToClosestCorrespondence(float x0, float y0) const override;

  float squareDistanceToClosestCorrespondenceT(const mrpt::math::TPoint2D& p0) const
  {
    return squareDistanceToClosestCorrespondence(d2f(p0.x), d2f(p0.y));
  }

  /** With this struct options are provided to the observation insertion
   * process.
   * \sa CObservation::insertIntoPointsMap
   */
  struct TInsertionOptions : public config::CLoadableOptions
  {
    /** Initialization of default parameters */
    TInsertionOptions();
    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source,
        const std::string& section) override;                 // See base docs
    void dumpToTextStream(std::ostream& out) const override;  // See base docs

    /** The minimum distance between points (in 3D): If two points are too
     * close, one of them is not inserted into the map. Default is 0.02
     * meters. */
    float minDistBetweenLaserPoints{0.02f};
    /** Applicable to "loadFromRangeScan" only! If set to false, the points
     * from the scan are loaded, clearing all previous content. Default is
     * false. */
    bool addToExistingPointsMap{true};
    /** If set to true, far points (<1m) are interpolated with samples at
     * "minDistSqrBetweenLaserPoints" intervals (Default is false). */
    bool also_interpolate{false};
    /** If set to true (default=false), inserted points are "fused" with
     * previously existent ones. This shrink the size of the points map, but
     * its slower. */
    bool fuseWithExisting{false};
    /** If set to true, only HORIZONTAL (in the XY plane) measurements will
     * be inserted in the map (Default value is false, thus 3D maps are
     * generated). \sa	horizontalTolerance */
    bool isPlanarMap{false};
    /** The tolerance in rads in pitch & roll for a laser scan to be
     * considered horizontal, considered only when isPlanarMap=true
     * (default=0). */
    float horizontalTolerance;
    /** The maximum distance between two points to interpolate between them
     * (ONLY when also_interpolate=true) */
    float maxDistForInterpolatePoints{2.0f};
    /** Points with x,y,z coordinates set to zero will also be inserted */
    bool insertInvalidPoints{false};

    /** Binary dump to stream - for usage in derived classes' serialization
     */
    void writeToStream(mrpt::serialization::CArchive& out) const;
    /** Binary dump to stream - for usage in derived classes' serialization
     */
    void readFromStream(mrpt::serialization::CArchive& in);
  };

  /** The options used when inserting observations in the map */
  TInsertionOptions insertionOptions;

  /** Options used when evaluating "computeObservationLikelihood" in the
   * derived classes.
   * \note For 2D range scans evaluated at horizontal robot poses (exactly
   * zero pitch and roll), distances are computed in the XY plane, ignoring the
   * height of map points: only valid for planar maps. Otherwise, distances are
   * computed in 3D.
   * \sa CObservation::computeObservationLikelihood
   */
  struct TLikelihoodOptions : public config::CLoadableOptions
  {
    /** Initialization of default parameters
     */
    TLikelihoodOptions();

    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source,
        const std::string& section) override;                 // See base docs
    void dumpToTextStream(std::ostream& out) const override;  // See base docs

    /** Binary dump to stream - for usage in derived classes' serialization
     */
    void writeToStream(mrpt::serialization::CArchive& out) const;
    /** Binary dump to stream - for usage in derived classes' serialization
     */
    void readFromStream(mrpt::serialization::CArchive& in);

    /** Sigma squared (variance, in m^2) of the exponential used to model the
     * likelihood: the returned log-likelihood is minus the mean (over the
     * used points) of the squared distances to their closest map points,
     * divided by sigma_dist (default= 0.05^2 m^2).
     * Being a mean, it does not grow with the number of points, unlike the
     * sum of per-ray log-likelihoods of COccupancyGridMap2D (likelihood
     * field with the default LF_alternateAverageMethod=false). Adding
     * -d_i^2/v for each of the M used points is equivalent to
     * sigma_dist = v/M, so sigma_dist is usually much smaller than the
     * per-point variance. Large values give a flat likelihood: a wide
     * particle cloud whose mean lags behind under odometry errors. */
    double sigma_dist{0.0025};
    /** Maximum distance in meters to consider for the numerator divided by
     * "sigma_dist", so that each point has a minimum (but very small)
     * likelihood to avoid underflows (default=1.0 meters) */
    double max_corr_distance{1.0};
    /** Speed up the likelihood computation by considering only one out of N
     * rays (default=10) */
    uint32_t decimation{10};
  };
  TLikelihoodOptions likelihoodOptions;

  /** Rendering options, used in getAs3DObject()
   */
  struct TRenderOptions : public config::CLoadableOptions
  {
    void loadFromConfigFile(
        const mrpt::config::CConfigFileBase& source,
        const std::string& section) override;                 // See base docs
    void dumpToTextStream(std::ostream& out) const override;  // See base docs

    /** Binary dump to stream - used in derived classes' serialization */
    void writeToStream(mrpt::serialization::CArchive& out) const;
    /** Binary dump to stream - used in derived classes' serialization */
    void readFromStream(mrpt::serialization::CArchive& in);

    float point_size{1.0f};
    /** Color of points. Superseded by per-point colors, if the map has
     * them (see hasColor_u8(), hasColor_f()), and by colormap if set. */
    mrpt::img::TColorf color{.0f, .0f, 1.0f};
    /** Colormap for points (index is "z" coordinates) */
    mrpt::img::TColormap colormap{mrpt::img::cmNONE};
    /** Hide points seen from behind, if the map has per-point directions.
     * \sa getPointDirectionsForRendering() */
    bool hide_back_facing{false};
    /** Max angle (degrees) between a point direction and the direction towards
     * the camera for the point to be visible, when directions are normals.
     * \sa mrpt::viz::VisualObjectParams_Points::setBackFacingMaxAngle() */
    float back_facing_max_angle_normals_deg{90.0f};
    /** Like back_facing_max_angle_normals_deg, for view vectors (directions
     * towards the sensor), which are only a rough proxy of the surface side. */
    float back_facing_max_angle_view_deg{120.0f};
  };
  TRenderOptions renderOptions;

  // mrpt::config::OptionsCapable interface:
  [[nodiscard]] std::map<std::string, mrpt::config::CLoadableOptions*> optionsByName() override;

  /** Insert the contents of another map into this one with some geometric
   * transformation, without fusing close points.
   * \param otherMap The other map whose points are to be inserted into this
   * one.
   * \param otherPose The pose of the other map in the coordinates of THIS map
   * \param filterOutPointsAtZero If true, points at (0,0,0) (in the frame of
   * reference of `otherMap`) will be assumed to be invalid and will not be
   * copied.
   * \param autoRegisterAllSourceFields If true (default) all source map fields will be registered
   * and copied. If false, only those fields already existing in the target (this) map will be
   * copied.
   *
   * \sa fuseWith, addFrom
   */
  void insertAnotherMap(
      const CPointsMap* otherMap,
      const mrpt::poses::CPose3D& otherPose,
      bool filterOutPointsAtZero = false,
      bool autoRegisterAllSourceFields = true);

  /** Inserts another map into this one. \sa insertAnotherMap() */
  void operator+=(const CPointsMap& anotherMap)
  {
    insertAnotherMap(&anotherMap, mrpt::poses::CPose3D::Identity());
  }

  /** @name Binary serialization options
    @{ */

  /** Options for the binary serialization of CSimplePointsMap and
   *  CGenericPointsMap (global for all objects): see serializationOptions().
   *  With Cloudini, large clouds load and save about 2-3x faster, and take less
   *  space (mostly from the x,y,z quantization). */
  struct TSerializationOptions
  {
    /** Compress the point clouds with [Cloudini](https://github.com/facontidavide/cloudini),
     *  if this build of MRPT supports it (see hasCloudini()). Otherwise, they are
     *  stored uncompressed, in the format of previous MRPT versions.
     *  Default: true, unless the environment variable `MRPT_POINTS_CLOUDINI=0`. */
    bool use_cloudini = true;

    /** With Cloudini, quantization step of the x,y,z coordinates [m]: the maximum
     *  error is half of it. Default: 1e-4 (0.1 mm), or the environment variable
     *  `MRPT_POINTS_CLOUDINI_XYZ_RESOLUTION`. */
    float xyz_resolution = 1e-4f;

    /** With Cloudini, quantization step of other `float` or `double` fields, by
     *  field name. Fields not listed here are stored exactly; integer fields always
     *  are. */
    std::map<std::string, float> field_resolutions;

    /** Clouds with fewer points are stored uncompressed: they load faster that
     *  way, since Cloudini decoding only pays off when done in parallel. Set to
     *  0 to always compress (smaller files). Default: 250000, or the environment
     *  variable `MRPT_POINTS_CLOUDINI_MIN_POINTS`. */
    std::size_t cloudini_min_points = 250'000;
  };

  /** Global options for the binary serialization of point maps. Set them before
   *  serializing (they are not protected against concurrent changes).
   *  Reading never depends on them: streams written with Cloudini are recognized
   *  and decoded, or an exception is thrown if this build does not support it. */
  static TSerializationOptions& serializationOptions();

  /** Whether this build of MRPT can write and read Cloudini-compressed point maps. */
  static bool hasCloudini();

  /** @} */

  /** @name Register/unregister custom data fields
    @{ */

  constexpr static const char* POINT_FIELD_INTENSITY = "intensity";
  constexpr static const char* POINT_FIELD_RING_ID = "ring";
  constexpr static const char* POINT_FIELD_TIMESTAMP = "t";
  constexpr static const char* POINT_FIELD_COLOR_Ru8 = "color_r";  //!< uint8_t RGB.r
  constexpr static const char* POINT_FIELD_COLOR_Gu8 = "color_g";  //!< uint8_t RGB.g
  constexpr static const char* POINT_FIELD_COLOR_Bu8 = "color_b";  //!< uint8_t RGB.b
  constexpr static const char* POINT_FIELD_COLOR_Rf = "color_rf";  //!< float RGB.r
  constexpr static const char* POINT_FIELD_COLOR_Gf = "color_gf";  //!< float RGB.g
  constexpr static const char* POINT_FIELD_COLOR_Bf = "color_bf";  //!< float RGB.b

  /** Registers a new data channel of type `float`.
   * If the map is not empty, the new channel is filled with default values (0)
   * to match the current point count.
   * \return true if the field could effectively be added to the underlying point map class.
   * \sa hasPointField(), getPointFieldNames_float()
   */
  virtual bool registerField_float(const std::string& fieldName)
  {
    return fieldName == "x" || fieldName == "y" || fieldName == "z";
  }

  /** Registers a new data channel of type `uint16_t`.
   * If the map is not empty, the new channel is filled with default values (0)
   * to match the current point count.
   * \return true if the field could effectively be added to the underlying point map class.
   * \sa hasPointField(), getPointFieldNames_uint16()
   */
  virtual bool registerField_uint16([[maybe_unused]] const std::string& fieldName) { return false; }

  /** Registers a new data channel of type `uint8_t`.
   * If the map is not empty, the new channel is filled with default values (0)
   * to match the current point count.
   * \return true if the field could effectively be added to the underlying point map class.
   * \sa hasPointField(), getPointFieldNames_uint8()
   */
  virtual bool registerField_uint8([[maybe_unused]] const std::string& fieldName) { return false; }

  /** Registers a new data channel of type `uint32_t`.
   * If the map is not empty, the new channel is filled with default values (0)
   * to match the current point count.
   * \return true if the field could effectively be added to the underlying point map class.
   * \sa hasPointField(), getPointFieldNames_uint32()
   * \note (New in MRPT 3.0.0)
   */
  virtual bool registerField_uint32([[maybe_unused]] const std::string& fieldName) { return false; }

  /** Registers a new data channel of type `double`.
   * If the map is not empty, the new channel is filled with default values (0)
   * to match the current point count.
   * \return true if the field could effectively be added to the underlying point map class.
   * \sa hasPointField(), getPointFieldNames_double()
   */
  virtual bool registerField_double([[maybe_unused]] const std::string& fieldName) { return false; }

  /** @} */

  // --------------------------------------------------
  /** @name File input/output methods
    @{ */

  /** Load from a text file. Each line should contain an "X Y" coordinate
   * pair, separated by whitespaces.
   *   Returns false if any error occurred, true elsewere.
   */
  bool load2D_from_text_file(const std::string& file)
  {
    return load2Dor3D_from_text_file(file, false);
  }
  bool load2D_from_text_stream(
      std::istream& in, mrpt::optional_ref<std::string> outErrorMsg = std::nullopt)
  {
    return load2Dor3D_from_text_stream(in, outErrorMsg, false);
  }

  /** Load from a text file. Each line should contain an "X Y Z" coordinate
   * tuple, separated by whitespaces.
   *   Returns false if any error occurred, true elsewere.
   */
  bool load3D_from_text_file(const std::string& file)
  {
    return load2Dor3D_from_text_file(file, true);
  }
  bool load3D_from_text_stream(
      std::istream& in, mrpt::optional_ref<std::string> outErrorMsg = std::nullopt)
  {
    return load2Dor3D_from_text_stream(in, outErrorMsg, true);
  }

  /** 2D or 3D generic implementation of \a load2D_from_text_file and
   * load3D_from_text_file */
  bool load2Dor3D_from_text_file(const std::string& file, bool is_3D);
  bool load2Dor3D_from_text_stream(
      std::istream& in, mrpt::optional_ref<std::string> outErrorMsg, bool is_3D);

  /**  Save to a text file. Each line will contain "X Y" point coordinates.
   *		Returns false if any error occurred, true elsewere.
   */
  [[nodiscard]] bool save2D_to_text_file(const std::string& file) const;
  bool save2D_to_text_stream(std::ostream& out) const;

  /**  Save to a text file. Each line will contain "X Y Z" point coordinates.
   *     Returns false if any error occurred, true elsewere.
   */
  [[nodiscard]] bool save3D_to_text_file(const std::string& file) const;
  bool save3D_to_text_stream(std::ostream& out) const;

  /** This virtual method saves the map to a file "filNamePrefix"+<
   * some_file_extension >, as an image or in any other applicable way (Notice
   * that other methods to save the map may be implemented in classes
   * implementing this virtual interface) */
  void saveMetricMapRepresentationToFile(const std::string& filNamePrefix) const override
  {
    std::string fil(filNamePrefix + std::string(".txt"));
    (void)save3D_to_text_file(fil);
  }

  /** Save the point cloud as a PCL PCD file, in either ASCII or binary format
   * \note This method requires user code to include PCL before MRPT headers.
   * \return false on any error */
#if defined(PCL_LINEAR_VERSION)
  [[nodiscard]] bool savePCDFile(
      const std::string& filename, PCDFormat format = PCDFormat::Binary) const
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    this->getPCLPointCloud(cloud);
    return 0 == pcl::io::savePCDFile(filename, cloud, format == PCDFormat::Binary);
  }

  /** \deprecated Use savePCDFile(filename, PCDFormat) instead. */
  [[deprecated("Use savePCDFile(filename, PCDFormat) instead")]] [[nodiscard]] bool savePCDFile(
      const std::string& filename, bool save_as_binary) const
  {
    return savePCDFile(filename, save_as_binary ? PCDFormat::Binary : PCDFormat::ASCII);
  }
#endif

  /** Load the point cloud from a PCL PCD file.
   * \note This method requires user code to include PCL before MRPT headers.
   * \return false on any error */
#if defined(PCL_LINEAR_VERSION)
  [[nodiscard]] bool loadPCDFile(const std::string& filename)
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (0 != pcl::io::loadPCDFile(filename, cloud))
    {
      return false;
    }
    this->setFromPCLPointCloud(cloud);
    return true;
  }
#endif

  /** @} */  // End of: File input/output methods
  // --------------------------------------------------

  /** Returns the number of stored points in the map.
   */
  size_t size() const noexcept { return m_x.size(); }
  /** Access to a given point from map, as a 2D point. First index is 0.
   * \exception Throws std::exception on index out of bound.
   * \sa setPoint, getPointFast
   */
  void getPoint(size_t index, float& x, float& y, float& z) const;
  /// \overload
  void getPoint(size_t index, float& x, float& y) const;
  /// \overload
  void getPoint(size_t index, double& x, double& y, double& z) const;
  /// \overload
  void getPoint(size_t index, double& x, double& y) const;
  /// \overload
  void getPoint(size_t index, mrpt::math::TPoint2D& p) const { getPoint(index, p.x, p.y); }
  /// \overload
  void getPoint(size_t index, mrpt::math::TPoint3D& p) const { getPoint(index, p.x, p.y, p.z); }
  void getPoint(size_t index, mrpt::math::TPoint3Df& p) const { getPoint(index, p.x, p.y, p.z); }

  /** Just like \a getPoint() but without checking out-of-bound index and
   * without returning the point weight, just XYZ.
   */
  void getPointFast(size_t index, float& x, float& y, float& z) const  // NOLINT
  {
    x = m_x[index];
    y = m_y[index];
    z = m_z[index];
  }

  /** Returns true if the point map has a color field for each point (uint8_t), named
   * "color_{r,g,b}" */
  [[nodiscard]] bool hasColor_u8() const;

  /** Returns true if the point map has a color field for each point (float), named
   * "color_{rf,gf,bf}" */
  [[nodiscard]] bool hasColor_f() const;

  /** Changes a given point from map, with Z defaulting to 0 if not provided.
   * \exception Throws std::exception on index out of bound.
   */
  void setPoint(size_t index, float x, float y, float z)
  {
    ASSERT_LT_(index, this->size());
    setPointFast(index, x, y, z);
    mark_as_modified();
  }
  /// \overload
  void setPoint(size_t index, const mrpt::math::TPoint2D& p)
  {
    setPoint(index, d2f(p.x), d2f(p.y), 0);
  }
  /// \overload
  void setPoint(size_t index, const mrpt::math::TPoint3D& p)
  {
    setPoint(index, d2f(p.x), d2f(p.y), d2f(p.z));
  }
  /// \overload
  void setPoint(size_t index, float x, float y) { setPoint(index, x, y, 0); }

  /** Provides a direct access to a read-only reference of the internal point
   * buffer. \sa getAllPoints */
  const mrpt::aligned_std_vector<float>& getPointsBufferRef_x() const { return m_x; }
  /** Provides a direct access to a read-only reference of the internal point
   * buffer. \sa getAllPoints */
  const mrpt::aligned_std_vector<float>& getPointsBufferRef_y() const { return m_y; }
  /** Provides a direct access to a read-only reference of the internal point
   * buffer. \sa getAllPoints */
  const mrpt::aligned_std_vector<float>& getPointsBufferRef_z() const { return m_z; }

  /** @name Generic, string-keyed field access virtual interface
   * @{ */

  /** Returns true if the map has a data channel with the given name.
   * \sa getPointField_float, getPointField_double, getPointField_uint16
   */
  virtual bool hasPointField(const std::string& fieldName) const
  {
    return (fieldName == "x") || (fieldName == "y") || (fieldName == "z");
  }

  /** Get list of all float channel names */
  virtual std::vector<std::string> getPointFieldNames_float() const { return {"x", "y", "z"}; }
  /** Get list of all double channel names */
  virtual std::vector<std::string> getPointFieldNames_double() const { return {}; }
  /** Get list of all uint16_t channel names */
  virtual std::vector<std::string> getPointFieldNames_uint16() const { return {}; }
  /** Get list of all uint8_t channel names */
  virtual std::vector<std::string> getPointFieldNames_uint8() const { return {}; }
  /** Get list of all uint32_t channel names.
   * \note (New in MRPT 3.0.0) */
  virtual std::vector<std::string> getPointFieldNames_uint32() const { return {}; }

  /** Get list of all float channel names, except x,y,z */
  std::vector<std::string> getPointFieldNames_float_except_xyz() const;

  /** Read the value of a float channel for a given point.
   * Returns 0 if field does not exist.
   * \exception std::exception on index out of bounds or if field exists but
   * is not float.
   */
  virtual float getPointField_float(size_t index, const std::string& fieldName) const
  {
    if (fieldName == "x")
    {
      return m_x.at(index);
    }
    if (fieldName == "y")
    {
      return m_y.at(index);
    }
    if (fieldName == "z")
    {
      return m_z.at(index);
    }
    return 0;
  }

  /** Read the value of a double channel for a given point.
   * Returns 0 if field does not exist.
   * \exception std::exception on index out of bounds or if field exists but
   * is not double.
   */
  virtual double getPointField_double(
      [[maybe_unused]] size_t index, [[maybe_unused]] const std::string& fieldName) const
  {
    return 0;
  }

  /** Read the value of a uint16_t channel for a given point.
   * Returns 0 if field does not exist.
   * \exception std::exception on index out of bounds or if field exists but
   * is not uint16_t.
   */
  virtual uint16_t getPointField_uint16(
      [[maybe_unused]] size_t index, [[maybe_unused]] const std::string& fieldName) const
  {
    return 0;
  }

  /** Read the value of a uint8_t channel for a given point.
   * Returns 0 if field does not exist.
   * \exception std::exception on index out of bounds or if field exists but
   * is not uint16_t.
   */
  virtual uint8_t getPointField_uint8(
      [[maybe_unused]] size_t index, [[maybe_unused]] const std::string& fieldName) const
  {
    return 0;
  }

  /** Read the value of a uint32_t channel for a given point.
   * Returns 0 if field does not exist.
   * \exception std::exception on index out of bounds or if field exists but
   * is not uint32_t.
   */
  virtual uint32_t getPointField_uint32(
      [[maybe_unused]] size_t index, [[maybe_unused]] const std::string& fieldName) const
  {
    return 0;
  }

  /** Sets the value of a float channel for a given point.
   * \exception std::exception on index out of bounds or if field does not
   * exist or is not float.
   */
  virtual void setPointField_float(size_t index, const std::string& fieldName, float value)
  {
    if (fieldName == "x")
    {
      m_x.at(index) = value;
    }
    else if (fieldName == "y")
    {
      m_y.at(index) = value;
    }
    else if (fieldName == "z")
    {
      m_z.at(index) = value;
    }
  }
  /** Sets the value of a double channel for a given point.
   * \exception std::exception on index out of bounds or if field does not
   * exist or is not double.
   */
  virtual void setPointField_double(
      [[maybe_unused]] size_t index,
      [[maybe_unused]] const std::string& fieldName,
      [[maybe_unused]] double value)
  {
  }

  /** Sets the value of a uint16_t channel for a given point.
   * \exception std::exception on index out of bounds or if field does not
   * exist or is not uint16_t.
   */
  virtual void setPointField_uint16(
      [[maybe_unused]] size_t index,
      [[maybe_unused]] const std::string& fieldName,
      [[maybe_unused]] uint16_t value)
  {
  }

  /** Sets the value of a uint8_t channel for a given point.
   * \exception std::exception on index out of bounds or if field does not
   * exist or is not uint8_t.
   */
  virtual void setPointField_uint8(
      [[maybe_unused]] size_t index,
      [[maybe_unused]] const std::string& fieldName,
      [[maybe_unused]] uint8_t value)
  {
  }

  /** Sets the value of a uint32_t channel for a given point.
   * \exception std::exception on index out of bounds or if field does not
   * exist or is not uint32_t.
   */
  virtual void setPointField_uint32(
      [[maybe_unused]] size_t index,
      [[maybe_unused]] const std::string& fieldName,
      [[maybe_unused]] uint32_t value)
  {
  }

  /** Appends a value to a float channel (for use after insertPointFast()) */
  virtual void insertPointField_float(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] float value)
  {
  }
  /** Appends a value to a double channel (for use after insertPointFast()) */
  virtual void insertPointField_double(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] double value)
  {
  }
  /** Appends a value to a uint16_t channel (for use after insertPointFast()) */
  virtual void insertPointField_uint16(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] uint16_t value)
  {
  }
  /** Appends a value to a uint8_t channel (for use after insertPointFast()) */
  virtual void insertPointField_uint8(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] uint8_t value)
  {
  }
  /** Appends a value to a uint32_t channel (for use after insertPointFast()) */
  virtual void insertPointField_uint32(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] uint32_t value)
  {
  }

  virtual void reserveField_float(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void reserveField_double(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void reserveField_uint16(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void reserveField_uint8(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void reserveField_uint32(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }

  virtual void resizeField_float(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void resizeField_double(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void resizeField_uint16(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void resizeField_uint8(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }
  virtual void resizeField_uint32(
      [[maybe_unused]] const std::string& fieldName, [[maybe_unused]] size_t n)
  {
  }

  virtual auto getPointsBufferRef_float_field(const std::string& fieldName) const
      -> const mrpt::aligned_std_vector<float>*
  {
    if (fieldName == "x")
    {
      return &m_x;
    }
    if (fieldName == "y")
    {
      return &m_y;
    }
    if (fieldName == "z")
    {
      return &m_z;
    }
    return nullptr;
  }
  virtual auto getPointsBufferRef_double_field([[maybe_unused]] const std::string& fieldName) const
      -> const mrpt::aligned_std_vector<double>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint16_field([[maybe_unused]] const std::string& fieldName) const
      -> const mrpt::aligned_std_vector<uint16_t>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint8_field([[maybe_unused]] const std::string& fieldName) const
      -> const mrpt::aligned_std_vector<uint8_t>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint32_field([[maybe_unused]] const std::string& fieldName) const
      -> const mrpt::aligned_std_vector<uint32_t>*
  {
    return nullptr;
  }

  virtual auto getPointsBufferRef_float_field(const std::string& fieldName)
      -> mrpt::aligned_std_vector<float>*
  {
    if (fieldName == "x")
    {
      return &m_x;
    }
    if (fieldName == "y")
    {
      return &m_y;
    }
    if (fieldName == "z")
    {
      return &m_z;
    }
    return nullptr;
  }
  virtual auto getPointsBufferRef_double_field([[maybe_unused]] const std::string& fieldName)
      -> mrpt::aligned_std_vector<double>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint16_field([[maybe_unused]] const std::string& fieldName)
      -> mrpt::aligned_std_vector<uint16_t>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint8_field([[maybe_unused]] const std::string& fieldName)
      -> mrpt::aligned_std_vector<uint8_t>*
  {
    return nullptr;
  }
  virtual auto getPointsBufferRef_uint32_field([[maybe_unused]] const std::string& fieldName)
      -> mrpt::aligned_std_vector<uint32_t>*
  {
    return nullptr;
  }

  /** @} */

  /** Returns a copy of the 2D/3D points as a std::vector of float
   * coordinates.
   * If decimation is greater than 1, only 1 point out of that number will be
   * saved in the output, effectively performing a subsampling of the points.
   * \sa getPointsBufferRef_x, getPointsBufferRef_y, getPointsBufferRef_z
   * \tparam VECTOR can be std::vector<float or double> or any row/column
   * Eigen::Array or Eigen::Matrix (this includes mrpt::math::CVectorFloat and
   * mrpt::math::CVectorDouble).
   */
  template <class VECTOR>
  void getAllPoints(VECTOR& xs, VECTOR& ys, VECTOR& zs, size_t decimation = 1) const
  {
    MRPT_START
    ASSERT_(decimation > 0);
    const size_t Nout = m_x.size() / decimation;
    xs.resize(Nout);
    ys.resize(Nout);
    zs.resize(Nout);
    size_t idx_in = 0;
    size_t idx_out = 0;
    for (idx_in = 0, idx_out = 0; idx_out < Nout; idx_in += decimation, ++idx_out)
    {
      xs[idx_out] = m_x[idx_in];
      ys[idx_out] = m_y[idx_in];
      zs[idx_out] = m_z[idx_in];
    }
    MRPT_END
  }

  /** Returns a copy of the 2D/3D points as a std::vector of float
   * coordinates.
   * If decimation is greater than 1, only 1 point out of that number will be
   * saved in the output, effectively performing a subsampling of the points.
   * \sa setAllPoints
   */
  void getAllPoints(std::vector<float>& xs, std::vector<float>& ys, size_t decimation = 1) const;

  void getAllPoints(std::vector<mrpt::math::TPoint2D>& ps, size_t decimation = 1) const
  {
    std::vector<float> dmy1;
    std::vector<float> dmy2;
    getAllPoints(dmy1, dmy2, decimation);
    ps.resize(dmy1.size());
    for (size_t i = 0; i < dmy1.size(); i++)
    {
      ps[i].x = static_cast<double>(dmy1[i]);
      ps[i].y = static_cast<double>(dmy2[i]);
    }
  }

  /** Provides a way to insert (append) individual points into the map: the
   * missing fields of child
   * classes (color, weight, etc) are left to their default values
   */
  void insertPoint(float x, float y, float z = 0)
  {
    insertPointFast(x, y, z);
    mark_as_modified();
  }
  /// \overload
  void insertPoint(const mrpt::math::TPoint3D& p) { insertPoint(d2f(p.x), d2f(p.y), d2f(p.z)); }

  /** Must be called before insertPointFrom() to make sure we have the required fields.
   *  \return true if ALL fields could be added, false if some would be missing because the
   *               underlying point cloud class cannot hold them.
   */
  bool registerPointFieldsFrom(const mrpt::maps::CPointsMap& source)
  {
    bool allAdded = true;
    for (const auto& f : source.getPointFieldNames_float())
    {
      if (!this->hasPointField(f))
      {
        const bool added = registerField_float(f);
        allAdded = allAdded && added;
      }
    }
    for (const auto& f : source.getPointFieldNames_double())
    {
      if (!this->hasPointField(f))
      {
        const bool added = registerField_double(f);
        allAdded = allAdded && added;
      }
    }
    for (const auto& f : source.getPointFieldNames_uint16())
    {
      if (!this->hasPointField(f))
      {
        const bool added = this->registerField_uint16(f);
        allAdded = allAdded && added;
      }
    }
    for (const auto& f : source.getPointFieldNames_uint8())
    {
      if (!this->hasPointField(f))
      {
        const bool added = this->registerField_uint8(f);
        allAdded = allAdded && added;
      }
    }
    for (const auto& f : source.getPointFieldNames_uint32())
    {
      if (!this->hasPointField(f))
      {
        const bool added = this->registerField_uint32(f);
        allAdded = allAdded && added;
      }
    }
    return allAdded;
  }

  /** Insert context for insertPointFrom().
   * \sa prepareForInsertPointsFrom()
   */
  struct InsertCtx
  {
    // For XYZ
    const mrpt::aligned_std_vector<float>* xs_src = nullptr;
    const mrpt::aligned_std_vector<float>* ys_src = nullptr;
    const mrpt::aligned_std_vector<float>* zs_src = nullptr;

    // Optional field mappings. src_buf == nullptr means the field is absent in the
    // source; insertPointFrom() will push a zero default in that case.
    struct FloatFieldMapping
    {
      const mrpt::aligned_std_vector<float>* src_buf = nullptr;
      mrpt::aligned_std_vector<float>* dst_buf = nullptr;
    };
    std::vector<FloatFieldMapping> float_fields;

    struct DoubleFieldMapping
    {
      const mrpt::aligned_std_vector<double>* src_buf = nullptr;
      mrpt::aligned_std_vector<double>* dst_buf = nullptr;
    };
    std::vector<DoubleFieldMapping> double_fields;

    struct UInt16FieldMapping
    {
      const mrpt::aligned_std_vector<uint16_t>* src_buf = nullptr;
      mrpt::aligned_std_vector<uint16_t>* dst_buf = nullptr;
    };
    std::vector<UInt16FieldMapping> uint16_fields;

    struct UInt8FieldMapping
    {
      const mrpt::aligned_std_vector<uint8_t>* src_buf = nullptr;
      mrpt::aligned_std_vector<uint8_t>* dst_buf = nullptr;
    };
    std::vector<UInt8FieldMapping> uint8_fields;

    struct UInt32FieldMapping
    {
      const mrpt::aligned_std_vector<uint32_t>* src_buf = nullptr;
      mrpt::aligned_std_vector<uint32_t>* dst_buf = nullptr;
    };
    std::vector<UInt32FieldMapping> uint32_fields;
  };

  /** Prepare efficient data structures for repeated insertion from another point map with
   * insertPointFrom()  */
  [[nodiscard]] InsertCtx prepareForInsertPointsFrom(const CPointsMap& source);

  /** Generic method to copy *all* applicable point properties from
   *  one map to another, e.g. timestamp, intensity, etc.
   *  \note Before calling this in a loop, make sure of calling registerPointFieldsFrom()
   */
  void insertPointFrom(size_t sourcePointIndex, const InsertCtx& ctx)
  {
    const size_t i = sourcePointIndex;
    insertPointFast((*ctx.xs_src)[i], (*ctx.ys_src)[i], (*ctx.zs_src)[i]);

    // Optional fields
    for (const auto& f : ctx.float_fields)
    {
      f.dst_buf->push_back(f.src_buf ? (*f.src_buf)[i] : 0.0f);
    }

    for (const auto& f : ctx.double_fields)
    {
      f.dst_buf->push_back(f.src_buf ? (*f.src_buf)[i] : 0.0);
    }

    for (const auto& f : ctx.uint16_fields)
    {
      f.dst_buf->push_back(f.src_buf ? (*f.src_buf)[i] : uint16_t{0});
    }

    for (const auto& f : ctx.uint8_fields)
    {
      f.dst_buf->push_back(f.src_buf ? (*f.src_buf)[i] : uint8_t{0});
    }

    for (const auto& f : ctx.uint32_fields)
    {
      f.dst_buf->push_back(f.src_buf ? (*f.src_buf)[i] : uint32_t{0});
    }

    mark_as_modified();
  }

  /** Set all the points at once from vectors with X,Y and Z coordinates (if Z
   * is not provided, it will be set to all zeros).
   * \tparam VECTOR can be mrpt::math::CVectorFloat or std::vector<float> or
   * any other column or row Eigen::Matrix.
   */
  template <typename VECTOR>
  [[deprecated]] void setAllPointsTemplate(
      const VECTOR& X, const VECTOR& Y, const VECTOR& Z = VECTOR())
  {
    const size_t N = X.size();
    ASSERT_EQUAL_(X.size(), Y.size());
    ASSERT_(Z.size() == 0 || Z.size() == X.size());
    this->setSize(N);
    const bool z_valid = !Z.empty();
    if (z_valid)
    {
      for (size_t i = 0; i < N; i++)
      {
        this->setPointFast(i, X[i], Y[i], Z[i]);
      }
    }
    else
    {
      for (size_t i = 0; i < N; i++)
      {
        this->setPointFast(i, X[i], Y[i], 0);
      }
    }
    mark_as_modified();
  }

  /** Set all the points at once from vectors with X,Y and Z coordinates. \sa
   * getAllPoints */
  [[deprecated]] void setAllPoints(
      const std::vector<float>& X, const std::vector<float>& Y, const std::vector<float>& Z);

  /** Set all the points at once from vectors with X and Y coordinates (Z=0).
   * \sa getAllPoints */
  [[deprecated]] void setAllPoints(const std::vector<float>& X, const std::vector<float>& Y);

  /** Get all the data fields for one point as a vector: depending on the
   * implementation class this can be [X Y Z] or [X Y Z R G B], etc...
   * \sa getPointAllFieldsFast, setPointAllFields, setPointAllFieldsFast
   */
  [[deprecated]] void getPointAllFields(size_t index, std::vector<float>& point_data) const
  {
    ASSERT_LT_(index, this->size());
    getPointAllFieldsFast(index, point_data);
  }

  /** Set all the data fields for one point as a vector: depending on the
   * implementation class this can be [X Y Z] or [X Y Z R G B], etc...
   *  Unlike setPointAllFields(), this method does not check for index out of
   * bounds
   * \sa setPointAllFields, getPointAllFields, getPointAllFieldsFast
   */
  [[deprecated]] void setPointAllFields(size_t index, const std::vector<float>& point_data)
  {
    ASSERT_LT_(index, this->size());
    setPointAllFieldsFast(index, point_data);
  }

  /** Stores into a new cloud all the points except those out of the given "z" azis range.
   */
  void clipOutOfRangeInZ(float zMin, float zMax, mrpt::maps::CPointsMap& result) const;

  /** Stores into a new cloud all the points except those farther than "maxRange" away
   *  from the given "point".
   */
  void clipOutOfRange(
      const mrpt::math::TPoint2D& point, float maxRange, mrpt::maps::CPointsMap& result) const;

  // See docs in base class.
  void determineMatching2D(
      const mrpt::maps::CMetricMap* otherMap,
      const mrpt::poses::CPose2D& otherMapPose,
      mrpt::tfest::TMatchingPairList& correspondences,
      const TMatchingParams& params,
      TMatchingExtraResults& extraResults) const override;

  // See docs in base class
  void determineMatching3D(
      const mrpt::maps::CMetricMap* otherMap,
      const mrpt::poses::CPose3D& otherMapPose,
      mrpt::tfest::TMatchingPairList& correspondences,
      const TMatchingParams& params,
      TMatchingExtraResults& extraResults) const override;

  // See docs in base class
  float compute3DMatchingRatio(
      const mrpt::maps::CMetricMap* otherMap,
      const mrpt::poses::CPose3D& otherMapPose,
      const TMatchingRatioParams& params) const override;

  /** Computes the matchings between this and another 3D points map.
     This method matches each point in the other map with the centroid of the
   3 closest points in 3D
     from this map (if the distance is below a defined threshold).
   * \param  otherMap					  [IN] The other map to compute the
   matching with.
   * \param  otherMapPose				  [IN] The pose of the other map as seen
   from "this".
   * \param  maxDistForCorrespondence   [IN] Maximum 2D linear distance
   between two points to be matched.
   * \param  correspondences			  [OUT] The detected matchings pairs.
   * \param  correspondencesRatio		  [OUT] The ratio [0,1] of points in
   otherMap with at least one correspondence.
   *
   * \sa determineMatching3D
   */
  void compute3DDistanceToMesh(
      const mrpt::maps::CMetricMap* otherMap2,
      const mrpt::poses::CPose3D& otherMapPose,
      float maxDistForCorrespondence,
      mrpt::tfest::TMatchingPairList& correspondences,
      float& correspondencesRatio);

  /** Transform the range scan into a set of cartessian coordinated
   *	 points. The options in "insertionOptions" are considered in this
   *method.
   * \param rangeScan The scan to be inserted into this map
   * \param robotPose Default to (0,0,0|0deg,0deg,0deg). Changes the frame of
   *reference for the point cloud (i.e. the vehicle/robot pose in world
   *coordinates).
   *
   *  Only ranges marked as "valid=true" in the observation will be inserted
   *
   *  \note Each derived class may enrich points in different ways (color,
   *weight, etc..), so please refer to the description of the specific
   *         implementation of mrpt::maps::CPointsMap you are using.
   *  \note The actual generic implementation of this file lives in
   *<src>/CPointsMap_crtp_common.h, but specific instantiations are generated
   *at each derived class.
   *
   * \sa CObservation2DRangeScan, CObservation3DRangeScan
   */
  virtual void loadFromRangeScan(
      const mrpt::obs::CObservation2DRangeScan& rangeScan,
      const std::optional<const mrpt::poses::CPose3D>& robotPose) = 0;

  /** Overload of \a loadFromRangeScan() for 3D range scans (for example,
   * Kinect observations).
   *
   * \param rangeScan The scan to be inserted into this map
   * \param robotPose Default to (0,0,0|0deg,0deg,0deg). Changes the frame of
   * reference for the point cloud (i.e. the vehicle/robot pose in world
   * coordinates).
   *
   *  \note Each derived class may enrich points in different ways (color,
   * weight, etc..), so please refer to the description of the specific
   *         implementation of mrpt::maps::CPointsMap you are using.
   *  \note The actual generic implementation of this file lives in
   * <src>/CPointsMap_crtp_common.h, but specific instantiations are generated
   * at each derived class.
   * \sa loadFromVelodyneScan
   */
  virtual void loadFromRangeScan(
      const mrpt::obs::CObservation3DRangeScan& rangeScan,
      const std::optional<const mrpt::poses::CPose3D>& robotPose) = 0;

  /** Like \a loadFromRangeScan() for Velodyne 3D scans. Points are translated
   * and rotated according to the \a sensorPose field in the observation and,
   * if provided, to the \a robotPose parameter.
   *
   * \param scan The Raw LIDAR data to be inserted into this map. It MUST
   * contain point cloud data, generated by calling to \a
   * mrpt::obs::CObservationVelodyneScan::generatePointCloud() prior to
   * insertion in this map.
   * \param robotPose Default to (0,0,0|0deg,0deg,0deg). Changes the frame of
   * reference for the point cloud (i.e. the vehicle/robot pose in world
   * coordinates).
   * \sa loadFromRangeScan
   */
  void loadFromVelodyneScan(
      const mrpt::obs::CObservationVelodyneScan& scan,
      const std::optional<const mrpt::poses::CPose3D>& robotPose = std::nullopt);

  /** Insert the contents of another map into this one, fusing the previous
   *content with the new one.
   *    This means that points very close to existing ones will be "fused",
   *rather than "added". This prevents
   *     the unbounded increase in size of these class of maps.
   *		NOTICE that "otherMap" is neither translated nor rotated here, so if
   *this is desired it must done
   *		 before calling this method.
   * \param otherMap The other map whose points are to be inserted into this
   *one.
   * \param minDistForFuse Minimum distance (in meters) between two points,
   *each one in a map, to be considered the same one and be fused rather than
   *added.
   * \param notFusedPoints If a pointer is supplied, this list will contain at
   *output a list with a "bool" value per point in "this" map. This will be
   *false/true according to that point having been fused or not.
   * \sa loadFromRangeScan, addFrom
   */
  void fuseWith(
      CPointsMap* anotherMap,
      float minDistForFuse = 0.02f,
      std::vector<bool>* notFusedPoints = nullptr);

  /** Replace each point \f$ p_i \f$ by \f$ p'_i = b \oplus p_i \f$ (pose
   * compounding operator).
   */
  void changeCoordinatesReference(const mrpt::poses::CPose2D& b);

  /** Replace each point \f$ p_i \f$ by \f$ p'_i = b \oplus p_i \f$ (pose
   * compounding operator).
   */
  void changeCoordinatesReference(const mrpt::poses::CPose3D& b);

  /** Copy all the points from "other" map to "this", replacing each point \f$
   * p_i \f$ by \f$ p'_i = b \oplus p_i \f$ (pose compounding operator).
   */
  void changeCoordinatesReference(const CPointsMap& other, const mrpt::poses::CPose3D& b);

  /** Returns true if the map is empty/no observation has been inserted.
   */
  bool isEmpty() const override;

  /** STL-like method to check whether the map is empty: */
  bool empty() const { return isEmpty(); }

  /** Returns a 3D object representing the map.
   *  The color of the points is controlled by renderOptions, or taken
   *  from the per-point color fields, if any.
   */
  void getVisualizationInto(mrpt::viz::CSetOfObjects& outObj) const override;

  /** Output of getPointDirectionsForRendering() */
  struct TPointDirections
  {
    /** One per point, or empty if the map has no direction fields */
    std::vector<mrpt::math::TPoint3Df> directions;
    /** True if taken from surface normals, false if from view vectors */
    bool fromNormals = false;
  };

  /** Returns one direction per point, pointing to the side from which it
   * should be visible: the "normal_{x,y,z}" fields if all three exist,
   * otherwise "view_{x,y,z}" (direction towards the sensor), otherwise none.
   * \sa mrpt::viz::VisualObjectParams_Points::setPointDirections()
   */
  [[nodiscard]] TPointDirections getPointDirectionsForRendering() const;

  /** Computes the bounding box of all the points, or (0,0 ,0,0, 0,0) if there
   * are no points.
   *  Results are cached unless the map is somehow modified to avoid repeated
   * calculations. It can be called from several threads at once, as long as
   * none of them modifies the map.
   */
  mrpt::math::TBoundingBoxf boundingBox() const override;

  /** Extracts the points in the map within a cylinder in 3D defined the
   * provided radius and zmin/zmax values.
   */
  void extractCylinder(
      const mrpt::math::TPoint2D& center,
      double radius,
      double zmin,
      double zmax,
      CPointsMap& outMap);

  /** Extracts the points in the map within the area defined by two corners.
   *  The points are coloured according the R,G,B input data.
   */
  void extractPoints(const mrpt::math::TBoundingBoxf& bbox, CPointsMap& outMap);

  /** @name Filter-by-height stuff
    @{ */

  /** Enable/disable the filter-by-height functionality \sa
   * setHeightFilterLevels \note Default upon construction is disabled. */
  void enableFilterByHeight(bool enable = true) { m_heightfilter_enabled = enable; }
  /** Return whether filter-by-height is enabled \sa enableFilterByHeight */
  bool isFilterByHeightEnabled() const { return m_heightfilter_enabled; }

  /** Set the min/max Z levels for points to be actually inserted in the map
   * (only if \a enableFilterByHeight() was called before). */
  void setHeightFilterLevels(const double _z_min, const double _z_max)
  {
    m_heightfilter_z_min = _z_min;
    m_heightfilter_z_max = _z_max;
  }
  /** Get the min/max Z levels for points to be actually inserted in the map
   * \sa enableFilterByHeight, setHeightFilterLevels
   * \deprecated Use getHeightFilterLevels() returning a pair instead.
   */
  [[deprecated("Use getHeightFilterLevels() returning a pair instead.")]] void
  getHeightFilterLevels(double& _z_min, double& _z_max) const
  {
    _z_min = m_heightfilter_z_min;
    _z_max = m_heightfilter_z_max;
  }

  /** Returns the min/max Z filter levels as a pair {z_min, z_max}.
   * \sa enableFilterByHeight, setHeightFilterLevels
   */
  [[nodiscard]] std::pair<double, double> getHeightFilterLevels() const
  {
    return {m_heightfilter_z_min, m_heightfilter_z_max};
  }

  /** @} */

  // See docs in base class
  double internal_computeObservationLikelihood(
      const mrpt::obs::CObservation& obs, const mrpt::poses::CPose3D& takenFrom) const override;

  double internal_computeObservationLikelihoodPointCloud3D(
      const mrpt::poses::CPose3D& pc_in_map,
      const float* xs,
      const float* ys,
      const float* zs,
      std::size_t num_pts) const;

  /** @name PCL library support
    @{ */

  /** Use to convert this MRPT point cloud object into a PCL point cloud
   * object (PointCloud<PointXYZ>). Only the XYZ coordinates are copied.
   *  Usage example:
   *  \code
   *    mrpt::maps::CSimplePointsMap   pc;
   *    pcl::PointCloud<pcl::PointXYZ> cloud;
   *
   *    pc.getPCLPointCloud(cloud);
   *  \endcode
   * \sa setFromPCLPointCloud
   */
  template <class POINTCLOUD>
  void getPCLPointCloud(POINTCLOUD& cloud) const
  {
    const size_t nThis = this->size();
    // Fill in the cloud data
    cloud.width = nThis;
    cloud.height = 1;
    cloud.is_dense = false;
    cloud.points.resize(cloud.width * cloud.height);
    for (size_t i = 0; i < nThis; ++i)
    {
      cloud.points[i].x = m_x[i];
      cloud.points[i].y = m_y[i];
      cloud.points[i].z = m_z[i];
    }
  }

  /** Loads a PCL point cloud into this MRPT class (note: this method ignores
   * potential RGB information).
   *  Usage example:
   *  \code
   *    pcl::PointCloud<pcl::PointXYZ> cloud;
   *    mrpt::maps::CSimplePointsMap   pc;
   *
   *    pc.setFromPCLPointCloud(cloud);
   *  \endcode
   * \sa getPCLPointCloud
   */
  template <class POINTCLOUD>
  void setFromPCLPointCloud(const POINTCLOUD& cloud)
  {
    const size_t N = cloud.points.size();
    clear();
    reserve(N);
    for (size_t i = 0; i < N; ++i)
    {
      this->insertPointFast(cloud.points[i].x, cloud.points[i].y, cloud.points[i].z);
    }
  }

  /** @} */

  /** @name Methods that MUST be implemented by children classes of
     KDTreeCapable
    @{ */

  /// Must return the number of data points
  size_t kdtree_get_point_count() const { return this->size(); }
  /// Returns the dim'th component of the idx'th point in the class:
  float kdtree_get_pt(size_t idx, int dim) const
  {
    if (dim == 0)
    {
      return m_x[idx];
    }
    if (dim == 1)
    {
      return m_y[idx];
    }
    if (dim == 2)
    {
      return m_z[idx];
    }
    return 0;
  }

  /// Returns the distance between the vector "p1[0:size-1]" and the data
  /// point with index "idx_p2" stored in the class:
  float kdtree_distance(const float* p1, size_t idx_p2, size_t size) const
  {
    if (size == 2)
    {
      const float d0 = p1[0] - m_x[idx_p2];
      const float d1 = p1[1] - m_y[idx_p2];
      return d0 * d0 + d1 * d1;
    }
    const float d0 = p1[0] - m_x[idx_p2];
    const float d1 = p1[1] - m_y[idx_p2];
    const float d2 = p1[2] - m_z[idx_p2];
    return d0 * d0 + d1 * d1 + d2 * d2;
  }

  // Bounding box of the points to build the index with, given to nanoflann.
  // It is always computed from the coordinates, ignoring NaN values, which
  // nanoflann itself does not. boundingBox() must not be used here:
  // - Its cached result is outdated if points were added without calling
  //   mark_as_modified(), and building an index with a wrong box may crash.
  // - In a derived class it may report another extent, or take a mutex from
  //   within the index build, i.e. while the kd-tree mutex is held: a lock-order
  //   inversion against any of its methods marking this map as modified.
  template <typename BBOX>
  bool kdtree_get_bbox(BBOX& bb) const
  {
    const auto setLimits = [&bb](size_t dim, const mrpt::aligned_std_vector<float>& coords)
    {
      float low = (std::numeric_limits<float>::max)();
      float high = std::numeric_limits<float>::lowest();
      for (const float v : coords)
      {
        // Both are false for NaN:
        if (v < low)
        {
          low = v;
        }
        if (v > high)
        {
          high = v;
        }
      }
      const bool anyValid = low <= high;
      bb[dim].low = anyValid ? low : 0.0f;
      bb[dim].high = anyValid ? high : 0.0f;
    };
    setLimits(0, m_x);
    setLimits(1, m_y);
    if (bb.size() == 3)
    {
      setLimits(2, m_z);
    }
    return true;
  }
  /** @} */

  /** Users normally don't need to call this. Called by this class or children
   * classes, set m_largestDistanceFromOriginIsUpdated=false, invalidates the
   * kd-tree cache, and such. */
  void mark_as_modified() const
  {
    // Called once per inserted point: no lock nor memory fence. Modifying the
    // map while others read it is a data race anyway.
    if (m_boundingBoxIsUpdated.load(std::memory_order_relaxed))
    {
      m_boundingBoxIsUpdated.store(false, std::memory_order_relaxed);
    }
    kdtree_mark_as_outdated();
  }

  /** Returns a short description of the map. */
  std::string asString() const override;

  /** @name API of the NearestNeighborsCapable virtual interface
    @{ */
  void nn_prepare_for_2d_queries() const override;
  void nn_prepare_for_3d_queries() const override;
  [[nodiscard]] bool nn_has_indices_or_ids() const override { return true; }
  [[nodiscard]] size_t nn_index_count() const override { return size(); }
  [[nodiscard]] bool nn_single_search(
      const mrpt::math::TPoint3Df& query,
      mrpt::math::TPoint3Df& result,
      float& out_dist_sqr,
      uint64_t& resultIndexOrID) const override;
  [[nodiscard]] bool nn_single_search(
      const mrpt::math::TPoint2Df& query,
      mrpt::math::TPoint2Df& result,
      float& out_dist_sqr,
      uint64_t& resultIndexOrID) const override;
  void nn_multiple_search(
      const mrpt::math::TPoint3Df& query,
      size_t N,
      std::vector<mrpt::math::TPoint3Df>& results,
      std::vector<float>& out_dists_sqr,
      std::vector<uint64_t>& resultIndicesOrIDs) const override;
  void nn_multiple_search(
      const mrpt::math::TPoint2Df& query,
      size_t N,
      std::vector<mrpt::math::TPoint2Df>& results,
      std::vector<float>& out_dists_sqr,
      std::vector<uint64_t>& resultIndicesOrIDs) const override;
  void nn_radius_search(
      const mrpt::math::TPoint3Df& query,
      float search_radius_sqr,
      std::vector<mrpt::math::TPoint3Df>& results,
      std::vector<float>& out_dists_sqr,
      std::vector<uint64_t>& resultIndicesOrIDs,
      size_t maxPoints) const override;
  void nn_radius_search(
      const mrpt::math::TPoint2Df& query,
      float search_radius_sqr,
      std::vector<mrpt::math::TPoint2Df>& results,
      std::vector<float>& out_dists_sqr,
      std::vector<uint64_t>& resultIndicesOrIDs,
      size_t maxPoints) const override;
  /** @} */

 protected:
  /** The point coordinates */
  mrpt::aligned_std_vector<float> m_x, m_y, m_z;

  /** Cache of sin/cos values for the latest 2D scan geometries. */
  mrpt::obs::CSinCosLookUpTableFor2DScans m_scans_sincos_cache;

  /** Cache of boundingBox(): the box can be read without the mutex once it is
   * up to date. No other mutex is taken while this one is held. */
  mutable std::mutex m_boundingBoxMtx;
  mutable std::atomic_bool m_boundingBoxIsUpdated{false};
  mutable mrpt::math::TBoundingBoxf m_boundingBox;

  /** This is a common version of CMetricMap::insertObservation() for point
   * maps (actually, CMetricMap::internal_insertObservation),
   *   so derived classes don't need to worry implementing that method unless
   * something special is really necessary.
   * See mrpt::maps::CPointsMap for the enumeration of types of observations
   * which are accepted. */
  bool internal_insertObservation(
      const mrpt::obs::CObservation& obs,
      const std::optional<const mrpt::poses::CPose3D>& robotPose) override;

  /** @name PLY Import virtual methods to implement in base classes
    @{ */
  /** In a base class, reserve memory to prepare subsequent calls to
   * PLY_import_set_face */
  void PLY_import_set_face_count([[maybe_unused]] size_t N) override {}

  /** In a base class, will be called after PLY_import_set_vertex_count() once
   * for each loaded point.
   *  \param pt_color Will be nullptr if the loaded file does not provide
   * color info.
   */
  void PLY_import_set_vertex(
      size_t idx,
      const mrpt::math::TPoint3Df& pt,
      const mrpt::img::TColorf* pt_color = nullptr) override;
  void PLY_import_set_vertex_timestamp(
      [[maybe_unused]] size_t idx, [[maybe_unused]] const double unixTimestamp) override
  {
    // do nothing, this class ignores timestamps
  }
  /** @} */

  /** @name PLY Export virtual methods to implement in base classes
    @{ */
  size_t PLY_export_get_vertex_count() const override;
  size_t PLY_export_get_face_count() const override { return 0; }
  void PLY_export_get_vertex(
      size_t idx,
      mrpt::math::TPoint3Df& pt,
      bool& pt_has_color,
      mrpt::img::TColorf& pt_color) const override;
  /** @} */

  /** The minimum and maximum height for a certain laser scan to be inserted
   * into this map
   * \sa m_heightfilter_enabled */
  double m_heightfilter_z_min{-10}, m_heightfilter_z_max{10};

  /** Whether or not (default=not) filter the input points by height
   * \sa m_heightfilter_z_min, m_heightfilter_z_max */
  bool m_heightfilter_enabled{false};

  // Friend methods:
  template <class Derived>
  friend struct detail::loadFromRangeImpl;
  template <class Derived>
  friend struct detail::pointmap_traits;

};  // End of class def.

/** Returns a points map "view" of the given metric map: the map itself if it
 * already is a points map, its only child points map if it is a
 * mrpt::maps::CMultiMetricMap holding exactly one, or else whatever the map
 * returns from mrpt::maps::CMetricMap::asPointsMapView(). Returns nullptr if
 * no such map exists.
 *
 * The returned pointer is a non-owning observer, valid as long as `map` is
 * alive and not modified: do not keep it across changes to `map`.
 *
 * \ingroup mrpt_maps_grp
 */
[[nodiscard]] const CPointsMap* asPointsMap(const mrpt::maps::CMetricMap& map);

}  // namespace mrpt::maps

namespace mrpt::viz
{
/** Specialization mrpt::viz::PointCloudAdapter<mrpt::maps::CPointsMap>
 *
 * The adapter is a short-lived view: which color fields exist, and where they
 * are stored, is resolved at construction. Do not keep an adapter alive across
 * changes to the map field layout (e.g. CGenericPointsMap::unregisterField()).
 *
 * \ingroup mrpt_adapters_grp*/
template <>
class PointCloudAdapter<mrpt::maps::CPointsMap>
{
 private:
  mrpt::maps::CPointsMap& m_obj;

 public:
  /** The type of each point XYZ coordinates */
  using coords_t = float;

  /** Has native RGB info (as floats)? */
  const bool HAS_RGBf = m_obj.hasColor_f();

  /** Has native RGB info (as uint8_t)? */
  const bool HAS_RGBu8 = m_obj.hasColor_u8();

 private:
  const mrpt::aligned_std_vector<float>* m_Rf = nullptr;
  const mrpt::aligned_std_vector<float>* m_Gf = nullptr;
  const mrpt::aligned_std_vector<float>* m_Bf = nullptr;
  const mrpt::aligned_std_vector<uint8_t>* m_Ru8 = nullptr;
  const mrpt::aligned_std_vector<uint8_t>* m_Gu8 = nullptr;
  const mrpt::aligned_std_vector<uint8_t>* m_Bu8 = nullptr;

 public:
  /** Constructor (accept a const ref for convenience) */
  explicit PointCloudAdapter(const mrpt::maps::CPointsMap& obj) :
      m_obj(*const_cast<mrpt::maps::CPointsMap*>(&obj))
  {
    // Resolve the color fields once: looking them up by name for each point
    // dominated the cost of bulk reads.
    using mrpt::maps::CPointsMap;
    const CPointsMap& o = obj;
    if (HAS_RGBf)
    {
      m_Rf = o.getPointsBufferRef_float_field(CPointsMap::POINT_FIELD_COLOR_Rf);
      m_Gf = o.getPointsBufferRef_float_field(CPointsMap::POINT_FIELD_COLOR_Gf);
      m_Bf = o.getPointsBufferRef_float_field(CPointsMap::POINT_FIELD_COLOR_Bf);
    }
    else if (HAS_RGBu8)
    {
      m_Ru8 = o.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Ru8);
      m_Gu8 = o.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Gu8);
      m_Bu8 = o.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Bu8);
    }
  }

  /** Get number of points */
  [[nodiscard]] size_t size() const { return m_obj.size(); }

  /** Set number of points (to uninitialized values) */
  void resize(size_t N) { m_obj.resize(N); }

  /** Does nothing as of now */
  void setDimensions(size_t /*height*/, size_t /*width*/) {}

  /** Get XYZ coordinates of i'th point */
  template <typename T>
  void getPointXYZ(size_t idx, T& x, T& y, T& z) const
  {
    m_obj.getPointFast(idx, x, y, z);
  }
  /** Set XYZ coordinates of i'th point */
  void setPointXYZ(size_t idx, const coords_t x, const coords_t y, const coords_t z)
  {
    m_obj.setPointFast(idx, x, y, z);
  }

  /** Get XYZ_RGBu8 coordinates of i'th point */
  template <typename T>
  void getPointXYZ_RGBu8(size_t idx, T& x, T& y, T& z, uint8_t& r, uint8_t& g, uint8_t& b) const
  {
    mrpt::img::TColorf c;
    getPointXYZ_RGBAf(idx, x, y, z, c.R, c.G, c.B, c.A);
    const auto cc = c.asTColor();
    r = cc.R;
    g = cc.G;
    b = cc.B;
  }
  /** Set XYZ_RGBu8 coordinates of i'th point */
  void setPointXYZ_RGBu8(
      size_t idx,
      const coords_t x,
      const coords_t y,
      const coords_t z,
      const uint8_t r,
      const uint8_t g,
      const uint8_t b)
  {
    setPointXYZ_RGBAf(idx, x, y, z, mrpt::u8tof(r), mrpt::u8tof(g), mrpt::u8tof(b), 1.0f);
  }

  /** Get XYZ_RGBf coordinates of i'th point */
  template <typename T>
  void getPointXYZ_RGBAf(size_t idx, T& x, T& y, T& z, float& r, float& g, float& b, float& a) const
  {
    using mrpt::maps::CPointsMap;
    m_obj.getPoint(idx, x, y, z);
    if (m_Rf && m_Gf && m_Bf)
    {
      r = (*m_Rf)[idx];
      g = (*m_Gf)[idx];
      b = (*m_Bf)[idx];
    }
    else if (m_Ru8 && m_Gu8 && m_Bu8)
    {
      r = mrpt::u8tof((*m_Ru8)[idx]);
      g = mrpt::u8tof((*m_Gu8)[idx]);
      b = mrpt::u8tof((*m_Bu8)[idx]);
    }
    a = 1.0f;
  }

  /** Set XYZ_RGBf coordinates of i'th point */
  void setPointXYZ_RGBAf(
      size_t idx,
      const coords_t x,
      const coords_t y,
      const coords_t z,
      const float r,
      const float g,
      const float b,
      [[maybe_unused]] const float a)
  {
    m_obj.setPoint(idx, x, y, z);
    setPointRGBf(idx, r, g, b);
  }

  // Color getters/setters:
  // (Get) Tries to read "R","G","B" or "intensity"
  void getPointRGBf(size_t idx, float& r, float& g, float& b) const
  {
    mrpt::math::TPoint3Df pt;
    float a = 1;
    getPointXYZ_RGBAf(idx, pt.x, pt.y, pt.z, r, g, b, a);
  }

  // (Set) Tries to write "R","G","B"
  void setPointRGBu8(size_t idx, const uint8_t r, const uint8_t g, const uint8_t b)
  {
    using mrpt::maps::CPointsMap;
    if (HAS_RGBf)
    {
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Rf, mrpt::u8tof(r));
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Gf, mrpt::u8tof(g));
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Bf, mrpt::u8tof(b));
    }
    else if (HAS_RGBu8)
    {
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Ru8, r);
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Gu8, g);
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Bu8, b);
    }
  }

  // (Set) Tries to write "R","G","B"
  void setPointRGBf(size_t idx, const float r, const float g, const float b)
  {
    using mrpt::maps::CPointsMap;
    if (HAS_RGBf)
    {
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Rf, r);
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Gf, g);
      m_obj.setPointField_float(idx, CPointsMap::POINT_FIELD_COLOR_Bf, b);
    }
    else if (HAS_RGBu8)
    {
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Ru8, mrpt::f2u8(r));
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Gu8, mrpt::f2u8(g));
      m_obj.setPointField_uint8(idx, CPointsMap::POINT_FIELD_COLOR_Bu8, mrpt::f2u8(b));
    }
  }

  void setInvalidPoint(size_t idx) { m_obj.setPointFast(idx, 0, 0, 0); }
};  // end of PointCloudAdapter<mrpt::maps::CPointsMap>
}  // namespace mrpt::viz
