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

#include <mrpt/maps/COccupancyGridMap2D.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservationRange.h>
#include <mrpt/serialization/CArchive.h>

using namespace mrpt;
using namespace mrpt::math;
using namespace mrpt::maps;
using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace std;

double COccupancyGridMap2D::internal_computeObservationLikelihood(
    const CObservation& obs, const CPose3D& takenFrom3D) const
{
  // Ignore laser scans if they are not planar or they are not at the
  // altitude of this grid map. Observations that cannot be evaluated get a
  // neutral log-likelihood (0), as in other maps:
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    const auto& scan = dynamic_cast<const CObservation2DRangeScan&>(obs);
    if (!scan.isPlanarScan(insertionOptions.horizontalTolerance) ||
        !isAtMapAltitude(scan.sensorPose.z()))
    {
      return 0;
    }
  }

  // Execute according to the selected method:
  // --------------------------------------------
  CPose2D takenFrom = CPose2D(takenFrom3D);  // 3D -> 2D, we are in a gridmap...

  switch (likelihoodOptions.likelihoodMethod)
  {
    default:
    case lmRayTracing:
      return computeObservationLikelihood_rayTracing(obs, takenFrom);

    case lmMeanInformation:
      return computeObservationLikelihood_MI(obs, takenFrom);

    case lmConsensus:
      return computeObservationLikelihood_Consensus(obs, takenFrom);

    case lmCellsDifference:
      return computeObservationLikelihood_CellsDifference(obs, takenFrom);

    case lmLikelihoodField_Thrun:
      return computeObservationLikelihood_likelihoodField_Thrun(obs, takenFrom);

    case lmLikelihoodField_II:
      return computeObservationLikelihood_likelihoodField_II(obs, takenFrom);

    case lmConsensusOWA:
      return computeObservationLikelihood_ConsensusOWA(obs, takenFrom);
  };
}

/*---------------------------------------------------------------
      computeObservationLikelihood_Consensus
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_Consensus(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  double likResult = 0;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (!IS_CLASS(obs, CObservation2DRangeScan))
  {
    return 0;  // Neutral log-likelihood: this method only handles 2D scans
  }
  // Observation is a laser range scan:
  // -------------------------------------------
  const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);

  // Insert only HORIZONTAL scans, since the grid is supposed to
  //  be a horizontal representation of space.
  if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
  {
    return 0;  // No way to evaluate non-horizontal scans
  }

  // Assure we have a 2D points-map representation of the points from the
  // scan:
  const auto* compareMap = o.buildAuxPointsMap<mrpt::maps::CPointsMap>();

  // Observation is a points map:
  // -------------------------------------------
  size_t Denom = 0;
  TPoint2D pointGlobal, pointLocal;

  // Get the points buffers:
  const size_t n = compareMap->size();

  for (size_t i = 0; i < n; i += likelihoodOptions.consensus_takeEachRange)
  {
    // Get the point and pass it to global coordinates:
    compareMap->getPoint(i, pointLocal);
    takenFrom.composePoint(pointLocal, pointGlobal);

    int cx0 = x2idx(pointGlobal.x);
    int cy0 = y2idx(pointGlobal.y);

    // getCell() returns 0.5 (unknown) for points out of the map:
    likResult += 1 - getCell(cx0, cy0);
    Denom++;
  }
  if (!Denom)
  {
    return 0;  // No points: neutral log-likelihood
  }
  likResult /= static_cast<double>(Denom);
  likResult = pow(likResult, static_cast<double>(likelihoodOptions.consensus_pow));

  return log(likResult);
}

/*---------------------------------------------------------------
      computeObservationLikelihood_ConsensusOWA
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_ConsensusOWA(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  double likResult = 0;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (!IS_CLASS(obs, CObservation2DRangeScan))
  {
    return 0;  // Neutral log-likelihood: this method only handles 2D scans
  }
  // Observation is a laser range scan:
  // -------------------------------------------
  const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);

  // Insert only HORIZONTAL scans, since the grid is supposed to
  //  be a horizontal representation of space.
  if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
  {
    return 0;  // No way to evaluate non-horizontal scans
  }

  // Assure we have a 2D points-map representation of the points from the
  // scan:
  CPointsMap::TInsertionOptions insOpt;
  insOpt.minDistBetweenLaserPoints = -1;  // ALL the laser points

  const auto* compareMap = o.buildAuxPointsMap<mrpt::maps::CPointsMap>(&insOpt);

  // Observation is a points map:
  // -------------------------------------------
  int Acells = 1;
  TPoint2D pointGlobal, pointLocal;

  // Get the points buffers:
  const size_t n = compareMap->size();

  // Store the likelihood values in this vector:
  m_likelihoodOutputs.OWA_pairList.clear();
  for (size_t i = 0; i < n; i++)
  {
    // Get the point and pass it to global coordinates:
    compareMap->getPoint(i, pointLocal);
    takenFrom.composePoint(pointLocal, pointGlobal);

    int cx0 = x2idx(pointGlobal.x);
    int cy0 = y2idx(pointGlobal.y);

    // Average over a fixed-size window; getCell() returns 0.5 (unknown)
    // for cells out of the map:
    double lik = 0;
    for (int cx = cx0 - Acells; cx <= cx0 + Acells; cx++)
    {
      for (int cy = cy0 - Acells; cy <= cy0 + Acells; cy++)
      {
        lik += 1 - getCell(cx, cy);
      }
    }
    const int nCells = square(2 * Acells + 1);
    lik /= nCells;

    TPairLikelihoodIndex element;
    element.first = lik;
    element.second = pointGlobal;
    m_likelihoodOutputs.OWA_pairList.push_back(element);
  }  // for each range point

  // Sort the list of likelihood values, in descending order:
  // ------------------------------------------------------------
  std::sort(
      m_likelihoodOutputs.OWA_pairList.begin(), m_likelihoodOutputs.OWA_pairList.end(),
      [](const TPairLikelihoodIndex& a, const TPairLikelihoodIndex& b)
      { return a.first > b.first; });

  // Cut the vector to the highest "m_likelihoodOutputs.OWA_length" elements:
  size_t M = likelihoodOptions.OWA_weights.size();
  ASSERT_(m_likelihoodOutputs.OWA_pairList.size() >= M);

  m_likelihoodOutputs.OWA_pairList.resize(M);
  m_likelihoodOutputs.OWA_individualLikValues.resize(M);
  likResult = 0;
  for (size_t k = 0; k < M; k++)
  {
    m_likelihoodOutputs.OWA_individualLikValues[k] = m_likelihoodOutputs.OWA_pairList[k].first;
    likResult += likelihoodOptions.OWA_weights[k] * m_likelihoodOutputs.OWA_individualLikValues[k];
  }

  return log(likResult);
}

/*---------------------------------------------------------------
      computeObservationLikelihood_CellsDifference
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_CellsDifference(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  // Neutral log-likelihood (log(1)) for observations other than 2D scans:
  double ret = 1;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    // Observation is a laser range scan:
    // -------------------------------------------
    const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);

    // Insert only HORIZONTAL scans, since the grid is supposed to
    //  be a horizontal representation of space.
    if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
    {
      return 0;  // No way to evaluate non-horizontal scans
    }

    // Build a copy of this occupancy grid:
    COccupancyGridMap2D compareGrid(
        static_cast<float>(takenFrom.x() - 10), static_cast<float>(takenFrom.x() + 10),
        static_cast<float>(takenFrom.y() - 10), static_cast<float>(takenFrom.y() + 10),
        m_resolution);
    CPose3D robotPose(takenFrom);
    int Ax, Ay;

    // Insert in this temporary grid:
    compareGrid.insertionOptions.maxDistanceInsertion = insertionOptions.maxDistanceInsertion;
    compareGrid.insertionOptions.maxOccupancyUpdateCertainty = 0.95f;
    o.insertObservationInto(compareGrid, robotPose);

    // Save Cells offset between the two grids:
    Ax = static_cast<int>(round((m_xMin - compareGrid.m_xMin) / m_resolution));
    Ay = static_cast<int>(round((m_yMin - compareGrid.m_yMin) / m_resolution));

    int nCellsCompared = 0;
    float cellsDifference = 0;
    int x0 = max(0, Ax);
    int y0 = max(0, Ay);
    int x1 = min(compareGrid.m_size_x, m_size_x + Ax);
    int y1 = min(compareGrid.m_size_y, m_size_y + Ay);

    for (int x = x0; x < x1; x += 1)
    {
      for (int y = y0; y < y1; y += 1)
      {
        float xx = compareGrid.idx2x(x);
        float yy = compareGrid.idx2y(y);

        float c1 = getPos(xx, yy);
        float c2 = compareGrid.getCell(x, y);
        if (c2 < 0.45f || c2 > 0.55f)
        {
          nCellsCompared++;
          if ((c1 > 0.5 && c2 < 0.5) || (c1 < 0.5 && c2 > 0.5)) cellsDifference++;
        }
      }
    }
    if (!nCellsCompared)
    {
      return 0;  // No cells to compare: neutral log-likelihood
    }
    ret = 1 - cellsDifference / static_cast<float>(nCellsCompared);
  }
  return log(ret);
}

/*---------------------------------------------------------------
      computeObservationLikelihood_MI
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_MI(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  MRPT_START

  CPose3D poseRobot(takenFrom);
  double res;

  // Dont modify the grid, only count the changes in Information
  m_updateInfoChangeOnly.enabled = true;
  const_cast<COccupancyGridMap2D*>(this)->insertionOptions.maxDistanceInsertion *=
      likelihoodOptions.MI_ratio_max_distance;

  // Reset the new information counters:
  m_updateInfoChangeOnly.cellsUpdated = 0;
  m_updateInfoChangeOnly.I_change = 0;
  m_updateInfoChangeOnly.laserRaysSkip = likelihoodOptions.MI_skip_rays;

  // Insert the observation (It will not be really inserted, only the
  // information counted)
  const_cast<COccupancyGridMap2D*>(this)->insertObservation(obs, poseRobot);

  // Compute the change in I aported by the observation:
  double newObservation_mean_I;
  if (m_updateInfoChangeOnly.cellsUpdated)
    newObservation_mean_I = m_updateInfoChangeOnly.I_change / m_updateInfoChangeOnly.cellsUpdated;
  else
    newObservation_mean_I = 0;

  // Let the normal mode enabled, i.e. the grid can be updated
  m_updateInfoChangeOnly.enabled = false;
  const_cast<COccupancyGridMap2D*>(this)->insertionOptions.maxDistanceInsertion /=
      likelihoodOptions.MI_ratio_max_distance;

  res = pow(newObservation_mean_I, static_cast<double>(likelihoodOptions.MI_exponent));

  return log(res);

  MRPT_END
}

double COccupancyGridMap2D::computeObservationLikelihood_rayTracing(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  double ret = 0;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    // Observation is a laser range scan:
    // -------------------------------------------
    const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);
    CObservation2DRangeScan simulatedObs;

    // Insert only HORIZONTAL scans, since the grid is supposed to
    //  be a horizontal representation of space.
    if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
    {
      return 0;  // No way to evaluate non-horizontal scans
    }

    // The number of simulated rays will be original range scan rays /
    // DOWNRATIO
    int decimation = likelihoodOptions.rayTracing_decimation;
    int nRays = static_cast<int>(o.getScanSize());

    // Perform simulation using same parameters than real observation:
    simulatedObs.aperture = o.aperture;
    simulatedObs.maxRange = o.maxRange;
    simulatedObs.rightToLeft = o.rightToLeft;
    simulatedObs.sensorPose = o.sensorPose;

    // Performs the scan simulation:
    laserScanSimulator(
        simulatedObs,  // The in/out observation
        takenFrom,     // robot pose
        0.45f,         // Cells threshold
        nRays,         // Scan length
        0, decimation);

    double stdLaser = likelihoodOptions.rayTracing_stdHit;
    double stdSqrt2 = sqrt(2.0f) * stdLaser;

    // Compute likelihoods:
    ret = 1;
    // bool		useDF = likelihoodOptions.rayTracing_useDistanceFilter;
    float r_sim, r_obs;
    double likelihood;

    for (int j = 0; j < nRays; j += decimation)
    {
      // Simulated and measured ranges:
      r_sim = simulatedObs.getScanRange(j);
      r_obs = o.getScanRange(j);

      // Is a valid range?
      if (o.getScanRangeValidity(j))
      {
        likelihood =
            0.1 / o.maxRange +
            0.9 * exp(-square(min(static_cast<float>(fabs(r_sim - r_obs)), 2.0f) / stdSqrt2));
        ret += log(likelihood);
        // printf("Sim=%f\tReal=%f\tlik=%f\n",r_sim,r_obs,likelihood);
      }
    }
  }

  return ret;
}
/**/

/*---------------------------------------------------------------
      computeObservationLikelihood_likelihoodField_Thrun
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_likelihoodField_Thrun(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  MRPT_START

  double ret = 0;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    // Observation is a laser range scan:
    // -------------------------------------------
    const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);

    // Insert only HORIZONTAL scans, since the grid is supposed to
    //  be a horizontal representation of space.
    if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
    {
      return 0;  // No way to evaluate non-horizontal scans
    }

    // Assure we have a 2D points-map representation of the points from the
    // scan:
    CPointsMap::TInsertionOptions opts;
    opts.minDistBetweenLaserPoints = m_resolution * 0.5f;
    opts.isPlanarMap = true;  // Already filtered above!
    opts.horizontalTolerance = insertionOptions.horizontalTolerance;

    // Compute the likelihood of the points in this grid map:
    ret = computeLikelihoodField_Thrun(
        *o.buildAuxPointsMap<mrpt::maps::CPointsMap>(&opts), takenFrom);

  }  // end of observation is a scan range 2D
  else if (IS_CLASS(obs, CObservationRange))
  {
    // Sonar-like observations:
    // ---------------------------------------
    const auto& o = dynamic_cast<const CObservationRange&>(obs);

    // Create a point map representation of the observation:
    CSimplePointsMap pts;
    pts.insertionOptions.minDistBetweenLaserPoints = m_resolution * 0.5f;
    pts.insertObservation(o);

    // Compute the likelihood of the points in this grid map:
    ret = computeLikelihoodField_Thrun(pts, takenFrom);
  }

  return ret;

  MRPT_END
}

/*---------------------------------------------------------------
    computeObservationLikelihood_likelihoodField_II
---------------------------------------------------------------*/
double COccupancyGridMap2D::computeObservationLikelihood_likelihoodField_II(
    const CObservation& obs, const CPose2D& takenFrom) const
{
  MRPT_START

  double ret = 0;

  // This function depends on the observation type:
  // -----------------------------------------------------
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    // Observation is a laser range scan:
    // -------------------------------------------
    const auto& o = dynamic_cast<const CObservation2DRangeScan&>(obs);

    // Insert only HORIZONTAL scans, since the grid is supposed to
    //  be a horizontal representation of space.
    if (!o.isPlanarScan(insertionOptions.horizontalTolerance))
    {
      return 0;  // No way to evaluate non-horizontal scans
    }

    // Assure we have a 2D points-map representation of the points from the
    // scan:

    // Compute the likelihood of the points in this grid map:
    ret = computeLikelihoodField_II(*o.buildAuxPointsMap<mrpt::maps::CPointsMap>(), takenFrom);

  }  // end of observation is a scan range 2D

  return ret;

  MRPT_END
}

/*---------------------------------------------------------------
          computeLikelihoodField_Thrun
 ---------------------------------------------------------------*/
double COccupancyGridMap2D::computeLikelihoodField_Thrun(
    const CPointsMap& pm, const std::optional<CPose2D>& relativePose) const
{
  MRPT_START

  double ret;
  size_t N = pm.size();
  int K = static_cast<int>(ceil(
      likelihoodOptions.LF_maxCorrsDistance /*m*/ /
      m_resolution));  // The size of the checking area for matchings:

  bool Product_T_OrSum_F = !likelihoodOptions.LF_alternateAverageMethod;

  if (!N)
  {
    return 0;  // No points: neutral log-likelihood
  }

  // Compute the likelihoods for each point:
  ret = 0;

  float stdHit = likelihoodOptions.LF_stdHit;
  float zHit = likelihoodOptions.LF_zHit;
  float zRandom = likelihoodOptions.LF_zRandom;
  float zRandomMaxRange = likelihoodOptions.LF_maxRange;
  float zRandomTerm = zRandom / zRandomMaxRange;
  float Q = -0.5f / square(stdHit);
  int M = 0;

  const unsigned int size_x_1 = m_size_x - 1;
  const unsigned int size_y_1 = m_size_y - 1;

#define LIK_LF_CACHE_INVALID (66)

  // Aux. variables for the "for j" loop:
  double thisLik = LIK_LF_CACHE_INVALID;
  double maxCorrDist_sq = square(likelihoodOptions.LF_maxCorrsDistance);
  double minimumLik = zRandomTerm + zHit * exp(Q * maxCorrDist_sq);
  double ccos, ssin;

  auto& precomputedCache = m_precomputedLikelihood.data;

  if (likelihoodOptions.enableLikelihoodCache)
  {
    // the mutex ONLY protects the vector itself, not each cell
    auto lck = std::lock_guard<std::mutex>(m_precomputedLikelihood_mtx.data);
    // Reset the precomputed likelihood values map
    if (m_likelihoodCacheOutDated || precomputedCache.size() != m_map.size())
    {
      if (!m_map.empty())
      {
        precomputedCache = std::vector<std::atomic<double>>(m_map.size());
        for (auto& v : precomputedCache)
        {
          v.store(LIK_LF_CACHE_INVALID, std::memory_order_relaxed);
        }
      }
      else
      {
        precomputedCache.clear();
      }

      m_likelihoodCacheOutDated = false;
    }
  }

  cellType thresholdCellValue = p2l(0.5f);
  int decimation = likelihoodOptions.LF_decimation;

  const double _resolution = this->m_resolution;
  const double constDist2DiscrUnits = 100 / (_resolution * _resolution);
  const double constDist2DiscrUnits_INV = 1.0 / constDist2DiscrUnits;

  if (N < 10) decimation = 1;

  // Likelihood at the center of cell (cx,cy), from the cache or computed now:
  const auto cellLikelihood = [&](int cx, int cy) -> double
  {
    // Tip: Comparison cx<0 is implicit in (unsigned)(x)>size...
    if (static_cast<unsigned>(cx) >= m_size_x || static_cast<unsigned>(cy) >= m_size_y)
    {
      // Outside of the map: the likelihood for the max. correspondence
      // distance:
      return minimumLik;
    }

    double lik = LIK_LF_CACHE_INVALID;
    if (likelihoodOptions.enableLikelihoodCache)
    {
      lik = precomputedCache[cx + cy * m_size_x].load(std::memory_order_relaxed);
    }
    if (likelihoodOptions.enableLikelihoodCache && lik != LIK_LF_CACHE_INVALID)
    {
      return lik;
    }

    // Find the closest occupied cell in a certain range, given by K:
    const int xx1 = std::max<int>(0, cx - K);
    const int xx2 = std::min<int>(size_x_1, cx + K);
    const int yy1 = std::max<int>(0, cy - K);
    const int yy2 = std::min<int>(size_y_1, cy + K);

    // Optimized code: this part will be invoked a *lot* of times:
    float occupiedMinDist;
    {
      // Initial pointer position
      const cellType* mapPtr = &m_map[xx1 + yy1 * m_size_x];
      unsigned incrAfterRow = m_size_x - static_cast<unsigned>((xx2 - xx1) + 1);

      signed int Ax0 = 10 * (xx1 - cx);
      signed int Ay = 10 * (yy1 - cy);

      unsigned int occupiedMinDistInt =
          static_cast<unsigned int>(mrpt::round(maxCorrDist_sq * constDist2DiscrUnits));

      for (int yy = yy1; yy <= yy2; yy++)
      {
        unsigned int Ay2 = square(static_cast<unsigned int>(Ay));  // Square is faster
        // with unsigned.
        signed short Ax = static_cast<signed short>(Ax0);
        cellType cell;

        for (int xx = xx1; xx <= xx2; xx++)
        {
          if ((cell = *mapPtr++) < thresholdCellValue)
          {
            unsigned int d = square(static_cast<unsigned int>(Ax)) + Ay2;
            keep_min(occupiedMinDistInt, d);
          }
          Ax += 10;
        }
        // Go to (xx1,yy++)
        mapPtr += incrAfterRow;
        Ay += 10;
      }

      occupiedMinDist = static_cast<float>(occupiedMinDistInt * constDist2DiscrUnits_INV);
    }

    if (likelihoodOptions.LF_useSquareDist)
    {
      occupiedMinDist *= occupiedMinDist;
    }

    lik = zRandomTerm + zHit * exp(Q * occupiedMinDist);

    if (likelihoodOptions.enableLikelihoodCache)
    {
      precomputedCache[cx + cy * m_size_x].store(lik, std::memory_order_relaxed);
    }
    return lik;
  };

  TPoint2D pointLocal;
  TPoint2D pointGlobal;

  for (size_t j = 0; j < N; j += decimation)
  {
    // Get the point and pass it to global coordinates:
    if (relativePose)
    {
      pm.getPoint(j, pointLocal);
// pointGlobal = *relativePose + pointLocal;
#ifdef HAVE_SINCOS
      ::sincos(relativePose->phi(), &ssin, &ccos);
#else
      ccos = cos(relativePose->phi());
      ssin = sin(relativePose->phi());
#endif
      pointGlobal.x = relativePose->x() + pointLocal.x * ccos - pointLocal.y * ssin;
      pointGlobal.y = relativePose->y() + pointLocal.x * ssin + pointLocal.y * ccos;
    }
    else
    {
      pm.getPoint(j, pointGlobal);
    }

    // Bilinear interpolation between the likelihoods at the centers of the 4
    // cells around the point, so the likelihood varies continuously with the
    // point position instead of being constant within each cell:
    const double fx = (pointGlobal.x - m_xMin) / _resolution - 0.5;
    const double fy = (pointGlobal.y - m_yMin) / _resolution - 0.5;
    const int cx = static_cast<int>(std::floor(fx));
    const int cy = static_cast<int>(std::floor(fy));
    const double tx = fx - cx;
    const double ty = fy - cy;

    thisLik = (1.0 - ty) * ((1.0 - tx) * cellLikelihood(cx, cy) + tx * cellLikelihood(cx + 1, cy)) +
              ty * ((1.0 - tx) * cellLikelihood(cx, cy + 1) + tx * cellLikelihood(cx + 1, cy + 1));

    // Update the likelihood:
    if (Product_T_OrSum_F)
    {
      ret += log(thisLik);
    }
    else
    {
      ret += thisLik;
      M++;
    }
  }  // end of for each point in the scan

  if (!Product_T_OrSum_F) ret = log(ret / M);

  return ret;

  MRPT_END
}

/*---------------------------------------------------------------
          computeLikelihoodField_II
 ---------------------------------------------------------------*/
double COccupancyGridMap2D::computeLikelihoodField_II(
    const CPointsMap& pm, const std::optional<CPose2D>& relativePose) const
{
  MRPT_START

  double ret;
  size_t N = pm.size();

  if (!N)
  {
    return 0;  // No points: neutral log-likelihood
  }

  // Compute the likelihoods for each point:
  ret = 0;
  //	if (likelihoodOptions.LF_alternateAverageMethod)
  //			ret = 0;
  //	else	ret = 1;

  TPoint2D pointLocal, pointGlobal;

  float zRandomTerm = 1.0f / likelihoodOptions.LF_maxRange;
  float Q = -0.5f / square(likelihoodOptions.LF_stdHit);

  // Aux. cell indixes variables:
  int cx, cy;
  size_t j;
  int cx0, cy0;
  int maxRangeInCells =
      static_cast<int>(ceil(likelihoodOptions.LF_maxCorrsDistance / m_resolution));
  const double nWindowCells = square(2.0 * maxRangeInCells + 1);
  int nCells = 0;

  // -----------------------------------------------------
  // Compute around a window of neigbors around each point
  // -----------------------------------------------------
  for (j = 0; j < N; j += likelihoodOptions.LF_decimation)
  {
    // Get the point and pass it to global coordinates:
    // ---------------------------------------------
    if (relativePose)
    {
      pm.getPoint(j, pointLocal);
      pointGlobal = *relativePose + pointLocal;
    }
    else
    {
      pm.getPoint(j, pointGlobal);
    }

    // Point to cell indixes:
    // ---------------------------------------------
    cx0 = x2idx(pointGlobal.x);
    cy0 = y2idx(pointGlobal.y);

    // Compute over a fixed-size window of cells. getCell() returns 0.5
    // (unknown) for cells out of the map:
    // ---------------------------------------------
    double lik = 0;
    for (cx = cx0 - maxRangeInCells; cx <= cx0 + maxRangeInCells; cx++)
    {
      for (cy = cy0 - maxRangeInCells; cy <= cy0 + maxRangeInCells; cy++)
      {
        float P_free = getCell(cx, cy);
        float termDist = static_cast<float>(
            exp(Q * (square(idx2x(cx) - pointGlobal.x) + square(idx2y(cy) - pointGlobal.y))));

        lik += P_free * zRandomTerm + (1 - P_free) * termDist;
      }  // end for cy
    }    // end for cx

    // Update the likelihood:
    lik /= nWindowCells;
    if (likelihoodOptions.LF_alternateAverageMethod)
    {
      ret += lik;
    }
    else
    {
      ret += log(lik);
    }
    nCells++;

  }  // end of for each point in the scan

  if (likelihoodOptions.LF_alternateAverageMethod && nCells > 0)
    ret = log(ret / nCells);
  else
    ret = ret / nCells;

  return ret;

  MRPT_END
}

/*---------------------------------------------------------------
  Initialization of values, don't needed to be called directly.
  ---------------------------------------------------------------*/
COccupancyGridMap2D::TLikelihoodOptions::TLikelihoodOptions() : OWA_weights(100, 1 / 100.0f) {}

/*---------------------------------------------------------------
          loadFromConfigFile
  ---------------------------------------------------------------*/
void COccupancyGridMap2D::TLikelihoodOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const std::string& section)
{
  likelihoodMethod = iniFile.read_enum(section, "likelihoodMethod", likelihoodMethod);

  enableLikelihoodCache =
      iniFile.read_bool(section, "enableLikelihoodCache", enableLikelihoodCache);

  LF_stdHit = iniFile.read_float(section, "LF_stdHit", LF_stdHit);
  LF_zHit = iniFile.read_float(section, "LF_zHit", LF_zHit);
  LF_zRandom = iniFile.read_float(section, "LF_zRandom", LF_zRandom);
  LF_maxRange = iniFile.read_float(section, "LF_maxRange", LF_maxRange);
  LF_decimation = iniFile.read_int(section, "LF_decimation", LF_decimation);
  LF_maxCorrsDistance = iniFile.read_float(section, "LF_maxCorrsDistance", LF_maxCorrsDistance);
  LF_useSquareDist = iniFile.read_bool(section, "LF_useSquareDist", LF_useSquareDist);
  LF_alternateAverageMethod =
      iniFile.read_bool(section, "LF_alternateAverageMethod", LF_alternateAverageMethod);

  MI_exponent = iniFile.read_float(section, "MI_exponent", MI_exponent);
  MI_skip_rays = iniFile.read_int(section, "MI_skip_rays", MI_skip_rays);
  MI_ratio_max_distance =
      iniFile.read_float(section, "MI_ratio_max_distance", MI_ratio_max_distance);

  rayTracing_useDistanceFilter =
      iniFile.read_bool(section, "rayTracing_useDistanceFilter", rayTracing_useDistanceFilter);
  rayTracing_decimation = iniFile.read_int(section, "rayTracing_decimation", rayTracing_decimation);
  rayTracing_stdHit = iniFile.read_float(section, "rayTracing_stdHit", rayTracing_stdHit);

  consensus_takeEachRange =
      iniFile.read_int(section, "consensus_takeEachRange", consensus_takeEachRange);
  consensus_pow = iniFile.read_float(section, "consensus_pow", consensus_pow);

  iniFile.read_vector(section, "OWA_weights", OWA_weights, OWA_weights);
}

/*---------------------------------------------------------------
          dumpToTextStream
  ---------------------------------------------------------------*/
void COccupancyGridMap2D::TLikelihoodOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n----------- [COccupancyGridMap2D::TLikelihoodOptions] "
         "------------ "
         "\n\n";

  out << "likelihoodMethod                        = ";
  switch (likelihoodMethod)
  {
    case lmMeanInformation:
      out << "lmMeanInformation";
      break;
    case lmRayTracing:
      out << "lmRayTracing";
      break;
    case lmConsensus:
      out << "lmConsensus";
      break;
    case lmCellsDifference:
      out << "lmCellsDifference";
      break;
    case lmLikelihoodField_Thrun:
      out << "lmLikelihoodField_Thrun";
      break;
    case lmLikelihoodField_II:
      out << "lmLikelihoodField_II";
      break;
    case lmConsensusOWA:
      out << "lmConsensusOWA";
      break;
    default:
      out << "UNKNOWN!!!";
      break;
  }
  out << "\n";

  out << mrpt::format(
      "enableLikelihoodCache                   = %c\n", enableLikelihoodCache ? 'Y' : 'N');

  out << mrpt::format("LF_stdHit                               = %f\n", LF_stdHit);
  out << mrpt::format("LF_zHit                                 = %f\n", LF_zHit);
  out << mrpt::format("LF_zRandom                              = %f\n", LF_zRandom);
  out << mrpt::format("LF_maxRange                             = %f\n", LF_maxRange);
  out << mrpt::format("LF_decimation                           = %u\n", LF_decimation);
  out << mrpt::format("LF_maxCorrsDistance                     = %f\n", LF_maxCorrsDistance);
  out << mrpt::format(
      "LF_useSquareDist                        = %c\n", LF_useSquareDist ? 'Y' : 'N');
  out << mrpt::format(
      "LF_alternateAverageMethod               = %c\n", LF_alternateAverageMethod ? 'Y' : 'N');
  out << mrpt::format("MI_exponent                             = %f\n", MI_exponent);
  out << mrpt::format("MI_skip_rays                            = %u\n", MI_skip_rays);
  out << mrpt::format("MI_ratio_max_distance                   = %f\n", MI_ratio_max_distance);
  out << mrpt::format(
      "rayTracing_useDistanceFilter            = %c\n", rayTracing_useDistanceFilter ? 'Y' : 'N');
  out << mrpt::format("rayTracing_decimation                   = %u\n", rayTracing_decimation);
  out << mrpt::format("rayTracing_stdHit                       = %f\n", rayTracing_stdHit);
  out << mrpt::format("consensus_takeEachRange                 = %u\n", consensus_takeEachRange);
  out << mrpt::format("consensus_pow                           = %.02f\n", consensus_pow);
  out << "OWA_weights   = [";
  for (size_t i = 0; i < OWA_weights.size(); i++)
  {
    if (i < 3 || i >= (OWA_weights.size() - 3))
      out << mrpt::format("%.03f ", OWA_weights[i]);
    else if (i == 3 && OWA_weights.size() > 6)
      out << " ... ";
  }
  out << mrpt::format("] (size=%u)\n", static_cast<unsigned>(OWA_weights.size()));
  out << "\n";
}

/** Returns true if this map is able to compute a sensible likelihood function
 * for this observation (i.e. an occupancy grid map cannot with an image).
 * \param obs The observation.
 * \sa computeObservationLikelihood
 */
bool COccupancyGridMap2D::internal_canComputeObservationLikelihood(
    const mrpt::obs::CObservation& obs) const
{
  // Ignore laser scans if they are not planar or they are not
  //  at the altitude of this grid map:
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    const auto& scan = dynamic_cast<const CObservation2DRangeScan&>(obs);

    return scan.isPlanarScan(insertionOptions.horizontalTolerance) &&
           isAtMapAltitude(scan.sensorPose.z());
  }
  else  // Is not a laser scanner...
  {
    return false;
  }
}
