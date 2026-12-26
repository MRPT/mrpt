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
#include <mrpt/obs/CActionCollection.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/random.h>
#include <mrpt/slam/CMonteCarloLocalization2D.h>
#include <mrpt/system/CTicTac.h>

#include "PF_aux_structs.h"

using namespace mrpt;
using namespace mrpt::bayes;
using namespace mrpt::poses;
using namespace mrpt::math;
using namespace mrpt::maps;
using namespace mrpt::obs;
using namespace mrpt::slam;
using namespace mrpt::random;
using namespace std;

#include <mrpt/slam/PF_implementations_data.h>

namespace mrpt::slam
{
/** Fills out a "TPoseBin2D" variable, given a path hypotesis and (if not set to
 * nullptr) a new pose appended at the end, using the KLD params in "options".
 */
template <>
void KLF_loadBinFromParticle(
    mrpt::slam::detail::TPoseBin2D& outBin,
    const TKLDParams& opts,
    const CMonteCarloLocalization2D::CParticleDataContent* currentParticleValue,
    const TPose3D* newPoseToBeInserted)
{
  // 2D pose approx: Use the latest pose only:
  if (newPoseToBeInserted)
  {
    outBin.x = round(newPoseToBeInserted->x / opts.KLD_binSize_XY);
    outBin.y = round(newPoseToBeInserted->y / opts.KLD_binSize_XY);
    outBin.phi = round(newPoseToBeInserted->yaw / opts.KLD_binSize_PHI);
  }
  else
  {
    ASSERT_(currentParticleValue);
    outBin.x = round(currentParticleValue->x / opts.KLD_binSize_XY);
    outBin.y = round(currentParticleValue->y / opts.KLD_binSize_XY);
    outBin.phi = round(currentParticleValue->phi / opts.KLD_binSize_PHI);
  }
}
}  // namespace mrpt::slam

#include <mrpt/slam/PF_implementations.h>

/*---------------------------------------------------------------
        ctor
 ---------------------------------------------------------------*/
// Passing a "this" pointer at this moment is not a problem since it will be NOT
// access until the object is fully initialized
CMonteCarloLocalization2D::CMonteCarloLocalization2D(size_t M) : CPosePDFParticles(M)
{
  this->setLoggerName("CMonteCarloLocalization2D");
}

CMonteCarloLocalization2D::~CMonteCarloLocalization2D() = default;
TPose3D CMonteCarloLocalization2D::getLastPose(size_t i, bool& is_valid_pose) const
{
  if (i >= m_particles.size()) THROW_EXCEPTION("Particle index out of bounds!");
  is_valid_pose = true;
  return TPose3D(m_particles[i].d);
}

/*---------------------------------------------------------------

      prediction_and_update_pfStandardProposal

 ---------------------------------------------------------------*/
void CMonteCarloLocalization2D::prediction_and_update_pfStandardProposal(
    const mrpt::obs::CActionCollection* actions,
    const mrpt::obs::CSensoryFrame* sf,
    const bayes::CParticleFilter::TParticleFilterOptions& PF_options)
{
  MRPT_START

  if (sf)
  {  // A map MUST be supplied!
    ASSERT_(options.metricMap || options.metricMaps.size() > 0);
    if (!options.metricMap) ASSERT_(options.metricMaps.size() == m_particles.size());
  }

  PF_SLAM_implementation_pfStandardProposal<mrpt::slam::detail::TPoseBin2D>(
      actions, sf, PF_options, options.KLD_params);

  MRPT_END
}

/*---------------------------------------------------------------

      prediction_and_update_pfAuxiliaryPFStandard

 ---------------------------------------------------------------*/
void CMonteCarloLocalization2D::prediction_and_update_pfAuxiliaryPFStandard(
    const mrpt::obs::CActionCollection* actions,
    const mrpt::obs::CSensoryFrame* sf,
    const bayes::CParticleFilter::TParticleFilterOptions& PF_options)
{
  MRPT_START

  if (sf)
  {  // A map MUST be supplied!
    ASSERT_(options.metricMap || options.metricMaps.size() > 0);
    if (!options.metricMap) ASSERT_(options.metricMaps.size() == m_particles.size());
  }

  PF_SLAM_implementation_pfAuxiliaryPFStandard<mrpt::slam::detail::TPoseBin2D>(
      actions, sf, PF_options, options.KLD_params);

  MRPT_END
}

/*---------------------------------------------------------------

      prediction_and_update_pfAuxiliaryPFOptimal

 ---------------------------------------------------------------*/
void CMonteCarloLocalization2D::prediction_and_update_pfAuxiliaryPFOptimal(
    const mrpt::obs::CActionCollection* actions,
    const mrpt::obs::CSensoryFrame* sf,
    const bayes::CParticleFilter::TParticleFilterOptions& PF_options)
{
  MRPT_START

  if (sf)
  {  // A map MUST be supplied!
    ASSERT_(options.metricMap || options.metricMaps.size() > 0);
    if (!options.metricMap) ASSERT_(options.metricMaps.size() == m_particles.size());
  }

  PF_SLAM_implementation_pfAuxiliaryPFOptimal<mrpt::slam::detail::TPoseBin2D>(
      actions, sf, PF_options, options.KLD_params);

  MRPT_END
}

/*---------------------------------------------------------------
      PF_SLAM_computeObservationLikelihoodForParticle
 ---------------------------------------------------------------*/
double CMonteCarloLocalization2D::PF_SLAM_computeObservationLikelihoodForParticle(
    [[maybe_unused]] const CParticleFilter::TParticleFilterOptions& PF_options,
    size_t particleIndexForMap,
    const CSensoryFrame& observation,
    const CPose3D& x) const
{
  ASSERT_(options.metricMap || particleIndexForMap < options.metricMaps.size());

  // All particles, one map, or One map per particle
  const auto map =
      (options.metricMap) ? options.metricMap : options.metricMaps[particleIndexForMap];

  // For each observation:
  double ret = 1;
  for (const auto& it : observation)
    ret += map->computeObservationLikelihood(*it, x);  // Compute the likelihood:

  // Done!
  return ret;
}

// Specialization for my kind of particles:
void CMonteCarloLocalization2D::PF_SLAM_implementation_custom_update_particle_with_new_pose(
    TPose2D* particleData, const TPose3D& newPose) const
{
  *particleData = TPose2D(newPose);
}

void CMonteCarloLocalization2D::PF_SLAM_implementation_replaceByNewParticleSet(
    CParticleList& old_particles,
    const vector<TPose3D>& newParticles,
    const vector<double>& newParticlesWeight,
    [[maybe_unused]] const vector<size_t>& newParticlesDerivedFromIdx) const
{
  ASSERT_EQUAL_(size_t(newParticlesWeight.size()), size_t(newParticles.size()));

  // ---------------------------------------------------------------------------------
  // Substitute old by new particle set:
  //   Old are in "m_particles"
  //   New are in "newParticles",
  //   "newParticlesWeight","newParticlesDerivedFromIdx"
  // ---------------------------------------------------------------------------------
  // Free old m_particles: not needed since "d" is now a smart ptr

  // Copy into "m_particles"
  const size_t N = newParticles.size();
  old_particles.resize(N);
  for (size_t i = 0; i < N; i++)
  {
    old_particles[i].log_w = newParticlesWeight[i];
    old_particles[i].d = TPose2D(newParticles[i]);
  }
}

void CMonteCarloLocalization2D::resetUniformFreeSpace(
    COccupancyGridMap2D* theMap,
    const double freeCellsThreshold,
    const int particlesCount,
    const double x_min,
    const double x_max,
    const double y_min,
    const double y_max,
    const double phi_min,
    const double phi_max)
{
  MRPT_START

  ASSERT_(theMap != nullptr);
  const int sizeX = static_cast<int>(theMap->getSizeX());
  const int sizeY = static_cast<int>(theMap->getSizeY());
  const double gridRes = theMap->getResolution();

  // Range of cell indices of the sampling box, clamped to the map. They must
  // be signed: a box outside of the map gives an empty range (idx2 < idx1).
  int xIdx1 = 0;
  int xIdx2 = sizeX - 1;
  int yIdx1 = 0;
  int yIdx2 = sizeY - 1;
  if (x_min > theMap->getXMin())
  {
    xIdx1 = std::max(xIdx1, theMap->x2idx(x_min));
  }
  if (x_max < theMap->getXMax())
  {
    xIdx2 = std::min(xIdx2, theMap->x2idx(x_max));
  }
  if (y_min > theMap->getYMin())
  {
    yIdx1 = std::max(yIdx1, theMap->y2idx(y_min));
  }
  if (y_max < theMap->getYMax())
  {
    yIdx2 = std::min(yIdx2, theMap->y2idx(y_max));
  }

  std::vector<double> freeCells_x;
  std::vector<double> freeCells_y;
  if (xIdx1 <= xIdx2 && yIdx1 <= yIdx2)
  {
    const auto nCells =
        static_cast<size_t>(xIdx2 - xIdx1 + 1) * static_cast<size_t>(yIdx2 - yIdx1 + 1);
    freeCells_x.reserve(nCells);
    freeCells_y.reserve(nCells);
  }

  for (int x = xIdx1; x <= xIdx2; x++)
  {
    for (int y = yIdx1; y <= yIdx2; y++)
    {
      if (theMap->getCell(x, y) >= freeCellsThreshold)
      {
        freeCells_x.push_back(theMap->idx2x(static_cast<size_t>(x)));
        freeCells_y.push_back(theMap->idx2y(static_cast<size_t>(y)));
      }
    }
  }

  const size_t nFreeCells = freeCells_x.size();

  ASSERTMSG_(
      nFreeCells > 0,
      mrpt::format(
          "No free cell found in the sampling area x=[%g,%g] y=[%g,%g] (the map spans "
          "x=[%g,%g] y=[%g,%g])",
          x_min, x_max, y_min, y_max, static_cast<double>(theMap->getXMin()),
          static_cast<double>(theMap->getXMax()), static_cast<double>(theMap->getYMin()),
          static_cast<double>(theMap->getYMax())));

  if (particlesCount > 0)
  {
    m_particles.resize(static_cast<size_t>(particlesCount));
  }

  const size_t M = m_particles.size();
  // Generate pose m_particles:
  for (size_t i = 0; i < M; i++)
  {
    // Uniform over the free cells, then uniform within the cell:
    const size_t idx = std::min(
        nFreeCells - 1, static_cast<size_t>(getRandomGenerator().drawUniform(
                            0.0, static_cast<double>(nFreeCells))));

    m_particles[i].d.x =
        freeCells_x[idx] + getRandomGenerator().drawUniform(-0.5 * gridRes, 0.5 * gridRes);
    m_particles[i].d.y =
        freeCells_y[idx] + getRandomGenerator().drawUniform(-0.5 * gridRes, 0.5 * gridRes);
    m_particles[i].d.phi = getRandomGenerator().drawUniform(phi_min, phi_max);
    m_particles[i].log_w = 0;
  }

  MRPT_END
}
