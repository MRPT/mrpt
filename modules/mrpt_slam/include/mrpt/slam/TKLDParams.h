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

namespace mrpt::slam
{
/** Option set for KLD algorithm.  \ingroup mrpt_slam_grp
 */
class TKLDParams : public mrpt::config::CLoadableOptions
{
 public:
  TKLDParams();

  void loadFromConfigFile(
      const mrpt::config::CConfigFileBase& source,
      const std::string& section) override;                 // See base docs
  void dumpToTextStream(std::ostream& out) const override;  // See base docs

  /** Parameters for the KLD adaptive sample size algorithm (see Dieter Fox's
   * papers), which is used only if the CParticleFilter is created with the
   * "adaptiveSampleSize" flag set to true.
   * KLD_binSize_PHI is in radians, but it is given in degrees in config files
   * (key `KLD_binSize_PHI_deg`, or `KLD_binSize_PHI`).
   */
  double KLD_binSize_XY{0.2f}, KLD_binSize_PHI, KLD_delta{0.01f}, KLD_epsilon{0.02f};

  /** Parameters for the KLD adaptive sample size algorithm (see Dieter Fox's
   * papers), which is used only if the CParticleFilter is created with the
   * "adaptiveSampleSize" flag set to true.
   */
  unsigned int KLD_minSampleSize{250}, KLD_maxSampleSize{100000};

  /** (Default: KLD_minSamplesPerBin=0) The minimum number of samples will be
   * the maximum of KLD_minSampleSize and KLD_minSamplesPerBin *
   * #ofBinsOccupied in the last time step */
  double KLD_minSamplesPerBin{0};
};

}  // namespace mrpt::slam
