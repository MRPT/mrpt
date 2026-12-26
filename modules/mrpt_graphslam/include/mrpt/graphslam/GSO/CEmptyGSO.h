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

#include <mrpt/graphslam/interfaces/CGraphSlamOptimizer.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CSensoryFrame.h>

namespace mrpt::graphslam::optimizers
{
/**\brief Empty graph optimizer: it leaves the graph untouched.
 *
 * Handy when you are testing other parts of the application but not the
 * specific optimization procedure
 */
template <class GRAPH_T = typename mrpt::graphs::CNetworkOfPoses2DInf>
class CEmptyGSO : public mrpt::graphslam::optimizers::CGraphSlamOptimizer<GRAPH_T>
{
 public:
  using constraint_t = typename GRAPH_T::constraint_t;

  CEmptyGSO() = default;
  ~CEmptyGSO() override = default;

  bool updateState(
      [[maybe_unused]] mrpt::obs::CActionCollection::Ptr action,
      [[maybe_unused]] mrpt::obs::CSensoryFrame::Ptr observations,
      [[maybe_unused]] mrpt::obs::CObservation::Ptr observation) override
  {
    return true;
  }

 protected:
  void optimizeGraph() override {}

 private:
  void registerNewEdge(
      const mrpt::graphs::TNodeID& from,
      const mrpt::graphs::TNodeID& to,
      const constraint_t& rel_edge)
  {
  }
};
}  // namespace mrpt::graphslam::optimizers
