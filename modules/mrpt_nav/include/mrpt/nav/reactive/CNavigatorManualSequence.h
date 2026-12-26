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

#include <mrpt/nav/reactive/CAbstractNavigator.h>
#include <mrpt/system/CTicTac.h>

#include <map>

namespace mrpt::nav
{
/** "Fake navigator" for tests: it just sends out a pre-programmed sequence of
 * commands to the robot.
 *
 * The commands are loaded by loadConfigFile() from the section
 * `[CNavigatorManualSequence]`, one key per command (key names are free),
 * with the format `{time_sec} {vel_cmd_component_0} {vel_cmd_component_1}...`:
 * 2 components for a mrpt::kinematics::CVehicleVelCmd_DiffDriven command or
 * 4 for a mrpt::kinematics::CVehicleVelCmd_Holo command.
 *
 * For a short discussion of the API, see CAbstractNavigator
 */
class CNavigatorManualSequence : public mrpt::nav::CAbstractNavigator
{
 public:
  CNavigatorManualSequence(CRobot2NavInterface& react_iterf_impl);
  ~CNavigatorManualSequence() override;

  /** @name Initialization API
   * @{ */
  void loadConfigFile(const mrpt::config::CConfigFileBase& c) override;  // See base class docs!
  void saveConfigFile(mrpt::config::CConfigFileBase& c) const override;  // See base class docs!
  /** Must be called for loading collision grids, etc. before invoking any
   * navigation command */
  void initialize() override;
  /** @} */

  /** Overridden in this class to ignore the cancel/pause/... commands */
  void navigationStep() override;

  struct TVelCmd
  {
    /** all with the same meaning than in
     * CRobot2NavInterface::changeSpeeds() */
    mrpt::kinematics::CVehicleVelCmd::Ptr cmd_vel;
  };

  /** map [time_in_secs_since_beginning] -> orders. */
  std::map<double, TVelCmd> programmed_orders;

 protected:
  void onStartNewNavigation() override {}

 private:
  // Not used in this class:
  void navigate([[maybe_unused]] const TNavigationParams* params) override {}
  void performNavigationStep() override {}
};
}  // namespace mrpt::nav
