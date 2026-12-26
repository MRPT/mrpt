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

#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationStereoImages.h>

#include "rawlog-edit-declarations.h"

using namespace mrpt;
using namespace mrpt::obs;
using namespace mrpt::system;
using namespace mrpt::apps;
using namespace std;
using namespace mrpt::io;

// ======================================================================
//		op_deexternalize
// ======================================================================
DECLARE_OP_FUNCTION(op_deexternalize)
{
  // A class to do this operation:
  class CRawlogProcessor_DeExternalize : public CRawlogProcessorOnEachObservation
  {
   protected:
    TOutputRawlogCreator outrawlog;

   public:
    size_t entries_converted;
    size_t entries_skipped;  // Already external

    CRawlogProcessor_DeExternalize(
        CCompressedInputStream& in_rawlog, CLI::App& cmdline, bool _verbose) :
        CRawlogProcessorOnEachObservation(in_rawlog, cmdline, _verbose)
    {
      entries_converted = 0;
      entries_skipped = 0;
    }

    bool processOneObservation(CObservation::Ptr& obs) override
    {
      using namespace std::string_literals;

      const string label_time =
          mrpt::format("%s_%f", obs->sensorLabel.c_str(), mrpt::Clock::toDouble(obs->timestamp));
      if (IS_CLASS(*obs, CObservationStereoImages))
      {
        auto obsSt = std::dynamic_pointer_cast<CObservationStereoImages>(obs);

        if (obsSt->imageLeft.isExternallyStored())
        {
          bool loadOk =
              obsSt->imageLeft.loadFromFile(obsSt->imageLeft.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
          entries_converted++;
        }
        else
          entries_skipped++;

        if (obsSt->imageRight.isExternallyStored())
        {
          bool loadOk = obsSt->imageRight.loadFromFile(
              obsSt->imageRight.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
          entries_converted++;
        }
        else
          entries_skipped++;

        if (obsSt->hasImageDisparity && obsSt->imageDisparity.isExternallyStored())
        {
          bool loadOk = obsSt->imageDisparity.loadFromFile(
              obsSt->imageDisparity.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
          entries_converted++;
        }
      }
      else if (IS_CLASS(*obs, CObservationImage))
      {
        auto obsIm = std::dynamic_pointer_cast<CObservationImage>(obs);

        if (obsIm->image.isExternallyStored())
        {
          bool loadOk =
              obsIm->image.loadFromFile(obsIm->image.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
          entries_converted++;
        }
        else
          entries_skipped++;
      }
      else if (IS_CLASS(*obs, CObservationPointCloud))
      {
        auto obsPc = std::dynamic_pointer_cast<CObservationPointCloud>(obs);

        if (obsPc->isExternallyStored())
        {
          obsPc->load();
          obsPc->overrideExternalStorageFormatFlag(
              CObservationPointCloud::ExternalStorageFormat::None);
          entries_converted++;
        }
        else
          entries_skipped++;
      }
      else if (IS_CLASS(*obs, CObservation3DRangeScan))
      {
        auto obs3D = std::dynamic_pointer_cast<CObservation3DRangeScan>(obs);

        if (obs3D->rangeImage_isExternallyStored() || obs3D->points3D_isExternallyStored() ||
            obs3D->confidenceImage.isExternallyStored() ||
            obs3D->intensityImage.isExternallyStored())
          entries_converted++;
        else
          entries_skipped++;

        // Intensity channel:
        if (obs3D->hasIntensityImage && obs3D->intensityImage.isExternallyStored())
        {
          bool loadOk = obs3D->intensityImage.loadFromFile(
              obs3D->intensityImage.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
        }

        // Confidence channel:
        if (obs3D->hasConfidenceImage && obs3D->confidenceImage.isExternallyStored())
        {
          bool loadOk = obs3D->confidenceImage.loadFromFile(
              obs3D->confidenceImage.getExternalStorageFileAbsolutePath());
          ASSERT_(loadOk);
        }

        // Range image & 3D points:
        obs3D->load();
        obs3D->rangeImage_forceResetExternalStorage();
        obs3D->points3D_overrideExternalStoredFlag(false);
      }

      return true;
    }

    // This method can be reimplemented to save the modified object to an
    // output stream.
    void OnPostProcess(
        mrpt::obs::CActionCollection::Ptr& actions,
        mrpt::obs::CSensoryFrame::Ptr& SF,
        mrpt::obs::CObservation::Ptr& obs) override
    {
      ASSERT_((actions && SF) || obs);
      if (actions)
        (*outrawlog.out_rawlog) << actions << SF;
      else
        (*outrawlog.out_rawlog) << obs;
    }
  };

  // Process
  // ---------------------------------
  CRawlogProcessor_DeExternalize proc(in_rawlog, cmdline, verbose);
  proc.doProcessRawlog();

  // Dump statistics:
  // ---------------------------------
  VERBOSE_COUT << "Time to process file (sec)        : " << proc.m_timToParse << "\n";
  VERBOSE_COUT << "Entries converted                 : " << proc.entries_converted << "\n";
  VERBOSE_COUT << "Entries skipped (already external): " << proc.entries_skipped << "\n";
}
