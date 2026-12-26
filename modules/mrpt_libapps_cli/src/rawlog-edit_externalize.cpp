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

#include <mrpt/io/lazy_load_path.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationStereoImages.h>

#include <algorithm>
#include <filesystem>
#include <set>
#include <system_error>

#include "rawlog-edit-declarations.h"

using namespace mrpt;
using namespace mrpt::obs;
using namespace mrpt::system;
using namespace mrpt::apps;
using namespace std;
using namespace mrpt::io;

namespace
{
namespace fs = std::filesystem;

// Whether the readers of external files take `name` (not empty) as an
// absolute path (see mrpt::io::lazy_load_absolute_path()):
bool isAbsoluteExternalName(const std::string& name)
{
  return fs::path(name).is_absolute() || name[0] == '/' ||
         (name.size() > 2 && name[1] == ':' && (name[2] == '/' || name[2] == '\\'));
}

// Canonical path of a directory, without a trailing separator:
fs::path canonicalDir(const std::string& dir)
{
  fs::path p = fs::weakly_canonical(fs::path(dir));
  if (!p.has_filename())
  {
    p = p.parent_path();
  }
  return p;
}

// Whether the canonical path `p` is inside the canonical directory `dir`:
bool isInsideDir(const fs::path& dir, const fs::path& p)
{
  const fs::path rel = p.lexically_relative(dir);
  return !rel.empty() && *rel.begin() != "." && *rel.begin() != "..";
}
}  // namespace

// ======================================================================
//		op_externalize
// ======================================================================
DECLARE_OP_FUNCTION(op_externalize)
{
  // A class to do this operation:
  class CRawlogProcessor_Externalize : public CRawlogProcessorOnEachObservation
  {
   protected:
    TOutputRawlogCreator outrawlog;

    string imgFileExtension;
    string inDir;  // Where the external files of the input rawlog are
    string outDir;
    fs::path m_inDirCanonical;
    fs::path m_outDirCanonical;
    bool m_external_txt{false};
    std::set<std::string> m_copiedFiles;  // Normalized names, relative to outDir

    // Copies an already external file of the input rawlog into the output
    // directory, with the same relative name, so the output keeps a valid
    // reference to it. The names come from the input rawlog, which may not be
    // trusted: they must stay inside the images directories.
    // Optional files are only copied if they exist.
    void copyExternalFile(const std::string& storedName, bool optional = false)
    {
      if (storedName.empty() || isAbsoluteExternalName(storedName))
      {
        return;  // Absolute paths remain valid: nothing to copy
      }
      const fs::path name(storedName);
      const bool hasDotDot =
          std::any_of(name.begin(), name.end(), [](const fs::path& part) { return part == ".."; });
      if (hasDotDot || name.has_root_path())
      {
        throw runtime_error(
            "*ABORTING*: The input rawlog references the external file '" + storedName +
            "', which is not a relative path inside its images directory.");
      }

      // The same file may be referenced with different spellings ("a.png", "./a.png"):
      const std::string key = name.lexically_normal().generic_string();
      if (m_copiedFiles.count(key) != 0)
      {
        return;  // Shared by several observations: already copied
      }

      // (Resolving symbolic links too)
      const fs::path src = fs::weakly_canonical(m_inDirCanonical / name);
      const fs::path dst = fs::weakly_canonical(m_outDirCanonical / name);
      if (!isInsideDir(m_inDirCanonical, src) || !isInsideDir(m_outDirCanonical, dst))
      {
        throw runtime_error(
            "*ABORTING*: The external file '" + storedName +
            "', referenced by the input rawlog, resolves to a path outside of the images "
            "directories: '" +
            src.string() + "'.");
      }
      if (!fs::is_regular_file(src))
      {
        if (optional)
        {
          return;
        }
        throw runtime_error(
            "*ABORTING*: Cannot copy the external file '" + src.string() +
            "', referenced by the input rawlog, into the output directory: it does not exist.");
      }
      if (fs::exists(dst))
      {
        throw runtime_error(
            "*ABORTING*: Cannot copy the external file '" + src.string() + "' into '" +
            dst.string() + "': another file with that name already exists.");
      }
      std::error_code ec;
      fs::create_directories(dst.parent_path(), ec);
      if (ec || !fs::copy_file(src, dst, ec) || ec)
      {
        throw runtime_error(
            "*ABORTING*: Cannot copy the external file '" + src.string() + "' into '" +
            dst.string() + "': " + ec.message());
      }
      m_copiedFiles.insert(key);
      entries_copied++;
    }

    // New external files must not replace other output files (copied ones,
    // or those of observations with the same sensor label and timestamp):
    void checkNewOutputFile(const std::string& fileName) const
    {
      const fs::path dst = fs::path(outDir) / fileName;
      if (fs::exists(dst))
      {
        throw runtime_error(
            "*ABORTING*: Cannot save an observation into the external file '" + dst.string() +
            "': another file with that name already exists in the output directory.");
      }
    }

   public:
    size_t entries_converted;
    size_t entries_copied{0};  // Already external
    size_t entries_skipped;    // Nothing to externalize

    CRawlogProcessor_Externalize(
        CCompressedInputStream& in_rawlog, CLI::App& cmdline, bool _verbose) :
        CRawlogProcessorOnEachObservation(in_rawlog, cmdline, _verbose)
    {
      entries_converted = 0;
      entries_skipped = 0;
      getArgValue<string>(cmdline, "image-format", imgFileExtension);
      m_external_txt = isFlagSet(cmdline, "txt-externals");

      mrpt::obs::CObservation3DRangeScan::EXTERNALS_AS_TEXT(m_external_txt);

      // Create the default "/Images" directory.
      const string out_rawlog_basedir = extractFileDirectory(outrawlog.out_rawlog_filename);

      outDir = (out_rawlog_basedir.empty() ? string() : (out_rawlog_basedir + string("/"))) +
               extractFileName(outrawlog.out_rawlog_filename) + string("_Images");
      if (directoryExists(outDir))
        throw runtime_error(
            string("*ABORTING*: Output directory for images already "
                   "exists: ") +
            outDir +
            string("\n. Select a different output path or "
                   "remove the directory."));

      VERBOSE_COUT << "Creating directory: " << outDir << "\n";

      mrpt::system::createDirectory(outDir);
      if (!fileExists(outDir))
        throw runtime_error(string("*ABORTING*: Couldn't create directory: ") + outDir);

      // Add the final /
      outDir += "/";

      // Establish as reference external path base:
      inDir = mrpt::io::getLazyLoadPathBase();
      mrpt::io::setLazyLoadPathBase(outDir);

      m_inDirCanonical = canonicalDir(inDir);
      m_outDirCanonical = canonicalDir(outDir);
    }

    bool processOneObservation(CObservation::Ptr& obs) override
    {
      using namespace std::string_literals;

      const string label_time = mrpt::format(
          "%s_%.09f", mrpt::system::fileNameStripInvalidChars(obs->sensorLabel).c_str(),
          mrpt::Clock::toDouble(obs->timestamp));
      if (IS_CLASS(*obs, CObservationStereoImages))
      {
        CObservationStereoImages::Ptr obsSt =
            std::dynamic_pointer_cast<CObservationStereoImages>(obs);
        // save image to file & convert into external storage:
        if (!obsSt->imageLeft.isExternallyStored())
        {
          const string fileName = "img_"s + label_time + "_left."s + imgFileExtension;
          checkNewOutputFile(fileName);
          bool savedOk = obsSt->imageLeft.saveToFile(outDir + fileName);
          ASSERT_(savedOk);

          obsSt->imageLeft.setExternalStorage(fileName);
          entries_converted++;
        }
        else
        {
          copyExternalFile(obsSt->imageLeft.getExternalStorageFile());
        }

        if (!obsSt->imageRight.isExternallyStored())
        {
          const string fileName = "img_"s + label_time + "_right."s + imgFileExtension;
          checkNewOutputFile(fileName);
          bool savedOk = obsSt->imageRight.saveToFile(outDir + fileName);
          ASSERT_(savedOk);

          obsSt->imageRight.setExternalStorage(fileName);
          entries_converted++;
        }
        else
        {
          copyExternalFile(obsSt->imageRight.getExternalStorageFile());
        }

        // Disparity images are kept as they are, but external ones must be copied too:
        if (obsSt->hasImageDisparity && obsSt->imageDisparity.isExternallyStored())
        {
          copyExternalFile(obsSt->imageDisparity.getExternalStorageFile());
        }
      }
      else if (IS_CLASS(*obs, CObservationImage))
      {
        CObservationImage::Ptr obsIm = std::dynamic_pointer_cast<CObservationImage>(obs);

        if (!obsIm->image.isExternallyStored())
        {
          const string fileName = "img_"s + label_time + "."s + imgFileExtension;
          checkNewOutputFile(fileName);
          bool savedOk = obsIm->image.saveToFile(outDir + fileName);
          ASSERT_(savedOk);

          obsIm->image.setExternalStorage(fileName);
          entries_converted++;
        }
        else
        {
          copyExternalFile(obsIm->image.getExternalStorageFile());
        }
      }
      else if (IS_CLASS(*obs, CObservationPointCloud))
      {
        auto obsPc = std::dynamic_pointer_cast<CObservationPointCloud>(obs);

        if (obsPc->isExternallyStored())
        {
          copyExternalFile(obsPc->getExternalStorageFile());
        }
        else if (obsPc->pointcloud)
        {
          const string fileName = "pc_"s + label_time + (m_external_txt ? ".txt"s : ".bin"s);
          checkNewOutputFile(fileName);
          obsPc->setAsExternalStorage(
              fileName, m_external_txt
                            ? CObservationPointCloud::ExternalStorageFormat::PlainTextFile
                            : CObservationPointCloud::ExternalStorageFormat::MRPT_Serialization);

          obsPc->unload();  // this actually saves the data to disk
          entries_converted++;
        }
        else
          entries_skipped++;
      }
      else if (IS_CLASS(*obs, CObservationRotatingScan))
      {
        auto o = std::dynamic_pointer_cast<CObservationRotatingScan>(obs);

        if (o->isExternallyStored())
        {
          copyExternalFile(o->getExternalStorageFile());
        }
        else if (!o->organizedPoints.empty())
        {
          const string fileName = "scan_"s + label_time + (m_external_txt ? ".txt"s : ".bin"s);
          checkNewOutputFile(fileName);
          o->setAsExternalStorage(
              fileName, m_external_txt
                            ? CObservationRotatingScan::ExternalStorageFormat::PlainTextFile
                            : CObservationRotatingScan::ExternalStorageFormat::MRPT_Serialization);

          o->unload();  // this actually saves the data to disk
          entries_converted++;
        }
        else
          entries_skipped++;
      }
      else if (IS_CLASS(*obs, CObservation3DRangeScan))
      {
        CObservation3DRangeScan::Ptr obs3D =
            std::dynamic_pointer_cast<CObservation3DRangeScan>(obs);

        // save images to file & convert into external storage:
        // Intensity channel:
        if (obs3D->hasIntensityImage && obs3D->intensityImage.isExternallyStored())
        {
          copyExternalFile(obs3D->intensityImage.getExternalStorageFile());
        }
        else if (obs3D->hasIntensityImage)
        {
          const string fileName = "3DCAM_"s + label_time + "_INT."s + imgFileExtension;
          checkNewOutputFile(fileName);
          bool savedOk = obs3D->intensityImage.saveToFile(outDir + fileName);
          ASSERT_(savedOk);

          obs3D->intensityImage.setExternalStorage(fileName);
          entries_converted++;
        }
        else
          entries_skipped++;

        // Confidence channel:
        if (obs3D->hasConfidenceImage && obs3D->confidenceImage.isExternallyStored())
        {
          copyExternalFile(obs3D->confidenceImage.getExternalStorageFile());
        }
        else if (obs3D->hasConfidenceImage)
        {
          const string fileName = "3DCAM_"s + label_time + "_CONF."s + imgFileExtension;
          checkNewOutputFile(fileName);
          bool savedOk = obs3D->confidenceImage.saveToFile(outDir + fileName);
          ASSERT_(savedOk);

          obs3D->confidenceImage.setExternalStorage(fileName);
          entries_converted++;
        }
        else
          entries_skipped++;

        // 3D points:
        if (obs3D->hasPoints3D && obs3D->points3D_isExternallyStored())
        {
          copyExternalFile(obs3D->points3D_getExternalStorageFile());
        }
        else if (obs3D->hasPoints3D)
        {
          // (points3D_convertToExternalStorage() sets the extension from EXTERNALS_AS_TEXT)
          const string fileName =
              "3DCAM_"s + label_time + (m_external_txt ? "_3D.txt"s : "_3D.bin"s);
          checkNewOutputFile(fileName);
          obs3D->points3D_convertToExternalStorage(fileName, outDir);
          entries_converted++;
        }
        else
          entries_skipped++;

        // Range image (one file per layer):
        if (obs3D->hasRangeImage && obs3D->rangeImage_isExternallyStored())
        {
          copyExternalFile(obs3D->rangeImage_getExternalStorageFile(""));
          // Layers are also stored in the rawlog, and older versions did not
          // write their files:
          for (const auto& layer : obs3D->rangeImageOtherLayers)
          {
            copyExternalFile(obs3D->rangeImage_getExternalStorageFile(layer.first), true);
          }
        }
        else if (obs3D->hasRangeImage)
        {
          // (rangeImage_convertToExternalStorage() sets the extension from EXTERNALS_AS_TEXT)
          const string fileName =
              "3DCAM_"s + label_time + (m_external_txt ? "_RANGES.txt"s : "_RANGES.bin"s);
          checkNewOutputFile(fileName);
          for (const auto& layer : obs3D->rangeImageOtherLayers)
          {
            checkNewOutputFile(
                CObservation3DRangeScan::rangeImage_layerFileName(fileName, layer.first));
          }
          obs3D->rangeImage_convertToExternalStorage(fileName, outDir);
          entries_converted++;
        }
        else
          entries_skipped++;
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
  CRawlogProcessor_Externalize proc(in_rawlog, cmdline, verbose);
  proc.doProcessRawlog();

  // Dump statistics:
  // ---------------------------------
  VERBOSE_COUT << "Time to process file (sec)        : " << proc.m_timToParse << "\n";
  VERBOSE_COUT << "Entries converted                 : " << proc.entries_converted << "\n";
  VERBOSE_COUT << "Entries copied (already external) : " << proc.entries_copied << "\n";
  VERBOSE_COUT << "Entries skipped (no data)         : " << proc.entries_skipped << "\n";
}
