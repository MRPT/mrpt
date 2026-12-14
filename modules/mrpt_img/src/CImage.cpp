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

#include <mrpt/core/StackAlloc.h>
#include <mrpt/core/cpu.h>
#include <mrpt/core/get_env.h>
#include <mrpt/core/round.h>
#include <mrpt/img/CImage.h>
#include <mrpt/img/CUndistortMap.h>
#include <mrpt/io/CFileInputStream.h>
#include <mrpt/io/CFileOutputStream.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/io/lazy_load_path.h>
#include <mrpt/io/vector_loadsave.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/math/fourier.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <optional>

#include "CImage.SSEx.h"
#include "CImage_impl.h"
#include "CImage_jpeg.h"

// STB library includes
STB_DISABLE_WARNINGS
#include "stb/stb_image.h"
#include "stb/stb_image_resize2.h"
#include "stb/stb_image_write.h"
STB_RESTORE_WARNINGS

// This must be added to any CSerializable class implementation file.
IMPLEMENTS_SERIALIZABLE(CImage, CSerializable, mrpt::img)

namespace
{
const thread_local bool MRPT_DEBUG_IMG_LAZY_LOAD =
    mrpt::get_env<bool>("MRPT_DEBUG_IMG_LAZY_LOAD", false);

/** Number of channels to ask stb for. CImage has no 2-channel layout, so gray+alpha sources are
 * expanded to RGBA instead of dropping their alpha. */
int stbDesiredChannels(mrpt::img::TImageChannels loadChannels, int sourceChannels)
{
  if (loadChannels == mrpt::img::CH_AS_IS && sourceChannels == 2)
  {
    return 4;
  }
  return static_cast<int>(loadChannels);
}

/** Luminance (Y = 0.299R + 0.587G + 0.114B) of an RGB pixel, in the units of its channels. */
template <typename T>
float luminance(const T* rgb)
{
  return (static_cast<float>(rgb[0]) * 0.299f) + (static_cast<float>(rgb[1]) * 0.587f) +
         (static_cast<float>(rgb[2]) * 0.114f);
}

stbir_pixel_layout mrpt_image_channel_to_stbir_layout(const mrpt::img::TImageChannels channels)
{
  using mrpt::img::TImageChannels;

  switch (channels)
  {
    case TImageChannels::CH_GRAY:
      return STBIR_1CHANNEL;

    case TImageChannels::CH_RGB:
      return STBIR_RGB;

    case TImageChannels::CH_RGBA:
      return STBIR_RGBA;

    default:
      THROW_EXCEPTION("Invalid TImageChannels value");
  };
}

stbir_datatype mrpt_pixel_depth_to_stbir_type(const mrpt::img::PixelDepth depth)
{
  using mrpt::img::PixelDepth;

  switch (depth)
  {
    case PixelDepth::D8U:
      return STBIR_TYPE_UINT8;

    case PixelDepth::D16U:
      return STBIR_TYPE_UINT16;

    default:
      THROW_EXCEPTION("Invalid PixelDepth value");
  };
}

/** stb_image_write callback that appends the encoded bytes to a
 * std::vector<uint8_t>, used by CImage::saveToStreamAsJPEG(). */
void stbWriteToVectorCallback(void* context, void* data, int size)
{
  auto* buf = static_cast<std::vector<uint8_t>*>(context);
  const auto* src = static_cast<const uint8_t*>(data);
  buf->insert(buf->end(), src, src + size);
}

/** Reads raw pixel bytes, converting 16-bit pixels from the little-endian stream format. */
void readPixelBuffer(
    mrpt::serialization::CArchive& in,
    uint8_t* data,
    std::size_t numBytes,
    mrpt::img::PixelDepth depth)
{
  if (depth == mrpt::img::PixelDepth::D16U)
  {
    in.ReadBufferFixEndianness(reinterpret_cast<uint16_t*>(data), numBytes / sizeof(uint16_t));
  }
  else
  {
    in.ReadBuffer(data, numBytes);
  }
}

/** Writes raw pixel bytes, storing 16-bit pixels in little-endian order. */
void writePixelBuffer(
    mrpt::serialization::CArchive& out,
    const uint8_t* data,
    std::size_t numBytes,
    mrpt::img::PixelDepth depth)
{
  if (depth == mrpt::img::PixelDepth::D16U)
  {
    out.WriteBufferFixEndianness(
        reinterpret_cast<const uint16_t*>(data), numBytes / sizeof(uint16_t));
  }
  else
  {
    out.WriteBuffer(data, numBytes);
  }
}

}  // namespace

namespace mrpt::img
{

CExceptionExternalImageNotFound::CExceptionExternalImageNotFound(const std::string& s) :
    std::runtime_error(s)
{
}

const std::string& CImage::getImagesPathBase() { return mrpt::io::getLazyLoadPathBase(); }
void CImage::setImagesPathBase(const std::string& path) { mrpt::io::setLazyLoadPathBase(path); }

// Default ctor
CImage::CImage() : m_state(std::make_shared<CImage::Impl>()) {}

// Ctor with size
CImage::CImage(int32_t width, int32_t height, TImageChannels nChannels) : CImage()
{
  resize(width, height, nChannels);
}

void CImage::swap(CImage& o) noexcept { std::swap(m_state, o.m_state); }

void CImage::copyFromForceLoad(const CImage& o)
{
  *this = o;
  forceLoad();
}

CImage::CImage(const CImage& img, copy_type_t copy_type) : CImage()
{
  MRPT_START

  if (copy_type == DEEP_COPY && !img.m_state->empty())
  {
    // deep copy
    m_state->deep_copy(*img.m_state);
  }
  else
  {
    // shallow copy
    m_state = img.m_state;
  }
  MRPT_END
}

void CImage::resize(int32_t width, int32_t height, TImageChannels nChannels, PixelDepth depth)
{
  MRPT_START

  // If we're resizing to exactly the current size, do nothing:
  if (m_state->width == width && m_state->height == height && m_state->channels == nChannels &&
      m_state->depth == depth)
  {
    return;
  }

  m_state->clear();
  m_state->width = width;
  m_state->height = height;
  m_state->channels = nChannels;
  m_state->depth = depth;

  const auto num_bytes = m_state->image_buffer_size_bytes();
  m_state->image_data = reinterpret_cast<uint8_t*>(std::malloc(num_bytes));  // NOLINT

  if (m_state->image_data == nullptr)
  {
    THROW_EXCEPTION("Failed to allocate image memory");
  }

  MRPT_END
}

PixelDepth CImage::getPixelDepth() const
{
  MRPT_START
  makeSureImageIsLoaded();
  return m_state->depth;
  MRPT_END
}

mrpt::img::CImage CImage::LoadFromFile(const std::string& fileName, TImageChannels loadChannels)
{
  CImage im;
  bool ok = im.loadFromFile(fileName, loadChannels);
  if (!ok)
  {
    THROW_EXCEPTION_FMT("Error loading image from '%s'", fileName.c_str());
  }
  return im;
}

bool CImage::loadFromFile(const std::string& fileName, TImageChannels loadChannels)
{
  MRPT_START

  m_state->clear();

  // Same decoder as for in-memory buffers, so both keep the source pixel depth:
  const auto fileData = mrpt::io::loadBinaryFile(fileName);
  const bool ok =
      fileData && loadFromEncodedBuffer(fileData->data(), fileData->size(), loadChannels);

  if (!ok && MRPT_DEBUG_IMG_LAZY_LOAD)
  {
    const char* reason = fileData ? stbi_failure_reason() : "cannot read the file";
    std::cerr << "[CImage::loadFromFile] Failed to load: " << fileName
              << " Reason: " << (reason != nullptr ? reason : "unknown") << "\n";
  }
  return ok;
  MRPT_END
}

void CImage::loadFromStreamAsJPEG(mrpt::io::CStream& in)
{
  MRPT_START

  // Read all available data from the stream
  std::vector<uint8_t> buf;
  {
    const size_t block = 4096;
    uint8_t tmp[block];
    size_t nRead;
    while ((nRead = in.Read(tmp, block)) > 0) buf.insert(buf.end(), tmp, tmp + nRead);
  }

  ASSERT_(!buf.empty());

  // Always 8-bit output, as documented.
  if (!loadFromEncodedBuffer(buf.data(), buf.size(), CH_AS_IS, PixelDepth::D8U))
  {
    THROW_EXCEPTION_FMT("loadFromStreamAsJPEG: stbi decode failed: %s", stbi_failure_reason());
  }

  MRPT_END
}

bool CImage::loadFromEncodedBuffer(
    const uint8_t* data,
    std::size_t length,
    TImageChannels loadChannels,
    std::optional<PixelDepth> loadDepth)
{
  MRPT_START

  m_state->clear();

  if (data == nullptr || length == 0 ||
      length > static_cast<std::size_t>(std::numeric_limits<int>::max()))
  {
    return false;
  }
  const auto len = static_cast<int>(length);

  int width = 0;
  int height = 0;
  int original_channels = 0;
  if (stbi_info_from_memory(data, len, &width, &height, &original_channels) == 0)
  {
    return false;
  }
  const int desired_channels = stbDesiredChannels(loadChannels, original_channels);
  const bool is16bit =
      loadDepth ? (*loadDepth == PixelDepth::D16U) : (stbi_is_16_bit_from_memory(data, len) != 0);

  void* pixels = nullptr;
  if (is16bit)
  {
    pixels =
        stbi_load_16_from_memory(data, len, &width, &height, &original_channels, desired_channels);
  }
  else
  {
    pixels = internal::load_8bit_from_memory(
        data, len, &width, &height, &original_channels, desired_channels);
  }
  if (pixels == nullptr)
  {
    return false;
  }

  m_state->width = width;
  m_state->height = height;
  m_state->depth = is16bit ? PixelDepth::D16U : PixelDepth::D8U;
  m_state->channels =
      static_cast<TImageChannels>(desired_channels != 0 ? desired_channels : original_channels);
  m_state->image_data = static_cast<uint8_t*>(pixels);
  return true;

  MRPT_END
}

CImage CImage::toPixelDepth(PixelDepth depth) const
{
  MRPT_START
  makeSureImageIsLoaded();

  if (m_state->depth == depth)
  {
    return *this;  // shallow copy
  }
  ASSERT_(depth == PixelDepth::D8U || depth == PixelDepth::D16U);

  CImage ret;
  ret.resize(m_state->width, m_state->height, m_state->channels, depth);

  const auto n = static_cast<size_t>(m_state->width) * static_cast<size_t>(m_state->channels);
  for (int32_t y = 0; y < m_state->height; y++)
  {
    if (depth == PixelDepth::D8U)
    {
      // Keep the high byte, as stb_image does when decoding 16-bit files to 8 bits:
      const auto* src = ptrLine<uint16_t>(y);
      auto* dst = ret.ptrLine<uint8_t>(y);
      for (size_t i = 0; i < n; i++)
      {
        dst[i] = static_cast<uint8_t>(src[i] >> 8);
      }
    }
    else
    {
      // Map 255 to 65535:
      const auto* src = ptrLine<uint8_t>(y);
      auto* dst = ret.ptrLine<uint16_t>(y);
      for (size_t i = 0; i < n; i++)
      {
        dst[i] = static_cast<uint16_t>(src[i] * 257);
      }
    }
  }
  return ret;
  MRPT_END
}

void CImage::saveToStreamAsJPEG(mrpt::io::CStream& out, int jpeg_quality) const
{
  MRPT_START
  // The encoder only writes 8-bit pixels:
  const CImage img = toPixelDepth(PixelDepth::D8U);
  const auto& st = *img.m_state;
  ASSERT_(!st.empty());

  const int w = static_cast<int>(st.width);
  const int h = static_cast<int>(st.height);
  const int comp = static_cast<int>(st.channels);

  std::vector<uint8_t> jpegBuf;
  const int ok = stbi_write_jpg_to_func(
      &stbWriteToVectorCallback, &jpegBuf, w, h, comp, st.image_data, jpeg_quality);

  if (ok == 0 || jpegBuf.empty())
  {
    THROW_EXCEPTION_FMT("saveToStreamAsJPEG: JPEG encoding failed: %s", stbi_failure_reason());
  }

  out.Write(jpegBuf.data(), jpegBuf.size());

  MRPT_END
}

bool CImage::saveToFile(const std::string& fileName, int jpeg_quality) const
{
  MRPT_START
  // The encoders only write 8-bit pixels:
  const CImage img = toPixelDepth(PixelDepth::D8U);
  const auto& st = *img.m_state;
  ASSERT_(!st.empty());

  const auto ext = mrpt::system::lowerCase(mrpt::system::extractFileExtension(fileName));

  const int w = static_cast<int>(st.width);
  const int h = static_cast<int>(st.height);
  const int comp = static_cast<int>(st.channels);
  const int stride = static_cast<int>(st.row_stride_in_bytes());

  if (ext == "jpg" || ext == "jpeg")
  {
    return 0 != stbi_write_jpg(fileName.c_str(), w, h, comp, st.image_data, jpeg_quality);
  }
  if (ext == "png")
  {
    return 0 != stbi_write_png(fileName.c_str(), w, h, comp, st.image_data, stride);
  }
  if (ext == "bmp")
  {
    return 0 != stbi_write_bmp(fileName.c_str(), w, h, comp, st.image_data);
  }
  if (ext == "tga")
  {
    return 0 != stbi_write_tga(fileName.c_str(), w, h, comp, st.image_data);
  }

  // Unsupported extension: report as a plain failure, consistent with the
  // documented "false on any error" contract (and with loadFromFile()).
  return false;

  MRPT_END
}

void CImage::loadFromMemoryBuffer(
    int32_t width,
    int32_t height,
    TImageChannels color_channels,
    uint8_t* rawpixels,
    bool swapRedBlue)
{
  MRPT_START

  resize(width, height, color_channels);

  // const auto bytes_per_row = m_state->row_stride_in_bytes();

  if (color_channels >= 3 && swapRedBlue)
  {
    // Do copy & swap at once (RGB <-> BGR):
    uint8_t* ptr_src = rawpixels;
    auto* ptr_dest = m_state->image_data;

    for (int32_t h = 0; h < height; h++)
    {
      for (int32_t w = 0; w < width; w++)
      {
        const uint8_t t0 = ptr_src[0];
        const uint8_t t1 = ptr_src[1];
        const uint8_t t2 = ptr_src[2];
        ptr_dest[0] = t2;  // Swap R and B
        ptr_dest[1] = t1;
        ptr_dest[2] = t0;

        if (color_channels == 4)
        {
          ptr_dest[3] = ptr_src[3];  // Alpha channel
          ptr_src += 4;
          ptr_dest += 4;
        }
        else
        {
          ptr_src += 3;
          ptr_dest += 3;
        }
      }
    }
  }
  else
  {
    // Direct copy:
    std::memcpy(m_state->image_data, rawpixels, m_state->image_buffer_size_bytes());
  }

  MRPT_END
}

uint8_t* CImage::internal_get(int32_t col, int32_t row, int8_t channel)
{
  makeSureImageIsLoaded();
  return m_state->image_data + (m_state->row_stride_in_bytes() * static_cast<std::size_t>(row)) +
         (m_state->pixel_size_in_bytes() * static_cast<std::size_t>(col)) +
         (static_cast<std::size_t>(channel) * static_cast<std::size_t>(m_state->depth));
}

const uint8_t* CImage::internal_get(int32_t col, int32_t row, int8_t channel) const
{
  makeSureImageIsLoaded();
  return m_state->image_data + (m_state->row_stride_in_bytes() * static_cast<std::size_t>(row)) +
         (m_state->pixel_size_in_bytes() * static_cast<std::size_t>(col)) +
         (static_cast<std::size_t>(channel) * static_cast<std::size_t>(m_state->depth));
}

uint8_t CImage::serializeGetVersion() const
{
  // v11 adds the channel count and pixel depth of color images. Plain 8-bit
  // RGB images keep v10, readable by older versions too.
  const bool extendedColor = !m_state->imgIsExternalStorage && !m_state->empty() &&
                             m_state->channels >= CH_RGB &&
                             (m_state->channels != CH_RGB || m_state->depth != PixelDepth::D8U);
  return extendedColor ? 11 : 10;
}

void CImage::serializeTo(mrpt::serialization::CArchive& out) const
{
  ASSERT_(m_state);

  // External storage mode?
  out << m_state->imgIsExternalStorage;

  if (m_state->imgIsExternalStorage)
  {
    out << m_state->externalFile;
    return;
  }

  // Write image properties
  const bool hasColor = m_state->empty() ? false : isColor();
  out << hasColor;

  const int32_t width = m_state->width;
  const int32_t height = m_state->height;
  const auto depth = static_cast<int32_t>(m_state->depth);

  if (!hasColor)
  {
    // GRAYSCALE
    const auto imageSize = static_cast<uint32_t>(m_state->image_buffer_size_bytes());
    out << width << height << imageSize << depth;

    // Raw bytes (no compression for now in v3.0.0)
    if (!m_state->empty())
    {
      writePixelBuffer(
          out, m_state->image_data, m_state->image_buffer_size_bytes(), m_state->depth);
    }
  }
  else
  {
    // COLOR (RGB/RGBA)
    out << width << height;
    if (serializeGetVersion() >= 11)
    {
      out.WriteAs<uint8_t>(static_cast<uint8_t>(m_state->channels));
      out.WriteAs<uint8_t>(static_cast<uint8_t>(m_state->depth));
    }

    // Raw bytes
    if (!m_state->empty())
    {
      writePixelBuffer(
          out, m_state->image_data, m_state->image_buffer_size_bytes(), m_state->depth);
    }
  }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void CImage::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  clear();

  switch (version)
  {
    case 10:  // MRPT 3.0.0 format
    case 11:  // v11: color images with their channel count and pixel depth
    {
      in >> m_state->imgIsExternalStorage;

      if (m_state->imgIsExternalStorage)
      {
        in >> m_state->externalFile;
      }
      else
      {
        bool hasColor = false;
        in >> hasColor;

        if (!hasColor)
        {
          // GRAYSCALE
          int32_t width = 0;
          int32_t height = 0;
          uint32_t imageSize = 0;
          int32_t depth_int = 0;

          in >> width >> height >> imageSize >> depth_int;

          const auto depth = static_cast<PixelDepth>(depth_int);
          resize(width, height, CH_GRAY, depth);

          ASSERT_EQUAL_(imageSize, static_cast<uint32_t>(m_state->image_buffer_size_bytes()));

          if (imageSize > 0)
          {
            readPixelBuffer(in, m_state->image_data, imageSize, depth);
          }
        }
        else
        {
          // COLOR
          int32_t width = 0;
          int32_t height = 0;
          in >> width >> height;

          // v10 color images were always 8-bit RGB:
          TImageChannels channels = CH_RGB;
          PixelDepth depth = PixelDepth::D8U;
          if (version >= 11)
          {
            channels = static_cast<TImageChannels>(in.ReadAs<uint8_t>());
            depth = static_cast<PixelDepth>(in.ReadAs<uint8_t>());
            ASSERT_(channels == CH_RGB || channels == CH_RGBA);
            ASSERT_(depth == PixelDepth::D8U || depth == PixelDepth::D16U);
          }
          resize(width, height, channels, depth);

          const auto imageSize = m_state->image_buffer_size_bytes();
          if (imageSize > 0)
          {
            readPixelBuffer(in, m_state->image_data, imageSize, depth);
          }
        }
      }
    }
    break;

    // ===================================================================
    // Backward compatibility: MRPT 2.x serialization formats (versions
    // 0-9 and 100). These were originally OpenCV-based. We reimplement
    // deserialization here using stb_image for JPEG decoding and manual
    // BGR→RGB conversion for raw color data.
    // ===================================================================
    case 100:  // Saved from an MRPT 2.x build without OpenCV
    {
      in >> m_state->imgIsExternalStorage;
      if (m_state->imgIsExternalStorage)
      {
        in >> m_state->externalFile;
      }
      // else: no image data was serialized in this case
    }
    break;

    case 0:
    {
      // v0: raw image data with explicit dimensions
      uint32_t width, height, nChannels, imgLength;  // NOLINT
      uint8_t originTopLeft = 0;

      in >> width >> height >> nChannels >> originTopLeft >> imgLength;

      if (nChannels == 1)
      {
        resize(width, height, CH_GRAY);
        ASSERT_EQUAL_(imgLength, static_cast<uint32_t>(m_state->image_buffer_size_bytes()));
        if (imgLength > 0)
        {
          in.ReadBuffer(m_state->image_data, imgLength);
        }
      }
      else
      {
        // v0 stored BGR (OpenCV convention). Read into temp, then
        // convert BGR→RGB.
        std::vector<uint8_t> buf(imgLength);
        if (imgLength > 0)
        {
          in.ReadBuffer(buf.data(), imgLength);
        }

        resize(width, height, nChannels >= 4 ? CH_RGBA : CH_RGB);
        ASSERT_GE_(static_cast<size_t>(imgLength), m_state->image_buffer_size_bytes());

        // Swap R and B channels
        loadFromMemoryBuffer(
            static_cast<int32_t>(width), static_cast<int32_t>(height),
            nChannels >= 4 ? CH_RGBA : CH_RGB, buf.data(), true /* swapRedBlue: BGR→RGB */);
      }
    }
    break;

    case 1:
    {
      // v1: entire image as JPEG blob
      uint32_t nBytes = 0;
      in >> nBytes;
      std::vector<uint8_t> buf(nBytes);
      in.ReadBuffer(buf.data(), nBytes);

      // Decode JPEG (libjpeg-turbo if available, otherwise stb_image)
      int w = 0, h = 0, channels = 0;  // NOLINT
      unsigned char* decoded = internal::load_8bit_from_memory(
          buf.data(), static_cast<int>(nBytes), &w, &h, &channels, 0);

      if (decoded == nullptr)
      {
        THROW_EXCEPTION("Error decoding JPEG from legacy v1 CImage serialization");
      }
      if (channels == 2)
      {
        // Gray + alpha (the decoder also takes e.g. PNG): keep the gray values
        for (size_t i = 0; i < static_cast<size_t>(w) * static_cast<size_t>(h); i++)
        {
          decoded[i] = decoded[2 * i];
        }
        channels = 1;
      }

      resize(w, h, channels == 1 ? CH_GRAY : (channels >= 4 ? CH_RGBA : CH_RGB));
      std::memcpy(m_state->image_data, decoded, m_state->image_buffer_size_bytes());
      stbi_image_free(decoded);
    }
    break;

    case 2:
    case 3:
    case 4:
    case 5:
    case 6:
    case 7:
    case 8:
    case 9:
    {
      // v6+: external storage flag
      if (version >= 6)
      {
        in >> m_state->imgIsExternalStorage;
      }
      else
      {
        m_state->imgIsExternalStorage = false;
      }

      if (m_state->imgIsExternalStorage)
      {
        in >> m_state->externalFile;
      }
      else
      {
        // v2+: Color→JPEG, GrayScale→raw bytes
        uint8_t hasColor = 0;
        in >> hasColor;

        if (!hasColor)
        {
          // GRAYSCALE
          int32_t width, height, origin, imageSize;  // NOLINT
          in >> width >> height >> origin >> imageSize;

          PixelDepth depth = PixelDepth::D8U;
          if (version >= 9)
          {
            int32_t tempdepth = 0;
            in >> tempdepth;
            // 0 is not a valid PixelDepth (D8U=1, D16U=2): files written by
            // pre-release MRPT 3.x snapshots serialized this field 0-based,
            // so a literal 0 here means "D8U", not "zero bytes per pixel".
            depth = tempdepth == 0 ? PixelDepth::D8U : static_cast<PixelDepth>(tempdepth);
          }

          resize(static_cast<uint32_t>(width), static_cast<uint32_t>(height), CH_GRAY, depth);

          ASSERT_EQUAL_(
              static_cast<uint32_t>(imageSize),
              static_cast<uint32_t>(m_state->image_buffer_size_bytes()));

          if (version == 2)
          {
            // v2: raw bytes directly
            if (imageSize > 0)
            {
              in.ReadBuffer(m_state->image_data, imageSize);
            }
          }
          else
          {
            // v3+: possible ZIP compression
            bool imageIsZIP = true;

            // v4: skip zip if image size <= 16Kb
            if (version == 4 && imageSize <= 16 * 1024)
            {
              imageIsZIP = false;
            }

            // v5+: stored in stream
            if (version >= 5)
            {
              in >> imageIsZIP;
            }

            if (imageIsZIP)
            {
              uint32_t zipDataLen = 0;
              in >> zipDataLen;

              // We must consume the zip data from the stream even
              // though we can't decompress it, to keep the archive
              // position correct.
              std::vector<uint8_t> zipBuf(zipDataLen);
              in.ReadBuffer(zipBuf.data(), zipDataLen);

              THROW_EXCEPTION(
                  "ZIP-compressed grayscale images from MRPT 2.x "
                  "serialization cannot be deserialized in MRPT 3.x. "
                  "Please re-save the data using MRPT 2.x without "
                  "ZIP compression first.");
            }

            // Raw bytes
            if (imageSize > 0)
            {
              readPixelBuffer(in, m_state->image_data, static_cast<std::size_t>(imageSize), depth);
            }
          }
        }
        else
        {
          // COLOR IMAGE
          bool loadJPEG = true;

          int32_t width = 0, height = 0;  // NOLINT

          if (version >= 7)
          {
            in >> width >> height;

            if (width >= 1 && height >= 1)
            {
              loadJPEG = true;
            }
            else
            {
              loadJPEG = false;

              if (width < 0 && height < 0)
              {
                // v8: raw BGR image (negative dims signal this)
                const int32_t real_w = -width;
                const int32_t real_h = -height;

                // Read raw BGR data, then convert to RGB
                const size_t bytes_per_row = static_cast<size_t>(real_w) * 3;
                const size_t total_bytes = bytes_per_row * static_cast<size_t>(real_h);
                std::vector<uint8_t> bgrBuf(total_bytes);

                for (int32_t y = 0; y < real_h; y++)
                {
                  const size_t nRead =
                      in.ReadBuffer(bgrBuf.data() + y * bytes_per_row, bytes_per_row);
                  if (nRead != bytes_per_row)
                  {
                    THROW_EXCEPTION(
                        "Error: Truncated data stream while parsing "
                        "raw color image from legacy format");
                  }
                }

                // Load with BGR→RGB swap
                loadFromMemoryBuffer(real_w, real_h, CH_RGB, bgrBuf.data(), true /* swapRedBlue */);
              }
              else
              {
                // 0xN or Nx0 image: just create an empty image
                resize(std::max(width, 0), std::max(height, 0), CH_RGB);
              }
            }
          }

          // COLOR IMAGE: JPEG
          if (loadJPEG)
          {
            uint32_t nBytes = 0;
            in >> nBytes;

            std::vector<uint8_t> buf(nBytes);
            in.ReadBuffer(buf.data(), nBytes);

            // Decode JPEG (replaces OpenCV's loadFromStreamAsJPEG). Both
            // libjpeg-turbo and stb_image output RGB, so no BGR→RGB
            // conversion needed.
            int dec_w = 0, dec_h = 0, dec_channels = 0;  // NOLINT
            // Request 3 channels (RGB) since this was a color image
            unsigned char* decoded = internal::load_8bit_from_memory(
                buf.data(), static_cast<int>(nBytes), &dec_w, &dec_h, &dec_channels, 3);

            if (decoded == nullptr)
            {
              THROW_EXCEPTION_FMT(
                  "Error decoding JPEG from legacy v%u CImage "
                  "serialization. stbi error: %s",
                  static_cast<unsigned>(version), stbi_failure_reason());
            }

            resize(dec_w, dec_h, CH_RGB);
            std::memcpy(m_state->image_data, decoded, m_state->image_buffer_size_bytes());
            stbi_image_free(decoded);
          }
        }
      }
    }
    break;

    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

TImageSize CImage::getSize() const
{
  if (this->isEmpty())
  {
    return {0, 0};
  }

  makeSureImageIsLoaded();
  return {static_cast<int>(m_state->width), static_cast<int>(m_state->height)};
}

int32_t CImage::getWidth() const
{
  makeSureImageIsLoaded();
  return m_state->width;
}

std::string CImage::getChannelsOrder() const
{
  makeSureImageIsLoaded();

  const auto chCount = m_state->channels;
  ASSERT_GE_(chCount, 1);
  ASSERT_LE_(chCount, 4);

  const std::array<const char*, 4> orderNames = {"GRAY", "", "RGB", "RGBA"};
  return {orderNames.at(chCount - 1)};
}

size_t CImage::getRowStride() const
{
  makeSureImageIsLoaded();
  return m_state->row_stride_in_bytes();
}

int32_t CImage::getHeight() const
{
  makeSureImageIsLoaded();
  return m_state->height;
}

bool CImage::isColor() const
{
  makeSureImageIsLoaded();
  return m_state->channels >= 3;
}

TImageChannels CImage::channels() const
{
  makeSureImageIsLoaded();
  return m_state->channels;
}

bool CImage::isEmpty() const { return !m_state->imgIsExternalStorage && m_state->empty(); }

float CImage::getAsFloat(const TPixelCoord& pt, int8_t channel) const
{
  makeSureImageIsLoaded();
  ASSERT_(pt.x >= 0 && pt.x < m_state->width && pt.y >= 0 && pt.y < m_state->height);
  if (m_state->depth == PixelDepth::D16U)
  {
    return static_cast<float>(at<uint16_t>(pt.x, pt.y, channel)) / 65535.0f;
  }
  return static_cast<float>(at<uint8_t>(pt.x, pt.y, channel)) / 255.0f;
}

float CImage::getAsFloat(const TPixelCoord& pt) const
{
  makeSureImageIsLoaded();
  ASSERT_(pt.x >= 0 && pt.x < m_state->width && pt.y >= 0 && pt.y < m_state->height);

  const bool color = isColor();
  const auto gray = [color](const auto* pixel, float maxValue)
  { return (color ? luminance(pixel) : static_cast<float>(pixel[0])) / maxValue; };

  if (m_state->depth == PixelDepth::D16U)
  {
    return gray(ptr<uint16_t>(pt.x, pt.y, 0), 65535.0f);
  }
  return gray(ptr<uint8_t>(pt.x, pt.y, 0), 255.0f);
}

CImage CImage::grayscale() const
{
  CImage ret;
  grayscale(ret);
  return ret;
}

bool CImage::grayscale(CImage& ret) const
{
  makeSureImageIsLoaded();

  if (m_state->channels == 1)
  {
    ret = *this;  // shallow copy
    return true;
  }

  // In-place operation is allowed (ret==*this), but resize() below frees the
  // source buffer, so keep the input alive in that case:
  CImage srcHolder;
  const Impl* srcState = m_state.get();
  if (ret.m_state == m_state)
  {
    srcHolder = this->makeDeepCopy();
    srcState = srcHolder.m_state.get();
  }

  const int32_t w = srcState->width;
  const int32_t h = srcState->height;
  const auto nChannels = srcState->channels;

  ret.resize(w, h, CH_GRAY, srcState->depth);

  const auto* src = srcState->image_data;
  auto* dst = ret.m_state->image_data;

  // Number of leading columns handled by the SIMD kernel, if any:
  int32_t simdCols = 0;

#if MRPT_ARCH_INTEL_COMPATIBLE
  // The kernel works on whole blocks of 16 pixels and requires both row strides
  // to be a multiple of 16 bytes, which for packed rows means width % 16 == 0:
  if (nChannels == 3 && srcState->depth == PixelDepth::D8U && w > 0 && (w % 16) == 0 &&
      mrpt::cpu::supports(mrpt::cpu::feature::SSSE3))
  {
    image_SSSE3_rgb_to_gray_8u(
        src, dst, w, h, srcState->row_stride_in_bytes(), ret.m_state->row_stride_in_bytes());
    simdCols = w;
  }
#endif

  // Remaining columns, with 8 or 16-bit channels:
  const auto convertRows = [&](auto channelType)
  {
    using T = decltype(channelType);
    for (int32_t y = 0; y < h; y++)
    {
      const auto* srcBytes = src + (static_cast<size_t>(y) * srcState->row_stride_in_bytes());
      auto* dstBytes = dst + (static_cast<size_t>(y) * ret.m_state->row_stride_in_bytes());
      const auto* srcRow = reinterpret_cast<const T*>(srcBytes) +  // NOLINT
                           (static_cast<size_t>(simdCols) * nChannels);
      auto* dstRow = reinterpret_cast<T*>(dstBytes) + simdCols;  // NOLINT

      for (int32_t x = simdCols; x < w; x++)
      {
        *dstRow = static_cast<T>(luminance(srcRow));
        srcRow += nChannels;
        dstRow++;
      }
    }
  };

  if (srcState->depth == PixelDepth::D16U)
  {
    convertRows(uint16_t{});
  }
  else
  {
    convertRows(uint8_t{});
  }

  return simdCols != 0;
}

void CImage::scaleImage(
    CImage& out_img, int32_t width, int32_t height, TInterpolationMethod interp) const
{
  MRPT_START
  makeSureImageIsLoaded();

  // Check if already the right size
  if (m_state->width == width && m_state->height == height)
  {
    if (&out_img != this)
    {
      out_img = *this;
    }
    return;
  }

  // Prepare output image
  out_img.resize(width, height, m_state->channels, m_state->depth);

  // Map interpolation method to stbir
  stbir_filter filter = STBIR_FILTER_DEFAULT;
  switch (interp)
  {
    case IMG_INTERP_NN:
      filter = STBIR_FILTER_BOX;
      break;
    case IMG_INTERP_LINEAR:
      filter = STBIR_FILTER_TRIANGLE;
      break;
    case IMG_INTERP_CUBIC:
      filter = STBIR_FILTER_CUBICBSPLINE;
      break;
    case IMG_INTERP_AREA:
      filter = STBIR_FILTER_BOX;
      break;
    default:
      filter = STBIR_FILTER_DEFAULT;
  }

  const auto filterEdge = STBIR_EDGE_CLAMP;

  // Perform resize using stbir
  stbir_resize(
      m_state->image_data, m_state->width, m_state->height,
      static_cast<int>(m_state->row_stride_in_bytes()), out_img.m_state->image_data, width, height,
      static_cast<int>(out_img.m_state->row_stride_in_bytes()),
      mrpt_image_channel_to_stbir_layout(m_state->channels),
      mrpt_pixel_depth_to_stbir_type(m_state->depth), filterEdge, filter);

  MRPT_END
}

bool CImage::scaleHalf(CImage& out_image, TInterpolationMethod interp) const
{
  MRPT_START
  makeSureImageIsLoaded();

#if MRPT_ARCH_INTEL_COMPATIBLE
  // The SIMD kernels read the source while writing the target, so they cannot
  // run in-place:
  if (m_state->depth == PixelDepth::D8U && out_image.m_state != m_state)
  {
    const int32_t w = m_state->width;
    const int32_t h = m_state->height;
    const auto nChannels = m_state->channels;

    const auto runKernel = [&](auto* kernel)
    {
      out_image.resize(w / 2, h / 2, nChannels, PixelDepth::D8U);
      kernel(
          m_state->image_data, out_image.m_state->image_data, w, h, m_state->row_stride_in_bytes(),
          out_image.m_state->row_stride_in_bytes());
    };

    if (nChannels == 3 && interp == IMG_INTERP_NN && mrpt::cpu::supports(mrpt::cpu::feature::SSSE3))
    {
      runKernel(&image_SSSE3_scale_half_3c8u);
      return true;
    }
    if (nChannels == 1 && mrpt::cpu::supports(mrpt::cpu::feature::SSE2))
    {
      if (interp == IMG_INTERP_NN)
      {
        runKernel(&image_SSE2_scale_half_1c8u);
        return true;
      }
      if (interp == IMG_INTERP_LINEAR)
      {
        runKernel(&image_SSE2_scale_half_smooth_1c8u);
        return true;
      }
    }
  }
#endif

  scaleImage(out_image, m_state->width / 2, m_state->height / 2, interp);
  return false;  // Portable (stb-based) path
  MRPT_END
}

void CImage::scaleDouble(CImage& out_image, TInterpolationMethod interp) const
{
  scaleImage(out_image, m_state->width * 2, m_state->height * 2, interp);
}

void CImage::setPixelGray(const TPixelCoord& pt, const uint8_t& grayLevel)
{
  makeSureImageIsLoaded();
  if (pt.x < 0 || pt.y < 0 || pt.y >= m_state->height || pt.x >= m_state->width)
  {
    return;  // Out of bounds
  }
  ASSERT_(!isColor());
  ASSERT_(getPixelDepth() == PixelDepth::D8U);

  at<uint8_t>(pt.x, pt.y, 0) = grayLevel;
}

void CImage::setPixel(const TPixelCoord& pt, const mrpt::img::TColor& color)
{
  makeSureImageIsLoaded();

  if (pt.x < 0 || pt.y < 0 || pt.y >= m_state->height || pt.x >= m_state->width)
  {
    return;  // Out of bounds
  }

  if (m_state->channels == 1)
  {
    // Grayscale: just use the B channel
    at<uint8_t>(pt.x, pt.y, 0) = color.B;
  }
  else if (m_state->channels == 3)
  {
    // RGB
    auto* pixel = ptr<uint8_t>(pt.x, pt.y, 0);
    pixel[0] = color.R;
    pixel[1] = color.G;
    pixel[2] = color.B;
  }
  else if (m_state->channels == 4)
  {
    // RGBA
    auto* pixel = ptr<uint8_t>(pt.x, pt.y, 0);
    pixel[0] = color.R;
    pixel[1] = color.G;
    pixel[2] = color.B;
    pixel[3] = color.A;
  }
}

void CImage::filledRectangle(
    const TPixelCoord& pt0, const TPixelCoord& pt1, const mrpt::img::TColor color)
{
  makeSureImageIsLoaded();
  CCanvas::filledRectangle(pt0, pt1, color);
}

void CImage::drawImage(const TPixelCoord& pt, const mrpt::img::CImage& img)
{
  makeSureImageIsLoaded();
  img.makeSureImageIsLoaded();

  const int dst_x = pt.x;
  const int dst_y = pt.y;
  const int src_w = img.getWidth();
  const int src_h = img.getHeight();

  // Clip to destination bounds
  for (int y = 0; y < src_h; y++)
  {
    const int dst_row = dst_y + y;
    if (dst_row < 0 || dst_row >= m_state->height)
    {
      continue;
    }

    for (int x = 0; x < src_w; x++)
    {
      const int dst_col = dst_x + x;
      if (dst_col < 0 || dst_col >= m_state->width)
      {
        continue;
      }

      // Copy pixel
      if (m_state->channels == img.m_state->channels)
      {
        std::memcpy(
            ptr<uint8_t>(dst_col, dst_row, 0), img.ptr<uint8_t>(x, y, 0),
            m_state->pixel_size_in_bytes());
      }
      else
      {
        // Channel conversion: grayscale <-> RGB/RGBA
        const int src_ch = static_cast<int>(img.m_state->channels);
        const int dst_ch = static_cast<int>(m_state->channels);

        if (src_ch == 1 && dst_ch >= 3)
        {
          // Grayscale src -> RGB/RGBA dst: replicate gray to R,G,B
          const uint8_t gray = *img.ptr<uint8_t>(x, y, 0);
          *ptr<uint8_t>(dst_col, dst_row, 0) = gray;
          *ptr<uint8_t>(dst_col, dst_row, 1) = gray;
          *ptr<uint8_t>(dst_col, dst_row, 2) = gray;
          if (dst_ch == 4)
          {
            *ptr<uint8_t>(dst_col, dst_row, 3) = 255;
          }
        }
        else if (src_ch >= 3 && dst_ch == 1)
        {
          // RGB/RGBA src -> grayscale dst: luminance
          const uint8_t r = *img.ptr<uint8_t>(x, y, 0);
          const uint8_t g = *img.ptr<uint8_t>(x, y, 1);
          const uint8_t b = *img.ptr<uint8_t>(x, y, 2);
          *ptr<uint8_t>(dst_col, dst_row, 0) =
              static_cast<uint8_t>(0.299f * r + 0.587f * g + 0.114f * b);
        }
        else
        {
          THROW_EXCEPTION_FMT("drawImage: unsupported channel conversion %d -> %d", src_ch, dst_ch);
        }
      }
    }
  }
}

void CImage::extract_patch(
    CImage& patch, const TPixelCoord& top_left_corner, const TImageSize& patch_size) const
{
  makeSureImageIsLoaded();

  patch.resize(patch_size.x, patch_size.y, m_state->channels, m_state->depth);

  const int x0 = top_left_corner.x;
  const int y0 = top_left_corner.y;

  for (int y = 0; y < patch_size.y; y++)
  {
    if (y0 + y >= m_state->height)
    {
      break;
    }

    std::memcpy(
        patch.ptrLine<uint8_t>(y),
        ptrLine<uint8_t>(y0 + y) + (static_cast<size_t>(x0) * m_state->pixel_size_in_bytes()),
        static_cast<size_t>(patch_size.x) * m_state->pixel_size_in_bytes());
  }
}

void CImage::normalize()
{
  makeSureImageIsLoaded();
  ASSERT_(m_state->depth == PixelDepth::D8U);

  const int w = m_state->width, h = m_state->height;
  const int ch = static_cast<int>(m_state->channels);
  uint8_t* data = m_state->image_data;
  const int total = w * h * ch;

  uint8_t mn = 255, mx = 0;
  for (int i = 0; i < total; i++)
  {
    mn = std::min(mn, data[i]);
    mx = std::max(mx, data[i]);
  }
  if (mx == mn)
  {
    return;
  }  // uniform image, nothing to do

  const float scale = 255.0f / (mx - mn);
  for (int i = 0; i < total; i++)
  {
    data[i] = static_cast<uint8_t>((data[i] - mn) * scale + 0.5f);
  }
}

void CImage::getAsMatrix(
    mrpt::math::CMatrixFloat& outMatrix,
    bool doResize,
    int x_min,
    int y_min,
    int x_max,
    int y_max,
    bool normalize_01) const
{
  MRPT_START
  makeSureImageIsLoaded();

  if (x_max == -1)
  {
    x_max = m_state->width - 1;
  }
  if (y_max == -1)
  {
    y_max = m_state->height - 1;
  }

  ASSERT_(x_min >= 0 && x_min < m_state->width && x_min <= x_max);
  ASSERT_(y_min >= 0 && y_min < m_state->height && y_min <= y_max);

  const int lx = (x_max - x_min + 1);
  const int ly = (y_max - y_min + 1);

  if (doResize || outMatrix.rows() < ly || outMatrix.cols() < lx)
  {
    outMatrix.setSize(ly, lx);
  }

  const bool is_color = isColor();
  const int nCh = static_cast<int>(m_state->channels);
  const bool is16bit = m_state->depth == PixelDepth::D16U;

  // Same output range for any pixel depth: [0,1] or [0,255]
  const float maxValue = is16bit ? 65535.0f : 255.0f;
  const float scale = normalize_01 ? (1.0f / maxValue) : (255.0f / maxValue);

  // Explicit const object: MSVC finds ptr() ambiguous through "this" in generic lambdas.
  const CImage& self = *this;
  const auto fill = [&](auto channelType)
  {
    using T = decltype(channelType);
    for (int y = 0; y < ly; y++)
    {
      const auto* pixels = self.ptr<T>(x_min, y_min + y, 0);
      for (int x = 0; x < lx; x++)
      {
        const float value = is_color ? luminance(pixels) : static_cast<float>(pixels[0]);
        pixels += nCh;
        outMatrix(y, x) = value * scale;
      }
    }
  };

  if (is16bit)
  {
    fill(uint16_t{});
  }
  else
  {
    fill(uint8_t{});
  }

  MRPT_END
}

void CImage::getAsMatrix(
    mrpt::math::CMatrix_u8& outMatrix, bool doResize, int x_min, int y_min, int x_max, int y_max)
    const
{
  MRPT_START
  makeSureImageIsLoaded();

  if (m_state->depth != PixelDepth::D8U)
  {
    toPixelDepth(PixelDepth::D8U).getAsMatrix(outMatrix, doResize, x_min, y_min, x_max, y_max);
    return;
  }

  if (x_max == -1)
  {
    x_max = m_state->width - 1;
  }
  if (y_max == -1)
  {
    y_max = m_state->height - 1;
  }

  ASSERT_(x_min >= 0 && x_min < m_state->width && x_min <= x_max);
  ASSERT_(y_min >= 0 && y_min < m_state->height && y_min <= y_max);

  const int lx = (x_max - x_min + 1);
  const int ly = (y_max - y_min + 1);

  if (doResize || outMatrix.rows() < ly || outMatrix.cols() < lx)
  {
    outMatrix.setSize(ly, lx);
  }

  const bool is_color = isColor();

  for (int y = 0; y < ly; y++)
  {
    const auto* pixels = ptr<uint8_t>(x_min, y_min + y, 0);
    for (int x = 0; x < lx; x++)
    {
      if (is_color)
      {
        // Luminance (integer arithmetic for speed)
        const unsigned int value = (pixels[0] * 299U) + (pixels[1] * 587U) + (pixels[2] * 114U);
        outMatrix(y, x) = static_cast<uint8_t>(value / 1000);
        pixels += m_state->channels;
      }
      else
      {
        outMatrix(y, x) = *pixels++;
      }
    }
  }

  MRPT_END
}

std::tuple<mrpt::math::CMatrixFloat, mrpt::math::CMatrixFloat, mrpt::math::CMatrixFloat>
CImage::getAsRGBMatricesFloat(int x_min, int y_min, int x_max, int y_max) const
{
  MRPT_START

  makeSureImageIsLoaded();  // For delayed loaded images stored externally

  // Set sizes:
  if (x_max == -1)
  {
    x_max = m_state->width - 1;
  }
  if (y_max == -1)
  {
    y_max = m_state->height - 1;
  }

  ASSERT_(x_min >= 0 && x_min < m_state->width && x_min <= x_max);
  ASSERT_(y_min >= 0 && y_min < m_state->height && y_min <= y_max);

  const int lx = (x_max - x_min + 1);
  const int ly = (y_max - y_min + 1);

  mrpt::math::CMatrixFloat R;
  mrpt::math::CMatrixFloat G;
  mrpt::math::CMatrixFloat B;
  R.setSize(ly, lx);
  G.setSize(ly, lx);
  B.setSize(ly, lx);

  const bool is_color = isColor();
  const int nCh = static_cast<int>(m_state->channels);

  // Explicit const object: MSVC finds ptr() ambiguous through "this" in generic lambdas.
  const CImage& self = *this;
  const auto fill = [&](auto channelType, float maxValue)
  {
    using T = decltype(channelType);
    for (int y = 0; y < ly; y++)
    {
      const auto* pixels = self.ptr<T>(x_min, y_min + y, 0);
      for (int x = 0; x < lx; x++)
      {
        R.coeffRef(y, x) = static_cast<float>(pixels[0]) / maxValue;
        G.coeffRef(y, x) = static_cast<float>(pixels[is_color ? 1 : 0]) / maxValue;
        B.coeffRef(y, x) = static_cast<float>(pixels[is_color ? 2 : 0]) / maxValue;
        pixels += nCh;
      }
    }
  };

  if (m_state->depth == PixelDepth::D16U)
  {
    fill(uint16_t{}, 65535.0f);
  }
  else
  {
    fill(uint8_t{}, 255.0f);
  }

  return {R, G, B};
  MRPT_END
}

std::tuple<mrpt::math::CMatrix_u8, mrpt::math::CMatrix_u8, mrpt::math::CMatrix_u8>
CImage::getAsRGBMatricesBytes(int x_min, int y_min, int x_max, int y_max) const
{
  MRPT_START

  makeSureImageIsLoaded();  // For delayed loaded images stored externally

  if (m_state->depth != PixelDepth::D8U)
  {
    return toPixelDepth(PixelDepth::D8U).getAsRGBMatricesBytes(x_min, y_min, x_max, y_max);
  }

  // Set sizes:
  if (x_max == -1)
  {
    x_max = m_state->width - 1;
  }
  if (y_max == -1)
  {
    y_max = m_state->height - 1;
  }

  ASSERT_(x_min >= 0 && x_min < m_state->width && x_min <= x_max);
  ASSERT_(y_min >= 0 && y_min < m_state->height && y_min <= y_max);

  const int lx = (x_max - x_min + 1);
  const int ly = (y_max - y_min + 1);

  mrpt::math::CMatrix_u8 R;
  mrpt::math::CMatrix_u8 G;
  mrpt::math::CMatrix_u8 B;

  R.setSize(ly, lx);
  G.setSize(ly, lx);
  B.setSize(ly, lx);

  const bool is_color = isColor();
  const int nCh = static_cast<int>(m_state->channels);
  for (int y = 0; y < ly; y++)
  {
    const auto* pixels = ptr<uint8_t>(x_min, y_min + y, 0);
    for (int x = 0; x < lx; x++)
    {
      R.coeffRef(y, x) = pixels[0];
      G.coeffRef(y, x) = pixels[is_color ? 1 : 0];
      B.coeffRef(y, x) = pixels[is_color ? 2 : 0];
      pixels += nCh;
    }
  }

  return {R, G, B};

  MRPT_END
}

void CImage::cross_correlation_FFT(
    const CImage& in_img,
    mrpt::math::CMatrixFloat& out_corr,
    std::optional<int32_t> u_search_ini,
    std::optional<int32_t> v_search_ini,
    std::optional<int32_t> u_search_size,
    std::optional<int32_t> v_search_size,
    std::optional<float> biasThisImg,
    std::optional<float> biasInImg) const
{
  MRPT_START

  makeSureImageIsLoaded();  // For delayed loaded images stored externally

  // Set limits:
  const auto u_ini = u_search_ini ? *u_search_ini : 0;
  const auto v_ini = v_search_ini ? *v_search_ini : 0;
  const auto u_size = u_search_size ? *u_search_size : getWidth();
  const auto v_size = v_search_size ? *v_search_size : getHeight();

  const auto u_search_end = u_ini + u_size - 1;
  const auto v_search_end = v_ini + v_size - 1;

  ASSERT_(u_search_end < getWidth());
  ASSERT_(v_search_end < getHeight());

  // Find smallest valid size:
  const auto actual_lx = std::max(u_size, in_img.getWidth());
  const auto actual_ly = std::max(v_size, in_img.getHeight());
  const auto lx = static_cast<size_t>(mrpt::round2up(actual_lx));
  const auto ly = static_cast<size_t>(mrpt::round2up(actual_ly));

  mrpt::math::CMatrixF i1(ly, lx);
  mrpt::math::CMatrixF i2(ly, lx);

  // We fill the images with the bias, such as when we substract the bias
  // later on,
  //  those pixels not really occupied by the image really becomes zero:
  const auto biasImg = biasInImg ? *biasInImg : .0f;
  const auto biasThis = biasThisImg ? *biasThisImg : .0f;
  i1.fill(biasImg);
  i2.fill(biasThis);

  // Get as matrixes, padded with zeros up to power-of-two sizes:
  getAsMatrix(i2, false, u_ini, v_ini, u_ini + u_size - 1, v_ini + v_size - 1);
  in_img.getAsMatrix(i1, false);

  // Remove the bias now:
  i2 -= biasThis;
  i1 -= biasImg;

  // FFT:
  mrpt::math::CMatrixF I1_R, I1_I, I2_R, I2_I, ZEROS(ly, lx);
  mrpt::math::dft2_complex(i1, ZEROS, I1_R, I1_I);
  mrpt::math::dft2_complex(i2, ZEROS, I2_R, I2_I);

  // Compute the COMPLEX division of I2 by I1:
  for (int y = 0; y < static_cast<int>(ly); y++)
  {
    for (int x = 0; x < static_cast<int>(lx); x++)
    {
      float r1 = I1_R(y, x);
      float r2 = I2_R(y, x);

      float ii1 = I1_I(y, x);
      float ii2 = I2_I(y, x);

      // A tiny epsilon avoids a division by (near) zero at frequency bins
      // where the patch spectrum happens to vanish (common with zero-padded
      // or periodic content), which would otherwise turn the whole
      // correlation output into NaN once propagated through the IDFT.
      const float den = std::max(square(r1) + square(ii1), 1e-12f);
      I2_R(y, x) = (r1 * r2 + ii1 * ii2) / den;
      I2_I(y, x) = (ii2 * r1 - r2 * ii1) / den;
    }
  }

  // IFFT:
  mrpt::math::CMatrixF res_R, res_I;
  math::idft2_complex(I2_R, I2_I, res_R, res_I);

  out_corr.setSize(actual_ly, actual_lx);
  for (int y = 0; y < actual_ly; y++)
  {
    for (int x = 0; x < actual_lx; x++)
    {
      out_corr(y, x) = std::sqrt(square(res_R(y, x)) + square(res_I(y, x)));
    }
  }

  MRPT_END
}

void CImage::clear()
{
  // Reset to defaults:
  *this = CImage();
}

void CImage::setExternalStorage(const std::string& fileName) noexcept
{
  clear();
  m_state->externalFile = fileName;
  m_state->imgIsExternalStorage = true;
}

void CImage::unload() const noexcept
{
  if (m_state->imgIsExternalStorage)
  {
    if (MRPT_DEBUG_IMG_LAZY_LOAD)
    {
      std::cout << "[CImage::unload()] Called on this="
                << reinterpret_cast<const void*>(this)  // NOLINT
                << "\n";
    }

    m_state->clear_image_data();
  }
}

void CImage::makeSureImageIsLoaded(bool allowNonInitialized) const
{
  if (!m_state->empty())
  {
    return;  // OK, continue
  }

  if (m_state->imgIsExternalStorage)
  {
    // Load the file:
    std::string wholeFile;
    getExternalStorageFileAbsolutePath(wholeFile);

    const std::string tmpFile = m_state->externalFile;

    bool ret = const_cast<CImage*>(this)->loadFromFile(wholeFile);

    // These are removed by "loadFromFile", and that's good, just fix it
    // here and carry on.
    m_state->imgIsExternalStorage = true;
    m_state->externalFile = tmpFile;

    if (!ret)
    {
      THROW_TYPED_EXCEPTION_FMT(
          CExceptionExternalImageNotFound, "Error loading externally-stored image from: %s",
          wholeFile.c_str());
    }

    if (MRPT_DEBUG_IMG_LAZY_LOAD)
    {
      std::cout << "[CImage] Loaded lazy-load image file '" << wholeFile
                << "' on this=" << reinterpret_cast<const void*>(this) << "\n";  // NOLINT
    }
  }
  else if (!allowNonInitialized)
  {
    THROW_EXCEPTION("Trying to access uninitialized image in a non externally-stored image.");
  }
}

void CImage::getExternalStorageFileAbsolutePath(std::string& out_path) const
{
  out_path = mrpt::io::lazy_load_absolute_path(m_state->externalFile);
}

void CImage::flipVertical()
{
  makeSureImageIsLoaded();
  auto& impl = *m_state;

  if (impl.height < 2 || impl.width == 0)
  {
    return;
  }

  const auto bytesPerRow = impl.row_stride_in_bytes();

  MRPT_STACK_ALLOC(std::byte, tempRow, bytesPerRow);

  // Swap rows:
  for (int row = 0; row < impl.height / 2; row++)
  {
    std::memcpy(tempRow.get(), ptrLine<std::byte>(row), bytesPerRow);
    std::memcpy(ptrLine<std::byte>(row), ptrLine<std::byte>(impl.height - 1 - row), bytesPerRow);
    std::memcpy(ptrLine<std::byte>(impl.height - 1 - row), tempRow.get(), bytesPerRow);
  }
}

void CImage::flipHorizontal()
{
  makeSureImageIsLoaded();
  auto& impl = *m_state;

  if (impl.width < 2 || impl.height == 0)
  {
    return;
  }

  const size_t pixSz = impl.pixel_size_in_bytes();
  const size_t stride = impl.row_stride_in_bytes();

  MRPT_STACK_ALLOC(std::byte, tmpPix, pixSz);

  for (int32_t row = 0; row < impl.height; row++)
  {
    auto* rowPtr = reinterpret_cast<std::byte*>(impl.image_data) + stride * row;
    for (int32_t col = 0; col < impl.width / 2; col++)
    {
      auto* left = rowPtr + static_cast<size_t>(col) * pixSz;
      auto* right = rowPtr + static_cast<size_t>(impl.width - 1 - col) * pixSz;
      std::memcpy(tmpPix.get(), left, pixSz);
      std::memcpy(left, right, pixSz);
      std::memcpy(right, tmpPix.get(), pixSz);
    }
  }
}

void CImage::swapRB()
{
  makeSureImageIsLoaded();  // For delayed loaded images stored externally

  if (m_state->channels < 3)
  {
    return;
  }  // Nothing to swap for grayscale

  const size_t total = static_cast<size_t>(m_state->width) * static_cast<size_t>(m_state->height);
  const size_t depthBytes = static_cast<size_t>(m_state->depth);
  const size_t pixSz = m_state->pixel_size_in_bytes();
  auto* p = m_state->image_data;

  for (size_t i = 0; i < total; i++, p += pixSz)
  {
    // Swap R (channel 0) and B (channel 2), byte by byte (handles D8U and D16U)
    for (size_t d = 0; d < depthBytes; d++)
    {
      std::swap(p[d], p[2 * depthBytes + d]);
    }
  }
}

void CImage::undistort(CImage& out_img, const mrpt::img::TCamera& cameraParams) const
{
  makeSureImageIsLoaded();  // For delayed loaded images stored externally

  CUndistortMap map;
  map.setFromCamParams(cameraParams);
  map.undistort(*this, out_img);
}

void CImage::filterMedian(CImage& out_img, int W) const
{
  makeSureImageIsLoaded();
  ASSERT_(m_state->depth == PixelDepth::D8U);
  ASSERT_(W >= 1 && (W % 2) == 1);  // W must be odd

  const int w = m_state->width, h = m_state->height;
  const int ch = static_cast<int>(m_state->channels);
  const int half = W / 2;

  // Prepare output (handle in-place by using a temporary)
  CImage tmp;
  CImage* dst = (&out_img == this) ? &tmp : &out_img;
  dst->resize(w, h, m_state->channels, m_state->depth);

  std::vector<uint8_t> window;
  window.reserve(static_cast<size_t>(W * W));

  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      for (int c = 0; c < ch; c++)
      {
        window.clear();
        for (int ky = -half; ky <= half; ky++)
        {
          const int sy = std::clamp(y + ky, 0, h - 1);
          for (int kx = -half; kx <= half; kx++)
          {
            const int sx = std::clamp(x + kx, 0, w - 1);
            window.push_back(*ptr<uint8_t>(sx, sy, static_cast<int8_t>(c)));
          }
        }
        std::nth_element(window.begin(), window.begin() + window.size() / 2, window.end());
        *dst->ptr<uint8_t>(x, y, static_cast<int8_t>(c)) = window[window.size() / 2];
      }
    }
  }

  if (&out_img == this)
  {
    out_img = std::move(tmp);
  }
}

void CImage::filterGaussian(CImage& out_img, int W, int H, double sigma) const
{
  makeSureImageIsLoaded();
  ASSERT_(m_state->depth == PixelDepth::D8U);
  ASSERT_(W >= 1 && (W % 2) == 1 && H >= 1 && (H % 2) == 1);

  const int w = m_state->width, h = m_state->height;
  const int ch = static_cast<int>(m_state->channels);
  const int halfW = W / 2, halfH = H / 2;

  // Build 2D Gaussian kernel (separable: kx * ky)
  const double sig2 = (sigma > 0) ? sigma : 0.3 * ((W - 1) * 0.5 - 1) + 0.8;
  const double inv2sig2 = 1.0 / (2.0 * sig2 * sig2);

  std::vector<double> kx(W), ky(H);
  double sumx = 0, sumy = 0;
  for (int i = 0; i < W; i++)
  {
    kx[i] = std::exp(-(i - halfW) * (i - halfW) * inv2sig2);
    sumx += kx[i];
  }
  for (int i = 0; i < H; i++)
  {
    ky[i] = std::exp(-(i - halfH) * (i - halfH) * inv2sig2);
    sumy += ky[i];
  }
  for (auto& v : kx)
  {
    v /= sumx;
  }
  for (auto& v : ky)
  {
    v /= sumy;
  }

  // Handle in-place
  CImage tmp;
  CImage* dst = (&out_img == this) ? &tmp : &out_img;
  dst->resize(w, h, m_state->channels, m_state->depth);

  // Horizontal pass into a float buffer
  std::vector<float> hbuf(static_cast<size_t>(w) * h * ch, 0.0f);
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      for (int c = 0; c < ch; c++)
      {
        double acc = 0;
        for (int kx2 = -halfW; kx2 <= halfW; kx2++)
        {
          const int sx = std::clamp(x + kx2, 0, w - 1);
          acc += *ptr<uint8_t>(sx, y, static_cast<int8_t>(c)) * kx[kx2 + halfW];
        }
        hbuf[(y * w + x) * ch + c] = static_cast<float>(acc);
      }
    }
  }

  // Vertical pass into dst
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      for (int c = 0; c < ch; c++)
      {
        double acc = 0;
        for (int ky2 = -halfH; ky2 <= halfH; ky2++)
        {
          const int sy = std::clamp(y + ky2, 0, h - 1);
          acc += hbuf[(sy * w + x) * ch + c] * ky[ky2 + halfH];
        }
        *dst->ptr<uint8_t>(x, y, static_cast<int8_t>(c)) =
            static_cast<uint8_t>(std::clamp(acc, 0.0, 255.0));
      }
    }
  }

  if (&out_img == this)
  {
    out_img = std::move(tmp);
  }
}

void CImage::rotateImage(CImage& out_img, double ang, const TPixelCoord& center, double scale) const
{
  makeSureImageIsLoaded();
  ASSERT_(m_state->depth == PixelDepth::D8U);

  const int w = m_state->width, h = m_state->height;
  const int ch = static_cast<int>(m_state->channels);

  CImage tmp;
  CImage* dst = (&out_img == this) ? &tmp : &out_img;
  dst->resize(w, h, m_state->channels, m_state->depth);

  const double cosA = std::cos(ang) / scale;
  const double sinA = std::sin(ang) / scale;
  const double cx = center.x, cy = center.y;

  // Inverse mapping: for each dst pixel, find source pixel
  for (int dy = 0; dy < h; dy++)
  {
    for (int dx = 0; dx < w; dx++)
    {
      const double dx0 = dx - cx, dy0 = dy - cy;
      // Inverse rotation
      const double sx = cosA * dx0 + sinA * dy0 + cx;
      const double sy = -sinA * dx0 + cosA * dy0 + cy;

      const int sx0 = static_cast<int>(std::floor(sx));
      const int sy0 = static_cast<int>(std::floor(sy));

      // Bilinear interpolation
      if (sx0 < 0 || sy0 < 0 || sx0 + 1 >= w || sy0 + 1 >= h)
      {
        // Border: fill with zero
        for (int c = 0; c < ch; c++)
        {
          *dst->ptr<uint8_t>(dx, dy, static_cast<int8_t>(c)) = 0;
        }
        continue;
      }

      const double fx = sx - sx0, fy = sy - sy0;
      for (int c = 0; c < ch; c++)
      {
        const double v00 = *ptr<uint8_t>(sx0, sy0, static_cast<int8_t>(c));
        const double v10 = *ptr<uint8_t>(sx0 + 1, sy0, static_cast<int8_t>(c));
        const double v01 = *ptr<uint8_t>(sx0, sy0 + 1, static_cast<int8_t>(c));
        const double v11 = *ptr<uint8_t>(sx0 + 1, sy0 + 1, static_cast<int8_t>(c));
        const double val =
            (1 - fx) * (1 - fy) * v00 + fx * (1 - fy) * v10 + (1 - fx) * fy * v01 + fx * fy * v11;
        *dst->ptr<uint8_t>(dx, dy, static_cast<int8_t>(c)) =
            static_cast<uint8_t>(std::clamp(val, 0.0, 255.0));
      }
    }
  }

  if (&out_img == this)
  {
    out_img = std::move(tmp);
  }

#if 0  // Old OpenCV implementation (kept for reference)

  auto srcImg = m_state->img;
  // Detect in-place operation and make a deep copy if needed:
  if (out_img.m_state->img.data == srcImg.data) srcImg = srcImg.clone();

  // quick rotation?
  if (std::abs(M_PI * 0.5 - std::abs(ang)) < 1e-3 || std::abs(M_PI - std::abs(ang)) < 1e-3)
  {
    int rotCode = 0;
    if (std::abs(M_PI * 0.5 - ang) < 1e-3)
      rotCode = cv::ROTATE_90_COUNTERCLOCKWISE;
    else if (std::abs(-M_PI * 0.5 - ang) < 1e-3)
      rotCode = cv::ROTATE_90_CLOCKWISE;
    else if (std::abs(M_PI - ang) < 1e-3)
      rotCode = cv::ROTATE_180;

    cv::rotate(srcImg, out_img.m_impl->img, rotCode);
    return;
  }
  // else: general rotation:

  out_img.resize(getWidth(), getHeight(), channels());

  // Based on the blog entry:
  // http://blog.weisu.org/2007/12/opencv-image-rotate-and-zoom-rotation.html

  // Apply rotation & scale:
  double m[2 * 3] = {scale * cos(ang), -scale * sin(ang), 1.0 * cx,
                     scale * sin(ang), scale * cos(ang),  1.0 * cy};
  cv::Mat M(2, 3, CV_64F, m);

  double dx = (srcImg.cols - 1) * 0.5;
  double dy = (srcImg.rows - 1) * 0.5;
  m[2] -= m[0] * dx + m[1] * dy;
  m[5] -= m[3] * dx + m[4] * dy;

  cv::warpAffine(
      srcImg, out_img.m_impl->img, M, out_img.m_impl->img.size(),
      cv::INTER_LINEAR + cv::WARP_INVERSE_MAP, cv::BORDER_REPLICATE);
#endif
}

bool CImage::drawChessboardCorners(
    [[maybe_unused]] const std::vector<TPixelCoordf>& cornerCoords,
    [[maybe_unused]] unsigned int check_size_x,
    [[maybe_unused]] unsigned int check_size_y,
    [[maybe_unused]] unsigned int lines_width,
    [[maybe_unused]] unsigned int r)
{
  if (cornerCoords.size() != static_cast<size_t>(check_size_x) * check_size_y)
  {
    return false;
  }

  static const mrpt::img::TColor rowColors[8] = {
      {255,   0,   0},
      {255, 128,   0},
      {255, 128,   0},
      {200, 200,   0},
      {  0, 255,   0},
      {  0, 200, 200},
      {  0,   0, 255},
      {255,   0, 255},
  };

  unsigned int i = 0;
  TPixelCoord prev_pt{0, 0};
  for (unsigned int y = 0; y < check_size_y; y++)
  {
    const auto& color = rowColors[y % 8];
    for (unsigned int x = 0; x < check_size_x; x++, i++)
    {
      const TPixelCoord pt{
          static_cast<int>(std::round(cornerCoords[i].x)),
          static_cast<int>(std::round(cornerCoords[i].y))};

      if (i != 0)
      {
        line(prev_pt, pt, color, static_cast<int>(lines_width));
      }

      // Cross lines
      line(
          {pt.x - static_cast<int>(r), pt.y - static_cast<int>(r)},
          {pt.x + static_cast<int>(r), pt.y + static_cast<int>(r)}, color,
          static_cast<int>(lines_width));
      line(
          {pt.x - static_cast<int>(r), pt.y + static_cast<int>(r)},
          {pt.x + static_cast<int>(r), pt.y - static_cast<int>(r)}, color,
          static_cast<int>(lines_width));

      if (r > 0)
      {
        drawCircle(pt, static_cast<int>(r + 1), color);
      }

      prev_pt = pt;
    }
  }
  return true;
}

CImage CImage::colorImage() const
{
  CImage ret;
  colorImage(ret);
  return ret;
}

void CImage::colorImage(CImage& ret) const
{
  if (this->isColor())
  {
    if (&ret != this)
    {
      ret = *this;
    }
    return;
  }

  makeSureImageIsLoaded();

  // Check for aliasing (ret and this share the same image buffer)
  const bool aliased = (!m_state->empty() && ret.m_state->image_data == m_state->image_data);

  CImage tmp;
  CImage* dst = aliased ? &tmp : &ret;

  dst->resize(m_state->width, m_state->height, CH_RGB, m_state->depth);

  const size_t total = static_cast<size_t>(m_state->width) * static_cast<size_t>(m_state->height);

  // Replicates each gray value, of 8 or 16 bits, into R, G and B:
  const auto replicate = [&](auto channelType)
  {
    using T = decltype(channelType);
    const auto* src = reinterpret_cast<const T*>(m_state->image_data);  // NOLINT
    auto* d = reinterpret_cast<T*>(dst->m_state->image_data);           // NOLINT
    for (size_t i = 0; i < total; i++, src++)
    {
      *d++ = *src;  // R
      *d++ = *src;  // G
      *d++ = *src;  // B
    }
  };

  if (m_state->depth == PixelDepth::D16U)
  {
    replicate(uint16_t{});
  }
  else
  {
    replicate(uint8_t{});
  }

  if (aliased)
  {
    ret = std::move(tmp);
  }
}

void CImage::joinImagesHorz(const CImage& img1, const CImage& img2)
{
  ASSERT_(img1.getHeight() == img2.getHeight());

  img1.makeSureImageIsLoaded();
  img2.makeSureImageIsLoaded();

  ASSERT_(img1.m_state->channels == img2.m_state->channels);
  ASSERT_(img1.m_state->depth == img2.m_state->depth);

  const int32_t w1 = img1.m_state->width;
  const int32_t w2 = img2.m_state->width;
  const int32_t h = img1.m_state->height;
  const auto ch = img1.m_state->channels;
  const auto depth = img1.m_state->depth;

  const size_t pixSz = img1.m_state->pixel_size_in_bytes();
  const size_t bytesW1 = static_cast<size_t>(w1) * pixSz;
  const size_t bytesW2 = static_cast<size_t>(w2) * pixSz;

  // Build into a temporary to handle in-place operations safely
  CImage tmp;
  tmp.resize(w1 + w2, h, ch, depth);

  for (int32_t row = 0; row < h; row++)
  {
    auto* dst = tmp.ptrLine<uint8_t>(row);
    std::memcpy(dst, img1.ptrLine<uint8_t>(row), bytesW1);
    std::memcpy(dst + bytesW1, img2.ptrLine<uint8_t>(row), bytesW2);
  }

  *this = std::move(tmp);
}  // end

namespace
{
template <int HALF_WIN_SIZE>
void image_KLT_response_template(
    const mrpt::img::CImage& im, int x, int y, int32_t& _gxx, int32_t& _gyy, int32_t& _gxy)
{
  const auto min_x = x - HALF_WIN_SIZE;
  const auto min_y = y - HALF_WIN_SIZE;

  int32_t gxx = 0;
  int32_t gxy = 0;
  int32_t gyy = 0;

  const unsigned int WIN_SIZE = 1 + (2 * HALF_WIN_SIZE);

  int yy = min_y;
  for (int iy = WIN_SIZE; iy; --iy, ++yy)
  {
    int xx = min_x;
    for (int ix = WIN_SIZE; ix; --ix, ++xx)
    {
      const int32_t dx = static_cast<int32_t>(im.at<uint8_t>(xx + 1, yy)) -
                         static_cast<int32_t>(im.at<uint8_t>(xx - 1, yy));
      const int32_t dy = static_cast<int32_t>(im.at<uint8_t>(xx, yy + 1)) -
                         static_cast<int32_t>(im.at<uint8_t>(xx, yy - 1));
      gxx += dx * dx;
      gxy += dx * dy;
      gyy += dy * dy;
    }
  }
  _gxx = gxx;
  _gyy = gyy;
  _gxy = gxy;
}
}  // namespace

float CImage::KLT_response(const TPixelCoord& pt, const int32_t half_window_size) const
{
  const auto& im1 = *this;
  const auto img_w = m_state->width;
  const auto img_h = m_state->height;

  // If any of those predefined values worked, do the generic way:
  const auto min_x = pt.x - half_window_size;
  const auto max_x = pt.x + half_window_size;
  const auto min_y = pt.y - half_window_size;
  const auto max_y = pt.y + half_window_size;

  // The gradient computation below reads one extra pixel beyond the window
  // on each side (xx-1/xx+1, yy-1/yy+1), so the valid range requires a
  // 1-pixel margin past [min_*, max_*].
  ASSERTMSG_(
      min_x >= 1 && (max_x + 1) < img_w && min_y >= 1 && (max_y + 1) < img_h,
      "Window is out of image bounds");

  // Gradient sums: Use integers since they're much faster than
  // doubles/floats!!
  int32_t gxx = 0;
  int32_t gxy = 0;
  int32_t gyy = 0;

  const auto x = pt.x;
  const auto y = pt.y;

  switch (half_window_size)
  {
    case 2:
      image_KLT_response_template<2>(im1, x, y, gxx, gyy, gxy);
      break;
    case 3:
      image_KLT_response_template<3>(im1, x, y, gxx, gyy, gxy);
      break;
    case 4:
      image_KLT_response_template<4>(im1, x, y, gxx, gyy, gxy);
      break;
    case 5:
      image_KLT_response_template<5>(im1, x, y, gxx, gyy, gxy);
      break;
    case 6:
      image_KLT_response_template<6>(im1, x, y, gxx, gyy, gxy);
      break;
    case 7:
      image_KLT_response_template<7>(im1, x, y, gxx, gyy, gxy);
      break;
    case 8:
      image_KLT_response_template<8>(im1, x, y, gxx, gyy, gxy);
      break;
    case 9:
      image_KLT_response_template<9>(im1, x, y, gxx, gyy, gxy);
      break;
    case 10:
      image_KLT_response_template<10>(im1, x, y, gxx, gyy, gxy);
      break;
    case 11:
      image_KLT_response_template<11>(im1, x, y, gxx, gyy, gxy);
      break;
    case 12:
      image_KLT_response_template<12>(im1, x, y, gxx, gyy, gxy);
      break;
    case 13:
      image_KLT_response_template<13>(im1, x, y, gxx, gyy, gxy);
      break;
    case 14:
      image_KLT_response_template<14>(im1, x, y, gxx, gyy, gxy);
      break;
    case 15:
      image_KLT_response_template<15>(im1, x, y, gxx, gyy, gxy);
      break;
    case 16:
      image_KLT_response_template<16>(im1, x, y, gxx, gyy, gxy);
      break;
    case 32:
      image_KLT_response_template<32>(im1, x, y, gxx, gyy, gxy);
      break;

    default:
      for (int yy = min_y; yy <= max_y; yy++)
      {
        for (int xx = min_x; xx <= max_x; xx++)
        {
          const int32_t dx = static_cast<int32_t>(im1.at<uint8_t>(xx + 1, yy)) -
                             static_cast<int32_t>(im1.at<uint8_t>(xx - 1, yy));
          const int32_t dy = static_cast<int32_t>(im1.at<uint8_t>(xx, yy + 1)) -
                             static_cast<int32_t>(im1.at<uint8_t>(xx, yy - 1));

          gxx += dx * dx;
          gxy += dx * dy;
          gyy += dy * dy;
        }
      }
      break;
  }
  // Convert to float's and normalize in the way:
  const float K = 0.5f / static_cast<float>((max_y - min_y + 1) * (max_x - min_x + 1));
  const float Gxx = static_cast<float>(gxx) * K;
  const float Gxy = static_cast<float>(gxy) * K;
  const float Gyy = static_cast<float>(gyy) * K;

  // Return the minimum eigenvalue of:
  //    ( gxx  gxy )
  //    ( gxy  gyy )
  // See, for example:
  // mrpt::math::detail::eigenVectorsMatrix_special_2x2():
  const float t = Gxx + Gyy;                   // Trace
  const float de = (Gxx * Gyy) - (Gxy * Gxy);  // Det
  const float discriminant = std::max<float>(.0f, (t * t) - (4.0f * de));
  // The smallest eigenvalue is:
  return 0.5f * (t - std::sqrt(discriminant));
}

}  // namespace mrpt::img