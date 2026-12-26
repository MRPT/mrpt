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

#include <gtest/gtest.h>
#include <mrpt/img/CImage.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/system/filesystem.h>

#include <cstdint>
#include <fstream>
#include <ios>
#include <string>
#include <vector>

using mrpt::img::CImage;
using mrpt::img::PixelDepth;

namespace
{
// Minimal 3x2 PNG files, written by hand since stb_image_write cannot save 16-bit PNG.
// 16-bit gray: see gray16()
const std::vector<uint8_t> kPngGray16 = {
    0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x10, 0x00, 0x00, 0x00, 0x00, 0xe8, 0x8f, 0xe5,
    0x85, 0x00, 0x00, 0x00, 0x16, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0x60, 0x60, 0xf7, 0x53,
    0x9f, 0xe3, 0xce, 0xc0, 0x68, 0xec, 0x1f, 0x3c, 0xb7, 0x18, 0x00, 0x11, 0xdd, 0x03, 0x46, 0x18,
    0x5f, 0xd7, 0x1a, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
// 16-bit RGB: see rgb16()
const std::vector<uint8_t> kPngRGB16 = {
    0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44,
    0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x10, 0x02, 0x00, 0x00, 0x00, 0x42,
    0x86, 0x2d, 0x0e, 0x00, 0x00, 0x00, 0x2b, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0x60,
    0x7e, 0xc9, 0x7e, 0xf9, 0xff, 0xff, 0x20, 0x4e, 0x20, 0x39, 0x7b, 0x81, 0x26, 0x90, 0x34,
    0x67, 0x60, 0x7e, 0x59, 0xcb, 0xfc, 0x7f, 0x76, 0x10, 0x27, 0x90, 0x34, 0x5f, 0xa0, 0x59,
    0xcb, 0xfc, 0xef, 0x32, 0x00, 0x55, 0x99, 0x11, 0x9e, 0xcc, 0xfc, 0xb4, 0x21, 0x00, 0x00,
    0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
// 16-bit gray+alpha: gray = 50000 - 1000x - 10000y, alpha = 60000 + x + 7y
const std::vector<uint8_t> kPngGrayAlpha16 = {
    0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44, 0x52,
    0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x10, 0x04, 0x00, 0x00, 0x00, 0x67, 0xed, 0x72,
    0xd2, 0x00, 0x00, 0x00, 0x23, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0x38, 0x1c, 0xf0, 0x2a,
    0x61, 0x7f, 0xc6, 0xab, 0xc4, 0xdd, 0x0d, 0xaf, 0x92, 0x18, 0xe6, 0x38, 0xbc, 0x4a, 0x9f, 0x11,
    0xf1, 0x2a, 0x63, 0x4a, 0xc1, 0xab, 0x4c, 0x00, 0xba, 0xbf, 0x0e, 0x1d, 0xdb, 0xc1, 0xeb, 0xcb,
    0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};
// 8-bit gray: value = 10 + 20x + 100y
const std::vector<uint8_t> kPngGray8 = {
    0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44,
    0x52, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x08, 0x00, 0x00, 0x00, 0x00, 0xb8,
    0x1f, 0x39, 0xc6, 0x00, 0x00, 0x00, 0x10, 0x49, 0x44, 0x41, 0x54, 0x78, 0xda, 0x63, 0xe0,
    0x92, 0x33, 0x62, 0xc8, 0x6b, 0x9a, 0x06, 0x00, 0x04, 0xe0, 0x01, 0xe1, 0x40, 0xe7, 0xac,
    0x49, 0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4e, 0x44, 0xae, 0x42, 0x60, 0x82};

constexpr int W = 3;
constexpr int H = 2;

// Values above 32767 too, to catch sign issues:
uint16_t gray16(int x, int y) { return static_cast<uint16_t>((20000 * x) + (300 * y) + 7); }

uint16_t rgb16(int x, int y, int ch)
{
  switch (ch)
  {
    case 0:
      return static_cast<uint16_t>((20000 * x) + 1001);
    case 1:
      return static_cast<uint16_t>((30000 * y) + 2003);
    default:
      return static_cast<uint16_t>(65535 - (100 * (x + y)));
  }
}

/** Writes the PNG into a temporary file, deleted on destruction. */
struct TempPng
{
  explicit TempPng(const std::vector<uint8_t>& data) :
      path(mrpt::system::getTempFileName() + ".png")
  {
    std::ofstream out(path, std::ios::binary);
    out.write(
        reinterpret_cast<const char*>(data.data()),  // NOLINT
        static_cast<std::streamsize>(data.size()));
  }
  ~TempPng() { mrpt::system::deleteFile(path); }
  TempPng(const TempPng&) = delete;
  TempPng& operator=(const TempPng&) = delete;

  std::string path;
};

CImage loadPng(const std::vector<uint8_t>& data, mrpt::img::TImageChannels ch = mrpt::img::CH_AS_IS)
{
  const TempPng f(data);
  CImage img;
  EXPECT_TRUE(img.loadFromFile(f.path, ch));
  return img;
}

float luminance(float r, float g, float b) { return (0.299f * r) + (0.587f * g) + (0.114f * b); }
}  // namespace

TEST(CImage_16bit, LoadFromFileKeeps16bitGray)
{
  const CImage img = loadPng(kPngGray16);
  ASSERT_EQ(img.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(img.getWidth(), W);
  EXPECT_EQ(img.getHeight(), H);
  EXPECT_EQ(img.channels(), mrpt::img::CH_GRAY);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      EXPECT_EQ(img.ptrLine<uint16_t>(y)[x], gray16(x, y));
    }
  }

  // Same result as decoding the buffer:
  CImage mem;
  ASSERT_TRUE(mem.loadFromEncodedBuffer(kPngGray16.data(), kPngGray16.size()));
  ASSERT_EQ(mem.getPixelDepth(), PixelDepth::D16U);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      EXPECT_EQ(mem.ptrLine<uint16_t>(y)[x], img.ptrLine<uint16_t>(y)[x]);
    }
  }

  const TempPng f(kPngGray16);
  EXPECT_EQ(CImage::LoadFromFile(f.path).getPixelDepth(), PixelDepth::D16U);
}

TEST(CImage_16bit, LoadFromFileKeeps16bitRGB)
{
  const CImage img = loadPng(kPngRGB16);
  ASSERT_EQ(img.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(img.channels(), mrpt::img::CH_RGB);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      for (int ch = 0; ch < 3; ch++)
      {
        EXPECT_EQ(img.ptrLine<uint16_t>(y)[(3 * x) + ch], rgb16(x, y, ch));
      }
    }
  }
}

TEST(CImage_16bit, LoadFromFile16bitGrayAlphaIsExpandedToRGBA)
{
  const CImage img = loadPng(kPngGrayAlpha16);
  ASSERT_EQ(img.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(img.channels(), mrpt::img::CH_RGBA);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      const auto* px = img.ptrLine<uint16_t>(y) + (4 * x);
      for (int ch = 0; ch < 3; ch++)
      {
        EXPECT_EQ(px[ch], 50000 - (1000 * x) - (10000 * y));
      }
      EXPECT_EQ(px[3], 60000 + x + (7 * y));
    }
  }
}

TEST(CImage_16bit, LoadFromFileForcedChannelsKeep16bit)
{
  const CImage gray = loadPng(kPngGray16, mrpt::img::CH_GRAY);
  EXPECT_EQ(gray.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(gray.channels(), mrpt::img::CH_GRAY);
  EXPECT_EQ(gray.ptrLine<uint16_t>(1)[2], gray16(2, 1));

  const CImage grayToRgb = loadPng(kPngGray16, mrpt::img::CH_RGB);
  EXPECT_EQ(grayToRgb.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(grayToRgb.channels(), mrpt::img::CH_RGB);
  for (int ch = 0; ch < 3; ch++)
  {
    EXPECT_EQ(grayToRgb.ptrLine<uint16_t>(1)[(3 * 2) + ch], gray16(2, 1));
  }

  const CImage rgbToGray = loadPng(kPngRGB16, mrpt::img::CH_GRAY);
  EXPECT_EQ(rgbToGray.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(rgbToGray.channels(), mrpt::img::CH_GRAY);
  // stb_image uses slightly different luminance weights:
  EXPECT_NEAR(
      rgbToGray.ptrLine<uint16_t>(1)[2], luminance(rgb16(2, 1, 0), rgb16(2, 1, 1), rgb16(2, 1, 2)),
      200.0f);

  const CImage rgba = loadPng(kPngRGB16, mrpt::img::CH_RGBA);
  EXPECT_EQ(rgba.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(rgba.channels(), mrpt::img::CH_RGBA);
  EXPECT_EQ(rgba.ptrLine<uint16_t>(0)[(4 * 1) + 0], rgb16(1, 0, 0));
  EXPECT_EQ(rgba.ptrLine<uint16_t>(0)[(4 * 1) + 3], 65535);
}

TEST(CImage_16bit, LoadFromFile8bitPngStays8bit)
{
  const CImage img = loadPng(kPngGray8);
  ASSERT_EQ(img.getPixelDepth(), PixelDepth::D8U);
  EXPECT_EQ(img.channels(), mrpt::img::CH_GRAY);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      EXPECT_EQ(img.at<uint8_t>(x, y), 10 + (20 * x) + (100 * y));
    }
  }

  const CImage rgb = loadPng(kPngGray8, mrpt::img::CH_RGB);
  EXPECT_EQ(rgb.getPixelDepth(), PixelDepth::D8U);
  EXPECT_EQ(rgb.at<uint8_t>(2, 1, 1), 150);
}

TEST(CImage_16bit, LoadFromFileFailures)
{
  CImage img = loadPng(kPngGray16);
  const auto missing = mrpt::system::getTempFileName() + "_does_not_exist.png";
  EXPECT_FALSE(img.loadFromFile(missing));
  EXPECT_TRUE(img.isEmpty());

  // Truncated file:
  const std::vector<uint8_t> truncated(kPngGray16.begin(), kPngGray16.begin() + 40);
  const TempPng f(truncated);
  EXPECT_FALSE(img.loadFromFile(f.path));
  EXPECT_TRUE(img.isEmpty());
}

TEST(CImage_16bit, ExternalStorageKeeps16bit)
{
  const TempPng f(kPngGray16);
  CImage img;
  img.setExternalStorage(f.path);
  EXPECT_EQ(img.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(img.ptrLine<uint16_t>(1)[2], gray16(2, 1));
  EXPECT_TRUE(img.isExternallyStored());
}

TEST(CImage_16bit, ToPixelDepth)
{
  const CImage img16 = loadPng(kPngRGB16);

  const CImage img8 = img16.toPixelDepth(PixelDepth::D8U);
  ASSERT_EQ(img8.getPixelDepth(), PixelDepth::D8U);
  EXPECT_EQ(img8.channels(), mrpt::img::CH_RGB);
  EXPECT_EQ(img8.getWidth(), W);
  EXPECT_EQ(img8.getHeight(), H);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      for (int8_t ch = 0; ch < 3; ch++)
      {
        // Same as stb_image decoding to 8 bits:
        EXPECT_EQ(img8.at<uint8_t>(x, y, ch), rgb16(x, y, ch) >> 8);
      }
    }
  }
  CImage stb8;
  ASSERT_TRUE(stb8.loadFromEncodedBuffer(
      kPngRGB16.data(), kPngRGB16.size(), mrpt::img::CH_AS_IS, PixelDepth::D8U));
  EXPECT_EQ(stb8.at<uint8_t>(2, 1, 2), img8.at<uint8_t>(2, 1, 2));

  const CImage back16 = img8.toPixelDepth(PixelDepth::D16U);
  ASSERT_EQ(back16.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(back16.ptrLine<uint16_t>(1)[(3 * 2) + 2], (rgb16(2, 1, 2) >> 8) * 257);

  // Same depth: shallow copy
  const CImage same = img16.toPixelDepth(PixelDepth::D16U);
  EXPECT_EQ(same.ptrLine<uint16_t>(0), img16.ptrLine<uint16_t>(0));
}

TEST(CImage_16bit, AccessorsScale16bitValues)
{
  const CImage gray = loadPng(kPngGray16);
  const float v = gray16(2, 1);
  EXPECT_FLOAT_EQ(gray.getAsFloat({2, 1}), v / 65535.0f);
  EXPECT_FLOAT_EQ(gray.getAsFloat({2, 1}, 0), v / 65535.0f);

  mrpt::math::CMatrixFloat m;
  gray.getAsMatrix(m);
  ASSERT_EQ(m.rows(), H);
  ASSERT_EQ(m.cols(), W);
  EXPECT_NEAR(m(1, 2), v / 65535.0f, 1e-6f);
  gray.getAsMatrix(m, true, 0, 0, -1, -1, false /*normalize_01*/);
  EXPECT_NEAR(m(1, 2), v * 255.0f / 65535.0f, 1e-3f);

  mrpt::math::CMatrix_u8 m8;
  gray.getAsMatrix(m8);
  EXPECT_EQ(m8(1, 2), gray16(2, 1) >> 8);

  const CImage rgb = loadPng(kPngRGB16);
  const float lum = luminance(rgb16(2, 1, 0), rgb16(2, 1, 1), rgb16(2, 1, 2));
  EXPECT_NEAR(rgb.getAsFloat({2, 1}), lum / 65535.0f, 1e-6f);
  EXPECT_FLOAT_EQ(rgb.getAsFloat({2, 1}, 1), rgb16(2, 1, 1) / 65535.0f);

  // RGBA pixels: checks the pixel stride too
  const CImage rgba = loadPng(kPngGrayAlpha16);
  const auto [R, G, B] = rgba.getAsRGBMatricesFloat();
  EXPECT_NEAR(R(1, 2), (50000 - 2000 - 10000) / 65535.0f, 1e-6f);
  EXPECT_NEAR(G(0, 1), (50000 - 1000) / 65535.0f, 1e-6f);
  EXPECT_NEAR(B(1, 0), (50000 - 10000) / 65535.0f, 1e-6f);

  const auto [R8, G8, B8] = rgba.getAsRGBMatricesBytes();
  EXPECT_EQ(R8(1, 2), (50000 - 2000 - 10000) >> 8);
  EXPECT_EQ(G8(0, 1), (50000 - 1000) >> 8);
  EXPECT_EQ(B8(1, 0), (50000 - 10000) >> 8);
}

TEST(CImage_16bit, ChannelConversionsKeep16bit)
{
  const CImage rgb = loadPng(kPngRGB16);
  const CImage gray = rgb.grayscale();
  ASSERT_EQ(gray.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(gray.channels(), mrpt::img::CH_GRAY);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      EXPECT_NEAR(
          gray.ptrLine<uint16_t>(y)[x], luminance(rgb16(x, y, 0), rgb16(x, y, 1), rgb16(x, y, 2)),
          1.0f);
    }
  }

  const CImage color = loadPng(kPngGray16).colorImage();
  ASSERT_EQ(color.getPixelDepth(), PixelDepth::D16U);
  EXPECT_EQ(color.channels(), mrpt::img::CH_RGB);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      for (int ch = 0; ch < 3; ch++)
      {
        EXPECT_EQ(color.ptrLine<uint16_t>(y)[(3 * x) + ch], gray16(x, y));
      }
    }
  }
}

TEST(CImage_16bit, SaveWrites8bit)
{
  const CImage img16 = loadPng(kPngGray16);

  const auto f = mrpt::system::getTempFileName() + ".png";
  ASSERT_TRUE(img16.saveToFile(f));
  CImage reloaded;
  ASSERT_TRUE(reloaded.loadFromFile(f));
  mrpt::system::deleteFile(f);
  ASSERT_EQ(reloaded.getPixelDepth(), PixelDepth::D8U);
  EXPECT_EQ(reloaded.channels(), mrpt::img::CH_GRAY);
  for (int y = 0; y < H; y++)
  {
    for (int x = 0; x < W; x++)
    {
      EXPECT_EQ(reloaded.at<uint8_t>(x, y), gray16(x, y) >> 8);
    }
  }

  mrpt::io::CMemoryStream buf;
  img16.saveToStreamAsJPEG(buf, 100);
  buf.Seek(0);
  CImage jpeg;
  jpeg.loadFromStreamAsJPEG(buf);
  EXPECT_EQ(jpeg.getWidth(), W);
  EXPECT_EQ(jpeg.getHeight(), H);
  EXPECT_NEAR(jpeg.at<uint8_t>(2, 1), gray16(2, 1) >> 8, 8);
}
