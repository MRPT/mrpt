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
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/config/CConfigFilePrefixer.h>

#include <algorithm>

using mrpt::config::CConfigFileMemory;
using mrpt::config::CConfigFilePrefixer;

TEST(CConfigFilePrefixer, UnboundThrows)
{
  CConfigFilePrefixer prefixer;
  EXPECT_THROW(prefixer.write("sec", "key", 1), std::exception);
  EXPECT_EQ(prefixer.getBoundConfigFileBase(), nullptr);
}

TEST(CConfigFilePrefixer, BindConstructorPrefixesKeysAndSections)
{
  CConfigFileMemory cfg;
  CConfigFilePrefixer prefixer(cfg, "sec_", "k_");

  EXPECT_EQ(prefixer.getSectionPrefix(), "sec_");
  EXPECT_EQ(prefixer.getKeyPrefix(), "k_");
  EXPECT_EQ(prefixer.getBoundConfigFileBase(), &cfg);

  prefixer.write("params", "value", 42);
  // The underlying object stores the prefixed section/key:
  EXPECT_EQ(cfg.read_int("sec_params", "k_value", 0), 42);
  // The prefixer transparently reads it back under the unprefixed names:
  EXPECT_EQ(prefixer.read_int("params", "value", 0), 42);
}

TEST(CConfigFilePrefixer, BindAndSetPrefixes)
{
  CConfigFileMemory cfg;
  CConfigFilePrefixer prefixer;
  prefixer.bind(cfg);
  prefixer.setPrefixes("s1_", "k1_");

  prefixer.write("group", "x", 7);
  EXPECT_EQ(cfg.read_int("s1_group", "k1_x", 0), 7);
}

TEST(CConfigFilePrefixer, GetAllSectionsAndKeysSeeOnlyPrefixedNames)
{
  CConfigFileMemory cfg;
  cfg.write("p_secA", "q_k1", 1);
  cfg.write("p_secA", "q_k2", 2);
  cfg.write("p_secA", "other", 3);
  cfg.write("secA", "q_k3", 4);
  cfg.write("secB", "q_k1", 5);

  // Names are returned as seen through the prefixer, i.e. without prefixes,
  // so they can be used to read the values back through it:
  CConfigFilePrefixer prefixer(cfg, "p_", "q_");
  std::vector<std::string> sections;
  prefixer.getAllSections(sections);
  EXPECT_EQ(sections, std::vector<std::string>({"secA"}));

  std::vector<std::string> keys;
  prefixer.getAllKeys("secA", keys);
  std::sort(keys.begin(), keys.end());
  EXPECT_EQ(keys, std::vector<std::string>({"k1", "k2"}));
  for (const auto& k : keys)
  {
    EXPECT_NE(prefixer.read_int("secA", k, 0), 0) << k;
  }

  EXPECT_TRUE(prefixer.sectionExists("secA"));
  EXPECT_FALSE(prefixer.sectionExists("secB"));
  EXPECT_TRUE(prefixer.keyExists("secA", "k1"));
  EXPECT_FALSE(prefixer.keyExists("secA", "other"));
  EXPECT_FALSE(prefixer.keyExists("secA", "k3"));
}

TEST(CConfigFilePrefixer, GetAllKeysWithSectionPrefixOnly)
{
  // As used to load the same parameters for different robot models:
  CConfigFileMemory cfg(
      "[DIFF_cmds]\ncmd1 = 1.0 0.5 0.0\ncmd2 = 4.0 1.0 0.5\n"
      "[HOLO_cmds]\ncmd1 = 1.0 0.5 0.1 1.0 0.9\n");

  CConfigFilePrefixer prefixer(cfg, "DIFF_", "");
  EXPECT_EQ(prefixer.keys("cmds").size(), 2U);
  prefixer.setPrefixes("HOLO_", "");
  EXPECT_EQ(prefixer.keys("cmds").size(), 1U);
  EXPECT_EQ(prefixer.read_string("cmds", prefixer.keys("cmds").at(0), ""), "1.0 0.5 0.1 1.0 0.9");
}

TEST(CConfigFilePrefixer, Clear)
{
  CConfigFileMemory cfg;
  cfg.write("sec", "key", 1);

  CConfigFilePrefixer prefixer(cfg, "", "");
  EXPECT_TRUE(cfg.sectionExists("sec"));
  prefixer.clear();
  EXPECT_FALSE(cfg.sectionExists("sec"));
}
