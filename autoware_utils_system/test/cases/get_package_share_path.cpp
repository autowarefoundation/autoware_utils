// Copyright 2026 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware_utils_system/get_package_share_path.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>

#include <gtest/gtest.h>

#include <filesystem>

TEST(TestGetPackageSharePath, KnownPackage)
{
  const auto path = autoware_utils_system::get_package_share_path("ament_index_cpp");
  EXPECT_EQ(path.filename(), "ament_index_cpp");
  EXPECT_TRUE(std::filesystem::exists(path / "package.xml"));
}

TEST(TestGetPackageSharePath, UnknownPackage)
{
  EXPECT_THROW(
    autoware_utils_system::get_package_share_path("autoware_utils_system_no_such_package"),
    ament_index_cpp::PackageNotFoundError);
}
