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

#if __has_include(<ament_index_cpp/version.h>)
#include <ament_index_cpp/version.h>
#endif

// ament_index_cpp 1.13 (Lyrical) is the first version that deprecates get_package_share_directory.
#if defined(AMENT_INDEX_CPP_VERSION_MAJOR) && \
  (AMENT_INDEX_CPP_VERSION_MAJOR > 1 || AMENT_INDEX_CPP_VERSION_MINOR >= 13)
#define AUTOWARE_UTILS_SYSTEM_USE_GET_PACKAGE_SHARE_PATH
#endif

#ifdef AUTOWARE_UTILS_SYSTEM_USE_GET_PACKAGE_SHARE_PATH
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

#include <string>

namespace autoware_utils_system
{

std::filesystem::path get_package_share_path(const std::string & package_name)
{
#ifdef AUTOWARE_UTILS_SYSTEM_USE_GET_PACKAGE_SHARE_PATH
  return ament_index_cpp::get_package_share_path(package_name);
#else
  return ament_index_cpp::get_package_share_directory(package_name);
#endif
}

}  // namespace autoware_utils_system
