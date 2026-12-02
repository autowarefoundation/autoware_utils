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

#ifndef AUTOWARE_UTILS_SYSTEM__GET_PACKAGE_SHARE_PATH_HPP_
#define AUTOWARE_UTILS_SYSTEM__GET_PACKAGE_SHARE_PATH_HPP_

#include <filesystem>
#include <string>

namespace autoware_utils_system
{

/// Same as ament_index_cpp::get_package_share_path, which Humble does not have.
/// Jazzy has it only since ament_index_cpp 1.8.4.
/// \throws ament_index_cpp::PackageNotFoundError when the package is not found.
///   The exception is declared in <ament_index_cpp/get_package_prefix.hpp>.
std::filesystem::path get_package_share_path(const std::string & package_name);

}  // namespace autoware_utils_system

#endif  // AUTOWARE_UTILS_SYSTEM__GET_PACKAGE_SHARE_PATH_HPP_
