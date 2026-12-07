// Copyright 2026 Open Source Robotics Foundation, Inc.
// Copyright 2026 Mohamed Abdelaziz
//
// Changes:
// - Renamed QcError to RkError and updated the namespace accordingly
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

#ifndef RK_BUFFER__RK_ERROR_HPP_
#define RK_BUFFER__RK_ERROR_HPP_

#include <stdexcept>
#include <string>

namespace rk_buffer_backend
{

/// \brief Exception type for rk_buffer errors that break the API contract
/// (e.g. an explicit rk allocation request that fails, or a type mismatch).
/// Environmental or scenario limitations that merely prevent zero-copy are
/// handled by graceful CPU fallback, not by throwing.
class RkError : public std::runtime_error
{
public:
  explicit RkError(const std::string & message)
  : std::runtime_error(message) {}
};

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER__RK_ERROR_HPP_
