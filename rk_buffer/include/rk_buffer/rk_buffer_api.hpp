// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#ifndef RK_BUFFER__RK_BUFFER_API_HPP_
#define RK_BUFFER__RK_BUFFER_API_HPP_

#include <fcntl.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "rk_buffer/dma_heap_allocator.hpp"
#include "rk_buffer/rk_buffer.hpp"
#include "rk_buffer/rk_buffer_impl.hpp"
#include "rk_buffer/rk_error.hpp"
#include "rosidl_buffer/buffer.hpp"

namespace rk_buffer_backend
{

/// \brief Allocate a fresh rk-backed rosidl::Buffer<uint8_t> of \p count
/// bytes. Pure allocation: no data is copied. The caller owns the returned
/// buffer and assigns it wherever the message schema needs it. Throws
/// RkError if the allocation cannot be satisfied.
inline rosidl::Buffer<uint8_t> allocate_buffer(
  size_t count, const AllocOptions & options = AllocOptions{})
{
  return rosidl::Buffer<uint8_t>(
    std::make_unique<RkBufferImpl<uint8_t>>(count, options));
}

/// \brief Wrap an existing dma-buf fd as an rk-backed buffer of \p count bytes, without copying.
///
/// The fd is dup()-ed: the caller keeps ownership of \p fd. Note that the
/// producer may reuse the underlying memory (e.g. a V4L2 buffer re-queued to
/// the driver) while subscribers still read it; only re-queue buffers once
/// consumers are done, or copy into an allocate_buffer() buffer instead.
inline rosidl::Buffer<uint8_t> wrap_dmabuf_fd(int fd, size_t count, Heap heap = Heap::kUnknown)
{
  const int owned = ::fcntl(fd, F_DUPFD_CLOEXEC, 0);
  if (owned < 0) {
    throw RkError(std::string("wrap_dmabuf_fd: dup failed: ") + std::strerror(errno));
  }
  auto buffer = std::make_shared<RkBuffer>(owned, count, heap);
  return rosidl::Buffer<uint8_t>(
    std::make_unique<RkBufferImpl<uint8_t>>(std::move(buffer), count));
}

namespace detail
{

inline RkBuffer * rk_buffer_of(rosidl::Buffer<uint8_t> & buffer)
{
  auto * impl = dynamic_cast<RkBufferImpl<uint8_t> *>(buffer.get_impl());
  return impl ? impl->get_rk_buffer().get() : nullptr;
}

inline const RkBuffer * rk_buffer_of(const rosidl::Buffer<uint8_t> & buffer)
{
  const auto * impl = dynamic_cast<const RkBufferImpl<uint8_t> *>(buffer.get_impl());
  return impl ? impl->get_rk_buffer().get() : nullptr;
}

}  // namespace detail

/// \brief Return the dma-buf fd backing \p buffer, or -1 if the buffer is not
/// rk-backed (e.g. a CPU buffer) or has no allocation.
///
/// This is the integration point for NPU/RGA zero-copy: the application passes
/// this fd to the accelerator so it reads the same physical memory the
/// CPU wrote, without a copy. The backend itself stays independent of any
/// accelerator SDK.
inline int get_dmabuf_fd(const rosidl::Buffer<uint8_t> & buffer)
{
  const auto * rk = detail::rk_buffer_of(buffer);
  return rk ? rk->dmabuf_fd() : -1;
}

/// \brief Return the heap the buffer was allocated from, or std::nullopt if
/// the buffer is not rk-backed. Heap::kUnknown means an imported fd.
inline std::optional<Heap> get_heap(const rosidl::Buffer<uint8_t> & buffer)
{
  const auto * rk = detail::rk_buffer_of(buffer);
  return rk ? std::optional<Heap>(rk->heap()) : std::nullopt;
}

/// \brief Return the CPU-accessible pointer backing \p buffer, or nullptr if
/// the buffer is not rk-backed. The bytes are directly readable/writable.
inline uint8_t * get_data_ptr(rosidl::Buffer<uint8_t> & buffer)
{
  auto * rk = detail::rk_buffer_of(buffer);
  return rk ? rk->data() : nullptr;
}

/// \brief Return a read-only CPU-accessible pointer backing \p buffer, or
/// nullptr if the buffer is not rk-backed.
inline const uint8_t * get_data_ptr(const rosidl::Buffer<uint8_t> & buffer)
{
  const auto * rk = detail::rk_buffer_of(buffer);
  return rk ? rk->data() : nullptr;
}

/// \brief DMA_BUF_IOCTL_SYNC start. Call before the CPU touches memory that a
/// hardware block wrote (kRead) or will read (kWrite). No-op if not rk-backed.
inline void begin_cpu_access(const rosidl::Buffer<uint8_t> & buffer, CpuAccess access)
{
  if (const auto * rk = detail::rk_buffer_of(buffer)) {
    rk->begin_cpu_access(access);
  }
}

/// \brief DMA_BUF_IOCTL_SYNC end. Call after CPU access and before handing
/// the fd to a hardware block. No-op if not rk-backed.
inline void end_cpu_access(const rosidl::Buffer<uint8_t> & buffer, CpuAccess access)
{
  if (const auto * rk = detail::rk_buffer_of(buffer)) {
    rk->end_cpu_access(access);
  }
}

/// \brief RAII begin/end_cpu_access for an rk-backed rosidl::Buffer. No-op
/// for other backends, so it is safe on the CPU fallback path.
class ScopedCpuAccess
{
public:
  ScopedCpuAccess(const rosidl::Buffer<uint8_t> & buffer, CpuAccess access)
  {
    if (const auto * rk = detail::rk_buffer_of(buffer)) {
      guard_.emplace(*rk, access);
    }
  }

private:
  std::optional<CpuAccessGuard> guard_;
};

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER__RK_BUFFER_API_HPP_
