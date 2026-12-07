#ifndef RK_BUFFER__RK_BUFFER_HPP_
#define RK_BUFFER__RK_BUFFER_HPP_

#include <cstddef>
#include <cstdint>

#include "rk_buffer/dma_heap_allocator.hpp"
#include "rk_buffer/visibility_control.h"

namespace rk_buffer_backend
{

/// Direction of CPU access, used for dma-buf cache maintenance.
enum class CpuAccess : uint8_t
{
  kRead = 1,
  kWrite = 2,
  kReadWrite = 3,
};

/// \brief RAII owner of one dma-buf fd and its CPU mapping.
///
/// Two construction paths, both ending in "own fd + own mapping"
/// (destruction = munmap + close):
///   - allocate: a fresh buffer from a DMA-BUF heap (see AllocOptions);
///   - adopt:    an existing dma-buf fd (received via SCM_RIGHTS, or imported
///               from V4L2 / MPP / RGA / DRM by the application).
///
/// Both RK3588 heaps are CPU-cached. Bracket CPU access with
/// begin_cpu_access()/end_cpu_access() whenever a hardware block (NPU, RGA,
/// VPU, ...) reads what the CPU wrote, or the CPU reads what hardware wrote.
/// CPU-to-CPU sharing (publisher -> subscriber) needs no syncing.
class RK_BUFFER_PUBLIC RkBuffer
{
public:
  RkBuffer() = default;

  /// Allocate \p byte_size bytes per \p options and mmap them.
  /// Throws RkError on failure. \p byte_size == 0 yields an empty buffer.
  explicit RkBuffer(size_t byte_size, const AllocOptions & options = AllocOptions{});

  /// Adopt \p fd (ownership is transferred, even on failure) and mmap
  /// \p byte_size bytes of it. Throws RkError if the fd is smaller than
  /// \p byte_size or cannot be mapped.
  RkBuffer(int fd, size_t byte_size, Heap heap);

  ~RkBuffer();

  RkBuffer(RkBuffer && other) noexcept;
  RkBuffer & operator=(RkBuffer && other) noexcept;
  RkBuffer(const RkBuffer &) = delete;
  RkBuffer & operator=(const RkBuffer &) = delete;

  uint8_t * data() {return ptr_;}
  const uint8_t * data() const {return ptr_;}

  int dmabuf_fd() const {return fd_;}
  size_t size() const {return size_;}
  uint64_t uid() const {return uid_;}
  Heap heap() const {return heap_;}

  /// DMA_BUF_IOCTL_SYNC start/end. No-op for empty buffers and for fds that
  /// are not dma-bufs (e.g. memfd). Throws RkError on other ioctl failures.
  void begin_cpu_access(CpuAccess access) const;
  void end_cpu_access(CpuAccess access) const;

private:
  void map(size_t byte_size);
  void reset() noexcept;

  uint8_t * ptr_{nullptr};
  int fd_{-1};
  size_t size_{0};
  uint64_t uid_{0};
  Heap heap_{Heap::kUnknown};
};

/// \brief RAII helper: begin_cpu_access() on construction, end_cpu_access()
/// on destruction.
class RK_BUFFER_PUBLIC CpuAccessGuard
{
public:
  CpuAccessGuard(const RkBuffer & buffer, CpuAccess access);
  ~CpuAccessGuard();
  CpuAccessGuard(const CpuAccessGuard &) = delete;
  CpuAccessGuard & operator=(const CpuAccessGuard &) = delete;

private:
  const RkBuffer & buffer_;
  CpuAccess access_;
};

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER__RK_BUFFER_HPP_
