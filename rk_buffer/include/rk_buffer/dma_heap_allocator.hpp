#ifndef RK_BUFFER__DMA_HEAP_ALLOCATOR_HPP_
#define RK_BUFFER__DMA_HEAP_ALLOCATOR_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "rk_buffer/visibility_control.h"

namespace rk_buffer_backend
{

/// DMA-BUF heap a buffer comes from. Values match RkBufferDescriptor.HEAP_*.
enum class Heap : uint8_t
{
  kUnknown = 0,  ///< Imported fd; origin unknown.
  kSystem = 1,   ///< /dev/dma_heap/system: cached, scattered pages, may be above 4 GB.
  kCma = 2,      ///< /dev/dma_heap/cma: cached, physically contiguous.
};

/// \brief Allocation policy.
///
/// - Default: `system` heap.
/// - `heap = kCma`: prefer the contiguous CMA heap; silently falls back to
///   `system` (with a warning) if CMA is missing or exhausted.
/// - `require_dma32 = true`: the buffer MUST be 32-bit addressable (e.g. RGA2)
struct AllocOptions
{
  Heap heap{Heap::kSystem};
  bool require_dma32{false};
};

/// \brief Process-wide allocator over Linux DMA-BUF heaps (/dev/dma_heap/*).
///
/// Uses only the upstream kernel UAPI (DMA_HEAP_IOCTL_ALLOC); no vendor
/// library is needed. Heap device nodes are opened lazily and kept open.
class RK_BUFFER_PUBLIC DmaHeapAllocator
{
public:
  static DmaHeapAllocator & instance();

  /// True if the given heap's device node can be opened.
  bool available(Heap heap);

  /// Allocate \p byte_size bytes from \p heap. Returns a new dma-buf fd
  /// (O_RDWR | O_CLOEXEC) owned by the caller. Throws RkError on failure.
  int allocate(Heap heap, size_t byte_size);

  /// Resolve \p options to a heap and allocate, applying the fallback rules
  /// documented on AllocOptions. \p used_heap receives the heap actually used.
  int allocate(const AllocOptions & options, size_t byte_size, Heap & used_heap);

  ~DmaHeapAllocator();
  DmaHeapAllocator(const DmaHeapAllocator &) = delete;
  DmaHeapAllocator & operator=(const DmaHeapAllocator &) = delete;

private:
  DmaHeapAllocator() = default;

  int heap_fd_locked(Heap heap);

  std::mutex mutex_;
  // Indexed by Heap value; -2 = not probed yet, -1 = unavailable.
  std::array<int, 3> heap_fds_{-2, -2, -2};
};

/// Human readable heap name ("system", "cma", "unknown").
RK_BUFFER_PUBLIC const char * heap_name(Heap heap);

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER__DMA_HEAP_ALLOCATOR_HPP_
