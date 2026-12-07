#include "rk_buffer/dma_heap_allocator.hpp"

#include <fcntl.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <string>

#include "rcutils/logging_macros.h"
#include "rk_buffer/rk_error.hpp"

namespace rk_buffer_backend
{

namespace
{

constexpr const char * kHeapDir = "/dev/dma_heap/";

// Device node names per heap, tried in order. CMA might be exposed
// under different names. We define "cma" as it is what we see on the Rock 5b
std::initializer_list<const char *> heap_node_names(Heap heap)
{
  static const std::initializer_list<const char *> kSystem = {"system"};
  static const std::initializer_list<const char *> kCma = {"cma"};
  static const std::initializer_list<const char *> kNone = {};
  switch (heap) {
    case Heap::kSystem: return kSystem;
    case Heap::kCma: return kCma;
    default: return kNone;
  }
}

size_t index_of(Heap heap)
{
  return static_cast<size_t>(heap);
}

}  // namespace

const char * heap_name(Heap heap)
{
  switch (heap) {
    case Heap::kSystem: return "system";
    case Heap::kCma: return "cma";
    default: return "unknown";
  }
}

DmaHeapAllocator & DmaHeapAllocator::instance()
{
  static DmaHeapAllocator allocator;
  return allocator;
}

DmaHeapAllocator::~DmaHeapAllocator()
{
  for (int & fd : heap_fds_) {
    if (fd >= 0) {
      ::close(fd);
    }
    fd = -1;
  }
}

int DmaHeapAllocator::heap_fd_locked(Heap heap)
{
  if (heap != Heap::kSystem && heap != Heap::kCma) {
    return -1;
  }
  int & slot = heap_fds_[index_of(heap)];
  if (slot != -2) {
    return slot;
  }
  slot = -1;
  for (const char * name : heap_node_names(heap)) {
    const std::string path = std::string(kHeapDir) + name;
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
      slot = fd;
      break;
    }
    if (errno == EACCES) {
      RCUTILS_LOG_WARN_NAMED(
        "rk_buffer_backend",
        "Permission denied opening %s", path.c_str());
    }
  }
  return slot;
}

bool DmaHeapAllocator::available(Heap heap)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return heap_fd_locked(heap) >= 0;
}

int DmaHeapAllocator::allocate(Heap heap, size_t byte_size)
{
  if (byte_size == 0) {
    throw RkError("dma-heap allocation of 0 bytes requested");
  }
  int heap_fd;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    heap_fd = heap_fd_locked(heap);
  }
  if (heap_fd < 0) {
    throw RkError(std::string("dma-heap '") + heap_name(heap) + "' is unavailable");
  }

  struct dma_heap_allocation_data data{};
  data.len = byte_size;
  data.fd_flags = O_RDWR | O_CLOEXEC;
  data.heap_flags = 0;

  int ret;
  do {
    ret = ::ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &data);
  } while (ret < 0 && (errno == EINTR || errno == EAGAIN));

  if (ret < 0) {
    throw RkError(
            std::string("DMA_HEAP_IOCTL_ALLOC on '") + heap_name(heap) + "' failed for " +
            std::to_string(byte_size) + " bytes: " + std::strerror(errno));
  }
  if (data.fd > static_cast<uint32_t>(std::numeric_limits<int>::max())) {
    throw RkError("DMA_HEAP_IOCTL_ALLOC returned an invalid fd");
  }
  return static_cast<int>(data.fd);
}

int DmaHeapAllocator::allocate(
  const AllocOptions & options, size_t byte_size, Heap & used_heap)
{
  if (options.require_dma32) {
    used_heap = Heap::kCma;
    try {
      return allocate(Heap::kCma, byte_size);
    } catch (const RkError & e) {
      throw RkError(
              std::string("32-bit addressable (require_dma32) allocation failed: ") + e.what());
    }
  }

  if (options.heap == Heap::kCma) {
    try {
      used_heap = Heap::kCma;
      return allocate(Heap::kCma, byte_size);
    } catch (const RkError & e) {
      RCUTILS_LOG_WARN_NAMED(
        "rk_buffer_backend", "%s; falling back to the system heap", e.what());
    }
  } else if (options.heap != Heap::kSystem) {
    throw RkError("AllocOptions.heap must be Heap::kSystem or Heap::kCma");
  }

  used_heap = Heap::kSystem;
  return allocate(Heap::kSystem, byte_size);
}

}  // namespace rk_buffer_backend
