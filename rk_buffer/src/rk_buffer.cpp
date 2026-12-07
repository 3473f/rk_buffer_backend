#include "rk_buffer/rk_buffer.hpp"

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <mutex>
#include <random>
#include <string>

#include "rcutils/logging_macros.h"
#include "rk_buffer/rk_error.hpp"

namespace rk_buffer_backend
{

namespace
{

// Random (not sequential) uids so other local processes cannot enumerate
// buffers held by a publisher's FdBroker.
uint64_t next_uid()
{
  static std::mutex mutex;
  static std::mt19937_64 rng{[] {
      std::random_device rd;
      std::seed_seq seq{rd(), rd(), rd(), rd(), rd(), rd(), rd(), rd()};
      return std::mt19937_64(seq);
    }()};
  std::lock_guard<std::mutex> lock(mutex);
  uint64_t uid = 0;
  while (uid == 0) {
    uid = rng();
  }
  return uid;
}

uint64_t sync_flags(CpuAccess access)
{
  switch (access) {
    case CpuAccess::kRead: return DMA_BUF_SYNC_READ;
    case CpuAccess::kWrite: return DMA_BUF_SYNC_WRITE;
    default: return DMA_BUF_SYNC_RW;
  }
}

void dmabuf_sync(int fd, uint64_t flags)
{
  if (fd < 0) {
    return;
  }
  struct dma_buf_sync sync{};
  sync.flags = flags;
  int ret;
  do {
    ret = ::ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
  } while (ret < 0 && (errno == EINTR || errno == EAGAIN));
  if (ret < 0) {
    if (errno == ENOTTY) {
      return;  // Not a dma-buf (e.g. memfd): no device cache to maintain.
    }
    throw RkError(std::string("DMA_BUF_IOCTL_SYNC failed: ") + std::strerror(errno));
  }
}

}  // namespace

RkBuffer::RkBuffer(size_t byte_size, const AllocOptions & options)
{
  if (byte_size == 0) {
    return;
  }
  Heap used = Heap::kUnknown;
  fd_ = DmaHeapAllocator::instance().allocate(options, byte_size, used);
  heap_ = used;
  try {
    map(byte_size);
  } catch (...) {
    reset();
    throw;
  }
}

RkBuffer::RkBuffer(int fd, size_t byte_size, Heap heap)
: fd_(fd), heap_(heap)
{
  if (fd_ < 0) {
    fd_ = -1;
    throw RkError("RkBuffer: invalid fd");
  }
  try {
    if (byte_size == 0) {
      throw RkError("RkBuffer: cannot adopt an fd with size 0");
    }
    const off_t actual = ::lseek(fd_, 0, SEEK_END);
    if (actual < 0) {
      throw RkError(
              std::string("RkBuffer: cannot determine fd size: ") + std::strerror(errno));
    }
    ::lseek(fd_, 0, SEEK_SET);
    if (static_cast<uint64_t>(actual) < byte_size) {
      throw RkError(
              "RkBuffer: fd is " + std::to_string(actual) + " bytes, smaller than requested " +
              std::to_string(byte_size));
    }
    map(byte_size);
  } catch (...) {
    reset();
    throw;
  }
}

void RkBuffer::map(size_t byte_size)
{
  void * ptr = ::mmap(nullptr, byte_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (ptr == MAP_FAILED) {
    throw RkError(std::string("RkBuffer: mmap failed: ") + std::strerror(errno));
  }
  ptr_ = static_cast<uint8_t *>(ptr);
  size_ = byte_size;
  uid_ = next_uid();
}

RkBuffer::~RkBuffer()
{
  reset();
}

RkBuffer::RkBuffer(RkBuffer && other) noexcept
: ptr_(other.ptr_), fd_(other.fd_), size_(other.size_), uid_(other.uid_), heap_(other.heap_)
{
  other.ptr_ = nullptr;
  other.fd_ = -1;
  other.size_ = 0;
  other.uid_ = 0;
  other.heap_ = Heap::kUnknown;
}

RkBuffer & RkBuffer::operator=(RkBuffer && other) noexcept
{
  if (this != &other) {
    reset();
    ptr_ = other.ptr_;
    fd_ = other.fd_;
    size_ = other.size_;
    uid_ = other.uid_;
    heap_ = other.heap_;
    other.ptr_ = nullptr;
    other.fd_ = -1;
    other.size_ = 0;
    other.uid_ = 0;
    other.heap_ = Heap::kUnknown;
  }
  return *this;
}

void RkBuffer::reset() noexcept
{
  if (ptr_ != nullptr) {
    ::munmap(ptr_, size_);
    ptr_ = nullptr;
  }
  if (fd_ >= 0) {
    ::close(fd_);
  }
  fd_ = -1;
  size_ = 0;
  uid_ = 0;
  heap_ = Heap::kUnknown;
}

void RkBuffer::begin_cpu_access(CpuAccess access) const
{
  if (ptr_ != nullptr) {
    dmabuf_sync(fd_, DMA_BUF_SYNC_START | sync_flags(access));
  }
}

void RkBuffer::end_cpu_access(CpuAccess access) const
{
  if (ptr_ != nullptr) {
    dmabuf_sync(fd_, DMA_BUF_SYNC_END | sync_flags(access));
  }
}

CpuAccessGuard::CpuAccessGuard(const RkBuffer & buffer, CpuAccess access)
: buffer_(buffer), access_(access)
{
  buffer_.begin_cpu_access(access_);
}

CpuAccessGuard::~CpuAccessGuard()
{
  try {
    buffer_.end_cpu_access(access_);
  } catch (const RkError & e) {
    RCUTILS_LOG_ERROR_NAMED("rk_buffer_backend", "end_cpu_access failed: %s", e.what());
  }
}

}  // namespace rk_buffer_backend
