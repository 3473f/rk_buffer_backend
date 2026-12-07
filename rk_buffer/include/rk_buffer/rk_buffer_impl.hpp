#ifndef RK_BUFFER__RK_BUFFER_IMPL_HPP_
#define RK_BUFFER__RK_BUFFER_IMPL_HPP_

#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include "rk_buffer/dma_heap_allocator.hpp"
#include "rk_buffer/rk_buffer.hpp"
#include "rk_buffer/rk_error.hpp"
#include "rosidl_buffer/buffer_impl_base.hpp"
#include "rosidl_buffer/cpu_buffer_impl.hpp"

namespace rk_buffer_backend
{

namespace detail
{

template<typename T>
size_t checked_byte_size(size_t count)
{
  if (count > std::numeric_limits<size_t>::max() / sizeof(T)) {
    throw RkError("rk buffer element count overflows size_t");
  }
  return count * sizeof(T);
}

}  // namespace detail

template<typename T>
class RkBufferImpl : public rosidl::BufferImplBase<T>
{
public:
  RkBufferImpl()
  : size_(0) {}

  /// Allocate \p count elements from a DMA-BUF heap per \p options.
  explicit RkBufferImpl(size_t count, const AllocOptions & options = AllocOptions{})
  : size_(count)
  {
    if (size_ > 0) {
      rk_buffer_ = std::make_shared<RkBuffer>(detail::checked_byte_size<T>(size_), options);
    }
  }

  /// Share an existing RkBuffer (same physical memory, zero-copy).
  RkBufferImpl(std::shared_ptr<RkBuffer> buffer, size_t count)
  : size_(count), rk_buffer_(std::move(buffer))
  {
    const size_t bytes = detail::checked_byte_size<T>(size_);
    if (bytes > 0 && (!rk_buffer_ || rk_buffer_->size() < bytes)) {
      throw RkError("RkBufferImpl: element count exceeds the underlying dma-buf");
    }
  }

  ~RkBufferImpl() override = default;

  RkBufferImpl(const RkBufferImpl &) = delete;
  RkBufferImpl & operator=(const RkBufferImpl &) = delete;
  RkBufferImpl(RkBufferImpl &&) = delete;
  RkBufferImpl & operator=(RkBufferImpl &&) = delete;

  std::string get_backend_type() const override {return "rk";}
  size_t size() const override {return size_;}

  std::unique_ptr<rosidl::BufferImplBase<T>> to_cpu() const override
  {
    auto cpu = std::make_unique<rosidl::CpuBufferImpl<T>>();
    cpu->get_storage().resize(size_);
    if (size_ > 0 && rk_buffer_ && rk_buffer_->data()) {
      CpuAccessGuard guard(*rk_buffer_, CpuAccess::kRead);
      std::memcpy(cpu->get_storage().data(), rk_buffer_->data(), size_ * sizeof(T));
    }
    return cpu;
  }

  std::unique_ptr<rosidl::BufferImplBase<T>> clone() const override
  {
    AllocOptions options;
    if (rk_buffer_ && rk_buffer_->heap() == Heap::kCma) {
      options.heap = Heap::kCma;
    }
    auto copy = std::make_unique<RkBufferImpl<T>>(size_, options);
    if (size_ > 0 && rk_buffer_ && rk_buffer_->data() &&
      copy->rk_buffer_ && copy->rk_buffer_->data())
    {
      CpuAccessGuard src_guard(*rk_buffer_, CpuAccess::kRead);
      CpuAccessGuard dst_guard(*copy->rk_buffer_, CpuAccess::kWrite);
      std::memcpy(copy->rk_buffer_->data(), rk_buffer_->data(), size_ * sizeof(T));
    }
    return copy;
  }

  const std::shared_ptr<RkBuffer> & get_rk_buffer() const {return rk_buffer_;}
  std::shared_ptr<RkBuffer> & get_rk_buffer() {return rk_buffer_;}

private:
  size_t size_;
  std::shared_ptr<RkBuffer> rk_buffer_;
};

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER__RK_BUFFER_IMPL_HPP_
