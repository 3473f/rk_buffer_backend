#include <gtest/gtest.h>

#include <sys/mman.h>
#include <unistd.h>

#include <memory>
#include <string>
#include <typeinfo>
#include <vector>

#include "rk_buffer/dma_heap_allocator.hpp"
#include "rk_buffer/fd_broker.hpp"
#include "rk_buffer/rk_buffer.hpp"
#include "rk_buffer/rk_buffer_impl.hpp"
#include "rk_buffer_backend/rk_buffer_backend.hpp"
#include "rk_buffer_backend_msgs/msg/rk_buffer_descriptor.hpp"
#include "rmw/topic_endpoint_info.h"
#include "rosidl_buffer/cpu_buffer_impl.hpp"

using rk_buffer_backend::DmaHeapAllocator;
using rk_buffer_backend::FdBroker;
using rk_buffer_backend::Heap;
using rk_buffer_backend::RkBuffer;
using rk_buffer_backend::RkBufferBackend;
using rk_buffer_backend::RkBufferImpl;
using Descriptor = rk_buffer_backend_msgs::msg::RkBufferDescriptor;

namespace
{

rmw_topic_endpoint_info_t make_endpoint()
{
  return rmw_get_zero_initialized_topic_endpoint_info();
}

int make_memfd(size_t size)
{
  int fd = ::memfd_create("rk_backend_test", MFD_CLOEXEC);
  if (fd >= 0 && ::ftruncate(fd, static_cast<off_t>(size)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

size_t impl_size(const std::unique_ptr<void, void (*)(void *)> & p)
{
  return static_cast<const rosidl::BufferImplBase<uint8_t> *>(p.get())->size();
}

Descriptor valid_descriptor()
{
  Descriptor desc;
  desc.element_type_name = typeid(uint8_t).name();
  desc.use_ipc = true;
  desc.uid = 0x1234ULL;
  desc.size = 64;
  desc.dmabuf_size = 64;
  desc.ipc_socket_path = FdBroker::instance().socket_path();
  return desc;
}

}  // namespace

TEST(RkBufferBackendTest, BackendTypeIsRk)
{
  EXPECT_EQ(RkBufferBackend().get_backend_type(), "rk");
}

TEST(RkBufferBackendTest, CreateDescriptorReturnsNullForNonRkImpl)
{
  RkBufferBackend backend;
  rosidl::CpuBufferImpl<uint8_t> cpu;
  EXPECT_EQ(backend.create_descriptor_with_endpoint(&cpu, make_endpoint()), nullptr);
}

// Publisher -> descriptor -> subscriber maps the same memory (memfd stands in
// for a dma-buf so this runs on any Linux host).
TEST(RkBufferBackendTest, RoundTripZeroCopy)
{
  RkBufferBackend backend;
  auto ep = make_endpoint();

  auto rk = std::make_shared<RkBuffer>(make_memfd(32), 32, Heap::kCma);
  RkBufferImpl<uint8_t> pub_impl(rk, 32);
  rk->data()[0] = 0xDE;
  rk->data()[31] = 0xAD;

  auto desc_ptr = backend.create_descriptor_with_endpoint(&pub_impl, ep);
  ASSERT_NE(desc_ptr, nullptr);
  const auto * desc = static_cast<const Descriptor *>(desc_ptr.get());
  EXPECT_EQ(desc->size, 32u);
  EXPECT_EQ(desc->uid, rk->uid());
  EXPECT_EQ(desc->heap, Descriptor::HEAP_CMA);
  EXPECT_TRUE(desc->use_ipc);

  auto sub = backend.from_descriptor_with_endpoint(desc_ptr.get(), ep);
  const auto * sub_impl = static_cast<const RkBufferImpl<uint8_t> *>(sub.get());
  ASSERT_NE(sub_impl->get_rk_buffer(), nullptr);
  EXPECT_EQ(sub_impl->size(), 32u);
  EXPECT_EQ(sub_impl->get_backend_type(), "rk");
  EXPECT_EQ(sub_impl->get_rk_buffer()->heap(), Heap::kCma);
  EXPECT_EQ(sub_impl->get_rk_buffer()->data()[0], 0xDE);
  EXPECT_EQ(sub_impl->get_rk_buffer()->data()[31], 0xAD);

  // Writes by the publisher are visible to the subscriber (same pages).
  rk->data()[1] = 0x77;
  EXPECT_EQ(sub_impl->get_rk_buffer()->data()[1], 0x77);
}

TEST(RkBufferBackendTest, RoundTripWithSystemHeap)
{
  if (!DmaHeapAllocator::instance().available(Heap::kSystem)) {
    GTEST_SKIP() << "/dev/dma_heap/system not available";
  }
  RkBufferBackend backend;
  auto ep = make_endpoint();
  RkBufferImpl<uint8_t> pub_impl(4096);
  pub_impl.get_rk_buffer()->data()[100] = 0x11;

  auto desc_ptr = backend.create_descriptor_with_endpoint(&pub_impl, ep);
  ASSERT_NE(desc_ptr, nullptr);
  auto sub = backend.from_descriptor_with_endpoint(desc_ptr.get(), ep);
  const auto * sub_impl = static_cast<const RkBufferImpl<uint8_t> *>(sub.get());
  ASSERT_NE(sub_impl->get_rk_buffer(), nullptr);
  EXPECT_EQ(sub_impl->get_rk_buffer()->data()[100], 0x11);
}

TEST(RkBufferBackendTest, FromDescriptorRejectsTypeMismatch)
{
  auto desc = valid_descriptor();
  desc.element_type_name = "wrong_type";
  EXPECT_EQ(impl_size(RkBufferBackend().from_descriptor_with_endpoint(&desc, make_endpoint())), 0u);
}

TEST(RkBufferBackendTest, FromDescriptorRejectsMissingSocket)
{
  auto desc = valid_descriptor();
  desc.use_ipc = false;
  desc.ipc_socket_path.clear();
  EXPECT_EQ(impl_size(RkBufferBackend().from_descriptor_with_endpoint(&desc, make_endpoint())), 0u);
}

// A descriptor claiming more elements than the dma-buf holds must not be
// mapped (would allow out-of-bounds reads).
TEST(RkBufferBackendTest, FromDescriptorRejectsInconsistentSizes)
{
  auto desc = valid_descriptor();
  desc.size = 128;
  desc.dmabuf_size = 64;
  EXPECT_EQ(impl_size(RkBufferBackend().from_descriptor_with_endpoint(&desc, make_endpoint())), 0u);
}

// The receiver verifies the real fd size, not just the descriptor fields.
TEST(RkBufferBackendTest, FromDescriptorRejectsSizeLargerThanFd)
{
  RkBufferBackend backend;
  auto ep = make_endpoint();
  auto rk = std::make_shared<RkBuffer>(make_memfd(64), 64, Heap::kUnknown);
  RkBufferImpl<uint8_t> pub_impl(rk, 64);
  auto desc_ptr = backend.create_descriptor_with_endpoint(&pub_impl, ep);
  ASSERT_NE(desc_ptr, nullptr);
  auto * desc = static_cast<Descriptor *>(desc_ptr.get());
  desc->size = 1 << 20;
  desc->dmabuf_size = 1 << 20;
  EXPECT_EQ(impl_size(backend.from_descriptor_with_endpoint(desc, ep)), 0u);
}

TEST(RkBufferBackendTest, FromDescriptorFallsBackOnBrokerMiss)
{
  auto desc = valid_descriptor();
  EXPECT_EQ(impl_size(RkBufferBackend().from_descriptor_with_endpoint(&desc, make_endpoint())), 0u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
