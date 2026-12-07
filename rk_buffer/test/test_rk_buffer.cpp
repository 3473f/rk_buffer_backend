#include <gtest/gtest.h>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rk_buffer/dma_heap_allocator.hpp"
#include "rk_buffer/fd_broker.hpp"
#include "rk_buffer/rk_buffer.hpp"
#include "rk_buffer/rk_buffer_api.hpp"
#include "rk_buffer/rk_buffer_impl.hpp"
#include "rk_buffer/rk_error.hpp"
#include "rosidl_buffer/buffer.hpp"

using rk_buffer_backend::AllocOptions;
using rk_buffer_backend::CpuAccess;
using rk_buffer_backend::DmaHeapAllocator;
using rk_buffer_backend::FdBroker;
using rk_buffer_backend::Heap;
using rk_buffer_backend::RkBuffer;
using rk_buffer_backend::RkBufferImpl;
using rk_buffer_backend::RkError;

namespace
{

int make_memfd(size_t size)
{
  int fd = ::memfd_create("rk_buffer_test", MFD_CLOEXEC);
  if (fd >= 0 && ::ftruncate(fd, static_cast<off_t>(size)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

bool fd_is_open(int fd)
{
  return ::fcntl(fd, F_GETFD) != -1 || errno != EBADF;
}

bool system_heap() {return DmaHeapAllocator::instance().available(Heap::kSystem);}
bool cma_heap() {return DmaHeapAllocator::instance().available(Heap::kCma);}

}  // namespace

// ── DMA-BUF heap allocation (requires /dev/dma_heap) ─────────────────────────

TEST(RkBufferHeapTest, SystemAllocPopulatesFields)
{
  if (!system_heap()) {GTEST_SKIP() << "/dev/dma_heap/system not available";}
  RkBuffer buf(4096);
  EXPECT_NE(buf.data(), nullptr);
  EXPECT_GE(buf.dmabuf_fd(), 0);
  EXPECT_EQ(buf.size(), 4096u);
  EXPECT_NE(buf.uid(), 0u);
  EXPECT_EQ(buf.heap(), Heap::kSystem);
}

TEST(RkBufferHeapTest, SyncedCpuReadWrite)
{
  if (!system_heap()) {GTEST_SKIP() << "/dev/dma_heap/system not available";}
  RkBuffer buf(64);
  {
    rk_buffer_backend::CpuAccessGuard guard(buf, CpuAccess::kWrite);
    std::memset(buf.data(), 0x5A, 64);
  }
  rk_buffer_backend::CpuAccessGuard guard(buf, CpuAccess::kRead);
  EXPECT_EQ(buf.data()[0], 0x5A);
  EXPECT_EQ(buf.data()[63], 0x5A);
}

TEST(RkBufferHeapTest, CmaAllocUsesCma)
{
  if (!cma_heap()) {GTEST_SKIP() << "CMA heap not available";}
  AllocOptions options;
  options.require_dma32 = true;
  RkBuffer buf(4096, options);
  EXPECT_EQ(buf.heap(), Heap::kCma);
}

TEST(RkBufferHeapTest, PreferCmaFallsBackToSystem)
{
  if (cma_heap() || !system_heap()) {
    GTEST_SKIP() << "needs a system heap without a CMA heap";
  }
  AllocOptions options;
  options.heap = Heap::kCma;
  RkBuffer buf(4096, options);
  EXPECT_EQ(buf.heap(), Heap::kSystem);
}

// require_dma32 must never silently fall back to the system heap.
TEST(RkBufferHeapTest, RequireDma32ThrowsWithoutCma)
{
  if (cma_heap()) {GTEST_SKIP() << "CMA heap is available";}
  AllocOptions options;
  options.require_dma32 = true;
  EXPECT_THROW(RkBuffer(4096, options), RkError);
}

TEST(RkBufferHeapTest, ZeroSizeIsEmpty)
{
  RkBuffer buf(0);
  EXPECT_EQ(buf.data(), nullptr);
  EXPECT_EQ(buf.dmabuf_fd(), -1);
  EXPECT_NO_THROW(buf.begin_cpu_access(CpuAccess::kRead));
}

// ── Adopting external fds (runs everywhere via memfd) ────────────────────────

TEST(RkBufferAdoptTest, AdoptMapsSameMemory)
{
  int fd = make_memfd(4096);
  ASSERT_GE(fd, 0);
  void * view = ::mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  ASSERT_NE(view, MAP_FAILED);
  static_cast<uint8_t *>(view)[10] = 0xAB;

  int owned = ::dup(fd);
  RkBuffer buf(owned, 4096, Heap::kUnknown);
  EXPECT_EQ(buf.data()[10], 0xAB);
  EXPECT_EQ(buf.heap(), Heap::kUnknown);
  // memfd is not a dma-buf: cache sync must be a harmless no-op.
  EXPECT_NO_THROW(buf.begin_cpu_access(CpuAccess::kRead));
  EXPECT_NO_THROW(buf.end_cpu_access(CpuAccess::kRead));

  ::munmap(view, 4096);
  ::close(fd);
}

// A descriptor claiming more bytes than the fd holds must not be mapped, and
// ownership of the fd is still honoured (closed) on failure.
TEST(RkBufferAdoptTest, AdoptRejectsOversizedRequestAndClosesFd)
{
  int fd = make_memfd(4096);
  ASSERT_GE(fd, 0);
  EXPECT_THROW(RkBuffer(fd, 8192, Heap::kUnknown), RkError);
  EXPECT_FALSE(fd_is_open(fd));
}

TEST(RkBufferAdoptTest, MoveTransfersOwnership)
{
  RkBuffer a(make_memfd(64), 64, Heap::kUnknown);
  const uint64_t uid = a.uid();
  RkBuffer b(std::move(a));
  EXPECT_EQ(b.uid(), uid);
  EXPECT_EQ(a.data(), nullptr);
  EXPECT_EQ(a.dmabuf_fd(), -1);
}

TEST(RkBufferAdoptTest, UidsAreDistinct)
{
  RkBuffer a(make_memfd(64), 64, Heap::kUnknown);
  RkBuffer b(make_memfd(64), 64, Heap::kUnknown);
  EXPECT_NE(a.uid(), b.uid());
}

// ── RkBufferImpl / public API ────────────────────────────────────────────────

TEST(RkBufferApiTest, WrapKeepsCallerFdAndSharesMemory)
{
  int fd = make_memfd(256);
  ASSERT_GE(fd, 0);
  auto buffer = rk_buffer_backend::wrap_dmabuf_fd(fd, 256);
  EXPECT_TRUE(fd_is_open(fd));
  EXPECT_EQ(buffer.get_backend_type(), "rk");
  EXPECT_EQ(buffer.size(), 256u);
  EXPECT_GE(rk_buffer_backend::get_dmabuf_fd(buffer), 0);
  EXPECT_NE(rk_buffer_backend::get_dmabuf_fd(buffer), fd);
  EXPECT_EQ(rk_buffer_backend::get_heap(buffer), Heap::kUnknown);

  uint8_t * p = rk_buffer_backend::get_data_ptr(buffer);
  ASSERT_NE(p, nullptr);
  {
    rk_buffer_backend::ScopedCpuAccess access(buffer, CpuAccess::kWrite);
    p[0] = 7;
  }
  uint8_t value = 0;
  ASSERT_EQ(::pread(fd, &value, 1, 0), 1);
  EXPECT_EQ(value, 7);
  ::close(fd);
}

TEST(RkBufferApiTest, ToCpuCopiesContents)
{
  auto rk = std::make_shared<RkBuffer>(make_memfd(16), 16, Heap::kUnknown);
  for (size_t i = 0; i < 16; ++i) {
    rk->data()[i] = static_cast<uint8_t>(i);
  }
  RkBufferImpl<uint8_t> impl(rk, 16);
  auto cpu = impl.to_cpu();
  ASSERT_EQ(cpu->size(), 16u);
  EXPECT_EQ(cpu->get_backend_type(), "cpu");
}

TEST(RkBufferApiTest, ImplRejectsCountLargerThanBuffer)
{
  auto rk = std::make_shared<RkBuffer>(make_memfd(16), 16, Heap::kUnknown);
  EXPECT_THROW(RkBufferImpl<uint32_t>(rk, 5), RkError);
  EXPECT_NO_THROW(RkBufferImpl<uint32_t>(rk, 4));
}

TEST(RkBufferApiTest, CpuBufferAccessorsReturnSentinels)
{
  rosidl::Buffer<uint8_t> cpu(std::vector<uint8_t>(8, 0));
  EXPECT_EQ(rk_buffer_backend::get_dmabuf_fd(cpu), -1);
  EXPECT_EQ(rk_buffer_backend::get_data_ptr(cpu), nullptr);
  EXPECT_FALSE(rk_buffer_backend::get_heap(cpu).has_value());
  EXPECT_NO_THROW(rk_buffer_backend::ScopedCpuAccess(cpu, CpuAccess::kRead));
}

// ── FdBroker ─────────────────────────────────────────────────────────────────

namespace
{

int connect_to_broker(const std::string & path)
{
  int sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (sock < 0) {
    return -1;
  }
  struct sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  if (::connect(sock, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
    ::close(sock);
    return -1;
  }
  struct timeval tv{1, 0};
  ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  return sock;
}

// Send \p uid and read back the status byte; \p received_fd gets the SCM_RIGHTS fd or -1.
uint8_t request_uid(int sock, uint64_t uid, int & received_fd)
{
  received_fd = -1;
  ::send(sock, &uid, sizeof(uid), 0);

  uint8_t status = 0xFF;
  struct iovec iov{&status, 1};
  union {char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr a;} cmsg_buf{};
  struct msghdr msg{};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = cmsg_buf.b;
  msg.msg_controllen = sizeof(cmsg_buf.b);
  ::recvmsg(sock, &msg, 0);

  struct cmsghdr * cmsg = CMSG_FIRSTHDR(&msg);
  if (cmsg) {
    std::memcpy(&received_fd, CMSG_DATA(cmsg), sizeof(int));
  }
  return status;
}

}  // namespace

// Singleton returns the same instance.
TEST(FdBrokerTest, SingletonIdentity)
{
  EXPECT_EQ(&FdBroker::instance(), &FdBroker::instance());
}

// Broker starts successfully.
TEST(FdBrokerTest, StartsRunning)
{
  EXPECT_TRUE(FdBroker::instance().running());
}

// Socket path contains the process pid.
TEST(FdBrokerTest, SocketPathContainsPid)
{
  const std::string & path = FdBroker::instance().socket_path();
  EXPECT_FALSE(path.empty());
  EXPECT_NE(path.find(std::to_string(getpid())), std::string::npos);
}

// register_buffer with invalid arguments is silently ignored.
TEST(FdBrokerTest, RegisterInvalidArgsIgnored)
{
  EXPECT_NO_THROW(FdBroker::instance().register_buffer(0, 42, 100));
  EXPECT_NO_THROW(FdBroker::instance().register_buffer(1, -1, 100));
}

// A registered buffer can be retrieved via the socket (SCM_RIGHTS), and the
// received fd maps the same memory.
TEST(FdBrokerTest, RegisterAndRetrieveFd)
{
  RkBuffer src(make_memfd(64), 64, Heap::kUnknown);
  src.data()[7] = 0x5A;
  auto & broker = FdBroker::instance();
  broker.register_buffer(src.uid(), src.dmabuf_fd(), src.size());

  int sock = connect_to_broker(broker.socket_path());
  ASSERT_GE(sock, 0);
  int received_fd = -1;
  EXPECT_EQ(request_uid(sock, src.uid(), received_fd), 0x01);
  ::close(sock);

  ASSERT_GE(received_fd, 0);
  EXPECT_NE(received_fd, src.dmabuf_fd());
  RkBuffer dst(received_fd, 64, Heap::kUnknown);
  EXPECT_EQ(dst.data()[7], 0x5A);
}

// Unknown uid returns kStatusMiss (0x02).
TEST(FdBrokerTest, UnknownUidReturnsMiss)
{
  int sock = connect_to_broker(FdBroker::instance().socket_path());
  ASSERT_GE(sock, 0);
  int received_fd = -1;
  EXPECT_EQ(request_uid(sock, 0xDEADDEADDEADDEADULL, received_fd), 0x02);
  EXPECT_EQ(received_fd, -1);
  ::close(sock);
}

// Registering the same uid twice is idempotent (no duplicate entry).
TEST(FdBrokerTest, RegisterSameUidIdempotent)
{
  RkBuffer buf(make_memfd(32), 32, Heap::kUnknown);
  auto & broker = FdBroker::instance();
  broker.register_buffer(buf.uid(), buf.dmabuf_fd(), buf.size());
  EXPECT_NO_THROW(broker.register_buffer(buf.uid(), buf.dmabuf_fd(), buf.size()));
}

// Broker survives a subscriber that disconnects immediately after sending uid.
TEST(FdBrokerTest, EarlyDisconnectDoesNotCrashBroker)
{
  auto & broker = FdBroker::instance();
  int sock = connect_to_broker(broker.socket_path());
  ASSERT_GE(sock, 0);
  uint64_t uid = 0xBADFEED0ULL;
  ::send(sock, &uid, sizeof(uid), 0);
  ::close(sock);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_TRUE(broker.running());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
