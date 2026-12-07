#include "rk_buffer_backend/rk_buffer_backend.hpp"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cinttypes>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <typeinfo>
#include <utility>

#include "pluginlib/class_list_macros.hpp"
#include "rcutils/logging_macros.h"
#include "rk_buffer/fd_broker.hpp"
#include "rk_buffer/rk_buffer.hpp"
#include "rk_buffer/rk_buffer_impl.hpp"
#include "rk_buffer_backend_msgs/msg/rk_buffer_descriptor.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"

namespace rk_buffer_backend
{

namespace
{

using Descriptor = rk_buffer_backend_msgs::msg::RkBufferDescriptor;

std::unique_ptr<void, void (*)(void *)> wrap_impl(
  std::unique_ptr<rosidl::BufferImplBase<uint8_t>> impl)
{
  return std::unique_ptr<void, void (*)(void *)>(
    impl.release(), [](void * p) {
      delete static_cast<rosidl::BufferImplBase<uint8_t> *>(p);
    });
}

std::unique_ptr<void, void (*)(void *)> make_empty()
{
  return wrap_impl(std::make_unique<RkBufferImpl<uint8_t>>());
}

Heap heap_from_descriptor(uint8_t heap)
{
  switch (heap) {
    case Descriptor::HEAP_SYSTEM: return Heap::kSystem;
    case Descriptor::HEAP_CMA: return Heap::kCma;
    default: return Heap::kUnknown;
  }
}

// Connect to the publisher's FdBroker socket, send \p uid, and receive the
// dma-buf fd via SCM_RIGHTS. Returns the fd, or -1 (after logging) on failure.
int fetch_fd_from_broker(const std::string & socket_path, uint64_t uid)
{
  int sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (sock < 0) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "FdBroker client: socket() failed: %s", strerror(errno));
    return -1;
  }

  struct timeval tv{0, 500'000};
  ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

  struct sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::strncpy(addr.sun_path, socket_path.c_str(), sizeof(addr.sun_path) - 1);

  if (::connect(sock, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "FdBroker client: connect(%s) failed: %s", socket_path.c_str(), strerror(errno));
    ::close(sock);
    return -1;
  }

  if (::send(sock, &uid, sizeof(uid), 0) != static_cast<ssize_t>(sizeof(uid))) {
    ::close(sock);
    return -1;
  }

  // Receive status byte + fd via SCM_RIGHTS.
  uint8_t status = 0;
  struct iovec iov{&status, 1};
  union {
    char buf[CMSG_SPACE(sizeof(int))];
    struct cmsghdr align;
  } cmsg_buf{};
  struct msghdr msg{};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = cmsg_buf.buf;
  msg.msg_controllen = sizeof(cmsg_buf.buf);

  ssize_t r = ::recvmsg(sock, &msg, 0);
  ::close(sock);

  if (r <= 0 || status != 0x01) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "FdBroker client: uid %" PRIu64 " not available (status=%u); falling back to CPU",
      uid, static_cast<unsigned>(status));
    return -1;
  }

  // If the cmsg buffer was too small, the kernel drops the fd silently.
  if (msg.msg_flags & MSG_CTRUNC) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "FdBroker client: SCM_RIGHTS control message truncated (MSG_CTRUNC) "
      "for uid %" PRIu64 "; fd dropped by kernel, falling back to CPU", uid);
    return -1;
  }

  int received_fd = -1;
  struct cmsghdr * cmsg = CMSG_FIRSTHDR(&msg);
  if (cmsg && cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
    std::memcpy(&received_fd, CMSG_DATA(cmsg), sizeof(int));
  }
  if (received_fd < 0) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "FdBroker client: SCM_RIGHTS fd missing for uid %" PRIu64, uid);
  }
  return received_fd;
}

}  // namespace

const rosidl_message_type_support_t *
RkBufferBackend::get_descriptor_type_support() const
{
  return rosidl_typesupport_cpp::get_message_type_support_handle<Descriptor>();
}

std::shared_ptr<void> RkBufferBackend::create_empty_descriptor() const
{
  return std::make_shared<Descriptor>();
}

std::shared_ptr<void> RkBufferBackend::create_descriptor_with_endpoint(
  const void * impl,
  const rmw_topic_endpoint_info_t & endpoint_info) const
{
  (void)endpoint_info;

  const auto * rk_impl = dynamic_cast<const RkBufferImpl<uint8_t> *>(
    static_cast<const rosidl::BufferImplBase<uint8_t> *>(impl));
  if (!rk_impl) {
    return nullptr;
  }

  const auto & rk = rk_impl->get_rk_buffer();
  if (!rk || rk->dmabuf_fd() < 0) {
    return nullptr;
  }

  auto & broker = FdBroker::instance();
  if (!broker.running()) {
    return nullptr;
  }

  // The broker's dup(fd) keeps the dma-buf alive until subscribers fetch it.
  broker.register_buffer(rk->uid(), rk->dmabuf_fd(), rk->size());

  auto descriptor = std::make_shared<Descriptor>();
  descriptor->size = rk_impl->size();
  descriptor->element_type_name = typeid(uint8_t).name();
  descriptor->pid = static_cast<int32_t>(getpid());
  descriptor->uid = rk->uid();
  descriptor->dmabuf_fd = rk->dmabuf_fd();
  descriptor->dmabuf_size = rk->size();
  descriptor->heap = static_cast<uint8_t>(rk->heap());
  descriptor->use_ipc = true;
  descriptor->ipc_socket_path = broker.socket_path();
  return descriptor;
}

std::unique_ptr<void, void (*)(void *)> RkBufferBackend::from_descriptor_with_endpoint(
  const void * descriptor_ptr,
  const rmw_topic_endpoint_info_t & endpoint_info) const
{
  (void)endpoint_info;

  if (descriptor_ptr == nullptr) {
    return make_empty();
  }
  const auto * descriptor = static_cast<const Descriptor *>(descriptor_ptr);

  if (descriptor->element_type_name != typeid(uint8_t).name()) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "RkBufferDescriptor element type mismatch: expected %s, got %s; dropping",
      typeid(uint8_t).name(), descriptor->element_type_name.c_str());
    return make_empty();
  }

  if (!descriptor->use_ipc || descriptor->ipc_socket_path.empty()) {
    RCUTILS_LOG_WARN_ONCE_NAMED(
      "rk_buffer_backend", "rk descriptor missing IPC socket path; falling back to CPU");
    return make_empty();
  }

  if (descriptor->size == 0 || descriptor->size > descriptor->dmabuf_size ||
    descriptor->dmabuf_size > std::numeric_limits<size_t>::max())
  {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend",
      "rk descriptor has inconsistent sizes (size=%" PRIu64 ", dmabuf_size=%" PRIu64 "); "
      "dropping", descriptor->size, descriptor->dmabuf_size);
    return make_empty();
  }

  const int fd = fetch_fd_from_broker(descriptor->ipc_socket_path, descriptor->uid);
  if (fd < 0) {
    return make_empty();
  }

  try {
    // RkBuffer takes ownership of fd and verifies its real size before mmap.
    auto buffer = std::make_shared<RkBuffer>(
      fd, static_cast<size_t>(descriptor->dmabuf_size), heap_from_descriptor(descriptor->heap));
    return wrap_impl(
      std::make_unique<RkBufferImpl<uint8_t>>(
        std::move(buffer), static_cast<size_t>(descriptor->size)));
  } catch (const std::exception & e) {
    RCUTILS_LOG_WARN_NAMED(
      "rk_buffer_backend", "Failed to map received dma-buf: %s", e.what());
    return make_empty();
  }
}

}  // namespace rk_buffer_backend

PLUGINLIB_EXPORT_CLASS(rk_buffer_backend::RkBufferBackend, rosidl::BufferBackend)
