#ifndef RK_BUFFER_BACKEND__RK_BUFFER_BACKEND_HPP_
#define RK_BUFFER_BACKEND__RK_BUFFER_BACKEND_HPP_

#include <memory>
#include <string>

#include "rmw/topic_endpoint_info.h"
#include "rosidl_buffer_backend/buffer_backend.hpp"

namespace rk_buffer_backend
{

/// \brief Rockchip (RK3588) buffer backend plugin: zero-copy sharing of
/// DMA-BUF heap memory between CPU and RKNPU / RGA / MPP / display.
///
/// The publisher registers each buffer's dma-buf fd with FdBroker; any
/// subscriber on the same device (same or different process) receives a fd
/// copy via SCM_RIGHTS and mmap()s the same physical pages.
class RkBufferBackend : public rosidl::BufferBackend
{
public:
  RkBufferBackend() = default;
  ~RkBufferBackend() override = default;

  std::string get_backend_type() const override {return "rk";}

  const rosidl_message_type_support_t * get_descriptor_type_support() const override;
  std::shared_ptr<void> create_empty_descriptor() const override;

  std::shared_ptr<void> create_descriptor_with_endpoint(
    const void * impl,
    const rmw_topic_endpoint_info_t & endpoint_info) const override;

  std::unique_ptr<void, void (*)(void *)> from_descriptor_with_endpoint(
    const void * descriptor,
    const rmw_topic_endpoint_info_t & endpoint_info) const override;
};

}  // namespace rk_buffer_backend

#endif  // RK_BUFFER_BACKEND__RK_BUFFER_BACKEND_HPP_
