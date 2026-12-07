# rk_buffer_backend

A `rosidl::Buffer<T>` storage backend for Rockchip RK3588 that delivers message payloads **zero-copy** between ROS 2 nodes and the SoC's hardware blocks (RKNPU, RGA, MPP/VPU, VOP2 display, V4L2 cameras).

Payloads are allocated from the upstream Linux **DMA-BUF heaps** (`/dev/dma_heap/*`). The memory is directly readable/writable by the CPU and, through its dma-buf fd, can be handed to any RK3588 block so it accesses the same physical pages, with no copy. Subscribers on the same device (same or different process) receive the fd through a per-publisher Unix-socket broker (`SCM_RIGHTS`). When zero-copy is not possible (cross-device, or the broker cannot deliver the buffer), the backend transparently falls back to the default CPU serialization path, so functionality is always correct.

The backend has no dependency on any Rockchip SDK. It uses only the kernel UAPI headers `<linux/dma-heap.h>` and `<linux/dma-buf.h>`, so the packages build on any standard Linux host. It is a port of Qualcomm's `qc_buffer_backend`, with the ION/rpcmem allocator replaced by DMA-BUF heaps.

## Layout

```
rk_buffer_backend/
├── rk_buffer/                          Core library (no accelerator SDK dependency)
│   ├── include/rk_buffer/
│   │   ├── dma_heap_allocator.hpp      Heap enum, AllocOptions, DmaHeapAllocator (DMA_HEAP_IOCTL_ALLOC)
│   │   ├── rk_buffer.hpp               RAII owner of one dma-buf fd + mapping, CPU cache sync
│   │   ├── rk_buffer_impl.hpp          rosidl::BufferImplBase<T> implementation ("rk")
│   │   ├── rk_buffer_api.hpp           user API: allocate_buffer / wrap_dmabuf_fd / get_dmabuf_fd / get_data_ptr / ...
│   │   ├── fd_broker.hpp               per-publisher fd broker (SCM_RIGHTS delivery)
│   │   ├── rk_error.hpp                exception type
│   │   └── visibility_control.h
│   └── src/                            implementations of the above
├── rk_buffer_backend/                  pluginlib backend plugin (rosidl::BufferBackend, name "rk")
│   ├── include/rk_buffer_backend/rk_buffer_backend.hpp
│   ├── src/rk_buffer_backend_plugin.cpp
│   └── rk_buffer_plugin.xml            plugin description registered with pluginlib
├── rk_buffer_backend_msgs/             RkBufferDescriptor.msg (published during serialization)
├── docs/                               design document
└── tutorial/                           minimal publisher/subscriber example (see tutorial/README.md)
```

## Heaps

| Heap | Properties | Use for |
| ---- | ---------- | ------- |
| `system` (default) | cached, scattered pages, may lie above 4 GB | RKNPU, RGA3, MPP/VPU, display: blocks behind an IOMMU |
| `cma` | cached, physically contiguous, small fixed pool (256 MB on a stock Rock 5B) | RGA2 and other 32-bit or contiguous-only devices |

`AllocOptions` selects the heap:

```cpp
rk_buffer_backend::AllocOptions opts;             // system heap (default)
opts.heap = rk_buffer_backend::Heap::kCma;         // prefer CMA, fall back to system with a warning
opts.require_dma32 = true;                        // CMA only; throws RkError instead of falling back
```

## Using it in a publisher

Allocate an rk-backed buffer, write into it through the CPU pointer, and publish as usual. No handles or streams are needed: the memory is plain CPU memory.

```cpp
#include "rk_buffer/rk_buffer_api.hpp"

sensor_msgs::msg::Image msg;
msg.data = rk_buffer_backend::allocate_buffer(width * height * 3);   // throws RkError on failure
// ... set msg.width / height / encoding / step ...

{
  // Both heaps are CPU-cached: bracket CPU writes that hardware will read.
  rk_buffer_backend::ScopedCpuAccess access(msg.data, rk_buffer_backend::CpuAccess::kWrite);
  uint8_t * p = rk_buffer_backend::get_data_ptr(msg.data);   // CPU pointer into the dma-buf
  // ... fill p[0 .. size) ...
}

publisher_->publish(msg);
```

`allocate_buffer()` throws `rk_buffer_backend::RkError` if the allocation fails, for example when `/dev/dma_heap/system` is missing or the user is not in the `video` group. Applications that must also run without heap access catch it and publish a plain `std::vector<uint8_t>` instead.

Frames produced by hardware (V4L2 camera, MPP decoder, RGA output) can be published without copying:

```cpp
msg.data = rk_buffer_backend::wrap_dmabuf_fd(dmabuf_fd, byte_count);   // fd is dup()-ed
```

The producer must not overwrite that memory (for example by re-queueing a V4L2 buffer) while subscribers may still read it.

## Using it in a subscriber

Accept any backend, then branch on `get_backend_type()`. When it is `"rk"` the payload is the same memory the publisher wrote (zero-copy); read it directly and/or hand its dma-buf fd to the hardware.

```cpp
#include "rk_buffer/rk_buffer_api.hpp"

rclcpp::SubscriptionOptions sub_opts;
sub_opts.acceptable_buffer_backends = "any";   // accept rk or cpu
subscription_ = create_subscription<sensor_msgs::msg::Image>(
  "rk_image", 10, callback, sub_opts);

// in the callback:
if (msg->data.get_backend_type() == "rk") {
  int fd = rk_buffer_backend::get_dmabuf_fd(msg->data);   // rknn_create_mem_from_fd / importbuffer_fd / mpp_buffer_import
  rk_buffer_backend::ScopedCpuAccess access(msg->data, rk_buffer_backend::CpuAccess::kRead);
  const uint8_t * p = rk_buffer_backend::get_data_ptr(msg->data);   // CPU read, no copy
  // ... use p / fd ...
} else {
  const std::vector<uint8_t> & data = msg->data;   // CPU fallback
  // ... use data ...
}
```

`get_heap()` returns the heap the payload came from (`system`, `cma`, or `kUnknown` for an imported fd), for example to decide whether it is safe for RGA2. The fd stays owned by the buffer; `dup()` it if it must outlive the message.

The backend is loaded by `pluginlib` at runtime; the subscriber only needs `acceptable_buffer_backends = "any"` (or `"rk"`) to receive rk-backed messages.

## Cache coherency

The RK3588 heaps are CPU-cached and the hardware blocks are not coherent with the CPU caches for these buffers. Call `begin_cpu_access` / `end_cpu_access` (or use `ScopedCpuAccess`) around CPU access whenever hardware reads what the CPU wrote, or the CPU reads what hardware wrote. These map to `DMA_BUF_IOCTL_SYNC`. CPU-to-CPU sharing between publisher and subscriber does not need syncing. `to_cpu()` and `clone()` sync automatically.

## Broker retention

Each publisher process runs one `FdBroker`, which keeps a `dup()` of the newest 64 published buffers so subscribers can still fetch them after the publisher has dropped the message. Every retained buffer pins its memory whether or not a subscriber fetches it: 64 buffers of 1080p RGB are roughly 380 MB, more than the stock 256 MB CMA pool. Prefer the `system` heap unless a device needs CMA. See `docs/rk_buffer_backend_design.md` for the lifetime details and the current limitations.

## Devices and permissions

`/dev/dma_heap/*` is `root:video 0660`, so the user needs to be in the `video` group. In a container, pass the heap devices and the group (for example `--device=/dev/dma_heap --group-add video`), and share `/tmp` between publisher and subscriber containers so they can reach each other's broker sockets.

## Build and test

```bash
colcon build --packages-up-to rk_buffer_backend rk_buffer_tutorial
colcon test --packages-select rk_buffer rk_buffer_backend && colcon test-result --verbose
```

The unit tests allocate from the real heaps. Tests that need a heap which is not present are skipped, and the broker and plugin round-trip tests use `memfd` in place of a dma-buf.

See `docs/rk_buffer_backend_design.md` for the design and `tutorial/README.md` for a runnable end-to-end example.
