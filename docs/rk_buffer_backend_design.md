# Design

## Introduction

`rk_buffer_backend` is a `rosidl::Buffer<T>` storage backend that allocates the message payload in a Linux **DMA-BUF heap** (`/dev/dma_heap/*`) on Rockchip RK3588 and delivers it to a subscriber **without serialization or host copies** when the runtime conditions allow it. When they don't, the system falls back to the default CPU path automatically.

The optimized path is taken when the publisher and subscriber are on the **same device**. The dma-buf is CPU-accessible and, through its fd, can be handed to RKNN, librga, MPP, V4L2 or DRM so the hardware reads the exact same physical pages the CPU wrote. Both same-process and cross-process subscribers on the same device are supported.

The core library depends only on the upstream kernel UAPI (`<linux/dma-heap.h>`, `<linux/dma-buf.h>`), not on any Rockchip SDK.

The design follows `qc_buffer_backend` (Qualcomm, ION/rpcmem based). The transport (descriptor, fd broker, plugin) is the same; the allocator and the cache-coherency handling are RK specific.

## Class diagram

Classes are grouped by origin. **ROS 2 framework classes** (from `rosidl` / `rosidl_buffer`) are shown in the `rosidl` package. **`rk_buffer_backend` classes** (implemented in this repository) are shown in the `rk_buffer_backend` package.

```mermaid
classDiagram
    direction TB

    namespace rosidl {
        class BufferBackend {
            <<interface, rosidl_buffer_backend>>
            +get_backend_type() string
            +create_descriptor_with_endpoint(impl, endpoint) shared_ptr
            +from_descriptor_with_endpoint(desc, endpoint) unique_ptr
        }

        class Buffer_T {
            <<rosidl_buffer>>
            +get_backend_type() string
            +size() size_t
            +get_impl() BufferImplBase_T*
        }

        class BufferImplBase_T {
            <<interface, rosidl_buffer>>
            +get_backend_type() string
            +size() size_t
            +to_cpu() unique_ptr
            +clone() unique_ptr
        }
    }

    namespace rk_buffer_backend {
        class RkBufferBackend {
            <<rk_buffer_backend>>
            +get_backend_type() string
            +create_descriptor_with_endpoint(impl, endpoint) shared_ptr
            +from_descriptor_with_endpoint(desc, endpoint) unique_ptr
        }

        class RkBufferImpl_T {
            <<rk_buffer>>
            -size_ size_t
            -rk_buffer_ shared_ptr~RkBuffer~
            +get_backend_type() string
            +size() size_t
            +to_cpu() unique_ptr
            +clone() unique_ptr
            +get_rk_buffer() shared_ptr~RkBuffer~
        }

        class RkBuffer {
            <<rk_buffer>>
            -ptr_ uint8_t*
            -fd_ int
            -size_ size_t
            -uid_ uint64_t
            -heap_ Heap
            +data() uint8_t*
            +dmabuf_fd() int
            +size() size_t
            +uid() uint64_t
            +heap() Heap
            +begin_cpu_access(access)
            +end_cpu_access(access)
        }

        class DmaHeapAllocator {
            <<rk_buffer>>
            -heap_fds_ array~int,3~
            +instance()$ DmaHeapAllocator&
            +available(heap) bool
            +allocate(heap, size) int
            +allocate(options, size, used_heap) int
        }

        class FdBroker {
            <<rk_buffer>>
            -table_ unordered_map
            -order_ deque
            -server_fd_ int
            -socket_path_ string
            -running_ atomic~bool~
            -active_connections_ atomic~int~
            +instance()$ FdBroker&
            +register_buffer(uid, fd, size)
            +socket_path() string
            +running() bool
        }

        class RkBufferDescriptor {
            <<rk_buffer_backend_msgs>>
            +uid uint64_t
            +pid int32_t
            +size uint64_t
            +dmabuf_size uint64_t
            +dmabuf_fd int32_t
            +heap uint8_t
            +use_ipc bool
            +ipc_socket_path string
            +element_type_name string
        }
    }

    BufferBackend <|.. RkBufferBackend : implements
    BufferImplBase_T <|.. RkBufferImpl_T : implements
    Buffer_T o-- BufferImplBase_T : holds pimpl
    RkBufferImpl_T *-- RkBuffer : owns
    RkBufferBackend ..> RkBufferImpl_T : creates / inspects
    RkBufferBackend ..> FdBroker : register_buffer
    RkBufferBackend ..> RkBufferDescriptor : creates / reads
    RkBuffer ..> DmaHeapAllocator : allocate (publisher path)
```

## Class descriptions of `rk_buffer_backend`

These classes are implemented in the folders `rk_buffer`, `rk_buffer_backend` and `rk_buffer_backend_msgs`, each a ROS 2 package: `rk_buffer` (core library), `rk_buffer_backend` (plugin) and `rk_buffer_backend_msgs` (message definition).

#### `RkBufferBackend` — `rk_buffer_backend` package

The pluginlib plugin entry point (backend name `rk`). On the publish path, `create_descriptor_with_endpoint()` takes the dma-buf from the `RkBufferImpl`, registers its fd with `FdBroker`, and fills an `RkBufferDescriptor`. On the subscribe path, `from_descriptor_with_endpoint()` validates the descriptor, connects to the publisher's broker socket, receives an fd via `SCM_RIGHTS`, adopts it in an `RkBuffer` (which `mmap()`s it), and constructs a new `RkBufferImpl`. Any failure returns an empty impl, triggering the CPU fallback.

#### `RkBufferImpl<T>` — `rk_buffer` package

The RK implementation of `BufferImplBase<T>`, holding a `shared_ptr<RkBuffer>`. Three construction paths:
- **Default**: empty impl (size 0, no allocation).
- **By count and `AllocOptions`**: publisher path, allocates a new `RkBuffer` from a DMA-BUF heap.
- **By `shared_ptr<RkBuffer>` and count**: subscriber path (and `wrap_dmabuf_fd`), shares an existing buffer. Throws `RkError` if the count exceeds the buffer.

`to_cpu()` and `clone()` copy the bytes under a `CpuAccessGuard`, so the CPU sees what hardware wrote. `clone()` keeps the source's heap when it is CMA.

#### `RkBuffer` — `rk_buffer` package

RAII owner of one dma-buf fd and its CPU mapping (destruction is `munmap` + `close`). Non-copyable, movable. Two construction paths:
- **Allocate**: a fresh buffer from a DMA-BUF heap, per `AllocOptions`.
- **Adopt**: takes ownership of an existing dma-buf fd (received via `SCM_RIGHTS`, or imported from V4L2 / MPP / RGA / DRM by the application) and maps it. Throws `RkError` if the fd is smaller than the requested size.

`uid()` is a random 64-bit id used by `FdBroker` for fd lookup. `dmabuf_fd()` is the fd passed to RKNN / RGA / MPP for zero-copy access. `begin_cpu_access()` / `end_cpu_access()` wrap `DMA_BUF_IOCTL_SYNC`; `CpuAccessGuard` is the RAII form.

#### `DmaHeapAllocator` — `rk_buffer` package

A process-level singleton over `DMA_HEAP_IOCTL_ALLOC`. Opens `/dev/dma_heap/system` and `/dev/dma_heap/cma` lazily and keeps them open. `allocate(options, size, used_heap)` applies the `AllocOptions` rules:
- default: `system` heap;
- `heap = kCma`: prefer CMA, fall back to `system` with a warning;
- `require_dma32 = true`: CMA only, throws `RkError` instead of falling back.

#### `FdBroker` — `rk_buffer` package

A process-level singleton Unix socket server in the publisher process, listening on `/tmp/rk_broker_<pid>.sock`. `register_buffer()` calls `dup(fd)` on each newly published buffer's dma-buf fd, keeping the kernel dma-buf object alive after `RkBuffer` destructs. Any subscriber (same or different process on the same device) connects, sends the uid, and receives a fresh fd via `sendmsg` + `SCM_RIGHTS`. The broker's stored `dup_fd` stays in the table until it is evicted, so several subscribers can fetch the same buffer. A rolling FIFO window (64 slots) bounds memory retention. The destructor spins on `active_connections_` so all detached connection threads finish before internal state is torn down.

#### `RkBufferDescriptor` — `rk_buffer_backend_msgs` package

The lightweight descriptor transmitted from publisher to subscriber over DDS. Key fields: `uid` for broker lookup, `ipc_socket_path` for the broker Unix socket, `dmabuf_size` for the `mmap()` call, `heap` for the origin heap, and `use_ipc` to signal that the FdBroker path is active. The `pid` and `dmabuf_fd` fields carry diagnostic information about the publisher-side allocation; `dmabuf_fd` is not valid in the subscriber's process.

## High-level architecture

```mermaid
flowchart LR
  Pub["Publisher node"]
  Sub["Subscriber node\n(same or different process)"]

  Pub -->|"allocate_buffer + CPU write"| Buffer["rosidl::Buffer&lt;uint8_t&gt;"]
  Buffer -->|"backend = 'rk'"| Plugin["rk_buffer_backend plugin"]
  Plugin -->|"create_descriptor"| Descriptor["RkBufferDescriptor\nuse_ipc=true, socket_path, uid, size, heap"]
  Descriptor -->|"published over RMW"| Sub
  Plugin -.->|"DMA_HEAP_IOCTL_ALLOC"| Heap["/dev/dma_heap/system | cma"]
  Plugin -.->|"register_buffer(uid, fd)"| Broker["FdBroker"]
  Sub -.->|"connect + SCM_RIGHTS"| Broker
  Sub -.->|"mmap(fd)"| Mem["Same physical pages"]
  Sub -.->|"get_dmabuf_fd to RKNN / RGA / MPP"| HW["Hardware block / app layer"]
```

## Publish / subscribe flow

```mermaid
sequenceDiagram
  autonumber
  participant Pub as Publisher
  participant Broker as FdBroker
  participant Sub as Subscriber
  participant App as App layer / RKNN / RGA

  Pub->>Pub: buf = allocate_buffer(N), dma-heap returns fd, mmap gives VA, uid is random
  Pub->>Pub: write data to buf via CPU pointer, no copy
  Pub->>Pub: msg.data = buf, then publish(msg)
  Pub->>Broker: register_buffer(uid, fd) — broker stores dup(fd)
  Note over Pub,Sub: descriptor = use_ipc=true, socket_path, uid, dmabuf_size, size, heap
  Pub->>Pub: RkBuffer destructs, original fd closed, broker's dup keeps dma-buf alive
  Sub->>Broker: connect(socket_path), send(uid)
  Broker-->>Sub: SCM_RIGHTS(dup of stored fd) — subscriber receives a new fd
  Sub->>Sub: RkBuffer(fd, dmabuf_size): checks fd size, mmap — same physical pages, zero-copy
  Sub->>App: get_dmabuf_fd(buf) returns fd
  App->>App: import fd (rknn_create_mem_from_fd, importbuffer_fd, ...), hardware reads the same memory
  Sub->>Sub: RkBufferImpl destructs: munmap + close(fd)
  Note over Broker: the stored dup stays until FIFO eviction; the dma-buf is freed once every fd is closed
```

The subscriber performs **no memcpy**: its `mmap()`-ed address and the publisher's original mapping point at the same physical pages.

## Cache coherency

Both RK3588 heaps are CPU-cached, and the hardware blocks are not coherent with the CPU caches for these buffers. CPU access that interacts with hardware must be bracketed with `begin_cpu_access()` / `end_cpu_access()` (or `ScopedCpuAccess`), which map to `DMA_BUF_IOCTL_SYNC`:

- the CPU wrote data that hardware will read: bracket the write with `kWrite`, end it before handing over the fd;
- hardware wrote data that the CPU will read: begin `kRead` before reading.

CPU-to-CPU sharing (publisher to subscriber) needs no syncing. `to_cpu()` and `clone()` sync automatically. The sync calls are a no-op on empty buffers and on fds that are not dma-bufs (for example `memfd`, used by the unit tests).

## Fallback decision

The backend never breaks functionality; the worst case is a CPU copy. It falls back (returns `nullptr` / an empty impl, letting the serialization layer use the CPU path) when any of the following holds:

```mermaid
flowchart TB
  Create["create_descriptor_with_endpoint(impl)"] --> A{"impl is RkBufferImpl?"}
  A -->|no| Fallback["CPU fallback"]
  A -->|yes| C{"dma-buf fd valid?"}
  C -->|no| Fallback
  C -->|yes| D{"FdBroker running?"}
  D -->|no| Fallback
  D -->|yes| Emit["register uid with FdBroker, emit descriptor"]

  From["from_descriptor_with_endpoint(desc)"] --> E{"element type matches?"}
  E -->|no| Drop["empty impl, CPU"]
  E -->|yes| F{"use_ipc and socket_path present?"}
  F -->|no| Drop
  F -->|yes| S{"0 < size <= dmabuf_size?"}
  S -->|no| Drop
  S -->|yes| G{"broker connect + uid found?"}
  G -->|no| Drop
  G -->|yes| H{"fd size >= dmabuf_size and mmap succeeds?"}
  H -->|no| Drop
  H -->|yes| Reuse["RkBufferImpl via adopted fd, zero-copy"]
```

A **type or contract violation** (for example a non-`uint8_t` element type name, or an explicit rk allocation that fails) is treated as an error: allocation throws `RkError`, while `from_descriptor` logs and drops. An **environmental limitation** (no heap access, cross-device, broker miss) is a normal expected downgrade and only logs at WARN.

Note that `allocate_buffer()` itself throws `RkError` when no heap can be used; the CPU fallback applies to descriptor handling, not to the allocation call. Applications that must run without heap access catch `RkError` and publish a plain `std::vector<uint8_t>` instead.

## Buffer lifetime

```mermaid
flowchart TD
  A["DmaHeapAllocator creates RkBuffer: fd + VA + random uid"] --> B["shared_ptr held by published msg"]
  B --> C["create_descriptor: FdBroker stores dup(fd)"]
  C --> D["descriptor published over DDS"]
  B --> E["RkBuffer destructs: munmap + close(original fd)"]
  E --> F["dma-buf kept alive by broker's dup_fd"]

  D --> G["subscriber connects to broker, requests uid"]
  G --> H{"uid still in broker window?"}
  H -->|yes| I["broker sends a dup of the stored fd via SCM_RIGHTS"]
  H -->|no| J["MISS — CPU fallback"]

  I --> K["subscriber: mmap(fd) — same physical pages"]
  K --> L["subscriber callback runs"]
  L --> M["RkBufferImpl destructs: munmap + close(fd)"]
  M --> N["memory freed once the broker evicts its dup and all subscribers have closed theirs"]
```

The `FdBroker` retention window (64 slots, FIFO eviction) bounds how long a buffer's fd stays available to subscribers. At 30 Hz a window of 64 covers a little over 2 seconds. A subscriber that arrives after eviction sees a miss and falls back to CPU.

**Retained buffers pin memory.** Every slot holds a dma-buf alive, whether or not any subscriber ever fetches it. 64 buffers of 1080p RGB (about 6 MB each) are roughly 380 MB. That is more than the 256 MB CMA pool of a stock board, so publishers using `Heap::kCma` can exhaust it; prefer the `system` heap unless a device needs contiguous or 32-bit memory.

## Heaps

| Heap | Properties | Use for |
| ---- | ---------- | ------- |
| `system` (default) | cached, scattered pages, may lie above 4 GB | RKNPU, RGA3, MPP/VPU, display: blocks behind an IOMMU |
| `cma` | cached, physically contiguous, small fixed pool | RGA2 and other 32-bit or contiguous-only devices |

RGA2 can only address 32-bit physical memory, so a `system` buffer may fail with it on boards where part of RAM is mapped above 4 GB. `AllocOptions::require_dma32` forces CMA and never falls back to `system`. This RGA2 behaviour has not yet been verified on the Rock 5B this port was developed on (4 GB RAM, 256 MB CMA).

## Current limitations

These are inherited from the QC design and have not been addressed yet:

- The broker window is a fixed 64 slots and is not configurable.
- The broker socket is always `/tmp/rk_broker_<pid>.sock` and is only unlinked on a clean exit; a process that is killed leaves its socket behind.
- The broker does not authenticate peers, and the subscriber connects to whatever `ipc_socket_path` the descriptor contains.
- Only `uint8_t` payloads are supported.
- Publisher and subscriber must see the same `/tmp` (in containers, a shared mount) and the same `/dev/dma_heap` devices.
