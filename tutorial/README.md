# rk_buffer_backend tutorial

A minimal pipeline showing `rk_buffer_backend` DMA-BUF zero-copy: one publisher node and one subscriber node.

- `src/rk_image_publisher.cpp` — allocates an rk-backed buffer, writes it via the CPU pointer, and publishes it on the `rk_image` topic.
- `src/rk_image_subscriber.cpp` — subscribes to `rk_image`, reads the same memory directly (zero-copy) and prints its dma-buf fd.
- `launch/rk_buffer_tutorial.launch.py` — loads both nodes into a single `component_container` process.

## Build

```bash
colcon build --packages-up-to rk_buffer_tutorial
```

## Run

```bash
source install/setup.bash
ros2 launch rk_buffer_tutorial rk_buffer_tutorial.launch.py
```

Expected output (publisher every 10 frames, subscriber every frame):

```
[rk_image_publisher]  published 10 images (backend: rk, fd: 42)
[rk_image_subscriber] image #1: 8x8, 192 bytes, backend=rk, dmabuf_fd=43, first_byte=0 ...
```

`backend=rk` on the subscriber side confirms the payload was delivered through dma-buf without a copy. The reported `dmabuf_fd` is what an application passes to RKNN, librga or MPP to let it read the same memory. The subscriber receives a fresh fd via SCM_RIGHTS and mmap()s it to the same physical pages the publisher wrote.

If you see `backend=cpu (CPU fallback)` instead, `/dev/dma_heap/system` is missing or not accessible. Check that the user, and the container, is in the `video` group.
