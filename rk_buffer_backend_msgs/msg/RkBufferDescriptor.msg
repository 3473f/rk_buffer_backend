# Copyright 2026 Open Source Robotics Foundation, Inc.
# Copyright 2026 Mohamed Abdelaziz
#
# Changes:
# - Introduce heap type constants and field
# - Remove vaddr
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# DMA-BUF heap the payload was allocated from.
uint8 HEAP_UNKNOWN = 0      # Imported fd: origin unknown
uint8 HEAP_SYSTEM = 1       # /dev/dma_heap/system: scattered pages, may lie above 4 GB
uint8 HEAP_CMA = 2          # /dev/dma_heap/cma: physically contiguous

uint64 size                 # Number of elements (equals byte count since only uint8_t is supported)
string element_type_name    # Type name for validation (e.g. typeid(uint8_t).name())

# Publisher-side identification
int32  pid                  # Publisher process ID (diagnostics only)
uint64 uid                  # Random per-allocation id; the subscriber presents it to the publisher's FdBroker to fetch the fd

# dma-buf metadata
int32  dmabuf_fd            # Publisher-side fd number (diagnostics only; not valid in the subscriber's process)
uint64 dmabuf_size          # Byte size of the dma-buf, used by the subscriber for mmap
uint8  heap                 # One of the HEAP_* constants above

# fd delivery (SCM_RIGHTS over the publisher's FdBroker socket)
bool   use_ipc              # True when the fd can be fetched from the publisher's FdBroker
string ipc_socket_path      # Unix socket of the publisher's FdBroker
