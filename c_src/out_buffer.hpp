// A binary a NIF allocates for an output buffer.
//
// A C function that answers into a `mjtNum* res` the caller provides needs
// somewhere to write: the NIF allocates a binary of the size the binding
// checked, hands its data to C, and returns it. When the call raises instead —
// MuJoCo fails a call with an exception — the memory goes back here rather
// than leaking.
//
// The memory is zeroed first: a function that writes fewer slots than its
// buffer holds (`mju_encodePyramid` writes `2*(dim-1)` of `2*dim`) would
// otherwise hand the caller whatever the allocator had, and the same call
// would answer differently twice.

#pragma once

#include <cstddef>
#include <cstring>
#include <new>

#include <erl_nif.h>

namespace exmujoco {

class OutBuffer {
 public:
  explicit OutBuffer(std::size_t size) {
    // `enif_alloc_binary` answers true on success, false when the allocation
    // failed.
    if (!enif_alloc_binary(size, &binary_)) {
      throw std::bad_alloc();
    }
    std::memset(binary_.data, 0, size);
  }

  ~OutBuffer() {
    if (owned_) {
      enif_release_binary(&binary_);
    }
  }

  OutBuffer(const OutBuffer &) = delete;
  OutBuffer &operator=(const OutBuffer &) = delete;

  void *data() { return binary_.data; }

  // Hands the binary to the caller: Fine's encoder makes the term out of it.
  ErlNifBinary release() {
    owned_ = false;
    return binary_;
  }

 private:
  ErlNifBinary binary_{};
  bool owned_ = true;
};

}  // namespace exmujoco
