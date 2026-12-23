// Open-addressing hash map from packed voxel keys to dense slot indices.
// Values live in contiguous arrays owned by the caller, so sweeps are cache friendly and
// memory use is explicit. Deletion uses backward shift, so there are no tombstones to clean.
#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>

namespace g1rt {

class FlatHash {
 public:
  static constexpr uint64_t kEmpty = ~0ull;

  explicit FlatHash(size_t capacity = 1 << 12) { reset(capacity); }

  void reset(size_t capacity) {
    size_t c = 16;
    while (c < capacity) c <<= 1;
    keys_.assign(c, kEmpty);
    vals_.assign(c, 0);
    mask_ = c - 1;
    size_ = 0;
  }

  size_t size() const { return size_; }
  size_t bytes() const { return keys_.capacity() * sizeof(uint64_t) + vals_.capacity() * sizeof(int32_t); }

  int32_t find(uint64_t k) const {
    size_t i = mix(k) & mask_;
    while (keys_[i] != kEmpty) {
      if (keys_[i] == k) return vals_[i];
      i = (i + 1) & mask_;
    }
    return -1;
  }

  // Inserts or overwrites.
  void set(uint64_t k, int32_t v) {
    if ((size_ + 1) * 10 > (mask_ + 1) * 6) grow();
    size_t i = mix(k) & mask_;
    while (keys_[i] != kEmpty) {
      if (keys_[i] == k) {
        vals_[i] = v;
        return;
      }
      i = (i + 1) & mask_;
    }
    keys_[i] = k;
    vals_[i] = v;
    ++size_;
  }

  bool erase(uint64_t k) {
    size_t i = mix(k) & mask_;
    while (keys_[i] != k) {
      if (keys_[i] == kEmpty) return false;
      i = (i + 1) & mask_;
    }
    size_t j = i;
    while (true) {
      j = (j + 1) & mask_;
      if (keys_[j] == kEmpty) break;
      const size_t home = mix(keys_[j]) & mask_;
      // Move j back into the hole unless its home lies cyclically inside (i, j].
      if (((j - home) & mask_) >= ((j - i) & mask_)) {
        keys_[i] = keys_[j];
        vals_[i] = vals_[j];
        i = j;
      }
    }
    keys_[i] = kEmpty;
    --size_;
    return true;
  }

 private:
  static uint64_t mix(uint64_t k) {
    k ^= k >> 32;
    k *= 0xd6e8feb86659fd93ull;
    k ^= k >> 32;
    k *= 0xd6e8feb86659fd93ull;
    k ^= k >> 32;
    return k;
  }
  void grow() {
    std::vector<uint64_t> ok;
    std::vector<int32_t> ov;
    ok.swap(keys_);
    ov.swap(vals_);
    const size_t c = ok.size() * 2;
    keys_.assign(c, kEmpty);
    vals_.assign(c, 0);
    mask_ = c - 1;
    size_ = 0;
    for (size_t i = 0; i < ok.size(); ++i)
      if (ok[i] != kEmpty) set(ok[i], ov[i]);
  }

  std::vector<uint64_t> keys_;
  std::vector<int32_t> vals_;
  size_t mask_ = 0, size_ = 0;
};

}  // namespace g1rt
