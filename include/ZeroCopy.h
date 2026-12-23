#pragma once
// Zero-copy pipeline and snapshot templates for cycle-accurate hardware modeling:
//   - ShiftRing<T, D> (sring): O(1) index-flipping pipeline shift register (0-byte stage shifts).
//   - CowSliceRef<T, W> (cowref): Copy-on-Write reference to a W-element slice of a table/SRAM.
//     Zero copy on the >99% cycles without a same-set write conflict; exact backup on conflict.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

template <typename T, size_t D>
class ShiftRing {
  static_assert(D >= 2, "ShiftRing depth D must be >= 2");
  T buf_[D]{};
  size_t head_ = 0;

  size_t phys(size_t k) const {
    if constexpr ((D & (D - 1)) == 0) {
      return (head_ + k) & (D - 1);
    } else {
      const size_t p = head_ + k;
      return (p >= D) ? (p - D) : p;
    }
  }

public:
  static constexpr size_t kDepth = D;

  T &stage(size_t k) { return buf_[phys(k)]; }
  const T &stage(size_t k) const { return buf_[phys(k)]; }
  T &operator[](size_t k) { return stage(k); }
  const T &operator[](size_t k) const { return stage(k); }

  // Advance every stage forward by 1: new stage(k) == old stage(k - 1), new stage(0) is recycled oldest slot.
  void shift() {
    if constexpr (D == 2) {
      head_ ^= 1u;
    } else {
      head_ = (head_ == 0) ? (D - 1) : (head_ - 1);
    }
  }

  void reset() {
    head_ = 0;
    for (size_t i = 0; i < D; ++i) buf_[i] = T{};
  }
};

template <typename T, size_t W>
class CowSliceRef {
  static_assert(W > 0, "CowSliceRef width W must be > 0");
  bool valid_ = false;
  bool snapped_ = false;
  uint32_t set_ = 0;
  T backup_[W]{};

public:
  static constexpr size_t kWidth = W;

  CowSliceRef() = default;
  CowSliceRef(const CowSliceRef &o) : valid_(o.valid_), snapped_(o.snapped_), set_(o.set_) {
    if (__builtin_expect(snapped_, 0)) {
      if constexpr (std::is_trivially_copyable_v<T>) {
        std::memcpy(backup_, o.backup_, sizeof(T) * W);
      } else {
        for (size_t w = 0; w < W; ++w) backup_[w] = o.backup_[w];
      }
    }
  }
  CowSliceRef &operator=(const CowSliceRef &o) {
    if (this == &o) return *this;
    valid_ = o.valid_;
    snapped_ = o.snapped_;
    set_ = o.set_;
    if (__builtin_expect(snapped_, 0)) {
      if constexpr (std::is_trivially_copyable_v<T>) {
        std::memcpy(backup_, o.backup_, sizeof(T) * W);
      } else {
        for (size_t w = 0; w < W; ++w) backup_[w] = o.backup_[w];
      }
    }
    return *this;
  }

  void reset() {
    valid_ = false;
    snapped_ = false;
    set_ = 0;
  }

  // Bind reference to table slice [set * W .. set * W + W - 1] with zero copy.
  void bind(uint32_t set) {
    valid_ = true;
    snapped_ = false;
    set_ = set;
  }

  bool valid() const { return valid_; }
  bool snapped() const { return snapped_; }
  uint32_t set() const { return set_; }

  // Must be invoked immediately BEFORE mutating table slice `wr_set`.
  // Takes an exact copy of the pre-write slice only on the rare same-set conflict.
  void on_write(uint32_t wr_set, const T *table_base) {
    if (__builtin_expect(valid_ && !snapped_ && set_ == wr_set, 0)) {
      const T *src = table_base + static_cast<size_t>(set_) * W;
      if constexpr (std::is_trivially_copyable_v<T>) {
        std::memcpy(backup_, src, sizeof(T) * W);
      } else {
        for (size_t w = 0; w < W; ++w) backup_[w] = src[w];
      }
      snapped_ = true;
    }
  }

  // Force snapshot immediately (e.g. if the reference must outlive untracked bulk resets).
  void materialize(const T *table_base) {
    if (valid_ && !snapped_) {
      const T *src = table_base + static_cast<size_t>(set_) * W;
      if constexpr (std::is_trivially_copyable_v<T>) {
        std::memcpy(backup_, src, sizeof(T) * W);
      } else {
        for (size_t w = 0; w < W; ++w) backup_[w] = src[w];
      }
      snapped_ = true;
    }
  }

  const T *data(const T *table_base) const {
    return snapped_ ? backup_ : (table_base + static_cast<size_t>(set_) * W);
  }
};

template <typename T, size_t D>
using sring = ShiftRing<T, D>;

template <typename T, size_t W>
using cowref = CowSliceRef<T, W>;
