#pragma once
// DirtyArray<T, N> (darr): Hardware-style q/d double-buffered register array with compile-time
// dirty tracking. Reads go through q(i) (registered start-of-cycle value) or d(i) (const view of
// this cycle's next value, does not mark dirty); writes must go through w(i), which automatically
// marks slot i dirty. On seq(), only dirty slots are copied from d_ to q_ (0-cost skip when clean).
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

template <typename T, size_t N>
class DirtyArray {
  static_assert(N > 0, "DirtyArray size N must be > 0");
  static constexpr size_t kWords = (N + 63) / 64;

  T q_[N]{};
  T d_[N]{};
  uint64_t dirty_[kWords]{};

public:
  static constexpr size_t kSize = N;

  const T &q(size_t i) const { return q_[i]; }
  const T &d(size_t i) const { return d_[i]; }

  T &w(size_t i) {
    if constexpr (kWords == 1) {
      dirty_[0] |= (1ULL << i);
    } else {
      dirty_[i >> 6] |= (1ULL << (i & 63));
    }
    return d_[i];
  }

  void mark(size_t i) {
    if constexpr (kWords == 1) {
      dirty_[0] |= (1ULL << i);
    } else {
      dirty_[i >> 6] |= (1ULL << (i & 63));
    }
  }

  bool any_dirty() const {
    if constexpr (kWords == 1) {
      return dirty_[0] != 0;
    } else {
      uint64_t acc = 0;
      for (size_t w = 0; w < kWords; ++w) acc |= dirty_[w];
      return acc != 0;
    }
  }

  uint64_t dirty_mask() const {
    static_assert(kWords == 1, "dirty_mask() requires N <= 64");
    return dirty_[0];
  }

  const T *q_data() const { return q_; }
  const T *d_data() const { return d_; }

  // Direct mutable access for debug poison / checkpoint restore only.
  T &q_raw_mut(size_t i) { return q_[i]; }
  T &d_raw_mut(size_t i) { return d_[i]; }

  void reset() {
    for (size_t i = 0; i < N; ++i) {
      q_[i] = T{};
      d_[i] = T{};
    }
    for (size_t w = 0; w < kWords; ++w) dirty_[w] = 0;
  }

  void seq() {
    if constexpr (kWords == 1) {
      uint64_t m = dirty_[0];
      if (!m) return;
      dirty_[0] = 0;
      do {
        const size_t i = static_cast<size_t>(__builtin_ctzll(m));
        m &= m - 1;
        q_[i] = d_[i];
      } while (m);
    } else {
      for (size_t w = 0; w < kWords; ++w) {
        uint64_t m = dirty_[w];
        if (!m) continue;
        dirty_[w] = 0;
        const size_t base = w << 6;
        do {
          const size_t i = base + static_cast<size_t>(__builtin_ctzll(m));
          m &= m - 1;
          q_[i] = d_[i];
        } while (m);
      }
    }
  }

  // Commit dirty slots while invoking on_dirty(size_t i, const T &old_q, const T &new_d)
  // before q_[i] is overwritten with d_[i].
  template <typename Fn>
  void seq_with(Fn &&on_dirty) {
    if constexpr (kWords == 1) {
      uint64_t m = dirty_[0];
      if (!m) return;
      dirty_[0] = 0;
      do {
        const size_t i = static_cast<size_t>(__builtin_ctzll(m));
        m &= m - 1;
        on_dirty(i, static_cast<const T &>(q_[i]), static_cast<const T &>(d_[i]));
        q_[i] = d_[i];
      } while (m);
    } else {
      for (size_t w = 0; w < kWords; ++w) {
        uint64_t m = dirty_[w];
        if (!m) continue;
        dirty_[w] = 0;
        const size_t base = w << 6;
        do {
          const size_t i = base + static_cast<size_t>(__builtin_ctzll(m));
          m &= m - 1;
          on_dirty(i, static_cast<const T &>(q_[i]), static_cast<const T &>(d_[i]));
          q_[i] = d_[i];
        } while (m);
      }
    }
  }
};

template <typename T, size_t N>
using darr = DirtyArray<T, N>;
