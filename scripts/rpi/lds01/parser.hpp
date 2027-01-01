#pragma once
#include <algorithm>
#include <array>
#include <cstdint>

// LDS-01: 60 ordered groups, six samples per group. Only expose a
// revolution after the final group. Never fill holes with old samples.
class Parser {
  std::array<uint8_t, 42> buf{};
  unsigned used = 0, next = 0, speed_sum = 0;

  unsigned word(unsigned i) const {
    return buf[i] | (unsigned(buf[i+1]) << 8);
  }
  bool valid() const {
    uint8_t sum = 0;
    for (unsigned i = 0; i < 41; ++i) sum += buf[i];
    return sum == 255 && buf[40] == buf[41] && word(2) != 0;
  }
  void abandon() {
    if (next) ++dropped;
    next = speed_sum = 0;
  }

 public:
  std::array<uint16_t, 360> range_mm{}, intensity{};
  unsigned bad = 0, dropped = 0;
  float rpm() const { return speed_sum / 600.f; }
  void reset() { used = 0; abandon(); }

  bool push(uint8_t b) {
    if (!used && b != 0xfa) return false;
    buf[used++] = b;
    if (used == 2 && (b < 0xa0 || b > 0xdb)) {
      used = b == 0xfa ? 1 : 0;
      return false;
    }
    if (used != buf.size()) return false;
    if (!valid()) {
      ++bad;
      abandon();
      // A short packet may already contain the next header.
      unsigned i = 1;
      while (i < used && (buf[i] != 0xfa ||
             (i+1 < used && (buf[i+1] < 0xa0 || buf[i+1] > 0xdb)))) ++i;
      std::move(buf.begin()+i, buf.end(), buf.begin());
      used -= i;
      return false;
    }
    used = 0;
    const unsigned group = buf[1] - 0xa0;
    if (group != next) abandon();
    if (group != next) return false;
    if (!group) speed_sum = 0;
    speed_sum += word(2);
    for (unsigned j = 0; j < 6; ++j) {
      const unsigned ray = 359 - 6*group - j;
      intensity[ray] = word(4 + j*6);
      range_mm[ray] = word(6 + j*6);
    }
    if (++next < 60) return false;
    next = 0;
    return true;
  }
};

// Limit start commands while the rotor could be stalled. Mere arrival of
// corrupt serial traffic is not evidence that scanning has resumed.
class RetryBudget {
  unsigned remaining = 3;
 public:
  bool take() {
    if (!remaining) return false;
    --remaining;
    return true;
  }
  void recovered() { remaining = 3; }
};
