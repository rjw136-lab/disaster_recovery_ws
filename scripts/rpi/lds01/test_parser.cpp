#include "parser.hpp"
#include <cassert>
#include <vector>

int main() {
  RetryBudget retries;
  assert(retries.take() && retries.take() && retries.take());
  assert(!retries.take() && !retries.take());
  retries.recovered();
  assert(retries.take());
  std::vector<uint8_t> data;
  for (int i=0; i<60; ++i) {
    uint8_t p[42] = {0xfa, uint8_t(160+i), 0xb8, 0x0b, 7, 1, 232, 3};
    unsigned sum = 0;
    for (int j=0; j<40; ++j) sum += p[j];
    p[41] = p[40] = uint8_t(~sum);
    data.insert(data.end(), p, p+42);
  }
  Parser parser;
  int count = 0;
  auto feed = [&](const auto &bytes) {
    for (auto b : bytes) if (parser.push(b)) {
      ++count;
      assert(parser.rpm() == 300);
      assert(parser.range_mm[359] == 1000 && parser.intensity[359] == 263);
      assert(parser.range_mm[0] == 0 && parser.range_mm[5] == 1000);
    }
  };
  feed(data);
  assert(count == 1);
  for (int index : {0, 1, 42+9, 41, 2519}) {
    auto broken = data;
    broken[index] ^= 1;
    feed(broken);
  }
  auto lost = data;
  lost.erase(lost.begin()+145);
  feed(lost);
  feed(std::vector<uint8_t>(data.begin(), data.begin()+168));
  parser.reset();
  feed(std::vector<uint8_t>(data.begin()+168, data.end()));
  auto reordered = data;
  std::swap_ranges(reordered.begin()+42, reordered.begin()+84, reordered.begin()+84);
  feed(reordered);
  assert(count == 1);
  feed(std::vector<uint8_t>{0xfa, 0xa0, 0xfa});
  feed(data);
  assert(count == 2);
}
