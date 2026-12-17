#include "fusion_header_policy.hpp"
#include <cassert>
#include <cstdint>
int main() {
  constexpr std::int64_t input = 1'796'629'150'368'613'120LL;
  using fa12r2::outputHeaderNs;
  assert(outputHeaderNs(input,false,false)==input);
  assert(outputHeaderNs(input,true,false)==input);  // missing Kistler/static path
  assert(outputHeaderNs(input,true,false)==input);  // preintegrator not ready
  assert(outputHeaderNs(input,true,false)==input);  // CUDA/deskew fallback
  assert(outputHeaderNs(input,true,false,0)==input);
  assert(outputHeaderNs(input,true,true)==input+50'000'000LL);
  assert(outputHeaderNs(input,false,true)==input);
}
