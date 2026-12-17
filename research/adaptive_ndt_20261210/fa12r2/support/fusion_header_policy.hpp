#pragma once
#include <cstdint>
namespace fa12r2 {
constexpr std::int64_t outputHeaderNs(std::int64_t source_header_ns, bool align_to_frame_end,
                                     bool deskew_was_applied,
                                     std::int64_t exposure_ns = 50'000'000LL) {
  return align_to_frame_end && deskew_was_applied ? source_header_ns + exposure_ns : source_header_ns;
}
}  // namespace fa12r2
