#pragma once
#include <fstream>
#include <map>
#include <cstdlib>
namespace eskf_localizer::parked {
// Immutable per-process research input. Half-open intervals in physical ns.
inline double age(int64_t t)
{
  static const auto intervals = [] {
    std::map<int64_t,int64_t> result;
    if (auto path = std::getenv("FA73_INTERVALS")) {
      std::ifstream f(path);
      if (!f) throw std::runtime_error("missing qualification file");
      int64_t a,b;
      while (f >> a) {
        if (!(f >> b) || a >= b || (!result.empty() && result.rbegin()->second > a))
          throw std::runtime_error("bad qualification interval");
        result.emplace(a,b);
      }
      if (!f.eof()) throw std::runtime_error("bad qualification file");
    }
    return result;
  }();
  auto i = intervals.upper_bound(t);
  if (i == intervals.begin()) return -1.;
  --i;
  return t < i->second ? (t - i->first)*1e-9 : -1.;
}
}
