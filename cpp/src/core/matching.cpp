#include "slam/core/matching.hpp"

#include "slam/core/points.hpp"

namespace slam::core {

std::vector<Match> nearest(const std::vector<Descriptor>& query,
                           const std::vector<Descriptor>& train) {
  std::vector<Match> found;
  if (train.empty()) return found;
  found.reserve(query.size());
  for (size_t i = 0; i < query.size(); ++i) {
    Match m;
    m.query = static_cast<int>(i);
    for (size_t j = 0; j < train.size(); ++j) {
      const int h = hamming(query[i], train[j]);
      if (h < m.distance) {
        m.second = m.distance;
        m.distance = h;
        m.train = static_cast<int>(j);
      } else if (h < m.second) {
        m.second = h;
      }
    }
    found.push_back(m);
  }
  return found;
}

std::vector<Match> match(const std::vector<Descriptor>& query, const std::vector<Descriptor>& train,
                         int max_distance, double ratio, bool mutual) {
  const std::vector<Match> back = mutual ? nearest(train, query) : std::vector<Match>{};
  std::vector<Match> out;
  for (const Match& m : nearest(query, train)) {
    if (m.distance > max_distance) continue;
    if (ratio <= 1.0 && !(m.distance < ratio * m.second)) continue;
    if (mutual && back[static_cast<size_t>(m.train)].train != m.query) continue;
    out.push_back(m);
  }
  return out;
}

}  // namespace slam::core
