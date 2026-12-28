#include "slam/core/bag_of_words.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

#include "slam/core/points.hpp"

namespace slam::core {

namespace {

// The medians usually settle in fewer rounds. The bound keeps the training time linear.
constexpr int kMaxRounds = 12;

using Descriptors = std::vector<Descriptor>;

// k-means++ (Arthur & Vassilvitskii, SODA 2007): every further center is an item drawn with
// probability proportional to its squared distance from the nearest center. Fewer than k
// centers when there are fewer different items.
Descriptors seeds(const Descriptors& items, int k, Rng& rng) {
  Descriptors centers{items[static_cast<size_t>(rng.below(static_cast<int>(items.size())))]};
  std::vector<int> gap;
  for (const Descriptor& x : items) gap.push_back(hamming(x, centers[0]));
  while (static_cast<int>(centers.size()) < k) {
    long long total = 0;
    for (int g : gap) total += static_cast<long long>(g) * g;
    if (total == 0) break;
    const double target = rng.uniform01() * static_cast<double>(total);
    long long reached = 0;
    size_t chosen = 0;
    for (size_t i = 0; i < items.size(); ++i) {
      reached += static_cast<long long>(gap[i]) * gap[i];
      if (gap[i] > 0) chosen = i;
      if (static_cast<double>(reached) > target) break;
    }
    centers.push_back(items[chosen]);
    for (size_t i = 0; i < items.size(); ++i) {
      gap[i] = std::min(gap[i], hamming(items[i], centers.back()));
    }
  }
  return centers;
}

std::vector<int> assign(const Descriptors& items, const Descriptors& centers) {
  std::vector<int> out;
  out.reserve(items.size());
  for (const Descriptor& x : items) {
    int best = 0, distance = kDescriptorBits + 1;
    for (size_t c = 0; c < centers.size(); ++c) {
      const int h = hamming(x, centers[c]);
      if (h < distance) {
        distance = h;
        best = static_cast<int>(c);
      }
    }
    out.push_back(best);
  }
  return out;
}

// Moves every center to the bit string with the smallest sum of distances to its cluster:
// the majority of every bit, and 0 when both values are equally frequent. The center of an
// empty cluster stays.
void move_to_medians(const Descriptors& items, const std::vector<int>& member,
                     Descriptors& centers) {
  std::vector<std::array<int, kDescriptorBits>> ones(centers.size());
  std::vector<int> count(centers.size(), 0);
  for (auto& bits : ones) bits.fill(0);
  for (size_t i = 0; i < items.size(); ++i) {
    const size_t c = static_cast<size_t>(member[i]);
    ++count[c];
    for (size_t k = 0; k < kDescriptorBits; ++k) {
      ones[c][k] += static_cast<int>((items[i][k >> 5] >> (k & 31)) & 1U);
    }
  }
  for (size_t c = 0; c < centers.size(); ++c) {
    if (count[c] == 0) continue;
    centers[c].fill(0);
    for (size_t k = 0; k < kDescriptorBits; ++k) {
      if (2 * ones[c][k] > count[c]) centers[c][k >> 5] |= 1U << (k & 31);
    }
  }
}

struct Clusters {
  Descriptors centers;
  std::vector<int> member;
};

// Centers and the cluster of every item. Empty clusters are left out.
Clusters cluster(const Descriptors& items, int k, Rng& rng) {
  Descriptors centers = seeds(items, k, rng);
  std::vector<int> member = assign(items, centers);
  for (int round = 0; round < kMaxRounds; ++round) {
    move_to_medians(items, member, centers);
    std::vector<int> again = assign(items, centers);
    if (again == member) break;
    member = std::move(again);
  }
  const std::set<int> used(member.begin(), member.end());
  std::vector<int> number(centers.size(), -1);
  Clusters out;
  for (int c : used) {
    number[static_cast<size_t>(c)] = static_cast<int>(out.centers.size());
    out.centers.push_back(centers[static_cast<size_t>(c)]);
  }
  for (int m : member) out.member.push_back(number[static_cast<size_t>(m)]);
  return out;
}

int grow(Vocabulary& tree, const Descriptor& center, const Descriptors& items, int level,
         int branching, int depth, Rng& rng) {
  const int at = static_cast<int>(tree.nodes.size());
  tree.nodes.push_back({center, {}, -1});
  const bool uniform = std::all_of(items.begin(), items.end(),
                                   [&](const Descriptor& x) { return x == items.front(); });
  if (level == depth || uniform) {
    tree.nodes.back().word = tree.size++;
    return at;
  }
  const Clusters found = cluster(items, branching, rng);
  std::vector<int> children;
  for (size_t c = 0; c < found.centers.size(); ++c) {
    Descriptors inside;
    for (size_t i = 0; i < items.size(); ++i) {
      if (found.member[i] == static_cast<int>(c)) inside.push_back(items[i]);
    }
    children.push_back(grow(tree, found.centers[c], inside, level + 1, branching, depth, rng));
  }
  tree.nodes[static_cast<size_t>(at)].children = std::move(children);
  return at;
}

}  // namespace

std::vector<int> Vocabulary::path(const Descriptor& descriptor) const {
  std::vector<int> out;
  const std::vector<int>* children = &nodes[0].children;
  while (!children->empty()) {
    int best = 0, distance = kDescriptorBits + 1;
    for (int c : *children) {
      const int h = hamming(descriptor, nodes[static_cast<size_t>(c)].center);
      if (h < distance) {
        distance = h;
        best = c;
      }
    }
    out.push_back(best);
    children = &nodes[static_cast<size_t>(best)].children;
  }
  return out;
}

int Vocabulary::word(const Descriptor& descriptor) const {
  const std::vector<int> found = path(descriptor);
  return nodes[found.empty() ? 0 : static_cast<size_t>(found.back())].word;
}

std::vector<int> Vocabulary::words(const std::vector<Descriptor>& descriptors) const {
  std::vector<int> out;
  out.reserve(descriptors.size());
  for (const Descriptor& d : descriptors) out.push_back(word(d));
  return out;
}

Vocabulary train_vocabulary(const std::vector<Descriptor>& descriptors, int branching, int depth,
                            Rng& rng) {
  if (branching < 2 || depth < 1 || descriptors.empty()) {
    throw std::invalid_argument(
        "vocabulary: branching >= 2, depth >= 1 and descriptors required");
  }
  Vocabulary tree;
  grow(tree, Descriptor{}, descriptors, 0, branching, depth, rng);
  return tree;
}

std::vector<double> idf(const std::vector<std::vector<int>>& images, int size) {
  std::vector<int> counts(static_cast<size_t>(size), 0);
  for (const std::vector<int>& words : images) {
    for (int w : std::set<int>(words.begin(), words.end())) ++counts[static_cast<size_t>(w)];
  }
  const double n = static_cast<double>(images.size());
  std::vector<double> out;
  for (int c : counts) out.push_back(c > 0 ? std::log(n / static_cast<double>(c)) : 0.0);
  return out;
}

BowVector bow_vector(const std::vector<int>& words, const std::vector<double>& weights) {
  std::map<int, int> counts;
  for (int w : words) ++counts[w];
  BowVector out;
  double total = 0.0;
  for (const auto& [w, count] : counts) {
    const double weight = weights[static_cast<size_t>(w)];
    if (weight <= 0.0) continue;
    out.emplace_back(w, static_cast<double>(count) * weight);
    total += out.back().second;
  }
  for (auto& entry : out) entry.second /= total;
  return out;
}

double similarity(const BowVector& a, const BowVector& b) {
  double total = 0.0;
  auto other = b.begin();
  for (const auto& [w, x] : a) {
    while (other != b.end() && other->first < w) ++other;
    if (other != b.end() && other->first == w) total += std::min(x, other->second);
  }
  return total;
}

int InvertedIndex::add(const BowVector& vector) {
  for (const auto& [w, x] : vector) postings_[static_cast<size_t>(w)].emplace_back(images_, x);
  return images_++;
}

std::vector<double> InvertedIndex::scores(const BowVector& vector) const {
  std::vector<double> out(static_cast<size_t>(images_), 0.0);
  for (const auto& [w, x] : vector) {
    for (const auto& [image, y] : postings_[static_cast<size_t>(w)]) {
      out[static_cast<size_t>(image)] += std::min(x, y);
    }
  }
  return out;
}

int InvertedIndex::visited(const BowVector& vector) const {
  size_t out = 0;
  for (const auto& [w, x] : vector) out += postings_[static_cast<size_t>(w)].size();
  return static_cast<int>(out);
}

}  // namespace slam::core
