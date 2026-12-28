#include "slam/place_recognition/fab_map.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace slam::place_recognition {

namespace {

// Two values of the mutual information that differ by less are equal up to rounding.
constexpr double kTie = 1e-12;
// Bounds of the probability that a word exists at a place, before anything was seen there.
constexpr double kRare = 1e-3;

struct Counts {
  std::vector<std::vector<int>> both;  // images that contain both words
  std::vector<double> marginal;        // with one added success and failure, so never 0 or 1
};

Counts count(const std::vector<Words>& images, int size) {
  const size_t n = static_cast<size_t>(size);
  Counts out{std::vector<std::vector<int>>(n, std::vector<int>(n, 0)), {}};
  for (const Words& words : images) {
    const std::set<int> seen(words.begin(), words.end());
    for (int a : seen) {
      for (int b : seen) ++out.both[static_cast<size_t>(a)][static_cast<size_t>(b)];
    }
  }
  for (size_t q = 0; q < n; ++q) {
    out.marginal.push_back((static_cast<double>(out.both[q][q]) + 1.0) /
                           (static_cast<double>(images.size()) + 2.0));
  }
  return out;
}

}  // namespace

double mutual_information(int n11, int n10, int n01, int n00) {
  const double n = static_cast<double>(n11 + n10 + n01 + n00);
  double total = 0.0;
  auto add = [&](int joint, int a, int b) {
    if (joint == 0) return;
    total += static_cast<double>(joint) / n *
             std::log(static_cast<double>(joint) * n /
                      (static_cast<double>(a) * static_cast<double>(b)));
  };
  add(n11, n11 + n10, n11 + n01);
  add(n10, n11 + n10, n10 + n00);
  add(n01, n01 + n00, n11 + n01);
  add(n00, n01 + n00, n10 + n00);
  return total;
}

DependenceTree independent_words(const std::vector<Words>& images, int size) {
  DependenceTree out;
  out.parent.assign(static_cast<size_t>(size), -1);
  out.marginal = count(images, size).marginal;
  for (double m : out.marginal) out.given.push_back({m, m});
  return out;
}

DependenceTree chow_liu(const std::vector<Words>& images, int size) {
  const int n = static_cast<int>(images.size());
  const Counts counts = count(images, size);
  const auto& both = counts.both;
  auto information = [&](size_t a, size_t b) {
    const int n11 = both[a][b];
    const int n10 = both[a][a] - n11, n01 = both[b][b] - n11;
    return mutual_information(n11, n10, n01, n - n11 - n10 - n01);
  };

  const size_t total = static_cast<size_t>(size);
  DependenceTree out;
  out.parent.assign(total, -1);
  out.marginal = counts.marginal;
  std::vector<double> link(total);
  std::vector<int> nearest(total, 0);
  std::vector<size_t> outside;
  for (size_t q = 0; q < total; ++q) {
    link[q] = information(q, 0);
    if (q > 0) outside.push_back(q);
  }
  while (!outside.empty()) {
    size_t chosen = outside.front();
    for (size_t q : outside) {
      if (link[q] > link[chosen] + kTie) chosen = q;
    }
    out.parent[chosen] = nearest[chosen];
    outside.erase(std::find(outside.begin(), outside.end(), chosen));
    for (size_t q : outside) {
      const double value = information(q, chosen);
      if (value > link[q] + kTie) {
        link[q] = value;
        nearest[q] = static_cast<int>(chosen);
      }
    }
  }
  for (size_t q = 0; q < total; ++q) {
    const double m = out.marginal[q];
    if (out.parent[q] < 0) {
      out.given.push_back({m, m});
      continue;
    }
    const size_t p = static_cast<size_t>(out.parent[q]);
    const int together = both[q][p];
    out.given.push_back({(static_cast<double>(both[q][q] - together) + m) /
                             (static_cast<double>(n - both[p][p]) + 1.0),
                         (static_cast<double>(together) + m) /
                             (static_cast<double>(both[p][p]) + 1.0)});
  }
  return out;
}

double word_likelihood(int z, int z_parent, int z_place, double marginal,
                       const std::array<double, 2>& given, const Detector& detector) {
  double exists = (marginal - detector.false_rate) / (detector.seen - detector.false_rate);
  exists = std::min(1.0 - kRare, std::max(kRare, exists));
  const double hit = z_place ? detector.seen : 1.0 - detector.seen;
  const double miss = z_place ? detector.false_rate : 1.0 - detector.false_rate;
  const double here = hit * exists / (hit * exists + miss * (1.0 - exists));
  const double conditional = given[static_cast<size_t>(z_parent)];
  double total = 0.0;
  auto add = [&](double p_z1, double p_e) {
    const double yes = p_z1 * conditional / marginal;
    const double no = (1.0 - p_z1) * (1.0 - conditional) / (1.0 - marginal);
    total += p_e * (z ? yes : no) / (yes + no);
  };
  add(detector.seen, here);
  add(detector.false_rate, 1.0 - here);
  return total;
}

FabMap::FabMap(const DependenceTree& tree, const std::vector<Words>& training,
               const Detector& detector, double p_new)
    : parent_(tree.parent), p_new_(p_new) {
  for (size_t q = 0; q < parent_.size(); ++q) {
    std::array<double, 8> row{};
    for (int k = 0; k < 8; ++k) {
      row[static_cast<size_t>(k)] = std::log(word_likelihood(
          k >> 2, (k >> 1) & 1, k & 1, tree.marginal[q], tree.given[q], detector));
    }
    table_.push_back(row);
  }
  for (const Words& words : training) elsewhere_.push_back(occurrence(words));
}

FabMap::Occurrence FabMap::occurrence(const Words& words) const {
  Occurrence out(parent_.size(), 0);
  for (int w : words) out[static_cast<size_t>(w)] = 1;
  return out;
}

void FabMap::add(const Words& words) { places_.push_back(occurrence(words)); }

double FabMap::log_likelihood(const Occurrence& z, const Occurrence& place) const {
  double out = 0.0;
  for (size_t q = 0; q < parent_.size(); ++q) {
    const int above = parent_[q] >= 0 ? z[static_cast<size_t>(parent_[q])] : 0;
    out += table_[q][static_cast<size_t>(4 * z[q] + 2 * above + place[q])];
  }
  return out;
}

Posterior FabMap::posterior(const Words& words, int count) const {
  if (count == 0) return {};
  const Occurrence z = occurrence(words);
  std::vector<double> old, fresh;
  for (size_t i = 0; i < static_cast<size_t>(count); ++i) {
    old.push_back(log_likelihood(z, places_[i]));
  }
  for (const Occurrence& e : elsewhere_) fresh.push_back(log_likelihood(z, e));
  const double largest = std::max(*std::max_element(old.begin(), old.end()),
                                  *std::max_element(fresh.begin(), fresh.end()));
  double average = 0.0;
  for (double x : fresh) average += std::exp(x - largest);
  Posterior out;
  out.fresh = average / static_cast<double>(fresh.size()) * p_new_;
  double total = out.fresh;
  for (double x : old) {
    out.places.push_back(std::exp(x - largest) * (1.0 - p_new_) / static_cast<double>(count));
    total += out.places.back();
  }
  for (double& p : out.places) p /= total;
  out.fresh /= total;
  return out;
}

Neighborhood strongest_neighborhood(const std::vector<double>& probabilities, int near) {
  Neighborhood out;
  if (probabilities.empty()) return out;
  const auto best = std::max_element(probabilities.begin(), probabilities.end());
  out.place = static_cast<int>(best - probabilities.begin());
  const int last = std::min(static_cast<int>(probabilities.size()) - 1, out.place + near);
  for (int i = std::max(0, out.place - near); i <= last; ++i) {
    out.probability += probabilities[static_cast<size_t>(i)];
  }
  return out;
}

}  // namespace slam::place_recognition
