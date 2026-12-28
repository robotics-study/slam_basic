#include "slam/graph_based/variable_ordering.hpp"

#include <algorithm>
#include <array>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>

#include "slam/core/least_squares.hpp"

namespace slam::graph_based {

using core::Matrix;
using core::Point;
using core::Vector;

namespace {

// Three variables or fewer cannot be split into two halves and a separator.
constexpr size_t kSmallestSplit = 4;

using Neighbors = std::vector<std::set<int>>;

Neighbors neighbors_of(int count, const std::vector<Pair>& links) {
  Neighbors near(count);
  for (const auto& [i, j] : links) {
    near[i].insert(j);
    near[j].insert(i);
  }
  return near;
}

// Take v out of the graph and link its neighbors. Returns them; new links go to `fill`.
std::vector<int> remove(Neighbors& near, int v, std::vector<Pair>* fill) {
  const std::vector<int> rest(near[v].begin(), near[v].end());
  for (size_t k = 0; k < rest.size(); ++k) {
    near[rest[k]].erase(v);
    for (size_t m = k + 1; m < rest.size(); ++m) {
      if (!near[rest[k]].insert(rest[m]).second) continue;
      near[rest[m]].insert(rest[k]);
      if (fill != nullptr) fill->push_back({rest[k], rest[m]});
    }
  }
  near[v].clear();
  return rest;
}

double coordinate(const Point& p, int axis) { return axis == 0 ? p.x : p.y; }

std::vector<int> split(const std::vector<int>& part, const Neighbors& near,
                       const std::vector<Point>& positions) {
  if (part.size() < kSmallestSplit) return part;
  std::array<std::vector<double>, 2> sorted;
  for (int axis : {0, 1}) {
    for (int v : part) sorted[axis].push_back(coordinate(positions[v], axis));
    std::sort(sorted[axis].begin(), sorted[axis].end());
  }
  const auto span = [&](int axis) { return sorted[axis].back() - sorted[axis].front(); };
  const int longer = span(0) >= span(1) ? 0 : 1;
  for (int axis : {longer, 1 - longer}) {
    const double cut = sorted[axis][part.size() / 2];
    std::vector<int> low, rest, separator;
    for (int v : part) {
      if (coordinate(positions[v], axis) < cut) low.push_back(v);
    }
    if (low.empty()) continue;
    for (int v : part) {
      if (coordinate(positions[v], axis) < cut) continue;
      const bool touches =
          std::any_of(low.begin(), low.end(), [&](int u) { return near[v].contains(u); });
      (touches ? separator : rest).push_back(v);
    }
    std::vector<int> order = split(low, near, positions);
    const std::vector<int> second = split(rest, near, positions);
    order.insert(order.end(), second.begin(), second.end());
    order.insert(order.end(), separator.begin(), separator.end());
    return order;
  }
  return part;
}

}  // namespace

// --- structure ---

Elimination eliminate(int count, const std::vector<Pair>& links, const std::vector<int>& order) {
  Neighbors near = neighbors_of(count, links);
  Elimination out;
  for (int v : order) {
    for (int u : remove(near, v, &out.fill)) out.columns.push_back({u, v});
  }
  return out;
}

Cost cost(const Elimination& elimination, const std::vector<int>& order,
          const std::vector<int>& dims) {
  std::vector<int> below(dims.size(), 0);
  for (const auto& [u, v] : elimination.columns) below[v] += dims[u];
  Cost out;
  for (int v : order) {
    for (int c = 0; c < dims[v]; ++c) {
      const long long k = dims[v] - c + below[v];
      out.nnz += k;
      out.operations += k * k;
    }
  }
  return out;
}

// --- orders ---

std::vector<int> minimum_degree(int count, const std::vector<Pair>& links) {
  Neighbors near = neighbors_of(count, links);
  std::vector<int> left(count);
  std::iota(left.begin(), left.end(), 0);
  std::vector<int> order;
  while (!left.empty()) {
    // min_element returns the first of equal elements, and `left` stays ascending.
    const auto next = std::min_element(
        left.begin(), left.end(), [&](int a, int b) { return near[a].size() < near[b].size(); });
    const int v = *next;
    left.erase(next);
    order.push_back(v);
    remove(near, v, nullptr);
  }
  return order;
}

std::vector<int> nested_dissection(const std::vector<Pair>& links,
                                   const std::vector<Point>& positions) {
  std::vector<int> all(positions.size());
  std::iota(all.begin(), all.end(), 0);
  return split(all, neighbors_of(static_cast<int>(positions.size()), links), positions);
}

// --- numbers ---

double Conditional::mean(const std::map<int, double>& x) const {
  double value = d;
  for (const auto& [u, s] : parents) value -= s * x.at(u);
  return value / r;
}

std::pair<Conditional, std::vector<Row>> eliminate_variable(const std::vector<Row>& rows, int v) {
  std::vector<Row> left;
  std::vector<const Row*> touching;
  std::set<int> others;
  for (const Row& row : rows) {
    if (!row.coefficients.contains(v)) {
      left.push_back(row);
      continue;
    }
    touching.push_back(&row);
    for (const auto& [u, value] : row.coefficients) {
      if (u != v) others.insert(u);
    }
  }
  if (touching.empty()) {
    throw std::invalid_argument("variable " + std::to_string(v) + " has no factor");
  }
  std::vector<int> keys{v};
  keys.insert(keys.end(), others.begin(), others.end());
  // householder_qr needs at least as many rows as columns. Zero rows say nothing.
  const size_t height = std::max(touching.size(), keys.size());
  Matrix a = core::zeros(static_cast<int>(height), static_cast<int>(keys.size()));
  Vector b(height, 0.0);
  for (size_t i = 0; i < touching.size(); ++i) {
    b[i] = touching[i]->rhs;
    for (size_t k = 0; k < keys.size(); ++k) {
      const auto found = touching[i]->coefficients.find(keys[k]);
      if (found != touching[i]->coefficients.end()) a[i][k] = found->second;
    }
  }
  const auto [r, d] = core::householder_qr(a, b);
  // A reflection may leave a negative diagonal. Flipping a row keeps the factor.
  const double sign = r[0][0] > 0.0 ? 1.0 : -1.0;
  Conditional conditional{v, sign * r[0][0], {}, sign * d[0]};
  for (size_t k = 1; k < keys.size(); ++k) conditional.parents[keys[k]] = sign * r[0][k];
  for (size_t i = 1; i < std::min(keys.size(), touching.size()); ++i) {
    Row row{{}, d[i]};
    for (size_t k = i; k < keys.size(); ++k) row.coefficients[keys[k]] = r[i][k];
    left.push_back(std::move(row));
  }
  return {std::move(conditional), std::move(left)};
}

std::vector<Conditional> bayes_net(std::vector<Row> rows, const std::vector<int>& order) {
  std::vector<Conditional> out;
  for (int v : order) {
    auto [conditional, left] = eliminate_variable(rows, v);
    out.push_back(std::move(conditional));
    rows = std::move(left);
  }
  return out;
}

std::map<int, double> back_substitute(const std::vector<Conditional>& net) {
  std::map<int, double> x;
  for (auto c = net.rbegin(); c != net.rend(); ++c) x[c->variable] = c->mean(x);
  return x;
}

}  // namespace slam::graph_based
