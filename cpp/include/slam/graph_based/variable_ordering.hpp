#pragma once

// Variable elimination as a graph algorithm: fill-in, cost and elimination orders. C++
// mirror of python/slam/graph_based/variable_ordering.py.
//
// Eliminating a variable from a linear Gaussian factor graph takes the rows that contain it,
// reduces them by QR and leaves one conditional density of that variable and one new factor
// on its neighbors (Dellaert & Kaess, IJRR 2006). The conditionals together are the Bayes
// net, whose matrix is the upper triangular factor R of A = QR. Which blocks of R are nonzero
// depends only on the graph and the order.

#include <map>
#include <utility>
#include <vector>

#include "slam/core/types.hpp"

namespace slam::graph_based {

using Pair = std::pair<int, int>;

// --- structure ---

struct Elimination {
  std::vector<Pair> fill;     // links that the elimination created, i < j
  std::vector<Pair> columns;  // off-diagonal blocks of L = R^T as (later variable, eliminated)
};

struct Cost {
  long long nnz = 0;         // scalar entries of the triangular factor
  long long operations = 0;  // additions, multiplications, divisions, roots of Cholesky
  bool operator==(const Cost&) const = default;
};

// Remove the variables of `order` one at a time from the graph of `count` variables. Entries
// that cancel by coincidence are counted as nonzero.
Elimination eliminate(int count, const std::vector<Pair>& links, const std::vector<int>& order);

// A scalar column with k entries including the diagonal takes k^2 operations.
Cost cost(const Elimination& elimination, const std::vector<int>& order,
          const std::vector<int>& dims);

// --- orders ---

// The variable with the fewest neighbors goes next, ties by index.
std::vector<int> minimum_degree(int count, const std::vector<Pair>& links);

// A separator splits the graph, both halves go first and the separator last (George 1973).
// The halves are found from the positions of the variables.
std::vector<int> nested_dissection(const std::vector<Pair>& links,
                                   const std::vector<core::Point>& positions);

// --- numbers ---

// One linear factor on scalar variables: coefficients . x = rhs, unit variance.
struct Row {
  std::map<int, double> coefficients;
  double rhs = 0.0;
};

// r x_v + sum s_u x_u = d with unit variance, the density p(x_v | parents).
struct Conditional {
  int variable = 0;
  double r = 0.0;
  std::map<int, double> parents;
  double d = 0.0;

  double mean(const std::map<int, double>& x) const;
};

// Partial QR: reduce the rows that contain v to one conditional and a factor without v.
// Throws std::invalid_argument when no row contains v.
std::pair<Conditional, std::vector<Row>> eliminate_variable(const std::vector<Row>& rows, int v);

// The conditionals in the order of elimination. Together they are R x = d.
std::vector<Conditional> bayes_net(std::vector<Row> rows, const std::vector<int>& order);

// The maximum of the posterior, from the last variable to the first.
std::map<int, double> back_substitute(const std::vector<Conditional>& net);

}  // namespace slam::graph_based
