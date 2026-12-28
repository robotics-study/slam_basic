#pragma once

// FAB-MAP: the probability that two images show the same place (Cummins & Newman, IJRR
// 27(6), 2008). C++ mirror of python/slam/place_recognition/fab_map.py, same operation order.
//
// An image is the set of its visual words. Words that belong to the same object appear
// together, so they are not independent evidence. Their joint distribution is approximated by
// the tree of pairwise dependences with the largest total mutual information (Chow & Liu, IEEE
// Trans. Inf. Theory 14(3), 1968), learned from training images. A place that is not in the map
// is represented by the training images. Simplification: every image is a place of its own,
// seen once.

#include <array>
#include <utility>
#include <vector>

namespace slam::place_recognition {

using Words = std::vector<int>;

// p(z_1 ... z_n) = product of p(z_q | z_parent(q)); the root has parent -1.
struct DependenceTree {
  std::vector<int> parent;
  std::vector<double> marginal;              // p(z_q = 1)
  std::vector<std::array<double, 2>> given;  // p(z_q = 1 | z_parent = 0), (... = 1)
};

// Of two binary variables, in nats, from the counts of their four combinations.
double mutual_information(int n11, int n10, int n01, int n00);

// No dependences at all (naive Bayes), for comparison.
DependenceTree independent_words(const std::vector<Words>& images, int size);
// The maximum spanning tree of the mutual information, grown from word 0 (Prim). A
// conditional is the observed frequency, with the marginal counted as one observation.
DependenceTree chow_liu(const std::vector<Words>& images, int size);

// How reliably a word that exists at a place appears in its image.
struct Detector {
  double seen = 0.8;         // p(z = 1 | e = 1)
  double false_rate = 0.07;  // p(z = 1 | e = 0)
};

// p(z_q = z | z_parent, L) for a place L whose image had z_q = z_place. Sums over e_q, the
// existence of the word there; e_q and z_parent are independent given z_q.
double word_likelihood(int z, int z_parent, int z_place, double marginal,
                       const std::array<double, 2>& given, const Detector& detector);

struct Posterior {
  std::vector<double> places;  // probability of each compared place
  double fresh = 1.0;          // probability of a place that is not in the map
};

// Places are added in the order of the images. `posterior` compares an image with the first
// `count` places and with a place that is not in the map.
class FabMap {
 public:
  FabMap(const DependenceTree& tree, const std::vector<Words>& training, const Detector& detector,
         double p_new = 0.9);

  void add(const Words& words);
  // The prior is p_new for a new place and uniform over the others.
  Posterior posterior(const Words& words, int count) const;

 private:
  using Occurrence = std::vector<char>;
  Occurrence occurrence(const Words& words) const;
  double log_likelihood(const Occurrence& z, const Occurrence& place) const;

  std::vector<int> parent_;
  double p_new_;
  // log p(z_q | z_parent, z_place), indexed 4 z + 2 z_parent + z_place.
  std::vector<std::array<double, 8>> table_;
  std::vector<Occurrence> elsewhere_;
  std::vector<Occurrence> places_;
};

struct Neighborhood {
  int place = -1;
  double probability = 0.0;
};

// The most probable place and the total probability of the places at most `near` images away
// from it. Neighboring images show the same surroundings and share the probability. (-1, 0)
// without places.
Neighborhood strongest_neighborhood(const std::vector<double>& probabilities, int near = 3);

}  // namespace slam::place_recognition
