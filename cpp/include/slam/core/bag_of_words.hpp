#pragma once

// Bags of binary words: an image as a sparse vector of visual words. C++ mirror of
// python/slam/core/bag_of_words.py, same operation order.
//
// A vocabulary tree (Nistér & Stewénius, CVPR 2006) maps a descriptor to a word by greedy
// descent. The tree is trained on binary descriptors by k-medians with the seeding of
// k-means++, as in Gálvez-López & Tardós (T-RO 28(5), 2012). An image becomes the tf-idf
// vector of its words, normalized to sum 1, and an inverted index scores it against all
// stored images at once.

#include <utility>
#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// (word, weight) with ascending word; the weights are positive and sum to 1.
using BowVector = std::vector<std::pair<int, double>>;

struct VocabularyNode {
  Descriptor center{};
  std::vector<int> children;  // indices of nodes; empty for a word
  int word = -1;              // -1 for an inner node
};

struct Vocabulary {
  std::vector<VocabularyNode> nodes;  // nodes[0] is the root, whose center is not used
  int size = 0;                       // number of words

  // Nodes from the first level to the word; at each node the nearest child, the first one
  // on a tie.
  std::vector<int> path(const Descriptor& descriptor) const;
  int word(const Descriptor& descriptor) const;
  std::vector<int> words(const std::vector<Descriptor>& descriptors) const;
};

// A tree with at most branching^depth words. A node is not divided further when its
// descriptors are all equal. Nodes and words are numbered depth first. Throws
// std::invalid_argument unless branching >= 2, depth >= 1 and there are descriptors.
Vocabulary train_vocabulary(const std::vector<Descriptor>& descriptors, int branching, int depth,
                            Rng& rng);

// ln(N / n) for every word, n of the N images containing it. A word that no image contains
// has weight 0, because its frequency is unknown.
std::vector<double> idf(const std::vector<std::vector<int>>& images, int size);

// Occurrences of each word times its idf, divided by the sum. Words of weight 0 are left
// out; empty when none remains.
BowVector bow_vector(const std::vector<int>& words, const std::vector<double>& weights);

// 1 - |a - b|_1 / 2, which is the sum of the smaller weight over the common words.
double similarity(const BowVector& a, const BowVector& b);

// For every word the images that contain it, with the weight there.
class InvertedIndex {
 public:
  explicit InvertedIndex(int size) : postings_(static_cast<size_t>(size)) {}

  // Stores the image and returns its number.
  int add(const BowVector& vector);
  // `similarity` to every stored image. Only images that share a word are touched.
  std::vector<double> scores(const BowVector& vector) const;
  // Number of stored entries that `scores` reads.
  int visited(const BowVector& vector) const;
  int images() const { return images_; }

 private:
  std::vector<std::vector<std::pair<int, double>>> postings_;
  int images_ = 0;
};

}  // namespace slam::core
