// Rendered images, features, bags of words and place recognition. The first two tests repeat
// python/tests/test_image_matching_golden.py and must give the same numbers.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "slam/core/bag_of_words.hpp"
#include "slam/core/camera.hpp"
#include "slam/core/matching.hpp"
#include "slam/core/points.hpp"
#include "slam/core/render.hpp"
#include "slam/core/se3.hpp"
#include "slam/place_recognition/appearance_based.hpp"
#include "slam/place_recognition/fab_map.hpp"
#include "slam/visual_geometry/corner_detection.hpp"
#include "slam/visual_geometry/feature_matching.hpp"
#include "slam/visual_geometry/orb.hpp"

namespace {

using namespace slam::core;
namespace pr = slam::place_recognition;
namespace vg = slam::visual_geometry;

CameraConfig small_camera() {
  CameraConfig c;
  c.width = 120;
  c.height = 90;
  c.fx = c.fy = 100.0;
  c.cx = 60.0;
  c.cy = 45.0;
  c.depth_min = 0.1;
  c.depth_max = 20.0;
  return c;
}

template <class Range>
long long digest(const Range& values, long long out = 0) {
  for (const auto& v : values) out = (out * 31 + static_cast<long long>(v)) % 1000003;
  return out;
}

Descriptor ones(int n) {
  Descriptor out{};
  for (int k = 0; k < n; ++k) out[static_cast<size_t>(k >> 5)] |= 1U << (k & 31);
  return out;
}

TEST(ImageMatching, FeaturesEqualPython) {
  Rng rng(3);
  const CameraConfig camera = small_camera();
  const std::vector<Facet> scene = vg::room_corner(rng, false);
  const Pose3 first;
  const Pose3 second{from_rpy(0.0, -0.12, 0.05), {0.4, 0.0, 0.1}};
  const Image one = render(scene, camera, first, {}, rng);
  const Image two = render(scene, camera, second, {0.8, 12.0, 3.0}, rng);
  EXPECT_EQ(digest(one.data), 492859);
  EXPECT_EQ(digest(two.data), 773991);

  const vg::StructureTensor tensor = vg::structure_tensor(two, 1.5);
  EXPECT_EQ(vg::harris_response(tensor).at(40, 50), 0x1.edefb2b220dedp+10);
  EXPECT_EQ(vg::eigenvalues(tensor).first.at(40, 50), 0x1.93e1f198f1a50p+4);
  EXPECT_EQ(vg::scale_response(one, 40, 50, {2.0})[0], 0x1.ebddaa5e7a6e0p+4);
  const auto pixel = corresponding_pixel(scene, camera, first, second, {70.0, 40.0});
  ASSERT_TRUE(pixel.has_value());
  EXPECT_EQ(pixel->u, 0x1.1f3122c0b942ap+6);

  vg::OrbOptions options;
  options.count = 120;
  options.levels = 3;
  const auto a = vg::extract(one, options), b = vg::extract(two, options);
  ASSERT_EQ(a.size(), 120u);
  ASSERT_EQ(b.size(), 120u);
  EXPECT_EQ(a[7].angle, -0x1.85e579bb489afp+1);
  EXPECT_EQ(b[9].u, 0x1.cc00000000000p+5);
  std::vector<Descriptor> da, db;
  long long all = 0;
  for (const auto& f : a) all = digest(f.descriptor, all), da.push_back(f.descriptor);
  for (const auto& f : b) all = digest(f.descriptor, all), db.push_back(f.descriptor);
  EXPECT_EQ(all, 127644);
  const std::vector<Match> pairs = match(da, db);
  const vg::Judged truth = vg::judge(scene, camera, first, second, a, b, pairs);
  EXPECT_EQ(pairs.size(), 40u);
  EXPECT_EQ(std::count(truth.correct.begin(), truth.correct.end(), true), 40);
  EXPECT_EQ(truth.possible, 109);
  EXPECT_EQ(truth.visible, 117);
}

TEST(ImageMatching, PlacesEqualPython) {
  Rng rng(3);
  const CameraConfig camera = pr::corridor_camera();
  const pr::Style style = pr::draw_style(40, 3, rng);
  const auto training = pr::drive(pr::build(style, 0.4, false, rng), camera, 26, 2.0, 0.0, 30);
  const auto views = pr::drive(pr::build(style, 0.4, true, rng), camera, 40, 2.0, 0.3, 31);
  std::vector<Descriptor> all;
  for (const pr::View& v : training) {
    for (const Descriptor& d : v.descriptors()) all.push_back(d);
  }
  const Vocabulary vocabulary = train_vocabulary(all, 4, 3, rng);
  EXPECT_EQ(vocabulary.size, 64);
  std::vector<std::vector<int>> training_words, words;
  for (const pr::View& v : training) training_words.push_back(vocabulary.words(v.descriptors()));
  for (const pr::View& v : views) words.push_back(vocabulary.words(v.descriptors()));
  long long all_words = 0;
  for (const auto& w : words) all_words = digest(w, all_words);
  EXPECT_EQ(all_words, 7686);

  const std::vector<double> weights = idf(training_words, vocabulary.size);
  std::vector<BowVector> vectors;
  for (const auto& w : words) vectors.push_back(bow_vector(w, weights));
  EXPECT_EQ(similarity(vectors[35], vectors[9]), 0x1.273d4e955a29ap-1);
  const std::vector<pr::Candidate> found = pr::candidates(vectors, vocabulary.size, 8, 2);
  EXPECT_EQ(found[35].normalized, 0x1.1d9cc774c7d85p+0);
  std::vector<int> images, streaks;
  std::vector<double> scores;
  std::vector<bool> correct;
  for (size_t t = 0; t < found.size(); ++t) {
    images.push_back(found[t].image + 1);
    if (t >= 30) streaks.push_back(found[t].streak);
    scores.push_back(found[t].score);
    correct.push_back(found[t].image >= 0 &&
                      pr::same_place(views[t].pose,
                                     views[static_cast<size_t>(found[t].image)].pose));
  }
  EXPECT_EQ(digest(images), 368698);
  EXPECT_EQ(streaks, (std::vector<int>{3, 1, 1, 2, 1, 2, 3, 4, 1, 1}));

  Rng draws(1);
  EXPECT_EQ(pr::geometric_inliers(views[35].features, views[9].features, camera, draws), 34);

  const pr::DependenceTree tree = pr::chow_liu(training_words, vocabulary.size);
  std::vector<int> parents;
  for (int p : tree.parent) parents.push_back(p + 1);
  EXPECT_EQ(digest(parents), 7719);
  pr::FabMap model(tree, training_words, {});
  for (size_t t = 0; t < 30; ++t) model.add(words[t]);
  const pr::Posterior posterior = model.posterior(words[35], 27);
  EXPECT_EQ(*std::max_element(posterior.places.begin(), posterior.places.end()),
            0x1.be13df7b9ebd8p-2);
  EXPECT_EQ(posterior.fresh, 0x1.864549525525cp-2);

  const auto curve = pr::precision_recall(scores, correct, 12);
  EXPECT_EQ(curve[10].precision, 0x1.d1745d1745d17p-2);
  EXPECT_EQ(pr::recall_at_full_precision(curve), 0x1.5555555555555p-3);
}

TEST(ImageMatching, DescriptorTests) {
  const std::vector<Descriptor> train{ones(0), ones(100)};
  EXPECT_TRUE(nearest({ones(3)}, {}).empty());
  EXPECT_EQ(nearest({ones(3)}, {ones(5)})[0].second, kNoNeighbor);
  EXPECT_TRUE(match({ones(50)}, train).empty());  // equally far from both
  EXPECT_EQ(match({ones(50)}, train, 64, 2.0, false).size(), 1u);
  EXPECT_TRUE(match({ones(20)}, train, 19).empty());
  EXPECT_EQ(match({ones(10), ones(4)}, train).size(), 1u);
  EXPECT_EQ(match({ones(10), ones(4)}, train, 64, 0.8, false).size(), 2u);
}

TEST(ImageMatching, InvertedIndexGivesTheSameScores) {
  Rng rng(11);
  std::vector<double> weights;
  for (int k = 0; k < 30; ++k) weights.push_back(1.0 + rng.uniform01());
  InvertedIndex index(30);
  std::vector<BowVector> images;
  for (int i = 0; i < 20; ++i) {
    std::vector<int> words;
    for (int k = 0; k < 6; ++k) words.push_back(rng.below(30));
    images.push_back(bow_vector(words, weights));
    EXPECT_EQ(index.add(images.back()), i);
  }
  const BowVector query = bow_vector({3, 4, 5}, weights);
  const std::vector<double> scores = index.scores(query);
  for (size_t i = 0; i < images.size(); ++i) EXPECT_EQ(scores[i], similarity(query, images[i]));
  EXPECT_LT(index.visited(query), 20 * 3);
  EXPECT_TRUE(bow_vector({0}, {0.0}).empty());
}

TEST(ImageMatching, VocabularyOfFewDescriptors) {
  Rng rng(1);
  const std::vector<Descriptor> same(5, ones(7));
  EXPECT_EQ(train_vocabulary(same, 4, 3, rng).size, 1);
  EXPECT_EQ(train_vocabulary(same, 4, 3, rng).word(ones(9)), 0);
  EXPECT_EQ(train_vocabulary({ones(0), ones(90), ones(0)}, 5, 3, rng).size, 2);
  EXPECT_THROW(train_vocabulary({}, 2, 2, rng), std::invalid_argument);
  EXPECT_THROW(train_vocabulary(same, 1, 2, rng), std::invalid_argument);
}

TEST(ImageMatching, FastIgnoresAnEdgeAndFindsACorner) {
  Image edge(21, 21), corner(21, 21);
  for (int r = 0; r < 21; ++r) {
    for (int c = 0; c < 21; ++c) {
      edge.at(r, c) = c >= 11 ? 100.0 : 0.0;
      corner.at(r, c) = r >= 10 && c >= 10 ? 100.0 : 0.0;
    }
  }
  const Image at_edge = vg::fast_response(edge), at_corner = vg::fast_response(corner);
  EXPECT_EQ(*std::max_element(at_edge.data.begin(), at_edge.data.end()), 0.0);
  EXPECT_EQ(*std::max_element(at_corner.data.begin(), at_corner.data.end()), 100.0);
  EXPECT_LT(vg::harris_response(vg::structure_tensor(edge, 1.5)).at(10, 10), 0.0);
  EXPECT_GT(vg::harris_response(vg::structure_tensor(corner, 1.5)).at(10, 10), 0.0);
}

TEST(ImageMatching, PlateausKeepOnePixel) {
  Image response(7, 8);
  response.at(2, 2) = response.at(2, 3) = 5.0;
  response.at(4, 6) = 9.0;
  const std::vector<vg::RowCol> all = vg::local_maxima(response, 1.0);
  EXPECT_EQ(all, (std::vector<vg::RowCol>{{2, 2}, {4, 6}}));
  EXPECT_EQ(vg::strongest(all, response, 1), (std::vector<vg::RowCol>{{4, 6}}));
  EXPECT_TRUE(vg::local_maxima(response, 1.0, 4).empty());
}

TEST(ImageMatching, MutualInformationAndIndependentWords) {
  EXPECT_EQ(pr::mutual_information(10, 10, 10, 10), 0.0);
  EXPECT_NEAR(pr::mutual_information(20, 0, 0, 20), std::log(2.0), 1e-12);
  const pr::DependenceTree free = pr::independent_words({{0}, {0, 1}}, 2);
  EXPECT_EQ(free.parent, (std::vector<int>{-1, -1}));
  EXPECT_EQ(free.given[1][0], free.marginal[1]);
  EXPECT_EQ(pr::FabMap(free, {{0}}, {}).posterior({0}, 0).fresh, 1.0);
}

TEST(ImageMatching, CandidatesSkipEmptyImages) {
  const BowVector a{{0, 1.0}};
  const auto found = pr::candidates({a, a, {}, a, a}, 1, 1, 1);
  EXPECT_EQ(found[0].image, -1);
  EXPECT_EQ(found[2].image, -1);
  EXPECT_EQ(found[4].streak, 2);
  EXPECT_EQ(pr::streaks({-1, 4, 5, 9, -1, 9, 7}, 3), (std::vector<int>{0, 1, 2, 1, 0, 1, 2}));
}

TEST(ImageMatching, NeighborsShareTheProbability) {
  const pr::Neighborhood best = pr::strongest_neighborhood({0.1, 0.2, 0.3, 0.05, 0.0, 0.2}, 1);
  EXPECT_EQ(best.place, 2);
  EXPECT_NEAR(best.probability, 0.55, 1e-15);
  EXPECT_EQ(pr::strongest_neighborhood({}).place, -1);
}

}  // namespace
