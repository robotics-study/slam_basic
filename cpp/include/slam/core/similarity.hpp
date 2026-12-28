#pragma once

// Similarity transforms of space, x_a = s R x_b + t: the alignment of two point sets, and
// the residual of a graph whose nodes are similarity transforms.
// C++ mirror of python/slam/core/similarity.py, same operation order.
//
// A map built with one camera has an unknown scale, so two such maps differ by seven
// degrees of freedom instead of six. The best transform between matched points has a
// closed form (Horn, J. Opt. Soc. Am. A 4(4), 1987; Umeyama, PAMI 13(4), 1991).

#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// x_a = s r x_b + t.
struct Similarity3 {
  double s = 1.0;
  Rotation r{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3 t{};
};

Vec3 act(const Similarity3& a, const Vec3& p);
// The pose with the same rotation and translation.
Pose3 rigid(const Similarity3& a);
Similarity3 from_pose(const Pose3& a);
Similarity3 compose(const Similarity3& a, const Similarity3& b);
Similarity3 inverse(const Similarity3& a);
// The transform that minimizes sum |target_i - (s R source_i + t)|^2, with s = 1 unless
// `with_scale`. Three pairs that are not collinear determine it.
Similarity3 align_points(const std::vector<Vec3>& source, const std::vector<Vec3>& target,
                        bool with_scale);

// --- similarity transforms as variables ---

// Increment (rho, phi, sigma): S becomes S o (exp(sigma), Exp(phi), rho).
inline constexpr int kSimilarityDof = 7;

Similarity3 to_similarity(const Vector& value);
// Without scale the increment has only its first six entries and s stays as it is.
Variable similarity_variable(const Similarity3& a, bool fixed = false, bool with_scale = true);
// The error transform E = Z^-1 S_i^-1 S_j of an edge, as (translation of E, Log of its
// rotation, log of its scale). It vanishes exactly when the nodes agree with Z. Without
// scale the last row and column are left out.
Residual relative_similarity_residual(int i, int j, const Similarity3& measured,
                                      const Matrix& information, bool with_scale = true);

}  // namespace slam::core
