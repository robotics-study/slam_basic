#include "slam/core/similarity.hpp"

#include <cmath>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

namespace {

Vec3 mean(const std::vector<Vec3>& points) {
  Vec3 sum{0.0, 0.0, 0.0};
  for (const Vec3& p : points) {
    for (size_t k = 0; k < 3; ++k) sum[k] += p[k];
  }
  const double n = static_cast<double>(points.size());
  return {sum[0] / n, sum[1] / n, sum[2] / n};
}

Vector to_value(const Similarity3& a) {
  Vector out{a.s};
  out.insert(out.end(), a.r.begin(), a.r.end());
  out.insert(out.end(), a.t.begin(), a.t.end());
  return out;
}

Vector retract(const Vector& value, const Vector& delta) {
  const double s =
      delta.size() == static_cast<size_t>(kSimilarityDof) ? std::exp(delta[6]) : 1.0;
  const Similarity3 step{s, so3_exp({delta[3], delta[4], delta[5]}), {delta[0], delta[1], delta[2]}};
  return to_value(compose(to_similarity(value), step));
}

}  // namespace

Vec3 act(const Similarity3& a, const Vec3& p) {
  const Vec3 x = rotate(a.r, p);
  return {a.s * x[0] + a.t[0], a.s * x[1] + a.t[1], a.s * x[2] + a.t[2]};
}

Pose3 rigid(const Similarity3& a) { return {a.r, a.t}; }

Similarity3 from_pose(const Pose3& a) { return {1.0, a.r, a.t}; }

Similarity3 compose(const Similarity3& a, const Similarity3& b) {
  return {a.s * b.s, multiply(a.r, b.r), act(a, b.t)};
}

Similarity3 inverse(const Similarity3& a) {
  const double s = 1.0 / a.s;
  const Rotation r = transpose(a.r);
  const Vec3 x = rotate(r, a.t);
  return {s, r, {-s * x[0], -s * x[1], -s * x[2]}};
}

Similarity3 align_points(const std::vector<Vec3>& source, const std::vector<Vec3>& target,
                        bool with_scale) {
  const Vec3 a = mean(source), b = mean(target);
  Matrix h = zeros(3, 3);
  double spread = 0.0;
  for (size_t i = 0; i < source.size(); ++i) {
    const Vec3 x{source[i][0] - a[0], source[i][1] - a[1], source[i][2] - a[2]};
    for (size_t r = 0; r < 3; ++r) {
      for (size_t c = 0; c < 3; ++c) h[r][c] += (target[i][r] - b[r]) * x[c];
    }
    spread += x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
  }
  const Rotation turn = nearest_rotation(flat3(h));
  double s = 1.0;
  if (with_scale && spread > 0.0) {
    double overlap = 0.0;
    for (size_t r = 0; r < 3; ++r) {
      for (size_t c = 0; c < 3; ++c) overlap += turn[3 * r + c] * h[r][c];
    }
    s = overlap / spread;
  }
  const Vec3 moved = rotate(turn, a);
  return {s, turn, {b[0] - s * moved[0], b[1] - s * moved[1], b[2] - s * moved[2]}};
}

// --- similarity transforms as variables ---

Similarity3 to_similarity(const Vector& value) {
  Similarity3 out;
  out.s = value[0];
  for (size_t k = 0; k < 9; ++k) out.r[k] = value[1 + k];
  for (size_t k = 0; k < 3; ++k) out.t[k] = value[10 + k];
  return out;
}

Variable similarity_variable(const Similarity3& a, bool fixed, bool with_scale) {
  Variable out;
  out.value = to_value(a);
  out.dim = with_scale ? kSimilarityDof : kSimilarityDof - 1;
  out.retract = retract;
  out.fixed = fixed;
  return out;
}

Residual relative_similarity_residual(int i, int j, const Similarity3& measured,
                                      const Matrix& information, bool with_scale) {
  const Similarity3 back = inverse(measured);
  const int dof = with_scale ? kSimilarityDof : kSimilarityDof - 1;
  auto evaluate = [back, dof, with_scale](const std::vector<Vector>& values) -> Evaluation {
    const Similarity3 between = compose(inverse(to_similarity(values[0])), to_similarity(values[1]));
    const Similarity3 e = compose(back, between);
    const Vec3 turn = so3_log(e.r);
    // Log(R Exp(d)) = Log(R) + J_r^-1 d, and J_r(phi) = J_l(-phi).
    const Rotation jr = so3_left_jacobian_inverse({-turn[0], -turn[1], -turn[2]});
    const Rotation lever = multiply(back.r, skew(between.t));
    const Vec3 along = rotate(back.r, between.t);
    const Rotation by_turn = multiply(jr, transpose(between.r));
    Matrix by_i = zeros(dof, dof), by_j = zeros(dof, dof);
    for (size_t r = 0; r < 3; ++r) {
      for (size_t c = 0; c < 3; ++c) {
        by_i[r][c] = -back.s * back.r[3 * r + c];
        by_i[r][3 + c] = back.s * lever[3 * r + c];
        by_i[3 + r][3 + c] = -by_turn[3 * r + c];
        by_j[r][c] = e.s * e.r[3 * r + c];
        by_j[3 + r][3 + c] = jr[3 * r + c];
      }
      if (with_scale) by_i[r][6] = -back.s * along[r];
    }
    Vector error{e.t[0], e.t[1], e.t[2], turn[0], turn[1], turn[2]};
    if (with_scale) {
      by_i[6][6] = -1.0;
      by_j[6][6] = 1.0;
      error.push_back(std::log(e.s));
    }
    return {error, {by_i, by_j}};
  };
  return {{i, j}, information, evaluate};
}

}  // namespace slam::core
