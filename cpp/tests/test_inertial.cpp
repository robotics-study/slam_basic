// core/strapdown, core/preintegration, core/error_state and slam/inertial — the C++ mirror of
// python/tests/test_inertial_core.py, test_imu_model.py and test_error_state_kf.py. Values of
// Python runs are pinned where the operation order is the contract.

#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/error_state.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/preintegration.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/strapdown.hpp"
#include "slam/inertial/error_state_kf.hpp"
#include "slam/inertial/imu_model.hpp"
#include "slam/inertial/imu_preintegration.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::inertial;

namespace {

const Vec3 kGravity{0.0, 0.0, -9.81};
const ImuNoise kNoise{0.002, 0.02, 1e-4, 1e-3};

Vec3 draw(Rng& rng, double sigma) {
  const double x = rng.gaussian(0.0, sigma), y = rng.gaussian(0.0, sigma);
  return {x, y, rng.gaussian(0.0, sigma)};
}

InertialState random_state(Rng& rng) {
  InertialState x;
  x.nav.r = so3_exp(draw(rng, 1.0));
  x.nav.p = draw(rng, 2.0);
  x.nav.v = draw(rng, 1.0);
  x.bias = {draw(rng, 0.02), draw(rng, 0.1)};
  x.gravity = kGravity;
  return x;
}

std::vector<ImuSample> random_samples(Rng& rng, int count) {
  std::vector<ImuSample> out;
  for (int k = 0; k < count; ++k) {
    const Vec3 gyro = draw(rng, 1.0), a = draw(rng, 1.0);
    out.push_back({k * 0.005, gyro, {a[0], a[1], a[2] + 9.81}});
  }
  return out;
}

InertialState integrate(InertialState x, const std::vector<ImuSample>& samples) {
  x.nav = dead_reckon(samples, x.nav, x.bias, x.gravity).back();
  return x;
}

Vector unit(size_t size, size_t k, double value) {
  Vector out(size, 0.0);
  out[k] = value;
  return out;
}

void expect_zero(const Vector& v, double tol) {
  for (size_t k = 0; k < v.size(); ++k) EXPECT_NEAR(v[k], 0.0, tol) << "component " << k;
}

double distance(const Vec3& a, const Vec3& b) {
  const double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
  return std::sqrt(x * x + y * y + z * z);
}

Matrix random_covariance(Rng& rng, double scale) {
  Matrix a = zeros(18, 18);
  for (Vector& row : a) {
    for (double& x : row) x = rng.gaussian(0.0, scale);
  }
  return gram_covariance(a);
}

slam::maps::Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

Episode episode_of(const slam::maps::Scenario& sc) {
  return build_episode(sc.grid, {}, INFINITY, sc.sensor, &sc.landmarks, sc.sigma_xy,
                       sc.sigma_theta, sc.seed, nullptr, sc.has_camera ? &sc.camera : nullptr,
                       sc.has_points ? &sc.points : nullptr, nullptr, &*sc.spline, &*sc.imu);
}

std::vector<ImuSample> all_samples(const Episode& episode) {
  std::vector<ImuSample> out;
  for (const Step& step : episode.steps) out.insert(out.end(), step.imu.begin(), step.imu.end());
  return out;
}

// Compare each column of a Jacobian with central differences of `f` (state -> error).
void expect_derivative(const Matrix& jacobian, size_t columns, double tol,
                       const std::function<Vector(const Vector&)>& f) {
  const double h = 1e-5;
  for (size_t k = 0; k < columns; ++k) {
    const Vector ahead = f(unit(18, k, h)), behind = f(unit(18, k, -h));
    for (size_t r = 0; r < jacobian.size(); ++r) {
      EXPECT_NEAR(jacobian[r][k], (ahead[r] - behind[r]) / (2 * h), tol) << r << ", " << k;
    }
  }
}

ErrorStateKf make_filter(const std::vector<std::pair<std::string, ParamValue>>& values = {}) {
  ParamSet params =
      ParamSet::from_yaml(slam::test::repo_path("configs/inertial/error_state_kf.yaml"));
  for (const auto& [key, value] : values) params.set(key, value);
  return ErrorStateKf(std::move(params));
}

std::map<std::string, double> metrics_of(ErrorStateKf filter, const Episode& episode) {
  return evaluate(filter.run(episode, nullptr), episode);
}

// A sensor that measures the position and the world point `kTarget` in body axes.
const Vec3 kTarget{1.0, 2.0, 0.5};

Vector sense(const InertialState& x) {
  const Vec3 seen = act_inverse({x.nav.r, x.nav.p}, kTarget);
  return {x.nav.p[0], x.nav.p[1], x.nav.p[2], seen[0], seen[1], seen[2]};
}

Matrix sense_jacobian(const InertialState& x) {
  const Vector z = sense(x);
  const Rotation cross = skew({z[3], z[4], z[5]}), back = transpose(x.nav.r);
  Matrix h = zeros(6, 18);
  for (size_t r = 0; r < 3; ++r) {
    h[r][3 + r] = 1.0;
    for (size_t c = 0; c < 3; ++c) {
      h[3 + r][c] = cross[3 * r + c];
      h[3 + r][3 + c] = -back[3 * r + c];
    }
  }
  return h;
}

Measure measure_of(const Vector& z, double sigma) {
  return [z, sigma](const InertialState& x) {
    const Matrix h = sense_jacobian(x);
    const Vector predicted = sense(x);
    Information info;
    for (size_t i = 0; i < 18; ++i) {
      for (size_t k = 0; k < 6; ++k) {
        info.b[i] += h[k][i] * (z[k] - predicted[k]) / (sigma * sigma);
        for (size_t j = 0; j < 18; ++j) info.lam[i][j] += h[k][i] * h[k][j] / (sigma * sigma);
      }
    }
    return info;
  };
}

}  // namespace

// --- strapdown and preintegration ---

TEST(Strapdown, ConstantForceGivesAParabola) {
  NavState x;
  x.v = {1.0, 0.0, 0.0};
  for (int k = 0; k < 100; ++k) x = advance(x, {{}, {0.0, 2.0, 9.81}}, kGravity, 0.01);
  EXPECT_NEAR(distance(x.p, {1.0, 1.0, 0.0}), 0.0, 1e-12);
  EXPECT_NEAR(distance(x.v, {1.0, 2.0, 0.0}), 0.0, 1e-12);
}

TEST(Strapdown, TheTransitionIsTheDerivativeOfTheIntegration) {
  Rng rng(5);
  const InertialState x = random_state(rng);
  const std::vector<ImuSample> samples = random_samples(rng, 41);
  Matrix phi;
  for (size_t k = 0; k < 18; ++k) phi.push_back(unit(18, k, 1.0));
  NavState nav = x.nav;
  for (size_t k = 0; k + 1 < samples.size(); ++k) {
    const Motion motion = unbiased_mean(samples[k], samples[k + 1], x.bias);
    phi = apply_transition(linearize(nav.r, motion, 0.005), phi);
    nav = advance(nav, motion, x.gravity, 0.005);
  }
  const InertialState end = integrate(x, samples);
  expect_derivative(phi, 18, 1e-8, [&](const Vector& d) {
    return minus(integrate(plus(x, d), samples), end);
  });
}

TEST(Strapdown, AlignmentAtRest) {
  const Rotation r = from_rpy(0.03, -0.05, 0.4);
  const Vec3 up{r[6], r[7], r[8]};
  std::vector<ImuSample> samples;
  for (int k = 0; k < 10; ++k) {
    samples.push_back({0.01 * k, {0.01, -0.02, 0.03},
                       {10.01 * up[0], 10.01 * up[1], 10.01 * up[2]}});
  }
  const Alignment found = align_at_rest(samples, 9.81, 0.4);
  for (size_t k = 0; k < 9; ++k) EXPECT_NEAR(found.r[k], r[k], 1e-14);
  EXPECT_NEAR(distance(found.bias.gyro, {0.01, -0.02, 0.03}), 0.0, 1e-15);
  EXPECT_NEAR(distance(found.bias.accel, {0.2 * up[0], 0.2 * up[1], 0.2 * up[2]}), 0.0, 1e-13);
}

TEST(Preintegration, IncrementsDoNotDependOnTheStartState) {
  Rng rng(6);
  const std::vector<ImuSample> samples = random_samples(rng, 101);
  InertialState x = random_state(rng);
  const Preintegrated pre = preintegrate(samples, x.bias, kNoise);
  for (int k = 0; k < 3; ++k) {
    x.nav = random_state(rng).nav;
    InertialState end = x;
    end.nav = predict(x.nav, pre, x.bias, kGravity);
    expect_zero(minus(end, integrate(x, samples)), 1e-12);
  }
}

TEST(Preintegration, TheFactorIsZeroAtThePredictionAndItsJacobiansAreExact) {
  Rng rng(7);
  const std::vector<ImuSample> samples = random_samples(rng, 41);
  const Preintegrated pre = preintegrate(samples, {{0.01, 0.0, 0.0}, {0.0, 0.1, 0.0}}, kNoise);
  const InertialState si = random_state(rng);
  InertialState sj = si;
  sj.nav = predict(si.nav, pre, si.bias, kGravity);
  const auto error = [&](const InertialState& i, const InertialState& j) {
    return imu_factor(pre, i.nav, i.bias, j.nav, j.bias, kGravity);
  };
  expect_zero(error(si, sj).e, 1e-12);
  Vector away(18);
  for (double& d : away) d = rng.gaussian(0.0, 0.1);
  sj = plus(sj, away);
  const Evaluation at = error(si, sj);
  expect_derivative(at.jacobians[0], 15, 1e-7,
                    [&](const Vector& d) { return error(plus(si, d), sj).e; });
  expect_derivative(at.jacobians[1], 15, 1e-7,
                    [&](const Vector& d) { return error(si, plus(sj, d)).e; });
}

TEST(Preintegration, MatchesPythonBitForBit) {
  const Episode episode = episode_of(scenario("room03_imu_walk"));
  const std::vector<ImuSample> samples = all_samples(episode);
  const std::vector<ImuSample> second(samples.begin(), samples.begin() + 201);
  const Preintegrated pre =
      preintegrate(second, {{0.01, -0.008, 0.005}, {0.08, -0.05, 0.1}}, kNoise);
  EXPECT_EQ(pre.increment.p, (Vec3{-0x1.78c769eb14994p-3, 0x1.7e47736e09b14p-2,
                                   0x1.3595de3ee7e46p+2}));
  EXPECT_EQ(pre.cov[4][4], 0x1.3e4fe3ac2691ep-13);
  EXPECT_EQ(pre.cov[0][7], -0x1.9f61383f73f28p-17);
  EXPECT_EQ(pre.by_bias[7][1], -0x1.53f894399f3b5p+0);
  const Alignment rest = align_at_rest({samples.begin(), samples.begin() + 21}, 9.81);
  EXPECT_EQ(rest.r[1], 0x1.2cd22c25e5ff4p-10);
  EXPECT_EQ(rest.bias.accel[2], 0x1.6d938860a09a2p-5);

  std::vector<std::vector<ImuSample>> segments;
  std::vector<Pose3> poses;
  for (int k = 0; k < 5; ++k) {
    poses.push_back(*episode.steps[static_cast<size_t>(10 * k)].gt3);
    if (k < 4) segments.push_back({samples.begin() + 200 * k, samples.begin() + 200 * k + 201});
  }
  const Smoothed found = smooth(segments, poses, 0.002, 0.005, kNoise, kGravity);
  EXPECT_EQ(found.result.status, Status::Converged);
  EXPECT_EQ(found.result.history.back().cost, 0x1.12a86ae5cdf6ap+2);
  EXPECT_EQ(found.biases[2].accel[0], 0x1.5898758e2f461p-4);
  EXPECT_EQ(found.states[1].v[1], 0x1.cd2b135ddf567p-1);
}

TEST(Preintegration, BiasCorrectionIsFirstOrder) {
  Rng rng(8);
  const std::vector<ImuSample> samples = random_samples(rng, 101);
  const Preintegrated pre = preintegrate(samples, ImuBias{}, kNoise);
  const Correction large = correction_error(samples, pre, {{0.02, 0.02, 0.02}, {}}, kNoise);
  const Correction small = correction_error(samples, pre, {{0.01, 0.01, 0.01}, {}}, kNoise);
  EXPECT_NEAR(large.first_order.velocity / small.first_order.velocity, 4.0, 0.1);
  EXPECT_NEAR(large.uncorrected.velocity / small.uncorrected.velocity, 2.0, 0.1);
  EXPECT_THROW(imu_residual(0, 1, preintegrate(samples, ImuBias{}, {0.002, 0.02}), kGravity),
               std::invalid_argument);
}

// --- IMU model ---

TEST(ImuModel, ConstantBiasesDriftAsTheClosedFormsSay) {
  std::vector<ImuSample> samples;
  for (int k = 0; k <= 1000; ++k) samples.push_back({0.01 * k, {0.0, 0.01, 0.0}, {0.0, 0.0, 9.81}});
  EXPECT_NEAR(dead_reckon(samples, {}, {}, kGravity).back().p[0], gyro_bias_drift(10.0, 0.01, 9.81),
              1e-4);
  for (ImuSample& s : samples) s = {s.stamp, {}, {0.05, 0.0, 9.81}};
  EXPECT_NEAR(dead_reckon(samples, {}, {}, kGravity).back().p[0],
              drift(10.0, 0.05, 0.0, {}, 9.81).accel_bias, 1e-10);
  EXPECT_EQ(gyro_bias_drift(7.0, 0.01, 9.81), 0x1.66d3c85cb8213p+2);
}

TEST(ImuModel, ThePropagatedCovarianceHasTheClosedFormSpread) {
  const Transition step = linearize(kIdentity, {{}, {0.0, 0.0, 9.81}}, 0.01);
  Matrix cov = zeros(15, 15);
  for (int k = 0; k < 1000; ++k) cov = propagate_covariance(step, cov, kNoise);
  const Drift d = drift(10.0, 0.0, 0.0, kNoise, 9.81);
  const double expected = d.accel_noise * d.accel_noise + d.gyro_noise * d.gyro_noise +
                          d.accel_walk * d.accel_walk + d.gyro_walk * d.gyro_walk;
  EXPECT_NEAR(cov[3][3] / expected, 1.0, 4e-3);
}

TEST(ImuModel, AllanDeviationMatchesPythonAndItsModel) {
  Rng rng(11);
  const std::vector<double> readings = record_at_rest(5000, 0.05, 0.002, 1e-4, rng);
  const std::vector<int> sizes = cluster_sizes(5000, 5);
  EXPECT_EQ(sizes, (std::vector<int>{1, 2, 3, 4, 6, 10, 16, 25, 40, 63, 100, 158, 251, 398}));
  const std::vector<double> deviations = allan_deviation(readings, 0.05, sizes);
  EXPECT_EQ(deviations.back(), 0x1.573c0b03ae914p-11);
  std::vector<double> taus;
  for (int m : sizes) taus.push_back(m * 0.05);
  const auto [density, walk] = fit_allan(taus, deviations);
  EXPECT_EQ(density, 0x1.06f3d67ea7914p-9);
  EXPECT_EQ(walk, 0x1.d67898d841291p-13);
  EXPECT_NEAR(deviations[0], allan_model(0.05, 0.002, 1e-4), 3e-4);
}

// --- error-state filter ---

TEST(ErrorState, PlusAndMinusAreInverse) {
  Rng rng(9);
  const InertialState x = random_state(rng);
  Vector d(18);
  for (double& v : d) v = rng.gaussian(0.0, 0.5);
  Vector found = minus(plus(x, d), x);
  for (size_t k = 0; k < 18; ++k) EXPECT_NEAR(found[k], d[k], 1e-12);
}

TEST(ErrorState, OneIterationIsTheEkfAndManyReachTheMinimum) {
  Rng rng(10);
  const Belief prior{random_state(rng), random_covariance(rng, 0.1)};
  Vector away(18);
  for (double& v : away) v = rng.gaussian(0.0, 0.4);
  const Measure measure = measure_of(sense(plus(prior.state, away)), 0.1);

  // The increment of the EKF solves (P^-1 + H^T R^-1 H) d = H^T R^-1 r.
  const Matrix inverse = spd_inverse(prior.cov);
  const Information info = measure(prior.state);
  Matrix h = info.lam;
  for (size_t r = 0; r < 18; ++r) {
    for (size_t c = 0; c < 18; ++c) h[r][c] += inverse[r][c];
  }
  const Vector d = solve_cholesky(*cholesky(h), info.b);
  const Update once = iterated_update(prior, measure, 1, 0.0);
  const Vector moved = minus(once.belief.state, prior.state);
  for (size_t k = 0; k < 18; ++k) EXPECT_NEAR(moved[k], d[k], 1e-6);
  EXPECT_FALSE(once.converged);
  const Matrix expected = reset(spd_inverse(h), {d[0], d[1], d[2]});
  for (size_t k = 0; k < 18; ++k) EXPECT_NEAR(once.belief.cov[k][k], expected[k][k], 1e-7);

  // At the result, the gradient of the negative log posterior vanishes.
  const Update many = iterated_update(prior, measure, 50, 1e-11);
  EXPECT_TRUE(many.converged);
  EXPECT_GT(many.iterates.size(), 4u);
  const Vector e = minus(many.belief.state, prior.state);
  const Rotation right = so3_left_jacobian_inverse({-e[0], -e[1], -e[2]});
  Vector pulled(18, 0.0);
  for (size_t r = 0; r < 18; ++r) {
    for (size_t c = 0; c < 18; ++c) pulled[r] += inverse[r][c] * e[c];
  }
  const Vec3 turned = rotate(transpose(right), {pulled[0], pulled[1], pulled[2]});
  for (size_t k = 0; k < 3; ++k) pulled[k] = turned[k];
  const Vector b = measure(many.belief.state).b;
  for (size_t k = 0; k < 18; ++k) EXPECT_NEAR(pulled[k] - b[k], 0.0, 1e-5);
}

TEST(ErrorState, AKnownQuantityStaysAndBrokenInputIsReported) {
  Rng rng(12);
  Belief prior{random_state(rng), random_covariance(rng, 0.05)};
  for (size_t known : {9, 15, 16, 17}) {
    for (size_t k = 0; k < 18; ++k) prior.cov[known][k] = prior.cov[k][known] = 0.0;
  }
  const Update got = iterated_update(prior, measure_of(Vector(6, 0.3), 0.1), 20, 1e-9);
  EXPECT_EQ(got.belief.state.gravity, prior.state.gravity);
  EXPECT_EQ(got.belief.state.bias.gyro[0], prior.state.bias.gyro[0]);
  const Measure broken = [](const InertialState&) {
    Information info;
    info.lam[0][0] = std::numeric_limits<double>::quiet_NaN();
    return info;
  };
  EXPECT_THROW(iterated_update(prior, broken, 1, 0.0), std::invalid_argument);
}

TEST(ErrorStateKf, MatchesThePythonRunBitForBit) {
  const slam::maps::Scenario sc = scenario("room03_camera_imu");
  const Episode episode = episode_of(sc);
  const auto metrics = metrics_of(make_filter(), episode);
  EXPECT_EQ(metrics.at("ate_rmse"), 0.006377550582070306);
  EXPECT_EQ(metrics.at("rpe_rmse"), 0.004016673938197389);
  EXPECT_GT(metrics_of(make_filter({{"iterations", 1}}), episode).at("ate_rmse"), 1.0);
  EXPECT_LT(metrics_of(make_filter({{"iterations", 1}, {"yaw_error_deg", 0.0}}), episode)
                .at("ate_rmse"),
            0.01);
}

TEST(ErrorStateKf, PixelErrorHasTheRightDerivative) {
  CameraConfig camera;
  camera.fx = 420.0;
  camera.fy = 410.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.depth_min = 0.1;
  const Pose3 mount{{0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0}, {0.15, 0.0, 0.1}};
  const InertialState x = plus(InertialState{}, Vector(18, 0.1));
  const Vec3 point{3.0, 0.5, 0.4};
  Feature seen;
  seen.u = 300.0;
  seen.v = 250.0;
  const auto at = pixel_error(camera, mount, x.nav, point, seen);
  ASSERT_TRUE(at);
  Matrix negative = at->h;
  for (Vector& row : negative) {
    for (double& v : row) v = -v;
  }
  expect_derivative(negative, 6, 1e-4, [&](const Vector& d) {
    return pixel_error(camera, mount, plus(x, d).nav, point, seen)->r;
  });
  EXPECT_FALSE(pixel_error(camera, mount, x.nav, {-3.0, 0.0, 0.0}, seen));
}

TEST(ErrorStateKf, RejectsWhatItCannotUse) {
  Episode episode = episode_of(scenario("room03_camera_imu"));
  ErrorStateKf filter = make_filter();
  EXPECT_EQ(filter.required_capabilities().size(), 3u);
  episode.steps.resize(1);
  episode.steps[0].features = {Feature{}};
  EXPECT_THROW(filter.run(episode, nullptr), std::runtime_error);
  episode.start.reset();
  EXPECT_THROW(filter.run(episode, nullptr), std::runtime_error);
  EXPECT_THROW(make_filter({{"iterations", 0}}), std::runtime_error);
}
