// 웹 라이브 TS 엔진과 저장소 python demo 의 정밀 대조.
// public/data/traces/<algo>/<scenario>.py.jsonl.gz 에서 run_started(params·seed 포함)를
// 읽고, 같은 입력(시나리오 JSON + grid + 파라미터)으로 TS 엔진을 돌려 run_finished 의
// 지표를 비교한다. JS 의 Math.* 는 CPython math(libm) 와 ulp 단위로 다를 수 있어서
// 부동소수 지표는 허용 오차 비교가 설계 사실이다 (기본 tol: 1e-9 — 정수 지표는 어떤
// tol 보다 훨씬 크게 갈라지므로 여전히 사실상 exact). 알고리즘이 추가되면 RUNNERS 에
// run<algo>(grid, scenario, params) → TraceEvent[] 를 등록하고 CHECKS 에 시나리오를 적는다.
// 실행: node scripts/check-engine-parity.mjs (esbuild 로 번들).
import {execFileSync} from "node:child_process";
import {gunzipSync} from "node:zlib";
import {mkdtempSync, readFileSync, rmSync} from "node:fs";
import {tmpdir} from "node:os";
import {dirname, join} from "node:path";
import {fileURLToPath} from "node:url";
import {createRequire} from "node:module";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const outDir = mkdtempSync(join(tmpdir(), "parity-"));
const bundle = join(outDir, "engines.cjs");
execFileSync(join(root, "node_modules", ".bin", "esbuild"), [
    join(root, "scripts", "parity-entry.ts"),
    "--bundle", "--format=cjs", "--platform=node", `--outfile=${bundle}`,
    "--loader:.ts=ts",
], {stdio: "pipe"});
const engines = createRequire(import.meta.url)(bundle);

// 시나리오 JSON은 브라우저 로더(libs/trace/load.ts)가 읽는 그 파일 그대로 — parity 는
// 같은 입력을 쓴다는 계약 자체가 검사 대상이다. map 필드("../grid/<name>.yaml")에서 맵
// 슬러그를 뽑아 grid를 만든다.
const loadMap = (name) => engines.parseGridMap(JSON.parse(
    readFileSync(join(root, "public", "data", "maps", `${name}.json`), "utf-8")));
const loadScenario = (slug) => {
    const scenario = JSON.parse(
        readFileSync(join(root, "public", "data", "scenarios", `${slug}.json`), "utf-8"));
    const mapName = scenario.map.split("/").pop().replace(/\.ya?ml$/, "");
    return {scenario, grid: loadMap(mapName)};
};

const loadTrace = (algo, slug) =>
    gunzipSync(readFileSync(join(root, "public", "data", "traces", algo, `${slug}.py.jsonl.gz`)))
        .toString("utf-8").trim().split("\n").map((l) => JSON.parse(l));

const finalOf = (events) => events[events.length - 1];

// 알고리즘 slug → TS 엔진 러너. 시그니처는 데모와 같은 계약:
//   run(grid, scenario, params) → TraceEvent[]
// (params 는 python demo 가 run_started 에 실어 보낸 파라미터 맵 그대로 — stochastic
// 알고리즘의 seed 포함. 시나리오 seed 는 demo 가 주입하므로 여기선 건드리지 않는다.)
const RUNNERS = {
    histogram_filter: engines.runHistogramFilter,
    grid_mapping: engines.runGridMapping,
    ekf_localization: engines.runEkfLocalization,
    particle_filter: engines.runParticleFilter,
    mcl: engines.runMcl,
    icp: engines.runIcp,
    gicp: engines.runGicp,
    ndt: engines.runNdt,
    dbscan: engines.runDbscan,
    ekf_slam: engines.runEkfSlam,
    fastslam_1: engines.runFastSlam1,
    gmapping: engines.runGMapping,
    cartographer: engines.runCartographer,
    spa: engines.runSpa,
    graphslam: engines.runGraphSlam,
    robust_backend: engines.runRobustBackend,
    error_state_kf: engines.runErrorStateKf,
    loam: engines.runLoam,
    fast_lio: engines.runFastLio,
    fast_lio2: engines.runFastLio2,
    visual_odometry: engines.runVisualOdometry,
    orb_slam: engines.runOrbSlam,
};

// algo × scenario 조합. metricKeys 를 생략하면 python trace 의 모든 지표 키를 기본 tol 로
// 비교한다. 시나리오 슬러그는 public/data/scenarios/<slug>.json 의 그 이름이다.
const CHECKS = [
    {algo: "histogram_filter", scenarios: ["corridor01_back_and_forth", "corridor02_ambiguous"]},
    {algo: "grid_mapping", scenarios: ["office01_tour"]},
    {algo: "ekf_localization", scenarios: ["office01_landmarks", "loop01_ring"]},
    {algo: "particle_filter", scenarios: ["corridor03_drift"]},
    {algo: "mcl", scenarios: ["corridor03_drift"]},
    {algo: "icp", scenarios: ["room01_straight"]},
    {algo: "gicp", scenarios: ["corridor04_lidar_degenerate"]},
    // hall 의 scan 에는 20번째 이웃이 1e-13 m² 안에서 비기는 점이 scan 마다 네 개쯤 있다. 어느 쪽을 고르는지는 sin·cos 의
    // 마지막 비트가 정하고, 고른 점이 다르면 normal 이 달라져 pose 가 1e-4 m 까지 갈라진다 (측정값 9e-5 m).
    {algo: "gicp", scenarios: ["hall01_lidar_loop"], metricKeys: [{key: "ate_rmse", tol: 1e-3}, {key: "rpe_rmse", tol: 1e-6}]},
    {algo: "ndt", scenarios: ["room02_diagonal"]},
    {algo: "dbscan", scenarios: ["blobs01_line"]},
    {algo: "ekf_slam", scenarios: ["office01_landmarks"]},
    {algo: "fastslam_1", scenarios: ["office01_landmarks", "loop01_ring", "office01_unknown_ids"]},
    {algo: "gmapping", scenarios: ["loop01_scan_ring"]},
    {algo: "cartographer", scenarios: ["loop01_scan_ring"]},
    {algo: "spa", scenarios: ["loop01_ring"]},
    {algo: "graphslam", scenarios: ["loop01_ring"]},
    {algo: "robust_backend", scenarios: ["loop01_wrong_loops", "loop01_ambiguous_places"]},
    {algo: "error_state_kf", scenarios: ["room03_camera_imu"]},
    {algo: "loam", scenarios: ["hall01_lidar_loop", "corridor04_lidar_degenerate"]},
    {algo: "fast_lio", scenarios: ["hall01_lidar_loop", "corridor04_lidar_degenerate"]},
    {algo: "fast_lio2", scenarios: ["hall01_lidar_loop", "corridor04_lidar_degenerate"]},
    {algo: "visual_odometry", scenarios: ["room03_camera_loop"]},
    {algo: "orb_slam", scenarios: ["room03_camera_loop"]},
];

const DEFAULT_TOL = 1e-9;

// 시뮬레이터 자체의 대조 — 지표가 아니라 입력 스트림의 모든 필드를 demo_episode 의 trace 와 비교한다.
// id·개수·순서·판정은 정확히 같아야 하고, 실수는 Math.sin/cos/log 의 ulp 차이만 허용한다.
const EPISODES = [
    "office01_unknown_ids", "loop01_wrong_loops", "loop01_ambiguous_places",
    "room03_camera_loop", "room03_two_views", "room03_unmatched_views",
    "room03_imu_walk", "room03_imu_rest", "room03_camera_imu",
    "hall01_lidar_loop", "corridor04_lidar_degenerate",
];
const EPISODE_TOL = 1e-12;
// theory 의 값은 1e4 까지 커지므로 큰 값에는 상대 오차를 쓴다.
const THEORY_TOL = (a, b) => 1e-9 * Math.max(1, Math.abs(a), Math.abs(b));

// 두 JSON 값이 다른 첫 위치. 같으면 null.
const firstDifference = (a, b, path, tolerance = () => EPISODE_TOL) => {
    if (typeof a === "number" && typeof b === "number")
        return Math.abs(a - b) <= tolerance(a, b) ? null : `${path}: ${a} != ${b}`;
    if (a === null || b === null || typeof a !== "object" || typeof b !== "object")
        return a === b ? null : `${path}: ${a} != ${b}`;
    const keys = Object.keys(a).sort(), expected = Object.keys(b).sort();
    if (keys.join() !== expected.join()) return `${path}: keys [${keys}] != [${expected}]`;
    for (const key of keys) {
        const found = firstDifference(a[key], b[key], `${path}.${key}`, tolerance);
        if (found) return found;
    }
    return null;
};

// trace 는 기본 파라미터의 것 하나뿐이다. robust_backend 의 나머지 method, gicp의 다른 residual, loam의 다른 variant, IMU를 쓰지 않는 fast_lio의 지표는 trace 대신 golden JSON 과 비교한다.
const VARIANTS = JSON.parse(readFileSync(join(root, "scripts", "variant-golden.json"), "utf-8"));

// theory 페이지는 추정기가 없어 trace 도 없다. tools/web_export/export_theory_golden.py 가 Python 구현으로
// 만든 입력과 출력을 읽어, 같은 입력을 TS 모듈에 넣은 결과와 비교한다.
const imuNoise = ({gyro, accel, gyro_walk: gyroWalk, accel_walk: accelWalk}) => ({gyro, accel, gyroWalk, accelWalk});
// 값과 위치에 모두 의존하는 요약. export_theory_golden.py의 _digest와 같다.
const digest = (values) => values.reduce((out, v) => (out * 31 + Math.trunc(v)) % 1000003, 0);
const THEORY = {
    motion_models: ({input: {start, seed, velocity, alphaV, motions, alphaO, actual, believed, side}}) => {
        const m = engines.motionModels, rng = new engines.Rng(seed);
        const four = (draw) => Array.from({length: 4}, draw);
        const velocitySamples = four(() => m.sampleVelocity(start, velocity, alphaV, rng));
        const odometry = motions.map((u) => {
            const samples = four(() => m.sampleOdometry(start, u, alphaO, rng));
            return {
                samples, densities: samples.map((p) => m.odometryDensity(p, start, u, alphaO)),
                covariance: m.odometryCovariance(u, alphaO),
            };
        });
        const squares = [true, false].map((clockwise) => m.squarePath(actual, believed, side, clockwise));
        const [cw, ccw] = squares.map((path) => path[path.length - 1]);
        return {
            velocity: {
                samples: velocitySamples,
                densities: velocitySamples.map((p) => m.velocityDensity(p, start, velocity, alphaV)),
                covariance: m.velocityCovariance(velocity, alphaV),
            },
            odometry, squares, wheels: m.calibrate(believed, side, cw, ccw),
        };
    },
    range_models: ({input: {model, field, seed, expected, start, scan, poses}}) => {
        const m = engines.rangeModels, rng = new engines.Rng(seed), grid = loadMap("office01");
        const readings = expected.map((e) => [m.sampleRange(e, model, rng), e]);
        const distances = m.distanceField(grid);
        return {
            readings, fits: m.fitBeamModel(readings, start, 6), distances: distances[9],
            beam: poses.map((p) => m.beamLogLikelihood(grid, p, scan, model)),
            likelihoodField: poses.map((p) => m.fieldLogLikelihood(grid, distances, p, scan, field)),
            correlation: poses.map((p) => m.scanCorrelation(grid, p, scan, model.rMax)),
        };
    },
    trajectory_evaluation: ({input: {truth, estimate, moves}}) => {
        const {align, alignedAteRmse, relativeError, nees, neesBounds} = engines.metrics;
        const {correct, innovation} = engines.poseGaussian;
        const drift = engines.deadReckoning(truth[0], moves, 0.05, 0.03).pop();
        const corrected = correct(drift, [innovation(drift.pose, [4, 3], 2.5, 0.4)], [0.01, 0.0009]);
        return {
            rigid: align(estimate, truth), similarity: align(estimate, truth, true),
            ate: [false, true].map((scale) => alignedAteRmse(estimate, truth, scale)),
            relative: [0.5, 2].map((d) => relativeError(estimate, truth, d)),
            corrected, nees: nees([0.02, -0.01, 0.03], corrected.covariance), bounds: neesBounds(3, 50),
        };
    },
    data_association: ({input: {landmarks, start, q, r, covariance, drives}}) => {
        const {compatible, jointCompatibility, localize} = engines.dataAssociation;
        const predicted = {pose: start, covariance}, exact = {pose: start, covariance: q.map((row) => row.map(() => 0))};
        const options = drives[0][0].detections.map((z) => compatible(predicted, landmarks, z, r, 0.95));
        return {
            compatible: options.map((found) => found.map((c) => [c.landmark, c.distance])),
            search: jointCompatibility(options, covariance, r, 0.95),
            drives: drives.map((frames) => Object.fromEntries(["nearest", "joint", "given"].map((method) => {
                const track = localize(frames, landmarks, exact, q, r, method, 0.95), {estimate} = track[track.length - 1];
                return [method, {pairs: track.map((s) => s.pairs), end: estimate.pose, covariance: estimate.covariance}];
            }))),
        };
    },
    nonlinear_least_squares: ({landmarks, bearings, sigma, runs}) => runs.map(({start, options}) => {
        const {status, state, history} = engines.localizeFromBearings(landmarks, bearings, sigma, start, options);
        const column = (key) => history.map((it) => it[key]);
        return {
            cost: engines.bearingCost(start, landmarks, bearings, sigma),
            result: {
                status, state, trialCost: column("trialCost"), lam: column("lam"),
                accepted: column("accepted"), nnz: column("nnz"),
            },
        };
    }),
    slam_problem: ({start, odometry, sigmaXy, sigmaTheta}) => {
        const path = engines.deadReckoning(start, odometry, sigmaXy, sigmaTheta);
        return {poses: path.map((p) => p.pose), covariances: path.map((p) => p.covariance)};
    },
    lie_groups: ({input: {pose, covariance, count, from, to, fractions}}) => {
        const m = engines.lieGroups, {se3} = engines;
        const step = {mean: se3.fromDegrees(pose), covariance};
        const last = m.repeat(step.mean, step, count)[count];
        const [a, b] = [from, to].map((angles) => se3.fromRpy(...angles));
        const xi = m.error(step.mean, last.mean);
        return {
            covariance: last.covariance, inverted: m.inverted(last).covariance, xi,
            distance: m.squaredDistance(xi, last.covariance), planar: m.planar(last.covariance),
            geodesic: fractions.map((s) => m.geodesic(a, b, s)),
            euler: fractions.map((s) => m.eulerInterpolation(from, to, s)), angle: m.angleBetween(a, b),
            jacobian: se3.se3LeftJacobian(xi.slice(0, 3), xi.slice(3)),
            jacobianInverse: se3.se3LeftJacobianInverse(xi.slice(0, 3), xi.slice(3)),
            between: se3.interpolate(step.mean, last.mean, 0.3),
        };
    },
    camera_model: ({input: {intrinsics, lens, size, square, boards, sigma, seed, points, camera}}) => {
        const m = engines.cameraModel, rng = new engines.Rng(seed);
        const corners = m.boardCorners(...size, square);
        const views = boards.map((b) => m.observeBoard(intrinsics, lens, engines.se3.fromDegrees(b), corners, sigma, rng));
        const {iterations, ...found} = m.calibrate(corners, views);
        return {
            views, found, undistorted: points.map(([x, y]) => m.undistort(lens, x, y)), limit: m.radiusLimit(lens),
            jacobian: engines.camera.poseJacobian(camera, [0.4, -0.3, 2]),
        };
    },
    ransac: ({input: {start, end, count, outliers, sigma, box, threshold, seed}}) => {
        const m = engines.lineFitting, rng = new engines.Rng(seed);
        const points = m.wallScan(start, end, count, outliers, sigma, box, rng);
        const {line, search} = m.ransacLine(points, threshold, rng);
        return {points, line, all: m.fitLine(points), inliers: search.inliers, trials: search.trials};
    },
    epipolar_geometry: ({input: {p, q, threshold, seed}}) => {
        const m = engines.epipolar;
        const {trials, ...found} = m.estimateRelativePose(p, q, threshold, new engines.Rng(seed));
        return {...found, trials: trials.length, singularValues: m.constraintSingularValues(p, q)};
    },
    triangulation: ({input: {motion, camera, p, q, pixels, sigma}}) => {
        const m = engines.triangulation;
        const cameras = [{r: engines.se3.IDENTITY, t: [0, 0, 0]}, engines.se3.inverse(motion)];
        const linear = m.triangulate(cameras, [p, q]);
        const refined = m.refine(cameras, camera, pixels, linear);
        return {
            linear, refined, covariance: m.pointCovariance(cameras, camera, sigma, refined),
            error: m.reprojectionError(cameras, camera, pixels, refined),
            parallax: m.parallax(...cameras, refined), inverseDepth: m.inverseDepth(motion, p, q),
            depthStd: m.depthStd(4, 0.3, camera.fx, sigma), interval: m.depthInterval(0.5, 0.05, 2),
        };
    },
    perspective_n_point: ({input: {camera, points, pixels, pose}}) => {
        const m = engines.perspectiveNPoint;
        const rays = pixels.map(([u, v]) => engines.camera.backProject(camera, u, v).slice(0, 2));
        const linear = m.epnp(points.slice(8), rays.slice(8));
        const planar = points.slice(8, 16).map(([x, y]) => [x, y, 4]);
        const seen = planar.map((p) => engines.se3.actInverse(pose, p));
        const {minimal, refined, inliers, trials} = m.estimateCameraPose(camera, points, pixels, 3, new engines.Rng(32));
        return {
            minimal: m.p3p(points.slice(8, 11), rays.slice(8, 11)), linear,
            flat: m.epnp(planar, seen.map(([x, y, z]) => [x / z, y / z])), ransac: minimal, refined, inliers,
            trials: trials.length, covariance: m.poseCovariance(camera, points.slice(8), linear, 1),
        };
    },
    bundle_adjustment: ({input: {camera, huber, start, observations}}) => {
        const m = engines.bundleAdjustment;
        const {bundle, result: {history, status}} = m.bundleAdjust(camera, start, observations, {huber});
        return {
            ...bundle, costs: history.map((it) => it.cost), status, nnz: history[history.length - 1].nnz,
            reduced: m.reducedSystem(m.normalEquations(camera, start, observations), start.poses.length),
            gauge: m.gaugeDirections(start),
        };
    },
    variable_ordering: ({input: {links, positions, dims}}) => {
        const m = engines.elimination;
        const orders = [dims.map((_, k) => k), m.minimumDegree(dims.length, links), m.nestedDissection(links, positions)];
        const eliminations = orders.map((order) => m.eliminate(links, order));
        return {orders, eliminations, costs: eliminations.map((e, k) => m.costOf(e, orders[k], dims))};
    },
    sliding_window: ({input: {steps, ...settings}}) => Object.fromEntries(
        ["fixed", "marginalized", "first_estimates"].map((strategy) => {
            const smoother = new engines.slidingWindow.SlidingWindow({...settings, strategy});
            return [strategy, steps.map((step) => smoother.update(step))];
        }),
    ),
    imu_model: ({input: {samples, yaw, gravity, p, v, noise, t, accelBias, gyroBias, count, dt, density, walk, seed}}) => {
        const m = engines.imuModel;
        const aligned = engines.strapdown.alignAtRest(samples, gravity, yaw);
        const sizes = m.clusterSizes(count, 5), taus = sizes.map((k) => k * dt);
        const deviations = m.allanDeviation(m.recordAtRest(count, dt, density, walk, new engines.Rng(seed)), dt, sizes);
        return {
            aligned, end: m.deadReckon(samples, {r: aligned.r, p, v}, aligned.bias, [0, 0, -gravity]).pop(),
            drift: Object.values(m.drift(t, accelBias, gyroBias, imuNoise(noise), gravity)),
            exact: m.gyroBiasDrift(t, gyroBias, gravity), sizes, deviations, fit: m.fitAllan(taus, deviations),
            model: taus.map((tau) => m.allanModel(tau, density, walk)),
        };
    },
    imu_preintegration: ({input: {samples, gravity, noise, bias, other, si, sj, keyframes, poses}}) => {
        const {preintegrate, predict, imuFactor} = engines.preintegration, m = engines.imuPreintegration;
        const pre = preintegrate(samples, bias, imuNoise(noise));
        const {uncorrected, firstOrder} = m.correctionError(samples, pre, other, imuNoise(noise));
        const segments = keyframes.slice(1).map((b, k) => samples.slice(20 * keyframes[k], 20 * b + 1));
        const {states, biases, result} = m.smooth(segments, poses, 0.002, 0.005, imuNoise(noise), gravity);
        return {
            increment: pre.increment, byBias: pre.byBias, cov: pre.cov, predicted: predict(si, pre, other, gravity),
            error: imuFactor(pre, si, other, sj, bias, gravity), correction: [uncorrected, firstOrder],
            states, biases, cost: result.history[result.history.length - 1].cost,
        };
    },
    motion_distortion: ({input: {scenario: slug, step: t, period, bias, offsets}}) => {
        const m = engines.motionDistortion, {scenario, grid} = loadScenario(slug);
        const {steps, tick, lidar: config} = engines.episodeOf(grid, scenario);
        const spline = new engines.Spline(scenario.spline), lidar = new engines.Lidar(config, tick);
        const {xyz, offset} = lidar.decode(steps[t].cloud), time = steps[t].stamp;
        const points = engines.alignment.moved(lidar.mount, engines.alignment.pointsOf(xyz));
        const samples = [steps[t - 1].imu.at(-1), ...steps[t].imu], truth = m.truePose(spline, time);
        return {
            velocity: m.bodyVelocity(spline.state(time)), rate: m.velocityRate(spline, time, period),
            motion: m.motion(spline, time, period),
            corrections: m.METHODS.map((method) => {
                const {points: found, errors, rms} = m.corrected(
                    points, offset, m.correction(method, spline, time, period, samples, bias), truth);
                const every = (_, k) => k % 411 === 0;
                return {rms, points: found.filter(every), errors: errors.filter(every),
                    coefficients: offsets.map((d) => m.coefficients(method, d, period))};
            }),
        };
    },
    feature_matching: ({input: {camera, seed, light, sigma, at, first, second, options}}) => {
        const {cornerDetection: corners, featureMatching: matching, orb} = engines;
        return [false, true].map((repeated) => {
            const rng = new engines.Rng(seed);
            const scene = matching.roomCorner(rng, repeated);
            const {render, correspondingPixel, PLAIN} = engines.render;
            const images = [render(scene, camera, first, PLAIN, rng), render(scene, camera, second, light, rng)];
            const tensor = corners.structureTensor(images[1], sigma);
            const pixel = ({cols, data}) => data[at[0] * cols + at[1]];
            const [a, b] = images.map((image) => orb.extract(image, options));
            const pairs = engines.matching.match(a.map((f) => f.descriptor), b.map((f) => f.descriptor));
            const fast = corners.fastResponse(images[1]);
            return {
                images: images.map(({data}) => digest(data)), harris: pixel(corners.harrisResponse(tensor)),
                eigenvalues: corners.eigenvalues(tensor).map(pixel), fast: digest(fast.data),
                maxima: corners.localMaxima(fast, 15).length, scales: corners.scaleResponse(images[0], ...at, [1, 2, 4]),
                pixel: correspondingPixel(scene, camera, first, second, [70, 40]),
                features: [...a, ...b].filter((_, k) => k % 12 === 0).map((f) => [f.u, f.v, f.level, f.angle, f.response]),
                descriptors: digest([...a, ...b].flatMap((f) => f.descriptor)), matches: pairs,
                judged: matching.judge(scene, camera, first, second, a, b, pairs),
            };
        });
    },
    appearance_based: ({input: {seed, repeated, count, step, shift, pairs}}) => {
        const {appearanceBased: m, bagOfWords: bag, fabMap} = engines;
        const rng = new engines.Rng(seed);
        const style = m.drawStyle(40, 3, rng);
        const training = m.drive(m.build(style, repeated, false, rng), m.CAMERA, 26, step, 0, 30);
        const views = m.drive(m.build(style, repeated, true, rng), m.CAMERA, count, step, shift, 31);
        const vocabulary = bag.trainVocabulary(training.flatMap((v) => m.descriptorsOf(v.features)), 4, 3, rng);
        const wordsOf = (v) => vocabulary.words(m.descriptorsOf(v.features));
        const known = training.map(wordsOf), words = views.map(wordsOf);
        const idf = bag.idf(known, vocabulary.size);
        const found = m.candidates(words.map((w) => bag.bowVector(w, idf)), vocabulary.size, 8, 2);
        const correct = found.map((c, t) => c.image >= 0 && m.samePlace(views[t].pose, views[c.image].pose));
        const curve = m.precisionRecall(found.map((c) => c.score), correct, 12);
        const tree = fabMap.chowLiu(known, vocabulary.size);
        const draws = new engines.Rng(1);
        const posteriors = [tree, fabMap.independentWords(known, vocabulary.size)].map((model) => {
            const fab = new fabMap.FabMap(model, known);
            words.slice(0, 30).forEach((w) => fab.add(w));
            return fab.posterior(words[35], 27);
        });
        return {
            poses: views.filter((_, k) => k % 7 === 0).map((v) => v.pose), size: vocabulary.size, words: words[35], idf,
            candidates: found, correct, curve, best: m.recallAtFullPrecision(curve), tree,
            posteriors, neighborhoods: posteriors.map(({places}) => fabMap.strongestNeighborhood(places)),
            inliers: pairs.map(([a, b]) => m.geometricInliers(views[a].features, views[b].features, m.CAMERA, draws)),
        };
    },
};
const THEORY_EXPECTED = {
    motion_models: ({output}) => output,
    range_models: ({output}) => output,
    trajectory_evaluation: ({output}) => output,
    nonlinear_least_squares: ({runs}) => runs.map(({cost, result}) => ({cost, result})),
    slam_problem: ({poses, covariances}) => ({poses, covariances}),
    lie_groups: ({output}) => output,
    camera_model: ({output}) => output,
    ransac: ({output}) => output,
    epipolar_geometry: ({output}) => output,
    triangulation: ({output}) => output,
    perspective_n_point: ({output}) => output,
    bundle_adjustment: ({output}) => output,
    variable_ordering: ({output}) => output,
    sliding_window: ({output}) => output,
    data_association: ({output}) => output,
    imu_model: ({output}) => output,
    imu_preintegration: ({output}) => output,
    motion_distortion: ({output}) => output,
    feature_matching: ({output}) => output,
    appearance_based: ({output}) => output,
};

// 어느 엔진의 trace 에도 드러나지 않는 기하 함수. 기준값은 python/tests/test_se3.py 와 test_lidar.py 의
// golden 과 같은 double 이다.
const geometry = () => {
    const {compose, fromDegrees, fromTrace, inverse, se3Exp, se3Log, toTrace} = engines.se3;
    const c = compose(fromDegrees([1, -2, 0.5, 10, -20, 130]), se3Exp([0.3, -0.2, 0.1], [0.5, 0.25, -1]));
    const small = se3Exp([1, 2, 3], [0.01, -0.02, 0.03]);
    const lidar = new engines.Lidar({rings: 2, columns: 3, elevation_deg: [-10, 20], resolution: 0.01, every: 2}, 0.1);
    const cloud = lidar.decode([0, 100, 250, 0, 0, 333]);
    return {
        t: c.t, log: se3Log(c), small: small.t, smallLog: se3Log(small)[0],
        identity: compose(fromTrace(toTrace(c)), inverse(c)),
        hamming: engines.hamming(engines.fromHex("ffffffff" + "0".repeat(48) + "80000001"), Array(8).fill(0)),
        xyz: [...cloud.xyz], ring: [...cloud.ring], offset: [...cloud.offset],
    };
};
const GEOMETRY = {
    t: [1.129762179760333, -1.6706299396593747, 0.5043689075162586],
    log: [[-0.3941841303376195, -1.989783855117402, 1.086114505275908],
          [0.3299253737789423, 0.7853564751122007, 1.2951333932599283]],
    small: [0.9398736756730304, 1.9993333799984443, 3.0195976947746197],
    smallLog: [1, 2, 3],
    identity: {r: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0]},
    hamming: 34,
    xyz: [-0.9396926207859084, -1.1507915602278503e-16, 0.3420201433256687,
          1.2310096912652597, -2.1321713298811082, -0.4341204441673258,
          1.5645882136085387, 2.709946278893414, 1.1389270772744768],
    ring: [1, 0, 1],
    offset: [-0.13333333333333333, -0.06666666666666667, 0.0],
};

let failures = 0;
const geometryDifference = firstDifference(geometry(), GEOMETRY, "se3");
if (geometryDifference) failures++;
console.log(geometryDifference ? `FAIL geometry × ${geometryDifference}` : "ok   geometry × se3");
const golden = JSON.parse(readFileSync(join(root, "scripts", "theory-golden.json"), "utf-8"));
for (const [slug, run] of Object.entries(THEORY)) {
    const difference = firstDifference(run(golden[slug]), THEORY_EXPECTED[slug](golden[slug]), slug, THEORY_TOL);
    if (difference) failures++;
    console.log(difference ? `FAIL theory × ${difference}` : `ok   theory × ${slug}`);
}
for (const slug of EPISODES) {
    const [started, ...observed] = loadTrace("episode", slug);
    const expected = {
        steps: observed.map(({seq, event, ...step}) => step),
        points: started.points ?? null,
    };
    const {scenario, grid} = loadScenario(slug);
    // JSON 왕복으로 값이 undefined 인 필드를 없앤다 (trace 는 없는 필드를 생략한다).
    const episode = engines.episodeOf(grid, scenario);
    const got = JSON.parse(JSON.stringify({steps: episode.steps, points: episode.points}));
    const difference = firstDifference(got, expected, slug);
    if (difference) {
        failures++;
        console.log(`FAIL episode × ${slug}: ${difference}`);
    } else {
        console.log(`ok   episode × ${slug}`);
    }
}
for (const {algo, scenario: slug, params, metrics} of VARIANTS) {
    const {scenario, grid} = loadScenario(slug);
    const got = finalOf(RUNNERS[algo](grid, scenario, params)).metrics;
    const difference = firstDifference(got, metrics, "metrics", () => DEFAULT_TOL);
    const tag = `${algo}(${params.method ?? params.residual ?? params.variant ?? params.motion}) × ${slug}`;
    if (difference) failures++;
    console.log(difference ? `FAIL ${tag}: ${difference}` : `ok   ${tag}`);
}
for (const check of CHECKS) {
    for (const slug of check.scenarios) {
        let events;
        try {
            events = loadTrace(check.algo, slug);
        } catch {
            continue;   // 해당 시나리오의 trace 미탑재 — 검사 대상 아님
        }
        const expected = finalOf(events);
        const started = events[0];
        const {scenario, grid} = loadScenario(slug);
        const got = finalOf(RUNNERS[check.algo](grid, scenario, started.params ?? {}));

        const problems = [];
        const keys = check.metricKeys
            ?? Object.keys(expected.metrics ?? {}).map((key) => ({key, tol: DEFAULT_TOL}));
        for (const {key, tol} of keys) {
            const a = got.metrics?.[key];
            const b = expected.metrics?.[key];
            if (a === undefined || b === undefined || Math.abs(a - b) > tol) {
                problems.push(`${key} ${a} != ${b}`);
            }
        }
        const tag = `${check.algo} × ${slug}`;
        if (problems.length) {
            failures++;
            console.log(`FAIL ${tag}: ${problems.join("; ")}`);
        } else {
            console.log(`ok   ${tag}`);
        }
    }
}
rmSync(outDir, {recursive: true, force: true});
if (failures) {
    console.error(`\n${failures} parity failure(s)`);
    process.exit(1);
}
console.log(CHECKS.length ? "\nall engines match the repository demos" : "no engine checks registered yet — nothing to compare");
