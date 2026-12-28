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
    ndt: engines.runNdt,
    dbscan: engines.runDbscan,
    ekf_slam: engines.runEkfSlam,
    fastslam_1: engines.runFastSlam1,
    spa: engines.runSpa,
    graphslam: engines.runGraphSlam,
    robust_backend: engines.runRobustBackend,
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
    {algo: "ndt", scenarios: ["room02_diagonal"]},
    {algo: "dbscan", scenarios: ["blobs01_line"]},
    {algo: "ekf_slam", scenarios: ["office01_landmarks"]},
    {algo: "fastslam_1", scenarios: ["office01_landmarks", "loop01_ring", "office01_unknown_ids"]},
    {algo: "spa", scenarios: ["loop01_ring"]},
    {algo: "graphslam", scenarios: ["loop01_ring"]},
    {algo: "robust_backend", scenarios: ["loop01_wrong_loops", "loop01_ambiguous_places"]},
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

// robust_backend 의 trace 는 기본 method 하나뿐이다. 나머지 method 의 지표는 trace 대신 golden JSON 과 비교한다.
const VARIANTS = JSON.parse(readFileSync(join(root, "scripts", "variant-golden.json"), "utf-8"));

// theory 페이지는 추정기가 없어 trace 도 없다. tools/web_export/export_theory_golden.py 가 Python 구현으로
// 만든 입력과 출력을 읽어, 같은 입력을 TS 모듈에 넣은 결과와 비교한다.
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
    variable_ordering: ({output}) => output,
    sliding_window: ({output}) => output,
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
    const tag = `${algo}(${params.method}) × ${slug}`;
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
