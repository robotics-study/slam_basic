// python/slam/lidar_odometry/fast_lio.py의 미러 — iterated error-state Kalman filter로 하는 tightly coupled LiDAR-inertial odometry
// (Xu & Zhang, FAST-LIO, RA-L 6(2), 2021). sweep마다 IMU로 상태를 forward propagation하고, 같은 sample을 뒤로 적분해 점을 sweep의 끝으로
// 옮긴 뒤, 지도의 평면까지의 거리로 상태를 보정하고 지도에 점을 더한다. motion이 constant_velocity이면 IMU 없이 직전 sweep의 운동이
// 이어진다고 보는 정렬이고, 비교에 쓴다.
import {minus, moved, NormalEquations, pointsOf, squaredError} from "../alignment"
import {backwardPropagation, constantVelocity, deskew, firstMotion, PoseAt} from "../deskew"
import {Belief, DIM, Information, iteratedUpdate, propagate, Update} from "../errorState"
import {GridMap} from "../grid"
import {KdTree, voxelFilter} from "../kdTree"
import {Matrix, Vector, zeros} from "../leastSquares"
import {Lidar, PointCloud} from "../lidar"
import {extract, mapPairs, Neighborhood} from "../lidarFeatures"
import {congruence} from "../linalg"
import {evaluate} from "../metrics"
import {compose, inverse, planarPose, se3Exp, se3Log, toTrace} from "../se3"
import {Episode, episodeOf, Step} from "../sim"
import {ImuNoise, NavState, NO_BIAS} from "../strapdown"
import {ScenarioJson} from "../trace/load"
import {ImuSample, ParamValue, Pose, Pose3, TraceEvent, Vec3} from "../trace/types"

// (δθ, δp)에 대한 Hᵀ R⁻¹ H와 Hᵀ R⁻¹ r, 그리고 측정에 쓴 feature의 번호.
export interface Observation {
    lam: Matrix;
    b: Vector;
    used: number[];
}

// nav의 pose에서 본 feature에서 지도의 평면까지의 거리. sigma는 그 표준편차이고, 거리가 maxResidual 이상인 feature는 쓰지 않는다.
export function observe(nav: NavState, features: Vec3[], tree: KdTree, near: Neighborhood, sigma: number,
                        maxResidual: number): Observation {
    const y = moved({r: nav.r, t: nav.p}, features)
    const weight = 1.0 / (sigma * sigma)
    const equations = new NormalEquations()
    const used: number[] = []
    for (const {who, q, projector} of mapPairs(y, tree, false, near)) {
        const e = minus(y[who], q)
        if (!(squaredError(e, projector) < maxResidual * maxResidual)) continue
        equations.add(minus(y[who], nav.p), e, projector, weight)
        used.push(who)
    }
    // NormalEquations는 점을 body를 중심으로 (ρ, φ)만큼 옮긴다. ρ = δp, φ = R δθ다.
    const {r} = nav
    const byError = [0, 1, 2].map((c) => [0, 0, 0, r[c], r[3 + c], r[6 + c]])
    for (let c = 0; c < 3; c++) byError.push([0, 1, 2, 3, 4, 5].map((k) => k === c ? 1 : 0))
    const g = equations.b
    return {
        lam: congruence(byError, equations.h), b: byError.map((row) => row.reduce((s, v, k) => s - v * g[k], 0.0)), used,
    }
}

// 세 축의 표준편차가 sigmas[k]인 부분들의 covariance.
function diagonal(sigmas: number[]): Matrix {
    const cov = zeros(DIM, DIM)
    for (let i = 0; i < DIM; i++) cov[i][i] = sigmas[Math.floor(i / 3)] * sigmas[Math.floor(i / 3)]
    return cov
}

// sweep 하나를 처리한 기록. 데모가 그린다.
export interface SweepRecord {
    features: Vec3[]; // 보정한 feature, body 좌표
    used: number[]; // 마지막 iteration에서 평면과 짝지은 feature의 번호
    prior: Belief;
    update: Update | null; // 첫 sweep에는 지도가 없어 보정하지 않는다
    poseAt: PoseAt; // sweep 동안의 pose. sweep이 끝날 때의 body 좌표다
}

export class FastLio {
    private readonly lidar: Lidar
    private readonly period: number
    private readonly inertial: boolean
    private readonly compensated: boolean
    private readonly noise: ImuNoise
    private readonly assumedCov: Matrix
    private readonly window: number
    private readonly threshold: number
    private readonly near: Neighborhood
    private readonly sigma: number
    private readonly maxResidual: number
    private readonly iterations: number
    private readonly tolerance: number
    private readonly voxel: number
    private motion: Pose3
    private samples: ImuSample[] = [] // 직전 sweep의 끝부터
    belief: Belief
    map: Vec3[] = []

    constructor(params: Record<string, ParamValue>, episode: Episode) {
        const {lidar, start, tick} = episode
        if (!lidar || !start || tick === null) throw new Error("fast_lio needs a lidar scenario")
        const get = (name: string): number => Number(params[name])
        this.lidar = new Lidar(lidar, tick)
        this.period = (lidar.every ?? 1) * tick
        this.inertial = params["motion"] === "imu"
        this.compensated = params["compensation"] === "backward"
        this.noise = {
            gyro: get("sigma_gyro"), accel: get("sigma_accel"), gyroWalk: get("sigma_gyro_walk"), accelWalk: get("sigma_accel_walk"),
        }
        this.assumedCov = diagonal([get("sigma_turn"), get("sigma_step"), 0, 0, 0, 0])
        this.window = get("window")
        this.threshold = get("curvature")
        this.near = {
            count: get("neighbors"), radius: get("neighbor_radius"), spread: get("plane_thickness") * get("plane_thickness"),
        }
        this.sigma = get("sigma_plane")
        this.maxResidual = get("max_residual")
        this.iterations = get("iterations")
        this.tolerance = get("tolerance")
        this.voxel = get("voxel")
        this.motion = firstMotion(start, this.period)
        this.belief = {
            state: {nav: {r: start.pose.r, p: start.pose.t, v: start.velocity}, bias: NO_BIAS, gravity: [0, 0, -get("gravity")]},
            cov: diagonal([
                0, 0, get("sigma_velocity"), get("sigma_gyro_bias"), get("sigma_accel_bias"), get("sigma_gravity"),
            ]),
        }
    }

    get pose(): Pose3 {
        const {r, p} = this.belief.state.nav
        return {r, t: p}
    }

    update(step: Step): SweepRecord | null {
        if (this.inertial) this.propagate(step.imu ?? [])
        return step.cloud ? this.add(this.lidar.decode(step.cloud)) : null
    }

    private propagate(samples: ImuSample[]): void {
        for (const sample of samples) {
            const last = this.samples[this.samples.length - 1]
            if (last) this.belief = propagate(this.belief, last, sample, this.noise)
            this.samples.push(sample)
        }
    }

    // 방금 끝난 sweep 동안의 운동.
    private duringSweep(): PoseAt {
        if (!this.inertial) return constantVelocity(this.motion, this.period)
        const {nav, bias, gravity} = this.belief.state
        return backwardPropagation(this.samples, nav, bias, gravity)
    }

    private add({xyz, ring, offset}: PointCloud): SweepRecord {
        const previous = this.pose
        if (!this.inertial) this.assumeConstantVelocity()
        const raw = pointsOf(xyz)
        const found = extract(raw, ring, this.window, this.threshold, this.voxel).planeTargets
        const poseAt = this.duringSweep()
        let features = moved(this.lidar.mount, found.map((i) => raw[i]))
        if (this.compensated) features = deskew(features, found.map((i) => offset[i]), poseAt)
        this.samples = this.samples.slice(-1)
        const prior = this.belief
        const {update, used} = this.map.length > 0 ? this.correct(features) : {update: null, used: []}
        // 로그를 거치지 않으면 회전 행렬의 반올림 오차가 다음 예측으로 되돌아가 지수적으로 커진다.
        if (!this.inertial) this.motion = se3Exp(...se3Log(compose(inverse(previous), this.pose)))
        const grown = [...this.map, ...moved(this.pose, features)]
        this.map = voxelFilter(grown, this.voxel).map((i) => grown[i])
        return {features, used, prior, update, poseAt}
    }

    // IMU를 적분하는 대신 직전 운동을 되풀이한다.
    private assumeConstantVelocity(): void {
        const {state} = this.belief
        const {r, t} = compose(this.pose, this.motion)
        this.belief = {state: {...state, nav: {...state.nav, r, p: t}}, cov: this.assumedCov}
    }

    private correct(features: Vec3[]): { update: Update; used: number[] } {
        const tree = new KdTree(this.map)
        let used: number[] = []
        const update = iteratedUpdate(this.belief, ({nav}) => {
            const seen = observe(nav, features, tree, this.near, this.sigma, this.maxResidual)
            used = seen.used
            const info: Information = {lam: zeros(DIM, DIM), b: Array<number>(DIM).fill(0)}
            seen.b.forEach((v, r) => { info.b[r] = v })
            seen.lam.forEach((row, r) => row.forEach((v, c) => { info.lam[r][c] = v }))
            return info
        }, this.iterations, this.tolerance)
        this.belief = update.belief
        return {update, used}
    }
}

// 데모와 같은 계약: (맵, 시나리오, 파라미터) → 완전한 이벤트 스트림.
export function runFastLio(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    const filter = new FastLio(params, episode)
    const poses: Pose[] = []
    const events: TraceEvent[] = [
        {seq: 0, event: "run_started", algorithm: "fast_lio", params: {...params}, seed: scenario.seed, sensor: scenario.sensor},
    ]
    for (const step of episode.steps) {
        filter.update(step)
        const pose = planarPose(filter.pose)
        poses.push(pose)
        events.push(
            {seq: events.length, event: "step_observed", ...step},
            {seq: events.length + 1, event: "pose_estimated", t: step.t, pose},
            {seq: events.length + 2, event: "pose3_estimated", t: step.t, pose3: toTrace(filter.pose)},
        )
    }
    events.push({seq: events.length, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}
