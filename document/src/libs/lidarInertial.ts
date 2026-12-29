// python/slam/core/lidar_inertial.py의 미러 — FAST-LIO와 FAST-LIO2가 함께 쓰는 iterated error-state Kalman filter. IMU로 상태를 forward
// propagation하고, LiDAR 점에서 지도의 평면까지의 거리로 보정한다. 두 추정기는 sweep에서 쓰는 점과 지도의 자료 구조가 다르고, 둘 다 correct에
// 넘긴다.
import {minus, moved, NormalEquations, squaredError} from "./alignment"
import {backwardPropagation, PoseAt} from "./deskew"
import {Belief, DIM, Information, iteratedUpdate, propagate, Update} from "./errorState"
import {NearestPoints} from "./kdTree"
import {Matrix, Vector, zeros} from "./leastSquares"
import {mapPairs, Neighborhood} from "./lidarFeatures"
import {congruence} from "./linalg"
import {evaluate} from "./metrics"
import {planarPose, toTrace} from "./se3"
import {Episode, Step} from "./sim"
import {ImuNoise, NavState, NO_BIAS} from "./strapdown"
import {ScenarioJson} from "./trace/load"
import {ImuSample, ParamValue, Pose, Pose3, TraceEvent, Vec3} from "./trace/types"

// (δθ, δp)에 대한 Hᵀ R⁻¹ H와 Hᵀ R⁻¹ r, 그리고 측정에 쓴 feature의 번호.
export interface Observation {
    lam: Matrix;
    b: Vector;
    used: number[];
}

// nav의 pose에서 본 feature에서 지도의 평면까지의 거리. sigma는 그 표준편차이고, 거리가 maxResidual 이상인 feature는 쓰지 않는다.
export function observe(nav: NavState, features: Vec3[], tree: NearestPoints, near: Neighborhood, sigma: number,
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
export function diagonal(sigmas: number[]): Matrix {
    const cov = zeros(DIM, DIM)
    for (let i = 0; i < DIM; i++) cov[i][i] = sigmas[Math.floor(i / 3)] * sigmas[Math.floor(i / 3)]
    return cov
}

// sweep 하나를 처리한 기록. 데모가 그린다.
export interface SweepRecord {
    features: Vec3[]; // 보정한 점, body 좌표
    used: number[]; // 마지막 iteration에서 평면과 짝지은 점의 번호
    prior: Belief;
    update: Update | null; // 첫 sweep에는 지도가 없어 보정하지 않는다
    poseAt: PoseAt; // sweep 동안의 pose. sweep이 끝날 때의 body 좌표다
}

export class LidarInertialFilter {
    private readonly noise: ImuNoise
    private readonly near: Neighborhood
    private readonly sigma: number
    private readonly maxResidual: number
    private readonly iterations: number
    private readonly tolerance: number
    private samples: ImuSample[] = [] // 직전 sweep의 끝부터
    belief: Belief

    // 출발 pose가 world frame을 정하므로 회전과 위치의 covariance는 0에서 시작한다.
    constructor(params: Record<string, ParamValue>, start: NonNullable<Episode["start"]>) {
        const get = (name: string): number => Number(params[name])
        this.noise = {
            gyro: get("sigma_gyro"), accel: get("sigma_accel"), gyroWalk: get("sigma_gyro_walk"), accelWalk: get("sigma_accel_walk"),
        }
        this.near = {
            count: get("neighbors"), radius: get("neighbor_radius"), spread: get("plane_thickness") * get("plane_thickness"),
        }
        this.sigma = get("sigma_plane")
        this.maxResidual = get("max_residual")
        this.iterations = get("iterations")
        this.tolerance = get("tolerance")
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

    propagate(samples: ImuSample[]): void {
        for (const sample of samples) {
            const last = this.samples[this.samples.length - 1]
            if (last) this.belief = propagate(this.belief, last, sample, this.noise)
            this.samples.push(sample)
        }
    }

    // 방금 끝난 sweep 동안의 운동. 다음 sweep이 마지막 sample에서 시작하므로 그것만 남긴다.
    endSweep(): PoseAt {
        const {nav, bias, gravity} = this.belief.state
        const poseAt = backwardPropagation(this.samples, nav, bias, gravity)
        this.samples = this.samples.slice(-1)
        return poseAt
    }

    // points는 sweep이 끝날 때의 body 좌표다.
    correct(points: Vec3[], tree: NearestPoints): { update: Update; used: number[] } {
        let used: number[] = []
        const update = iteratedUpdate(this.belief, ({nav}) => {
            const seen = observe(nav, points, tree, this.near, this.sigma, this.maxResidual)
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
export function runLidarInertial(algorithm: string, filter: { readonly pose: Pose3; update(step: Step): unknown },
                                 episode: Episode, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const poses: Pose[] = []
    const events: TraceEvent[] = [
        {seq: 0, event: "run_started", algorithm, params: {...params}, seed: scenario.seed, sensor: scenario.sensor},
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
