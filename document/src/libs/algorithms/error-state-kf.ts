// python/slam/inertial/error_state_kf.py의 미러 — iterated error-state Kalman filter로 하는 visual-inertial localization.
// IMU는 sample마다 회전, 위치, 속도, bias, 중력을 propagate하고, 카메라 frame은 위치와 id를 아는 점의 픽셀로 보정한다
// (Solà, arXiv:1711.02508. Bell & Cathey, IEEE TAC 38(2), 1993). filter 자체는 libs/errorState이고 이 파일은 카메라 측정,
// 잘못된 match를 거르는 gate, 시작 상태를 더한다. iterations = 1이면 error-state EKF다.
import {project, projectionJacobian} from "../camera"
import {Belief, DIM, InertialState, iteratedUpdate, propagate, Update} from "../errorState"
import {GridMap} from "../grid"
import {Matrix, Vector, zeros} from "../leastSquares"
import {evaluate} from "../metrics"
import {actInverse, compose, fromRpy, fromTrace, multiply, rotate, skew, toTrace, transpose} from "../se3"
import {Episode, episodeOf, Step} from "../sim"
import {chi2Quantile} from "../stats"
import {ImuNoise, NavState, NO_BIAS} from "../strapdown"
import {ScenarioJson} from "../trace/load"
import {CameraConfig, Feature, ImuSample, ParamValue, Pose, Pose3, TraceEvent, Vec3} from "../trace/types"

type Params = Record<string, ParamValue>

// 픽셀이 의존하는 (δθ, δp)의 차원.
const POSE = 6
const DEGREE = Math.PI / 180.0

export interface PixelError {
    r: Vector;      // 측정한 픽셀 − 예측한 픽셀
    h: Matrix;      // 예측의 (δθ, δp)에 대한 2×6 미분
}

// 점이 카메라 앞 depth_min보다 가까우면 null.
export function pixelError(camera: CameraConfig, bodyCamera: Pose3, nav: NavState, point: Vec3,
                           [u, v]: [number, number]): PixelError | null {
    const back = transpose(nav.r)
    const inBody = rotate(back, [point[0] - nav.p[0], point[1] - nav.p[1], point[2] - nav.p[2]])
    const p = actInverse(bodyCamera, inBody)
    if (p[2] < camera.depth_min) return null
    const [x, y] = project(camera, p)
    const toCamera = transpose(bodyCamera.r)
    // body가 δθ만큼 돌면 body 좌표의 점은 inBody × δθ만큼 움직인다.
    const byAngle = multiply(toCamera, skew(inBody))
    const byPosition = multiply(toCamera, back)
    const h = projectionJacobian(camera, p).map(([a, b, c]) => [
        ...[0, 1, 2].map((k) => a * byAngle[k] + b * byAngle[3 + k] + c * byAngle[6 + k]),
        ...[0, 1, 2].map((k) => -(a * byPosition[k] + b * byPosition[3 + k] + c * byPosition[6 + k])),
    ])
    return {r: [u - x, v - y], h}
}

// 픽셀 하나의 rᵀ (H P Hᵀ + variance I)⁻¹ r.
export function squaredDistance({r, h}: PixelError, cov: Matrix, variance: number): number {
    const ph = zeros(2, POSE)
    for (let a = 0; a < 2; a++)
        for (let i = 0; i < POSE; i++)
            for (let k = 0; k < POSE; k++) ph[a][i] += h[a][k] * cov[k][i]
    const s = [[variance, 0.0], [0.0, variance]]
    for (let a = 0; a < 2; a++)
        for (let b = 0; b < 2; b++)
            for (let k = 0; k < POSE; k++) s[a][b] += ph[a][k] * h[b][k]
    const det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
    const cross = s[0][1] + s[1][0]
    return (s[1][1] * r[0] * r[0] - cross * r[0] * r[1] + s[0][0] * r[1] * r[1]) / det
}

export class ErrorStateKf {
    belief: Belief
    private last: ImuSample | null = null
    private readonly noise: ImuNoise
    private readonly camera: CameraConfig
    private readonly bodyCamera: Pose3
    private readonly points: Vec3[]
    private readonly iterations: number
    private readonly tolerance: number
    private readonly gate: number

    constructor(params: Params, {start, body_camera, points}: Episode) {
        if (!start || !body_camera || !points) throw new Error("error_state_kf needs a start state, a camera and its points")
        const value = (key: string) => Number(params[key])
        this.noise = {gyro: value("sigma_gyro"), accel: value("sigma_accel"),
                      gyroWalk: value("sigma_gyro_walk"), accelWalk: value("sigma_accel_walk")}
        this.camera = {
            width: value("width"), height: value("height"), fx: value("fx"), fy: value("fy"), cx: value("cx"), cy: value("cy"),
            depth_min: value("min_depth"), depth_max: Infinity, sigma_pixel: value("sigma_pixel"),
        }
        this.bodyCamera = body_camera
        this.points = points
        this.iterations = value("iterations")
        this.tolerance = value("tolerance")
        this.gate = chi2Quantile(value("gate_probability"), 2)

        // 선언된 시작 상태를 body를 지나는 연직축으로 yaw 오차만큼 돌린다. heading의 variance도 같은 축에 더한다.
        const r = multiply(fromRpy(0.0, 0.0, value("yaw_error_deg") * DEGREE), start.pose.r)
        const sigmas = [value("sigma_tilt_deg") * DEGREE, value("sigma_position"), value("sigma_velocity"),
                        value("sigma_gyro_bias"), value("sigma_accel_bias"), value("sigma_gravity")]
        const sigmaYaw = value("sigma_yaw_deg") * DEGREE
        const cov = zeros(DIM, DIM)
        for (let i = 0; i < DIM; i++) cov[i][i] = sigmas[Math.floor(i / 3)] * sigmas[Math.floor(i / 3)]
        for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) cov[i][j] += sigmaYaw * sigmaYaw * r[6 + i] * r[6 + j]
        this.belief = {
            state: {nav: {r, p: start.pose.t, v: start.velocity}, bias: NO_BIAS, gravity: [0.0, 0.0, -value("gravity")]},
            cov,
        }
    }

    // 스텝의 카메라 frame을 쓰기 직전의 belief.
    predict({imu = []}: Step): Belief {
        let {belief, last} = this
        for (const sample of imu) {
            if (last) belief = propagate(belief, last, sample, this.noise)
            last = sample
        }
        return belief
    }

    // prior와 일치하는 feature.
    accepted({state, cov}: Belief, features: Feature[]): Feature[] {
        const variance = this.camera.sigma_pixel * this.camera.sigma_pixel
        return features.filter((f) => {
            const e = this.error(state, f)
            return e !== null && squaredDistance(e, cov, variance) <= this.gate
        })
    }

    correct(belief: Belief, features: Feature[]): Update {
        const weight = 1.0 / (this.camera.sigma_pixel * this.camera.sigma_pixel)
        return iteratedUpdate(belief, (x) => {
            const lam = zeros(DIM, DIM), b = new Array<number>(DIM).fill(0.0)
            for (const f of features) {
                const e = this.error(x, f)
                if (!e) continue
                const {r, h} = e
                for (let i = 0; i < POSE; i++) {
                    b[i] += weight * (h[0][i] * r[0] + h[1][i] * r[1])
                    for (let j = 0; j < POSE; j++) lam[i][j] += weight * (h[0][i] * h[0][j] + h[1][i] * h[1][j])
                }
            }
            return {lam, b}
        }, this.iterations, this.tolerance)
    }

    // 스텝 하나를 처리한다. 카메라 frame이 있는 스텝이면 그 update를 돌려준다.
    update(step: Step): Update | null {
        this.belief = this.predict(step)
        if (step.imu?.length) this.last = step.imu[step.imu.length - 1]
        if (!step.features) return null
        const update = this.correct(this.belief, this.accepted(this.belief, step.features))
        this.belief = update.belief
        return update
    }

    private error({nav}: InertialState, {id, u, v}: Feature): PixelError | null {
        if (id === undefined) throw new Error("error_state_kf needs features with ids")
        return pixelError(this.camera, this.bodyCamera, nav, this.points[id], [u, v])
    }
}

export const planarPose = ({r, p}: NavState): Pose => [p[0], p[1], Math.atan2(r[3], r[0])]

// [σx, σy, σyaw]. heading은 회전 오차의 연직 성분만큼 바뀐다.
export function planarSigmas({state, cov}: Belief): [number, number, number] {
    const {r} = state.nav
    let yaw = 0.0
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) yaw += r[6 + i] * cov[i][j] * r[6 + j]
    return [Math.sqrt(cov[3][3]), Math.sqrt(cov[4][4]), Math.sqrt(Math.max(yaw, 0.0))]
}

export function runErrorStateKf(grid: GridMap, scenario: ScenarioJson, params: Params): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    const filter = new ErrorStateKf(params, episode)
    const poses: Pose[] = []
    let seq = 0
    const events: TraceEvent[] = [{
        seq: seq++, event: "run_started", algorithm: "error_state_kf", params: {...params}, seed: scenario.seed,
        sensor: scenario.sensor,
    }]
    for (const step of episode.steps) {
        filter.update(step)
        const {nav} = filter.belief.state
        const pose = planarPose(nav)
        poses.push(pose)
        events.push(
            {seq: seq++, event: "step_observed", ...step},
            {seq: seq++, event: "pose_estimated", t: step.t, pose, cov: planarSigmas(filter.belief)},
            {seq: seq++, event: "pose3_estimated", t: step.t,
             pose3: toTrace(compose({r: nav.r, t: nav.p}, episode.body_camera!))},
        )
    }
    events.push({seq, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}

// 데모가 그리는 값. 카메라 frame이 있는 스텝만 담는다.
export interface TrackRow {
    stamp: number;
    nav: NavState;
    truth: Pose3;
    error: number;          // 위치 오차 (m)
    yawError: number;       // rad
    sigma: number;          // 위치의 표준편차 √tr(P_pp) (m)
    iterations: number;
    used: number[];         // gate를 통과한 점의 id
}

export interface Track {
    rows: TrackRow[];
    first: NavState[];      // 첫 update의 iterate. prior의 mean이 첫 원소다
    points: Vec3[];
    finite: boolean;        // 발산해 숫자가 넘치면 그 앞까지만 담고 false
}

const episodes = new Map<string, Episode>()

export function trackErrorState(grid: GridMap, scenario: ScenarioJson, params: Params): Track {
    const key = JSON.stringify(scenario)
    let episode = episodes.get(key)
    if (!episode) episodes.set(key, episode = episodeOf(grid, scenario))
    const filter = new ErrorStateKf(params, episode)
    const rows: TrackRow[] = []
    let first: NavState[] = []
    const track = (finite: boolean): Track => ({rows, first, points: episode?.points ?? [], finite})
    for (const step of episode.steps) {
        const prior = filter.predict(step)
        const used = step.features ? filter.accepted(prior, step.features).map((f) => f.id ?? -1) : []
        let update: Update | null
        try {
            update = filter.update(step)
        } catch {
            return track(false)
        }
        if (!update || !step.gt3) continue
        const {state: {nav}, cov} = filter.belief
        if (![...nav.r, ...nav.p].every(Number.isFinite)) return track(false)
        if (rows.length === 0) first = update.iterates.map((x) => x.nav)
        const truth = fromTrace(step.gt3)
        const [x, y, z] = truth.t
        const turned = multiply(transpose(truth.r), nav.r)
        rows.push({
            stamp: step.stamp ?? 0, nav, truth, used, iterations: update.iterates.length - 1,
            error: Math.hypot(nav.p[0] - x, nav.p[1] - y, nav.p[2] - z), yawError: Math.atan2(turned[3], turned[0]),
            sigma: Math.sqrt(cov[3][3] + cov[4][4] + cov[5][5]),
        })
    }
    return track(true)
}
