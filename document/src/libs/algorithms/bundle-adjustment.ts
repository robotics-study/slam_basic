// python/slam/visual_geometry/bundle_adjustment.py의 미러 — 모든 영상을 가장 잘 설명하는 카메라 pose와 점을 함께 구한다.
// 모든 관측의 reprojection error를 모든 pose와 점에 대해 최소화한다(Triggs, McLauchlan, Hartley & Fitzgibbon, 2000). 점은 몇 대의
// 카메라에만 보이고 다른 점과 직접 이어지지 않으므로, 점을 먼저 소거하면 카메라 사이의 system만 남는다.
import {pose3Variable, toPose3} from "../factors"
import {
    buildSystem, Matrix, optimize, Residual, Result, System, Variable, Vector, WeightFn, zeros,
} from "../leastSquares"
import {matmul, spdInverse, transposed} from "../linalg"
import {point3Variable, reprojectionResidual, toVec3} from "../reprojection"
import {huber} from "../robustLoss"
import {rotate, skew, transpose} from "../se3"
import {CameraConfig, Pose3, Vec3} from "../trace/types"

export interface Observation {
    pose: number;
    point: number;
    pixel: Vector;   // [u, v], stereo면 [u, v, u_right]
}

// 문제의 변수. pose는 T_world_camera다.
export interface Bundle {
    poses: Pose3[];
    points: Vec3[];
}

export interface BundleResult {
    bundle: Bundle;
    result: Result;  // 변수 i는 pose i, 변수 poses.length + j는 점 j다
}

export interface BundleOptions {
    fixedPoses?: number[];
    sigma?: number;
    huber?: number | null;   // 표준편차의 배수
    maxIterations?: number;
    stepTolerance?: number;
}

// Huber loss의 ρ′(χ²). |e| = width까지는 2차, 그 뒤로는 1차다(Huber, Ann. Math. Stat. 35(1), 1964).
export const huberWeights = (width: number): WeightFn => (_, chi2) =>
    chi2.map((c) => huber(c, width * width))

function problemOf(camera: CameraConfig, start: Bundle, observations: Observation[], fixedPoses: number[],
                   sigma: number): [Variable[], Residual[]] {
    const count = start.poses.length
    const seen = new Set(observations.map((o) => o.point))
    return [
        // 어느 영상에도 없는 점은 블록이 0이라 system 전체를 singular하게 만든다.
        [...start.poses.map((p, i) => pose3Variable(p, fixedPoses.includes(i))),
            ...start.points.map((x, j) => point3Variable(x, !seen.has(j)))],
        observations.map((o) => reprojectionResidual(o.pose, count + o.point, camera, o.pixel, sigma)),
    ]
}

// state의 앞 count개 블록은 pose, 나머지는 점이다.
export const bundleAt = (count: number, state: Vector[]): Bundle =>
    ({poses: state.slice(0, count).map(toPose3), points: state.slice(count).map(toVec3)})

// 고정하지 않은 변수를 점 먼저, pose 나중으로 늘어놓은 소거 순서. 카메라 사이의 system이 마지막에 남는다.
export const pointsFirst = (count: number, free: number[]): number[] =>
    [...free.filter((v) => v >= count), ...free.filter((v) => v < count)]

// 고정하지 않은 모든 pose와 모든 점에 대한 Levenberg–Marquardt. 카메라 한 대에만 보이는 점은 stereo 관측이 없으면 깊이를 알 수
// 없고, 이때는 damping이 광선 방향의 움직임을 제한한다. 관측이 없는 점은 움직이지 않는다.
export function bundleAdjust(camera: CameraConfig, start: Bundle, observations: Observation[],
                             options: BundleOptions = {}): BundleResult {
    const {fixedPoses = [0], sigma = 1.0, huber = null, maxIterations = 50, stepTolerance = 1e-6} = options
    const [variables, residuals] = problemOf(camera, start, observations, fixedPoses, sigma)
    const free = variables.flatMap((v, k) => v.fixed ? [] : [k])
    const order = pointsFirst(start.poses.length, free)
    const result = optimize(variables, residuals, {maxIterations, stepTolerance, order},
        huber === null ? undefined : huberWeights(huber))
    return {bundle: bundleAt(start.poses.length, result.state), result}
}

export function normalEquations(camera: CameraConfig, at: Bundle, observations: Observation[], fixedPoses = [0],
                                sigma = 1.0): System {
    const [variables, residuals] = problemOf(camera, at, observations, fixedPoses, sigma)
    return buildSystem(variables, residuals, variables.map((v) => v.value))
}

// --- 카메라 사이의 system ---

// 고정하지 않은 pose에 대한 S d = −rhs. 순서는 poses와 같다.
export interface ReducedSystem {
    poses: number[];
    s: Matrix;
    rhs: Vector;
}

// 점 블록의 Schur complement S = U − Σ W_j V_j⁻¹ W_jᵀ. 두 카메라는 같은 점을 볼 때만 S에서 이어진다.
export function reducedSystem(system: System, count: number): ReducedSystem {
    const poses = system.free.filter((v) => v < count)
    const row = new Map(poses.map((v, k) => [v, 6 * k]))
    const at = (v: number): number => row.get(v) as number
    const s = zeros(6 * poses.length, 6 * poses.length)
    const rhs = new Array<number>(s.length).fill(0.0)
    for (const v of poses) {
        const block = system.h(v, v)
        for (let r = 0; r < 6; r++) {
            rhs[at(v) + r] = system.b[v][r]
            for (let c = 0; c < 6; c++) s[at(v) + r][at(v) + c] = block[r][c]
        }
    }
    const seen = new Map<number, number[]>()
    for (const [i, j] of system.pairs()) seen.set(j, [...(seen.get(j) ?? []), i])
    for (const [j, cameras] of [...seen].sort(([a], [b]) => a - b)) {
        const inverse = spdInverse(system.h(j, j))
        for (const a of cameras) {
            const gain = matmul(system.h(a, j), inverse)
            for (let r = 0; r < 6; r++) for (let k = 0; k < 3; k++) rhs[at(a) + r] -= gain[r][k] * system.b[j][k]
            for (const b of cameras) {
                const block = matmul(gain, transposed(system.h(b, j)))
                for (let r = 0; r < 6; r++) for (let c = 0; c < 6; c++) s[at(a) + r][at(b) + c] -= block[r][c]
            }
        }
    }
    return {poses, s, rhs}
}

// --- gauge ---

// 어느 영상에도 나타나지 않는 일곱 가지 변화: world의 translation 셋, 회전 셋, scale 하나. 각각 변수마다의 증분을 담는다.
// stereo 관측이 있거나 아는 거리가 있으면 마지막 것은 영상에 나타난다.
export function gaugeDirections(bundle: Bundle): Vector[][] {
    const axes: Vec3[] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    const zero: Vec3 = [0.0, 0.0, 0.0]
    const changes: [Vec3, Vec3, number][] = [
        ...axes.map((a): [Vec3, Vec3, number] => [a, zero, 0.0]),
        ...axes.map((a): [Vec3, Vec3, number] => [zero, a, 0.0]), [zero, zero, 1.0],
    ]
    return changes.map(([shift, turn, scale]) => {
        const moved = (p: Vec3): Vec3 => {
            const [x, y, z] = rotate(skew(turn), p)
            return [x + shift[0] + scale * p[0], y + shift[1] + scale * p[1], z + shift[2] + scale * p[2]]
        }
        return [
            ...bundle.poses.map((pose) => {
                const back = transpose(pose.r)
                return [...rotate(back, moved(pose.t)), ...rotate(back, turn)]
            }),
            ...bundle.points.map(moved),
        ]
    })
}
