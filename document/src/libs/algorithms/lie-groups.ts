// python/slam/foundations/lie_groups.py의 미러 — 회전의 보간과 pose 불확실성의 1차 전파. 군 연산은 libs/se3에 있고,
// 여기에는 페이지가 비교하는 것만 둔다: Euler angle을 지나는 경로와 최단 경로, tangent space에서 나타낸 pose의
// covariance (Barfoot & Furgale, T-RO 30(3), 2014).
import {cholesky, Matrix, solveLower, Vector, zeros} from "../leastSquares"
import {congruence} from "../linalg"
import {adjoint, compose, fromRpy, inverse, multiply, se3Exp, se3Log, so3Exp, so3Log, transpose} from "../se3"
import {Pose3, Rotation, Vec3} from "../trace/types"

// tangent vector (ρ, φ)에서 (x, y, heading)의 자리.
const PLANAR = [0, 1, 5]

// roll, pitch, yaw(rad)를 따로 보간한다.
export const eulerInterpolation = (start: Vec3, end: Vec3, s: number): Rotation => fromRpy(
    start[0] + s * (end[0] - start[0]), start[1] + s * (end[1] - start[1]), start[2] + s * (end[2] - start[2]))

// a Exp(s Log(aᵀ b)) — SO(3) 위의 최단 경로이고 각속도가 일정하다.
export function geodesic(a: Rotation, b: Rotation, s: number): Rotation {
    const phi = so3Log(multiply(transpose(a), b))
    return multiply(a, so3Exp([s * phi[0], s * phi[1], s * phi[2]]))
}

// 회전 aᵀ b의 각, [0, π].
export function angleBetween(a: Rotation, b: Rotation): number {
    const [x, y, z] = so3Log(multiply(transpose(a), b))
    return Math.sqrt(x * x + y * y + z * z)
}

// T = mean Exp(ξ), ξ ~ N(0, covariance). perturbation이 오른쪽에 있으므로 mean의 body frame에서 나타낸 값이다.
export interface UncertainPose {
    mean: Pose3;
    covariance: Matrix;
}

export const perturb = (mean: Pose3, xi: Vector): Pose3 =>
    compose(mean, se3Exp([xi[0], xi[1], xi[2]], [xi[3], xi[4], xi[5]]))

// pose = mean Exp(ξ)인 ξ.
export const error = (mean: Pose3, pose: Pose3): Vector => se3Log(compose(inverse(mean), pose)).flat()

// 같은 오차를 왼쪽에 쓴 T = Exp(ξ′) mean의 covariance.
export const worldCovariance = (a: UncertainPose): Matrix => congruence(adjoint(a.mean), a.covariance)

// T⁻¹ = Exp(−ξ) mean⁻¹ = mean⁻¹ Exp(−Ad ξ)
export const inverted = (a: UncertainPose): UncertainPose =>
    ({mean: inverse(a.mean), covariance: worldCovariance(a)})

// 오차가 독립인 a b를 1차까지 — a의 오차를 b 너머로 옮긴다.
export function compound(a: UncertainPose, b: UncertainPose): UncertainPose {
    const moved = congruence(adjoint(inverse(b.mean)), a.covariance)
    return {
        mean: compose(a.mean, b.mean),
        covariance: moved.map((row, r) => row.map((x, c) => x + b.covariance[r][c])),
    }
}

// 정확히 아는 시작에서 같은 step을 0, 1, ..., count번 밟은 추정.
export function repeat(start: Pose3, step: UncertainPose, count: number): UncertainPose[] {
    const out: UncertainPose[] = [{mean: start, covariance: zeros(6, 6)}]
    for (let k = 0; k < count; k++) out.push(compound(out[k], step))
    return out
}

// 평면 운동의 6×6 covariance에서 (x, y, heading) 부분.
export const planar = (m: Matrix): Matrix => PLANAR.map((r) => PLANAR.map((c) => m[r][c]))

// Mahalanobis distance의 제곱 eᵀ covariance⁻¹ e. singular면 무한대다.
export function squaredDistance(e: Vector, covariance: Matrix): number {
    const low = cholesky(covariance)
    if (!low) return Infinity
    let total = 0.0
    for (const y of solveLower(low, e)) total += y * y
    return total
}
