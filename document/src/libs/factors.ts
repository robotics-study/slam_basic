// python/slam/core/factors.py의 미러. 평면 SLAM 그래프의 factor마다 error, Jacobian, information을 낸다.
// error는 측정값에서 예측값을 뺀 것이고 각도는 [-π, π)로 접는다. Jacobian은 그 error의 미분이다. pose의 갱신은
// world frame에서 더하고 heading을 접는 방식이며(SPA와 같다) SE(2)의 exponential map이 아니다. 3D pose에는 그런 지름길이
// 없어 exponential map으로 갱신한다(retractPose3).
import {poseMinus, wrap} from "./geometry"
import {Matrix, Residual, Retraction, Variable, Vector} from "./leastSquares"
import {compose, se3Exp} from "./se3"
import {Pose, Pose3, Twist} from "./trace/types"

export const diagonal = (...entries: number[]): Matrix =>
    entries.map((v, i) => entries.map((_, j) => (i === j ? v : 0.0)))

// 세 성분의 노이즈가 독립인 relative pose의 information.
export function poseInformation(sigmaXy: number, sigmaTheta: number): Matrix {
    const wXy = 1.0 / (sigmaXy * sigmaXy)
    return diagonal(wXy, wXy, 1.0 / (sigmaTheta * sigmaTheta))
}

export const toPose = (value: Vector): Pose => [value[0], value[1], value[2]]

export const retractPose: Retraction = (value, delta) =>
    [value[0] + delta[0], value[1] + delta[1], wrap(value[2] + delta[2])]

export const poseVariable = (pose: Pose, fixed = false): Variable =>
    ({value: [...pose], dim: 3, retract: retractPose, fixed})

// 회전의 원소 아홉 개(row-major)와 translation.
export const toPose3 = (v: Vector): Pose3 =>
    ({r: [v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]], t: [v[9], v[10], v[11]]})

// T Exp(δ), δ = (ρ, φ) — body frame의 perturbation.
export const retractPose3: Retraction = (value, delta) => {
    const {r, t} = compose(toPose3(value), se3Exp([delta[0], delta[1], delta[2]], [delta[3], delta[4], delta[5]]))
    return [...r, ...t]
}

export const pose3Variable = ({r, t}: Pose3, fixed = false): Variable =>
    ({value: [...r, ...t], dim: 6, retract: retractPose3, fixed})

export const pointVariable = (x: number, y: number): Variable => ({value: [x, y], dim: 2})

// --- 두 pose 사이의 relative pose (odometry, scan matching, loop closure) ---

// z에서, i에서 본 j의 pose (R_iᵀ(t_j − t_i), θ_j − θ_i)를 뺀다.
export function betweenError(xi: Vector, xj: Vector, z: Twist): Vector {
    const h = poseMinus(toPose(xi), toPose(xj))
    return [z[0] - h[0], z[1] - h[1], wrap(z[2] - h[2])]
}

export function betweenJacobians(xi: Vector, xj: Vector): [Matrix, Matrix] {
    const dx = xj[0] - xi[0]
    const dy = xj[1] - xi[1]
    const c = Math.cos(xi[2])
    const s = Math.sin(xi[2])
    return [
        [[c, s, s * dx - c * dy], [-s, c, c * dx + s * dy], [0.0, 0.0, 1.0]],
        [[-c, -s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]],
    ]
}

export const betweenResidual = (i: number, j: number, z: Twist, information: Matrix): Residual => ({
    keys: [i, j], information,
    evaluate: ([xi, xj]) => ({e: betweenError(xi, xj, z), jacobians: betweenJacobians(xi, xj)}),
})

// --- pose에서 점 landmark까지의 range와 bearing ---

export function bearingRangeError(x: Vector, landmark: Vector, zRange: number, zBearing: number): Vector {
    const dx = landmark[0] - x[0]
    const dy = landmark[1] - x[1]
    const rHat = Math.sqrt(dx * dx + dy * dy)
    return [zRange - rHat, wrap(zBearing - wrap(Math.atan2(dy, dx) - x[2]))]
}

export function bearingRangeJacobians(x: Vector, landmark: Vector): [Matrix, Matrix] {
    const dx = landmark[0] - x[0]
    const dy = landmark[1] - x[1]
    const r2 = dx * dx + dy * dy
    const rHat = Math.sqrt(r2)
    return [
        [[dx / rHat, dy / rHat, 0.0], [-dy / r2, dx / r2, 1.0]],
        [[-dx / rHat, -dy / rHat], [dy / r2, -dx / r2]],
    ]
}

export const bearingRangeResidual = (i: number, landmark: number, zRange: number, zBearing: number,
                                     information: Matrix): Residual => ({
    keys: [i, landmark], information,
    evaluate: ([x, lm]) => ({
        e: bearingRangeError(x, lm, zRange, zBearing), jacobians: bearingRangeJacobians(x, lm),
    }),
})

// --- pose 하나의 prior. 이 factor 하나가 gauge freedom을 없앤다. ---

export const priorResidual = (i: number, pose: Pose, information: Matrix): Residual => ({
    keys: [i], information,
    evaluate: ([x]) => ({
        e: [pose[0] - x[0], pose[1] - x[1], wrap(pose[2] - x[2])], jacobians: [diagonal(-1.0, -1.0, -1.0)],
    }),
})
