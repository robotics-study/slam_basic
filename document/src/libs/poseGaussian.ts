// python/slam/core/pose_gaussian.py의 미러. Gaussian 오차가 붙은 2D pose와, 모든 추정기가 쓰는 두 연산이다. propagate는
// 불확실한 움직임으로 1차 전파하고(Smith & Cheeseman, IJRR 1986), correct는 위치를 아는 landmark의 range와 bearing으로
// 보정한다(EKF의 update). 오차는 world frame의 (x, y, θ) 순서로 더해지고 θ는 wrap한다.
import {bearingRangeError, bearingRangeJacobians} from "./factors";
import {poseCompose, wrap} from "./geometry";
import {cholesky, Matrix, solveCholesky, Vector, zeros} from "./leastSquares";
import {congruence} from "./linalg";
import {Point, Pose, Twist} from "./trace/types";

// covariance는 (x, y, θ) 순서이고 world frame에서 잰 오차의 것이다.
export interface PoseEstimate {
    pose: Pose;
    covariance: Matrix;
}

// 한 landmark의 (range, bearing)에 대한 측정값 − 예측값과 H = ∂(예측)/∂x.
export interface Innovation {
    y: Vector;
    h: Matrix;
}

// pose ⊕ u를 pose로 미분한 F와 u로 미분한 G.
export function motionJacobians(pose: Pose, u: Twist): [Matrix, Matrix] {
    const c = Math.cos(pose[2])
    const s = Math.sin(pose[2])
    return [
        [[1.0, 0.0, -s * u[0] - c * u[1]], [0.0, 1.0, c * u[0] - s * u[1]], [0.0, 0.0, 1.0]],
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
    ]
}

const sum = (a: Matrix, b: Matrix): Matrix => a.map((row, r) => row.map((x, c) => x + b[r][c]))

// 움직임 한 스텝. q는 robot frame에서 나타낸 u의 covariance다.
export function propagate(estimate: PoseEstimate, u: Twist, q: Matrix): PoseEstimate {
    const [f, g] = motionJacobians(estimate.pose, u)
    return {
        pose: poseCompose(estimate.pose, u),
        covariance: sum(congruence(f, estimate.covariance), congruence(g, q)),
    }
}

export function innovation(pose: Pose, landmark: Point, zRange: number, zBearing: number): Innovation {
    // factors는 오차 z − h(x)를 미분하므로 부호를 바꾼다.
    return {
        y: bearingRangeError(pose, landmark, zRange, zBearing),
        h: bearingRangeJacobians(pose, landmark)[0].map((row) => row.map((v) => -v)),
    }
}

// 한 스텝의 측정을 한꺼번에 쓰는 EKF update. H의 모든 행을 같은 예측에서 계산하므로 측정의 순서는 결과에 영향이 없다.
// r은 range와 bearing의 분산이다. covariance는 Joseph form으로 갱신한다.
export function correct(estimate: PoseEstimate, seen: Innovation[], r: Vector): PoseEstimate {
    if (seen.length === 0) return estimate
    const {pose, covariance: p} = estimate
    const h = seen.flatMap((one) => one.h)
    const y = seen.flatMap((one) => one.y)
    const m = y.length
    const s = congruence(h, p)
    for (let i = 0; i < m; i++) s[i][i] += r[i % 2]
    const low = cholesky(s)
    if (!low) throw new Error("the innovation covariance is not positive definite")
    const gain: Matrix = []
    for (let i = 0; i < 3; i++) {   // K S = P Hᵀ를 K의 행마다 푼다
        const cross = new Array<number>(m).fill(0.0)
        for (let j = 0; j < m; j++)
            for (let k = 0; k < 3; k++) cross[j] += p[i][k] * h[j][k]
        gain.push(solveCholesky(low, cross))
    }
    const step = [0.0, 0.0, 0.0]
    const a = zeros(3, 3)
    for (let i = 0; i < 3; i++) {
        for (let j = 0; j < m; j++) step[i] += gain[i][j] * y[j]
        for (let k = 0; k < 3; k++) {
            let total = 0.0
            for (let j = 0; j < m; j++) total += gain[i][j] * h[j][k]
            a[i][k] = (i === k ? 1.0 : 0.0) - total
        }
    }
    const noise = zeros(m, m)
    for (let i = 0; i < m; i++) noise[i][i] = r[i % 2]
    return {
        pose: [pose[0] + step[0], pose[1] + step[1], wrap(pose[2] + step[2])],
        covariance: sum(congruence(a, p), congruence(gain, noise)),
    }
}

// (x, y, θ)의 표준편차와, x와 y의 상관계수(하나라도 정확히 알면 0). 위치의 오차 타원이 이것으로 정해진다.
export function deviations(covariance: Matrix): {cov: [number, number, number]; rho: number} {
    const cov: [number, number, number] = [
        Math.sqrt(covariance[0][0]), Math.sqrt(covariance[1][1]), Math.sqrt(covariance[2][2])]
    const scale = cov[0] * cov[1]
    return {cov, rho: scale > 0.0 ? covariance[0][1] / scale : 0.0}
}
