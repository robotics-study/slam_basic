// python/slam/core/preintegration.py의 미러 — 두 상태 사이의 IMU sample을 factor 하나로 만든다. relative increment
// (ΔR, Δp, Δv)는 중력 없이 identity에서 시작한 strapdown integration이라 시작 상태에 의존하지 않는다 (Lupton & Sukkarieh,
// IEEE T-RO 28(1), 2012. Forster et al., IEEE T-RO 33(1), 2017). bias의 변화는 first-order로 반영한다.
import {Matrix, Residual, Retraction, Variable, Vector, zeros} from "./leastSquares"
import {spdInverse} from "./linalg"
import {multiply, rotate, skew, so3Exp, so3LeftJacobian, so3LeftJacobianInverse, so3Log, transpose} from "./se3"
import {
    advance, applyTransition, AT_ORIGIN, ImuBias, ImuNoise, linearize, NavState, propagateCovariance, unbiasedMean, ZERO,
} from "./strapdown"
import {ImuSample, Rotation, Vec3} from "./trace/types"

// increment는 bias에서 적분한 (ΔR, Δp, Δv), byBias는 그 오차 (δθ, δp, δv)의 (gyro, accel) bias에 대한 9×6 미분,
// cov는 (δθ, δp, δv, δbg, δba)의 15×15 covariance다.
export interface Preintegrated {
    dt: number;
    bias: ImuBias;
    increment: NavState;
    byBias: Matrix;
    cov: Matrix;
}

export function preintegrate(samples: ImuSample[], bias: ImuBias, noise: ImuNoise): Preintegrated {
    let increment = AT_ORIGIN
    let cov = zeros(15, 15)
    // 전이행렬 가운데 bias에 해당하는 열.
    let phi = zeros(15, 6)
    for (let i = 0; i < 6; i++) phi[9 + i][i] = 1.0
    for (let k = 1; k < samples.length; k++) {
        const dt = samples[k][0] - samples[k - 1][0]
        const motion = unbiasedMean(samples[k - 1], samples[k], bias)
        const step = linearize(increment.r, motion, dt)
        cov = propagateCovariance(step, cov, noise)
        phi = applyTransition(step, phi)
        increment = advance(increment, motion, ZERO, dt)
    }
    return {dt: samples[samples.length - 1][0] - samples[0][0], bias, increment, byBias: phi.slice(0, 9), cov}
}

// bias가 바뀔 때 increment의 first-order 변화 (δθ, δp, δv).
export function biasOffset({bias, byBias}: Preintegrated, {gyro, accel}: ImuBias): Vector {
    const d = [...gyro.map((x, i) => x - bias.gyro[i]), ...accel.map((x, i) => x - bias.accel[i])]
    return byBias.map((row) => row.reduce((s, x, k) => s + x * d[k], 0.0))
}

// 다시 적분하지 않고 구한 다른 bias의 increment.
export function corrected(pre: Preintegrated, bias: ImuBias): NavState {
    const c = biasOffset(pre, bias)
    const {r, p, v} = pre.increment
    return {
        r: multiply(r, so3Exp([c[0], c[1], c[2]])),
        p: [p[0] + c[3], p[1] + c[4], p[2] + c[5]],
        v: [v[0] + c[6], v[1] + c[7], v[2] + c[8]],
    }
}

// 구간의 시작 상태에서 끝 상태를 구한다.
export function predict({r, p, v}: NavState, pre: Preintegrated, bias: ImuBias, gravity: Vec3): NavState {
    const d = corrected(pre, bias)
    const {dt} = pre
    const dp = rotate(r, d.p), dv = rotate(r, d.v)
    const half = 0.5 * dt * dt
    return {
        r: multiply(r, d.r),
        p: [p[0] + dt * v[0] + half * gravity[0] + dp[0], p[1] + dt * v[1] + half * gravity[1] + dp[1],
            p[2] + dt * v[2] + half * gravity[2] + dp[2]],
        v: [v[0] + dt * gravity[0] + dv[0], v[1] + dt * gravity[1] + dv[1], v[2] + dt * gravity[2] + dv[2]],
    }
}

function set(out: Matrix, row: number, column: number, sign: number, block: Rotation): void {
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) out[row + r][column + c] = sign * block[3 * r + c]
}

const minus = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

export interface ImuError {
    e: Vector;
    byI: Matrix;
    byJ: Matrix;
}

// 측정의 오차와, 두 상태의 오차 (δθ, δp, δv, δbg, δba)에 대한 Jacobian. 앞의 아홉 행은 두 상태 사이의 움직임을
// increment와 비교하고, 뒤의 여섯 행은 두 bias를 비교한다. 오차의 covariance는 pre.cov다.
export function imuFactor(pre: Preintegrated, si: NavState, bi: ImuBias, sj: NavState, bj: ImuBias, gravity: Vec3): ImuError {
    const {dt} = pre
    const half = 0.5 * dt * dt
    const d = corrected(pre, bi)
    const back = transpose(si.r)
    const dv = rotate(back, [
        sj.v[0] - si.v[0] - dt * gravity[0], sj.v[1] - si.v[1] - dt * gravity[1], sj.v[2] - si.v[2] - dt * gravity[2]])
    const dp = rotate(back, [
        sj.p[0] - si.p[0] - dt * si.v[0] - half * gravity[0], sj.p[1] - si.p[1] - dt * si.v[1] - half * gravity[1],
        sj.p[2] - si.p[2] - dt * si.v[2] - half * gravity[2]])
    const relative = multiply(back, sj.r)
    const turn = so3Log(multiply(transpose(d.r), relative))
    const e = [...turn, ...minus(dp, d.p), ...minus(dv, d.v), ...minus(bj.gyro, bi.gyro), ...minus(bj.accel, bi.accel)]
    const byI = zeros(15, 15), byJ = zeros(15, 15)
    const rightInverse = so3LeftJacobianInverse([-turn[0], -turn[1], -turn[2]])
    set(byI, 0, 0, -1.0, multiply(rightInverse, transpose(relative)))
    set(byJ, 0, 0, 1.0, rightInverse)
    set(byI, 3, 0, 1.0, skew(dp))
    set(byI, 3, 3, -1.0, back)
    set(byI, 3, 6, -dt, back)
    set(byJ, 3, 3, 1.0, back)
    set(byI, 6, 0, 1.0, skew(dv))
    set(byI, 6, 6, -1.0, back)
    set(byJ, 6, 6, 1.0, back)
    // 보정 c는 ΔR을 Exp(c)만큼 돌린다. Log(Exp(c + ε)⁻¹ X)의 변화는 −Jr⁻¹(turn) X' Jr(c) ε이고 X' = Exp(turn)ᵀ다.
    const c = biasOffset(pre, bi)
    const chain = multiply(multiply(rightInverse, transpose(so3Exp(turn))), so3LeftJacobian([-c[0], -c[1], -c[2]]))
    for (let column = 0; column < 6; column++) {
        for (let r = 0; r < 3; r++) {
            let s = 0.0
            for (let k = 0; k < 3; k++) s += chain[3 * r + k] * pre.byBias[k][column]
            byI[r][9 + column] = -s
        }
        for (let r = 3; r < 9; r++) byI[r][9 + column] = -pre.byBias[r][column]
    }
    for (let k = 9; k < 15; k++) [byI[k][k], byJ[k][k]] = [-1.0, 1.0]
    return {e, byI, byJ}
}

// --- least-squares 문제의 factor로 ---

// 회전(row-major), 위치, 속도, gyroscope bias, accelerometer bias.
export const inertialValue = ({r, p, v}: NavState, {gyro, accel}: ImuBias): Vector => [...r, ...p, ...v, ...gyro, ...accel]

export const toInertial = (x: Vector): [NavState, ImuBias] => [
    {r: [x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8]], p: [x[9], x[10], x[11]], v: [x[12], x[13], x[14]]},
    {gyro: [x[15], x[16], x[17]], accel: [x[18], x[19], x[20]]},
]

const retract: Retraction = (value, delta) => [
    ...multiply(toInertial(value)[0].r, so3Exp([delta[0], delta[1], delta[2]])),
    ...value.slice(9).map((x, k) => x + delta[3 + k]),
]

export const inertialVariable = (nav: NavState, bias: ImuBias, fixed = false): Variable =>
    ({value: inertialValue(nav, bias), dim: 15, retract, fixed})

// 두 bias의 random walk가 0이면 covariance가 singular라 factor를 만들 수 없다.
export const imuResidual = (i: number, j: number, pre: Preintegrated, gravity: Vec3): Residual => ({
    keys: [i, j], information: spdInverse(pre.cov),
    evaluate: ([xi, xj]) => {
        const {e, byI, byJ} = imuFactor(pre, ...toInertial(xi), ...toInertial(xj), gravity)
        return {e, jacobians: [byI, byJ]}
    },
})
