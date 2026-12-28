// python/slam/core/strapdown.py의 미러 — IMU sample의 strapdown integration과 한 구간의 선형화한 오차. 상태는 world 좌표의
// 자세 R, 위치 p, 속도 v다. 이웃한 두 sample의 평균에서 bias를 빼고, specific force는 구간 가운데의 자세로 돌린다.
// 오차는 (δθ, δp, δv)이고 R_true = R Exp(δθ)다 (Solà, arXiv:1711.02508, local angular error). filter와 preintegration이
// 같은 Transition을 쓴다. preintegration은 중력 없이 identity에서 시작한 같은 적분이다.
import {Matrix, zeros} from "./leastSquares"
import {transposed} from "./linalg"
import {fromRpy, IDENTITY, multiply, rotate, skew, so3Exp, so3LeftJacobian} from "./se3"
import {ImuSample, Rotation, Vec3} from "./trace/types"

export const ZERO: Vec3 = [0.0, 0.0, 0.0]

export interface NavState {
    r: Rotation;
    p: Vec3;
    v: Vec3;
}

export const AT_ORIGIN: NavState = {r: IDENTITY, p: ZERO, v: ZERO}

export interface ImuBias {
    gyro: Vec3;
    accel: Vec3;
}

export const NO_BIAS: ImuBias = {gyro: ZERO, accel: ZERO}

// white noise의 density와 bias random walk의 density. 단위는 시나리오의 imu 블록과 같다.
export interface ImuNoise {
    gyro: number;
    accel: number;
    gyroWalk: number;
    accelWalk: number;
}

// 구간 하나의 평균 각속도와 specific force.
export interface Motion {
    rate: Vec3;
    force: Vec3;
}

// 길이 dt인 구간의 오차 전파:
//   δθ' = turn δθ + turnBias δbg
//   δv' = δv + forceTurn δθ + forceGyro δbg + forceAccel δba + dt δg
//   δp' = δp + dt δv + dt/2 (δv' − δv)
export interface Transition {
    dt: number;
    turn: Rotation;
    turnBias: Rotation;
    forceTurn: Rotation;
    forceGyro: Rotation;
    forceAccel: Rotation;
}

export const scaled = (k: number, m: Rotation): Rotation =>
    [k * m[0], k * m[1], k * m[2], k * m[3], k * m[4], k * m[5], k * m[6], k * m[7], k * m[8]]

const times = (k: number, v: Vec3): Vec3 => [k * v[0], k * v[1], k * v[2]]

export const unbiasedMean = (a: ImuSample, b: ImuSample, {gyro, accel}: ImuBias): Motion => ({
    rate: [0.5 * (a[1] + b[1]) - gyro[0], 0.5 * (a[2] + b[2]) - gyro[1], 0.5 * (a[3] + b[3]) - gyro[2]],
    force: [0.5 * (a[4] + b[4]) - accel[0], 0.5 * (a[5] + b[5]) - accel[1], 0.5 * (a[6] + b[6]) - accel[2]],
})

export function advance({r, p, v}: NavState, {rate, force}: Motion, gravity: Vec3, dt: number): NavState {
    const half = 0.5 * dt
    const f = rotate(multiply(r, so3Exp(times(half, rate))), force)
    const a: Vec3 = [f[0] + gravity[0], f[1] + gravity[1], f[2] + gravity[2]]
    return {
        r: multiply(r, so3Exp(times(dt, rate))),
        p: [p[0] + dt * v[0] + half * dt * a[0], p[1] + dt * v[1] + half * dt * a[1], p[2] + dt * v[2] + half * dt * a[2]],
        v: [v[0] + dt * a[0], v[1] + dt * a[1], v[2] + dt * a[2]],
    }
}

// 자세가 r인 상태에서 advance의 미분. gyroscope bias가 커지면 구간 가운데의 자세가 되돌아가므로 forceGyro가 생긴다.
export function linearize(r: Rotation, {rate, force}: Motion, dt: number): Transition {
    const half = 0.5 * dt
    const toMiddle = times(half, rate)
    const turn = times(-dt, rate)
    // Jr(x) = Jl(−x)
    const rightHalf = so3LeftJacobian([-toMiddle[0], -toMiddle[1], -toMiddle[2]])
    const inStart = so3Exp(toMiddle)
    const middle = multiply(r, inStart)
    return {
        dt,
        turn: so3Exp(turn),
        turnBias: scaled(-dt, so3LeftJacobian(turn)),
        forceTurn: scaled(-dt, multiply(r, skew(rotate(inStart, force)))),
        forceGyro: scaled(half * dt, multiply(multiply(middle, skew(force)), rightHalf)),
        forceAccel: scaled(-dt, middle),
    }
}

// 오차 (δθ, δp, δv, δbg, δba) 또는 (..., δg)의 전이행렬 F에 대한 F m. bias와 중력의 행은 변하지 않는다.
export function applyTransition(step: Transition, m: Matrix): Matrix {
    const n = m.length, columns = m[0].length
    const out = zeros(9, columns)
    const {dt, turn, turnBias, forceTurn, forceGyro, forceAccel} = step
    const half = 0.5 * dt
    for (let i = 0; i < 3; i++) {
        const a = 3 * i, b = 3 * i + 1, c = 3 * i + 2
        for (let k = 0; k < columns; k++) {
            const x0 = m[0][k], x1 = m[1][k], x2 = m[2][k]
            const g0 = m[9][k], g1 = m[10][k], g2 = m[11][k]
            let dv = forceTurn[a] * x0 + forceTurn[b] * x1 + forceTurn[c] * x2
                + forceGyro[a] * g0 + forceGyro[b] * g1 + forceGyro[c] * g2
                + forceAccel[a] * m[12][k] + forceAccel[b] * m[13][k] + forceAccel[c] * m[14][k]
            if (n === 18) dv += dt * m[15 + i][k]
            out[i][k] = turn[a] * x0 + turn[b] * x1 + turn[c] * x2 + turnBias[a] * g0 + turnBias[b] * g1 + turnBias[c] * g2
            out[3 + i][k] = m[3 + i][k] + dt * m[6 + i][k] + half * dv
            out[6 + i][k] = m[6 + i][k] + dv
        }
    }
    for (let r = 9; r < n; r++) out.push([...m[r]])
    return out
}

// F P Fᵀ + Q. 각속도와 specific force의 noise가 isotropic이라 Q에 회전이 나타나지 않는다. gyroscope noise와 속도를
// 잇는 dt의 고차항은 뺐다.
export function propagateCovariance(step: Transition, p: Matrix, noise: ImuNoise): Matrix {
    const full = applyTransition(step, transposed(applyTransition(step, p)))
    const {dt} = step
    const accel = noise.accel * noise.accel * dt
    const q = [noise.gyro * noise.gyro * dt, 0.25 * dt * dt * accel, accel,
               noise.gyroWalk * noise.gyroWalk * dt, noise.accelWalk * noise.accelWalk * dt]
    q.forEach((variance, block) => {
        for (let i = 3 * block; i < 3 * block + 3; i++) full[i][i] += variance
    })
    for (let i = 0; i < 3; i++) full[3 + i][6 + i] += 0.5 * dt * accel
    return mirrored(full)
}

// 위쪽 삼각을 아래로 복사한다.
export function mirrored(full: Matrix): Matrix {
    for (let r = 0; r < full.length; r++) for (let c = 0; c < r; c++) full[r][c] = full[c][r]
    return full
}

// 정지한 동안의 sample로 정해지는 값: roll과 pitch, 그리고 중력에 수직인 accelerometer bias를 뺀 나머지 bias.
export interface Alignment {
    r: Rotation;
    bias: ImuBias;
}

export function alignAtRest(samples: ImuSample[], gravity: number, yaw = 0.0): Alignment {
    const n = samples.length
    const total = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    for (const s of samples) for (let i = 0; i < 6; i++) total[i] += s[1 + i]
    const x = total[3] / n, y = total[4] / n, z = total[5] / n
    const norm = Math.sqrt(x * x + y * y + z * z)
    const excess = (norm - gravity) / norm
    return {
        r: fromRpy(Math.atan2(y, z), Math.atan2(-x, Math.sqrt(y * y + z * z)), yaw),
        bias: {gyro: [total[0] / n, total[1] / n, total[2] / n], accel: [excess * x, excess * y, excess * z]},
    }
}
