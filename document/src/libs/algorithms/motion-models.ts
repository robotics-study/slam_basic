// python/slam/foundations/motion_models.py의 미러. 속도와 odometry의 noise에서 나온 p(x' | x, u), 그리고 바퀴 calibration.
// 두 모델 모두 한 스텝을 나타내는 세 수에 noise를 더해 relative pose로 옮긴다(Probabilistic Robotics 5장). density는 이
// 사상을 거꾸로 풀기 때문에 Jacobian의 행렬식이 필요하다. calibration은 Borenstein & Feng (T-RA 1996)의 방법이다.
import {poseCompose, poseMinus, wrap} from "../geometry";
import {Matrix, zeros} from "../leastSquares";
import {congruence} from "../linalg";
import {Rng} from "../rng";
import {Point, Pose, Twist} from "../trace/types";

// 이보다 작은 각에서는 sin(a)/a의 도함수를 급수로 구한다. 닫힌 식은 1에 가까운 두 수를 뺀다.
const SMALL_ANGLE = 1e-3
const HALF_PI = 0.5 * Math.PI

const normal = (e: number, variance: number): number =>
    Math.exp(-0.5 * e * e / variance) / Math.sqrt(2.0 * Math.PI * variance)
const sinc = (a: number): number => a !== 0.0 ? Math.sin(a) / a : 1.0
const sincRate = (a: number): number =>
    Math.abs(a) < SMALL_ANGLE ? a * (a * a / 30.0 - 1.0 / 3.0) : (Math.cos(a) - Math.sin(a) / a) / a

type Triple = [number, number, number]

const mapped = (jacobian: Matrix, variances: Triple): Matrix => {
    const m = zeros(3, 3)
    for (let i = 0; i < 3; i++) m[i][i] = variances[i]
    return congruence(jacobian, m)
}

// --- velocity motion model ---

// dt초 동안 일정한 속도 v(m/s)와 w(rad/s).
export interface Velocity {
    v: number;
    w: number;
    dt: number;
}

// v, w, 추가 회전 속도 g의 분산.
export function velocityVariances(u: Velocity, alpha: number[]): Triple {
    const v2 = u.v * u.v, w2 = u.w * u.w
    return [alpha[0] * v2 + alpha[1] * w2, alpha[2] * v2 + alpha[3] * w2, alpha[4] * v2 + alpha[5] * w2]
}

// robot frame에서 본 호. 길이 v dt sin(a)/a, 방향 a = w dt / 2인 현으로 적으면 직진을 따로 다룰 필요가 없다.
export function velocityMotion(u: Velocity, g: number = 0.0): Twist {
    const a = 0.5 * u.w * u.dt
    const chord = u.v * u.dt * sinc(a)
    return [chord * Math.cos(a), chord * Math.sin(a), u.w * u.dt + g * u.dt]
}

// velocityMotion을 (v, w, g)로 미분한 것. g = 0에서 구한다.
export function velocityJacobian(u: Velocity): Matrix {
    const a = 0.5 * u.w * u.dt
    const c = Math.cos(a), s = Math.sin(a)
    const k = sinc(a), rate = sincRate(a)
    const half = 0.5 * u.v * u.dt * u.dt
    return [
        [u.dt * k * c, half * (rate * c - k * s), 0.0],
        [u.dt * k * s, half * (rate * s + k * c), 0.0],
        [0.0, u.dt, u.dt],
    ]
}

export const velocityCovariance = (u: Velocity, alpha: number[]): Matrix =>
    mapped(velocityJacobian(u), velocityVariances(u, alpha))

export function sampleVelocity(pose: Pose, u: Velocity, alpha: number[], rng: Rng): Pose {
    const [varV, varW, varG] = velocityVariances(u, alpha)
    const v = u.v + rng.gaussian(0.0, Math.sqrt(varV))
    const w = u.w + rng.gaussian(0.0, Math.sqrt(varW))
    const g = rng.gaussian(0.0, Math.sqrt(varG))
    return poseCompose(pose, velocityMotion({v, w, dt: u.dt}, g))
}

// 반 바퀴보다 짧은 호에 대한 p(after | pose, u). 분산은 모두 양수여야 한다.
export function velocityDensity(after: Pose, pose: Pose, u: Velocity, alpha: number[]): number {
    const [dx, dy, dtheta] = poseMinus(pose, after)
    let distance = Math.sqrt(dx * dx + dy * dy)
    if (distance === 0.0) return Infinity
    let a = Math.atan2(dy, dx)
    // 현이 뒤쪽을 향하면 후진한 호다.
    if (a > HALF_PI) [a, distance] = [a - Math.PI, -distance]
    else if (a <= -HALF_PI) [a, distance] = [a + Math.PI, -distance]
    const k = sinc(a)
    const v = distance / (u.dt * k)
    const w = 2.0 * a / u.dt
    const g = wrap(dtheta - 2.0 * a) / u.dt
    const [varV, varW, varG] = velocityVariances(u, alpha)
    const noise = normal(v - u.v, varV) * normal(w - u.w, varW) * normal(g, varG)
    return noise * 2.0 / (Math.abs(distance) * k * u.dt * u.dt * u.dt)
}

// --- odometry motion model ---

// 회전, 직진, 다시 회전으로 나눈 relative pose.
export interface Turns {
    rot1: number;
    trans: number;
    rot2: number;
}

// 첫 회전이 작은 쪽으로 나눈다. 뒤쪽을 향한 이동은 반 바퀴 돌아 전진한 것이 아니라 후진한 것으로 본다.
export function decompose([dx, dy, dtheta]: Twist): Turns {
    let trans = Math.sqrt(dx * dx + dy * dy)
    let rot1 = trans > 0.0 ? Math.atan2(dy, dx) : 0.0
    if (rot1 > HALF_PI) [rot1, trans] = [rot1 - Math.PI, -trans]
    else if (rot1 <= -HALF_PI) [rot1, trans] = [rot1 + Math.PI, -trans]
    return {rot1, trans, rot2: wrap(dtheta - rot1)}
}

export const turnsMotion = (d: Turns): Twist =>
    [d.trans * Math.cos(d.rot1), d.trans * Math.sin(d.rot1), d.rot1 + d.rot2]

export function turnsVariances(d: Turns, alpha: number[]): Triple {
    const r1 = d.rot1 * d.rot1, t = d.trans * d.trans, r2 = d.rot2 * d.rot2
    return [alpha[0] * r1 + alpha[1] * t, alpha[2] * t + alpha[3] * (r1 + r2), alpha[0] * r2 + alpha[1] * t]
}

// turnsMotion을 (rot1, trans, rot2)로 미분한 것.
export function turnsJacobian(d: Turns): Matrix {
    const c = Math.cos(d.rot1), s = Math.sin(d.rot1)
    return [[-d.trans * s, c, 0.0], [d.trans * c, s, 0.0], [1.0, 0.0, 1.0]]
}

export function odometryCovariance(m: Twist, alpha: number[]): Matrix {
    const d = decompose(m)
    return mapped(turnsJacobian(d), turnsVariances(d, alpha))
}

// m은 odometry가 보고한 relative pose다.
export function sampleOdometry(pose: Pose, m: Twist, alpha: number[], rng: Rng): Pose {
    const d = decompose(m)
    const [var1, varT, var2] = turnsVariances(d, alpha)
    const rot1 = d.rot1 + rng.gaussian(0.0, Math.sqrt(var1))
    const trans = d.trans + rng.gaussian(0.0, Math.sqrt(varT))
    const rot2 = d.rot2 + rng.gaussian(0.0, Math.sqrt(var2))
    return poseCompose(pose, turnsMotion({rot1, trans, rot2}))
}

// p(after | pose, m). 분산은 모두 양수여야 한다.
export function odometryDensity(after: Pose, pose: Pose, m: Twist, alpha: number[]): number {
    const d = decompose(m)
    const e = decompose(poseMinus(pose, after))
    if (e.trans === 0.0) return Infinity
    const [var1, varT, var2] = turnsVariances(d, alpha)
    let total = 0.0
    // 반 바퀴 돌아 전진한 것과 그대로 후진한 것은 같은 pose에 이른다.
    for (const [turn, sign] of [[0.0, 1.0], [Math.PI, -1.0]]) {
        total += normal(wrap(e.rot1 + turn - d.rot1), var1) * normal(sign * e.trans - d.trans, varT) *
            normal(wrap(e.rot2 - turn - d.rot2), var2)
    }
    return total / Math.abs(e.trans)
}

// --- 바퀴 odometry와 calibration ---

// 공칭 지름에 대한 두 바퀴의 지름과 wheelbase(m).
export interface Wheels {
    left: number;
    right: number;
    base: number;
}

// 두 바퀴가 left, right 미터를 굴렀을 때의 relative pose.
export const wheelMotion = (left: number, right: number, base: number): Twist =>
    velocityMotion({v: 0.5 * (left + right), w: (right - left) / base, dt: 1.0})

// 자신의 odometry로는 정사각형을 도는 로봇의 실제 pose. 출발점, 그리고 변과 제자리 회전이 끝날 때마다의 pose다.
// odometry는 believed로 계산하고 로봇은 actual로 구른다.
export function squarePath(actual: Wheels, believed: Wheels, side: number, clockwise: boolean): Pose[] {
    const turn = (clockwise ? -HALF_PI : HALF_PI) * 0.5 * believed.base
    const slipLeft = actual.left / believed.left
    const slipRight = actual.right / believed.right
    const poses: Pose[] = [[0.0, 0.0, 0.0]]
    for (let k = 0; k < 4; k++)
        for (const [left, right] of [[side, side], [-turn, turn]])
            poses.push(poseCompose(poses[poses.length - 1], wheelMotion(left * slipLeft, right * slipRight, actual.base)))
    return poses
}

// 시계 방향과 반시계 방향 정사각형이 끝난 위치(출발점 기준)를 설명하는 바퀴. 크기가 틀린 정사각형도 닫히므로 평균 지름은
// 그대로 둔다.
export function calibrate(believed: Wheels, side: number, cw: Point, ccw: Point): Wheels {
    const alpha = -(cw[0] + ccw[0] + cw[1] - ccw[1]) / (8.0 * side)
    const beta = -(cw[0] - ccw[0] + cw[1] + ccw[1]) / (8.0 * side)
    const base = believed.base * HALF_PI / (HALF_PI - alpha)
    const lean = 0.5 * beta * base / side
    const ratio = (1.0 + lean) / (1.0 - lean) * believed.right / believed.left
    const mean = 0.5 * (believed.left + believed.right)
    const left = mean * 2.0 / (ratio + 1.0)
    return {left, right: ratio * left, base}
}
