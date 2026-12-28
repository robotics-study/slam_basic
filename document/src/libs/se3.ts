// python/slam/core/se3.py의 미러 — SO(3)/SE(3) 공식은 이 파일에만 둔다. Pose3 {r, t}는 T_ab, 곧 b 좌표계의 점을 a 좌표계로
// 옮기는 변환이고 r은 row-major다. 합은 왼쪽부터 더한다. tangent는 (ρ, φ)로 병진이 먼저다
// (Solà, Deray & Atchuthan, arXiv:1812.01537).
import {Matrix, zeros} from "./leastSquares"
import {Pose, Pose3, Quaternion, Rotation, TracePose3, Vec3, Vec6} from "./trace/types"

export const IDENTITY: Rotation = [1, 0, 0, 0, 1, 0, 0, 0, 1]

// 이보다 작은 각(제곱)에서는 상쇄가 일어나는 계수를 Taylor 급수로 계산한다.
const SERIES_BELOW = 1e-2
// SE(3) Jacobian의 가장 높은 두 계수는 자릿수를 더 잃으므로 급수를 길게 두고 1 rad까지 쓴다.
// 1/4!, 1/6!, ... 과 (k−1)/(2k+1)!, k = 2, 3, ...
const FOURTH = [1 / 24, 1 / 720, 1 / 40320, 1 / 3628800, 1 / 479001600, 1 / 87178291200, 1 / 20922789888000]
const FIFTH = [1 / 120, 1 / 2520, 1 / 120960, 1 / 9979200, 1 / 1245404160, 1 / 217945728000, 1 / 50812489728000]
const DEGREE = Math.PI / 180.0

export function multiply(a: Rotation, b: Rotation): Rotation {
    const entry = (i: number, j: number) => a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]
    return [entry(0, 0), entry(0, 1), entry(0, 2),
            entry(1, 0), entry(1, 1), entry(1, 2),
            entry(2, 0), entry(2, 1), entry(2, 2)]
}

export function transpose(r: Rotation): Rotation {
    return [r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]]
}

export function rotate(r: Rotation, v: Vec3): Vec3 {
    return [r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
            r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
            r[6] * v[0] + r[7] * v[1] + r[8] * v[2]]
}

// T_ac = T_ab T_bc
export function compose(a: Pose3, b: Pose3): Pose3 {
    return {r: multiply(a.r, b.r), t: act(a, b.t)}
}

export function inverse(a: Pose3): Pose3 {
    const r = transpose(a.r)
    const t = rotate(r, a.t)
    return {r, t: [-t[0], -t[1], -t[2]]}
}

// b 좌표계의 점 p를 a 좌표계로.
export function act(a: Pose3, p: Vec3): Vec3 {
    const q = rotate(a.r, p)
    return [q[0] + a.t[0], q[1] + a.t[1], q[2] + a.t[2]]
}

// a 좌표계의 점 p를 b 좌표계로 — 역변환을 만들지 않는다.
export function actInverse(a: Pose3, p: Vec3): Vec3 {
    return rotate(transpose(a.r), [p[0] - a.t[0], p[1] - a.t[1], p[2] - a.t[2]])
}

// R_z(yaw) R_y(pitch) R_x(roll)
export function fromRpy(roll: number, pitch: number, yaw: number): Rotation {
    const cr = Math.cos(roll), sr = Math.sin(roll)
    const cp = Math.cos(pitch), sp = Math.sin(pitch)
    const cy = Math.cos(yaw), sy = Math.sin(yaw)
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr]
}

// roll, pitch, yaw가 rates로 변할 때 fromRpy(roll, pitch, yaw)의 각속도 (body 좌표). yaw 자체에는 의존하지 않는다.
export function bodyRate(roll: number, pitch: number, [dRoll, dPitch, dYaw]: Vec3): Vec3 {
    const cr = Math.cos(roll), sr = Math.sin(roll)
    const cp = Math.cos(pitch), sp = Math.sin(pitch)
    return [dRoll - dYaw * sp, dPitch * cr + dYaw * cp * sr, -dPitch * sr + dYaw * cp * cr]
}

// yaml의 [x, y, z, roll, pitch, yaw (도)].
export function fromDegrees([x, y, z, roll, pitch, yaw]: Vec6): Pose3 {
    return {r: fromRpy(roll * DEGREE, pitch * DEGREE, yaw * DEGREE), t: [x, y, z]}
}

// 평면 pose를 3D 변환으로 (z = 0, z축 회전).
export function lift(p: Pose): Pose3 {
    const c = Math.cos(p[2])
    const s = Math.sin(p[2])
    return {r: [c, -s, 0, s, c, 0, 0, 0, 1], t: [p[0], p[1], 0]}
}

// 위에서 본 pose (x, y, yaw). yaw는 fromRpy의 것이다.
export const planarPose = ({r, t}: Pose3): Pose => [t[0], t[1], Math.atan2(r[3], r[0])]

// 단위 quaternion (x, y, z, w), w ≥ 0. 가장 큰 성분으로 나눈다.
export function toQuaternion(r: Rotation): Quaternion {
    const trace = r[0] + r[4] + r[8]
    let q: Quaternion
    if (trace > 0.0) {
        const s = 2.0 * Math.sqrt(trace + 1.0)
        q = [(r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s, 0.25 * s]
    } else if (r[0] >= r[4] && r[0] >= r[8]) {
        const s = 2.0 * Math.sqrt(1.0 + r[0] - r[4] - r[8])
        q = [0.25 * s, (r[1] + r[3]) / s, (r[2] + r[6]) / s, (r[7] - r[5]) / s]
    } else if (r[4] >= r[8]) {
        const s = 2.0 * Math.sqrt(1.0 + r[4] - r[0] - r[8])
        q = [(r[1] + r[3]) / s, 0.25 * s, (r[5] + r[7]) / s, (r[2] - r[6]) / s]
    } else {
        const s = 2.0 * Math.sqrt(1.0 + r[8] - r[0] - r[4])
        q = [(r[2] + r[6]) / s, (r[5] + r[7]) / s, 0.25 * s, (r[3] - r[1]) / s]
    }
    return q[3] >= 0.0 ? q : [-q[0], -q[1], -q[2], -q[3]]
}

export function fromQuaternion([x, y, z, w]: Quaternion): Rotation {
    return [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
            2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
            2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)]
}

const sinc = (x: number) => x === 0.0 ? 1.0 : Math.sin(x) / x
const normSq = (v: Vec3) => v[0] * v[0] + v[1] * v[1] + v[2] * v[2]

// I + first [φ]ₓ + second [φ]ₓ² — Exp와 두 Jacobian이 함께 쓰는 꼴.
function polynomial([x, y, z]: Vec3, first: number, second: number): Rotation {
    const xx = x * x, yy = y * y, zz = z * z
    const xy = second * (x * y), xz = second * (x * z), yz = second * (y * z)
    return [1.0 - second * (yy + zz), xy - first * z, xz + first * y,
            xy + first * z, 1.0 - second * (xx + zz), yz - first * x,
            xz - first * y, yz + first * x, 1.0 - second * (xx + yy)]
}

// Rodrigues 공식. (1 − cos)/θ²은 반각 꼴로 계산해 상쇄를 피한다.
export function so3Exp(phi: Vec3): Rotation {
    const theta = Math.sqrt(normSq(phi))
    const half = sinc(0.5 * theta)
    return polynomial(phi, sinc(theta), 0.5 * (half * half))
}

// 각이 [0, π]인 rotation vector. quaternion을 거치므로 0과 π 근처에서도 정확하다.
export function so3Log(r: Rotation): Vec3 {
    const [x, y, z, w] = toQuaternion(r)
    const n = Math.sqrt(normSq([x, y, z]))
    const k = n === 0.0 ? 2.0 : 2.0 * Math.atan2(n, w) / n
    return [k * x, k * y, k * z]
}

// [v]ₓ — [v]ₓ w = v × w 인 행렬.
export const skew = (v: Vec3): Rotation => [0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0]

// (θ − sin θ) / θ³
const third = (sq: number, theta: number) => sq < SERIES_BELOW
    ? 1.0 / 6.0 - sq * (1.0 / 120.0 - sq * (1.0 / 5040.0 - sq / 362880.0))
    : (theta - Math.sin(theta)) / (sq * theta)

// I + (1 − cos)/θ² [φ]ₓ + (θ − sin)/θ³ [φ]ₓ². 0 ≤ s ≤ 1에서 회전 Exp(sφ)의 평균이다.
export function so3LeftJacobian(phi: Vec3): Rotation {
    const sq = normSq(phi)
    const theta = Math.sqrt(sq)
    const half = sinc(0.5 * theta)
    return polynomial(phi, 0.5 * (half * half), third(sq, theta))
}

// 각이 2π보다 작을 때 존재한다.
export function so3LeftJacobianInverse(phi: Vec3): Rotation {
    const sq = normSq(phi)
    let d: number
    if (sq < SERIES_BELOW) {
        d = 1.0 / 12.0 + sq * (1.0 / 720.0 + sq * (1.0 / 30240.0 + sq / 1209600.0))
    } else {
        const half = 0.5 * Math.sqrt(sq)
        d = (1.0 - half * Math.cos(half) / Math.sin(half)) / sq
    }
    return polynomial(phi, -0.5, d)
}

// R = Exp(φ), t = V(φ) ρ. V는 SO(3)의 left Jacobian이다.
export const se3Exp = (rho: Vec3, phi: Vec3): Pose3 => ({r: so3Exp(phi), t: rotate(so3LeftJacobian(phi), rho)})

// se3Exp(ρ, φ) = a 인 [ρ, φ].
export function se3Log(a: Pose3): [Vec3, Vec3] {
    const phi = so3Log(a.r)
    return [rotate(so3LeftJacobianInverse(phi), a.t), phi]
}

// a Exp(s Log(a⁻¹ b)) — a(s = 0)에서 b(s = 1)까지 body 속도가 일정하다.
export function interpolate(a: Pose3, b: Pose3, s: number): Pose3 {
    const [rho, phi] = se3Log(compose(inverse(a), b))
    return compose(a, se3Exp([s * rho[0], s * rho[1], s * rho[2]], [s * phi[0], s * phi[1], s * phi[2]]))
}

// [[D, C], [0, D]] — (ρ, φ)에 작용하는 6×6 행렬은 모두 이 꼴이다.
function blocks(diagonal: Rotation, corner: Rotation): Matrix {
    const out = zeros(6, 6)
    for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
            out[r][c] = out[r + 3][c + 3] = diagonal[3 * r + c]
            out[r][c + 3] = corner[3 * r + c]
        }
    }
    return out
}

// a Exp(ξ) a⁻¹ = Exp(Ad ξ) 인 행렬 Ad.
export const adjoint = (a: Pose3): Matrix => blocks(a.r, multiply(skew(a.t), a.r))

// c0 − c1 sq + c2 sq² − ...
const alternating = (sq: number, coefficients: number[]) => coefficients.reduceRight((total, c) => c - sq * total, 0.0)

// SE(3) left Jacobian의 오른쪽 위 블록 (Barfoot, State Estimation for Robotics; Solà et al. 식 180).
function coupling(rho: Vec3, phi: Vec3): Rotation {
    const sq = normSq(phi)
    const theta = Math.sqrt(sq)
    const c3 = third(sq, theta)
    let c4: number, c5: number
    if (sq < 1.0) {
        c4 = alternating(sq, FOURTH)
        c5 = alternating(sq, FIFTH)
    } else {
        const cosine = Math.cos(theta)
        c4 = (sq + 2.0 * cosine - 2.0) / (2.0 * sq * sq)
        c5 = (2.0 * theta - 3.0 * Math.sin(theta) + theta * cosine) / (2.0 * sq * sq * theta)
    }
    const p = skew(rho), f = skew(phi)
    const fp = multiply(f, p), pf = multiply(p, f)
    const fpf = multiply(fp, f)
    const ffp = multiply(f, fp), pff = multiply(pf, f)
    const fpff = multiply(fpf, f), ffpf = multiply(f, fpf)
    return mapped(p, (_, k) => 0.5 * p[k] + c3 * (fp[k] + pf[k] + fpf[k])
        + c4 * (ffp[k] + pff[k] - 3.0 * fpf[k]) + c5 * (fpff[k] + ffpf[k]))
}

function mapped(m: Rotation, f: (x: number, k: number) => number): Rotation {
    const [a, b, c, d, e, g, h, i, j] = m.map(f)
    return [a, b, c, d, e, g, h, i, j]
}

// Exp(ξ + δ) ≈ Exp(J_l(ξ) δ) Exp(ξ). right Jacobian은 J_r(ξ) = J_l(−ξ)다.
export const se3LeftJacobian = (rho: Vec3, phi: Vec3): Matrix => blocks(so3LeftJacobian(phi), coupling(rho, phi))

export function se3LeftJacobianInverse(rho: Vec3, phi: Vec3): Matrix {
    const inv = so3LeftJacobianInverse(phi)
    return blocks(inv, mapped(multiply(multiply(inv, coupling(rho, phi)), inv), (x) => -x))
}

// trace와 Step이 싣는 꼴 [x, y, z, qx, qy, qz, qw] 과의 변환.
export function toTrace(p: Pose3): TracePose3 {
    return [...p.t, ...toQuaternion(p.r)]
}

export function fromTrace([x, y, z, ...q]: TracePose3): Pose3 {
    return {r: fromQuaternion(q), t: [x, y, z]}
}
