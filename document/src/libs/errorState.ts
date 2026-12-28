// python/slam/core/error_state.py의 미러 — 회전, 위치, 속도, IMU bias, 중력의 error-state Kalman filter. 추정값 x는 manifold
// 위의 점이고 covariance는 18차원 오차 δ = (δθ, δp, δv, δbg, δba, δg)의 것이다. x_true = x ⊞ δ에서 ⊞는 회전의 오른쪽에
// Exp(δθ)를 곱하고 나머지는 더한다. iteratedUpdate는 negative log posterior의 Gauss-Newton이고, 첫 iteration이 EKF의
// update다 (Bell & Cathey, IEEE TAC 38(2), 1993. Xu & Zhang, RA-L 6(2), 2021).
import {cholesky, Matrix, solveCholesky, solveLower, Vector, zeros} from "./leastSquares"
import {congruence, gramCovariance, transposed} from "./linalg"
import {multiply, so3Exp, so3LeftJacobian, so3Log, transpose} from "./se3"
import {advance, ImuBias, ImuNoise, linearize, mirrored, NavState, propagateCovariance, unbiasedMean} from "./strapdown"
import {ImuSample, Rotation, Vec3} from "./trace/types"

export const DIM = 18
// 처음 variance에 대한 비율이 이보다 작게 남으면 반올림 오차로 본다.
const RANK_TOLERANCE = 1e-12

export interface InertialState {
    nav: NavState;
    bias: ImuBias;
    gravity: Vec3;
}

export interface Belief {
    state: InertialState;
    cov: Matrix;
}

// 한 선형화 지점에서 모든 측정의 합: lam = Hᵀ R⁻¹ H, b = Hᵀ R⁻¹ r. r = z − h(x)이고 H는 h(x ⊞ δ)의 미분이다.
export interface Information {
    lam: Matrix;
    b: Vector;
}

export type Measure = (x: InertialState) => Information

export interface Update {
    belief: Belief;
    iterates: InertialState[];   // prior의 mean에서 결과까지
    converged: boolean;
}

const shifted = (v: Vec3, d: Vector, at: number): Vec3 => [v[0] + d[at], v[1] + d[at + 1], v[2] + d[at + 2]]

export const plus = ({nav, bias, gravity}: InertialState, d: Vector): InertialState => ({
    nav: {r: multiply(nav.r, so3Exp([d[0], d[1], d[2]])), p: shifted(nav.p, d, 3), v: shifted(nav.v, d, 6)},
    bias: {gyro: shifted(bias.gyro, d, 9), accel: shifted(bias.accel, d, 12)},
    gravity: shifted(gravity, d, 15),
})

// x ⊞ d = y인 d.
export function minus(y: InertialState, x: InertialState): Vector {
    const out: Vector = [...so3Log(multiply(transpose(x.nav.r), y.nav.r))]
    const pairs: Array<[Vec3, Vec3]> = [
        [y.nav.p, x.nav.p], [y.nav.v, x.nav.v], [y.bias.gyro, x.bias.gyro], [y.bias.accel, x.bias.accel],
        [y.gravity, x.gravity],
    ]
    for (const [a, b] of pairs) out.push(a[0] - b[0], a[1] - b[1], a[2] - b[2])
    return out
}

// sample a의 시각의 belief를 sample b의 시각으로 옮긴다.
export function propagate({state, cov}: Belief, a: ImuSample, b: ImuSample, noise: ImuNoise): Belief {
    const dt = b[0] - a[0]
    const motion = unbiasedMean(a, b, state.bias)
    const step = linearize(state.nav.r, motion, dt)
    return {
        state: {...state, nav: advance(state.nav, motion, state.gravity, dt)},
        cov: propagateCovariance(step, cov, noise),
    }
}

// positive semidefinite p에 대한 L Lᵀ = p. variance가 없는 방향(안다고 가정한 값)의 열은 0이다.
export function squareRoot(p: Matrix): Matrix {
    const n = p.length
    const low = zeros(n, n)
    for (let j = 0; j < n; j++) {
        let s = p[j][j]
        for (let k = 0; k < j; k++) s -= low[j][k] * low[j][k]
        if (!(s > RANK_TOLERANCE * p[j][j])) continue
        low[j][j] = Math.sqrt(s)
        for (let i = j + 1; i < n; i++) {
            let rest = p[i][j]
            for (let k = 0; k < j; k++) rest -= low[i][k] * low[j][k]
            low[i][j] = rest / low[j][j]
        }
    }
    return low
}

// blockdiag(j, I) m
export function turnRows(j: Rotation, m: Matrix): Matrix {
    const out = m.map((row) => [...row])
    for (let i = 0; i < 3; i++)
        for (let c = 0; c < m[0].length; c++)
            out[i][c] = j[3 * i] * m[0][c] + j[3 * i + 1] * m[1][c] + j[3 * i + 2] * m[2][c]
    return out
}

// 추정값이 보정 δθ를 흡수한 뒤의 covariance G P Gᵀ. G = blockdiag(Jr(δθ), I).
export function reset(cov: Matrix, dtheta: Vec3): Matrix {
    const g = so3LeftJacobian([-dtheta[0], -dtheta[1], -dtheta[2]])
    return mirrored(turnRows(g, transposed(turnRows(g, cov))))
}

const times = (m: Matrix, v: Vector): Vector => m.map((row) => row.reduce((s, a, k) => s + a * v[k], 0.0))

// |y|² + |r + H back − H L y|²의 최소점을 δ = L y − back으로 쓴 해와 covariance L (I + Lᵀ lam L)⁻¹ Lᵀ. prior covariance의
// 역행렬을 쓰지 않으므로 singular한 prior에서도 성립한다.
function solve(root: Matrix, info: Information, back: Vector): [Vector, Matrix] {
    const byColumn = transposed(root)
    const m = congruence(byColumn, info.lam)
    m.forEach((row, i) => { row[i] += 1.0 })
    const factor = cholesky(m)
    if (!factor) throw new Error("error state: the information matrix is not finite")
    const moved = times(info.lam, back)
    const y = solveCholesky(factor, times(byColumn, info.b.map((x, i) => x + moved[i])))
    const cov = gramCovariance(root.map((row) => solveLower(factor, row)))
    return [times(root, y).map((x, i) => x - back[i]), cov]
}

export function iteratedUpdate(belief: Belief, measure: Measure, iterations: number, tolerance: number): Update {
    const root = squareRoot(belief.cov)
    let x = belief.state
    const iterates = [x]
    let cov = belief.cov
    let converged = false
    for (let k = 0; k < iterations && !converged; k++) {
        const e = minus(x, belief.state)
        // d(x ⊞ δ ⊟ prior)/dδ = blockdiag(Jr⁻¹(e_θ), I) = J. x에서 본 prior는 covariance J⁻¹ P J⁻ᵀ, mean −J⁻¹ e를 갖는다.
        const jr = so3LeftJacobian([-e[0], -e[1], -e[2]])
        const back = turnRows(jr, e.map((v) => [v])).map((row) => row[0])
        const [delta, spread] = solve(turnRows(jr, root), measure(x), back)
        x = plus(x, delta)
        iterates.push(x)
        cov = reset(spread, [delta[0], delta[1], delta[2]])
        converged = delta.every((d) => Math.abs(d) <= tolerance)
    }
    return {belief: {state: x, cov}, iterates, converged}
}
