// python/slam/core/alignment.py의 미러 — 3D point cloud 정렬의 부품: 점 주변의 모양, rigid 정렬의 normal equation, data가 정하지
// 못하는 방향이 있을 때의 해.
// pose는 왼쪽에서 갱신한다: T ← Exp(ξ) T, ξ = (ρ, φ). 변환된 점 y는 1차로 ρ + φ × y만큼 움직이므로 오차 e = y − q의 Jacobian은
// [I, −[y]×]이다. 3×3 대칭 행렬은 xx, xy, xz, yy, yz, zz 여섯 수로 적는다.
import {Neighbor} from "./kdTree"
import {Matrix, Vector, zeros} from "./leastSquares"
import {svd} from "./linalg"
import {act, se3Exp} from "./se3"
import {Pose3, Vec3} from "./trace/types"

export type Symmetric = [number, number, number, number, number, number]

// cyclic Jacobi는 2차로 수렴한다. 3×3 행렬은 sweep 여섯 번이면 반올림 오차에 이른다.
const SWEEPS = 6
export const UNIT: Symmetric = [1, 0, 0, 1, 0, 1]

export const moved = (pose: Pose3, points: Vec3[]): Vec3[] => points.map((p) => act(pose, p))

export const minus = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
export const divided = (v: Vec3, by: number): Vec3 => [v[0] / by, v[1] / by, v[2] / by]
export const length = (v: Vec3): number => Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
export const cross = (a: Vec3, b: Vec3): Vec3 =>
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

// LiDAR가 돌려준 배열(xyz가 이어져 있다)을 점의 목록으로 바꾼다.
export const pointsOf = (xyz: Float64Array): Vec3[] =>
    Array.from({length: xyz.length / 3}, (_, i) => [xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]])

// 이웃한 점들의 평균과 주축. values는 covariance의 eigenvalue(내림차순), axes[k]는 k번째 eigenvector다. 첫째가 직선의 방향, 마지막이
// 평면의 normal이다.
export interface Shape {
    mean: Vec3;
    values: Vec3;
    axes: [Vec3, Vec3, Vec3];
}

export function shape(points: Vec3[], neighbors: Neighbor[]): Shape {
    const k = neighbors.length
    const mean: Vec3 = [0, 0, 0]
    for (const {index} of neighbors) for (let i = 0; i < 3; i++) mean[i] += points[index][i]
    for (let i = 0; i < 3; i++) mean[i] /= k
    const covariance: Symmetric = [0, 0, 0, 0, 0, 0]
    for (const {index} of neighbors) {
        const o = outer(minus(points[index], mean))
        for (let i = 0; i < 6; i++) covariance[i] += o[i]
    }
    for (let i = 0; i < 6; i++) covariance[i] /= k
    return {mean, ...symmetricEigen(covariance)}
}

// eigenvalue(내림차순)와 eigenvector (cyclic Jacobi 회전).
export function symmetricEigen(m: Symmetric): Pick<Shape, "values" | "axes"> {
    const a = [[m[0], m[1], m[2]], [m[1], m[3], m[4]], [m[2], m[4], m[5]]]
    const v: Vec3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for (let sweep = 0; sweep < SWEEPS; sweep++) {
        for (let o = 2; o >= 0; o--) {
            const p = o === 0 ? 1 : 0, q = o === 2 ? 1 : 2
            const off = a[p][q]
            if (off === 0.0) continue
            const tau = (a[q][q] - a[p][p]) / (2.0 * off)
            const root = Math.sqrt(1.0 + tau * tau)
            const t = tau >= 0.0 ? 1.0 / (tau + root) : -1.0 / (root - tau)
            const c = 1.0 / Math.sqrt(1.0 + t * t), s = c * t
            const ap = a[o][p], aq = a[o][q]
            a[o][p] = a[p][o] = c * ap - s * aq
            a[o][q] = a[q][o] = s * ap + c * aq
            a[p][p] -= t * off
            a[q][q] += t * off
            a[p][q] = a[q][p] = 0.0
            for (let k = 0; k < 3; k++) {
                const vp = v[p][k], vq = v[q][k]
                v[p][k] = c * vp - s * vq
                v[q][k] = s * vp + c * vq
            }
        }
    }
    const order = [0, 1, 2].sort((i, j) => a[j][j] - a[i][i])
    return {values: order.map((i) => a[i][i]) as Vec3, axes: order.map((i) => v[i]) as Shape["axes"]}
}

export const outer = (n: Vec3): Symmetric =>
    [n[0] * n[0], n[0] * n[1], n[0] * n[2], n[1] * n[1], n[1] * n[2], n[2] * n[2]]

export function symmetricInverse([a, b, c, d, e, f]: Symmetric): Symmetric {
    const aa = d * f - e * e, ab = c * e - b * f, ac = b * e - c * d
    const det = a * aa + b * ab + c * ac
    return [aa / det, ab / det, ac / det, (a * f - c * c) / det, (b * c - a * e) / det, (a * d - b * b) / det]
}

const product = (m: Symmetric, x: Vec3): Vec3 => [
    m[0] * x[0] + m[1] * x[1] + m[2] * x[2], m[1] * x[0] + m[3] * x[1] + m[4] * x[2],
    m[2] * x[0] + m[4] * x[1] + m[5] * x[2],
]

// eᵀ M e
export function squaredError(e: Vec3, m: Symmetric): number {
    const f = product(m, e)
    return e[0] * f[0] + e[1] * f[1] + e[2] * f[2]
}

// H = Σ w Jᵀ M J, b = Σ w Jᵀ M e, J = [I, −[y]×].
export class NormalEquations {
    private readonly total = new Float64Array(27)

    // y는 변환된 점, e는 그 오차, m은 오차의 information 행렬, w는 가중치다.
    add(y: Vec3, e: Vec3, m: Symmetric, w: number): void {
        const s = m.map((v) => w * v) as Symmetric
        const force = product(s, e)
        // −M [y]×의 행 r은 y × (M의 행 r)이고, 오른쪽 아래 블록은 [y]× M [y]×ᵀ이다.
        const corner = [cross(y, [s[0], s[1], s[2]]), cross(y, [s[1], s[3], s[4]]), cross(y, [s[2], s[4], s[5]])]
        const {total} = this
        let at = 0
        for (const v of s) total[at++] += v
        for (const row of corner) for (const v of row) total[at++] += v
        for (let c = 0; c < 3; c++) {
            const lower = cross(y, [corner[0][c], corner[1][c], corner[2][c]])
            for (let k = c; k < 3; k++) total[at++] += lower[k]
        }
        for (const v of force) total[at++] += v
        for (const v of cross(y, force)) total[at++] += v
    }

    get h(): Matrix {
        const h = zeros(6, 6)
        let k = 0
        for (let r = 0; r < 3; r++) {
            for (let c = r; c < 3; c++, k++) {
                h[r][c] = h[c][r] = this.total[k]
                h[r + 3][c + 3] = h[c + 3][r + 3] = this.total[15 + k]
            }
            for (let c = 0; c < 3; c++) h[r][c + 3] = h[c + 3][r] = this.total[6 + 3 * r + c]
        }
        return h
    }

    get b(): Vector {
        return Array.from(this.total.subarray(21))
    }
}

// H x = −b의 해를 eigenvalue가 minimum보다 큰 eigenvector들이 만드는 공간에서 구하고, 그 eigenvector의 수를 함께 돌려준다. 나머지
// 방향의 갱신은 0이라 pose가 초기값을 유지한다 (Zhang, Kaess & Singh, ICRA 2016).
export function solveDetermined(h: Matrix, b: Vector, minimum = 0.0): { x: Vector; rank: number } {
    const {s, v} = svd(h)
    // 가장 큰 eigenvalue에 견주어 이보다 작으면 반올림 오차다.
    const floor = Math.max(minimum, 1e-12 * s[0])
    const x = b.map(() => 0.0)
    let rank = 0
    for (let k = 0; k < b.length && s[k] > floor; k++, rank++) {
        let along = 0.0
        for (let i = 0; i < b.length; i++) along += v[i][k] * b[i]
        for (let i = 0; i < b.length; i++) x[i] -= v[i][k] * (along / s[k])
    }
    return {x, rank}
}

export const stepPose = (x: Vector): Pose3 => se3Exp([x[0], x[1], x[2]], [x[3], x[4], x[5]])

// 가장 큰 성분의 절댓값.
export const largest = (x: Vector): number => x.reduce((most, v) => Math.max(most, Math.abs(v)), 0.0)
