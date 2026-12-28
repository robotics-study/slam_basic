// python/slam/core/linalg.py의 미러 — 작은 dense 행렬의 곱, singular value decomposition, null vector.
// visual geometry의 추정 문제는 homogeneous system A x = 0이나 정해진 구조를 갖는 가장 가까운 행렬로 끝나고, 둘 다
// SVD에서 읽는다. one-sided Jacobi 회전(Hestenes, J. SIAM 6(1), 1958)은 사칙연산과 sqrt만 쓰므로 세 언어의
// 결과가 비트까지 같다. 합은 index가 커지는 순서로 0.0에서 시작한다.
import {cholesky, householderQr, Matrix, solveLower, Vector, zeros} from "./leastSquares"
import {Rotation} from "./trace/types"

// 두 열이 직교한다고 보는 사이각의 cosine이자, 열을 반올림 오차로 보는 (행렬 전체에 대한) 상대 크기.
const NEGLIGIBLE = 1e-15
// 수렴은 2차라 sweep 열 번이면 충분하다. 상한은 유한하지 않은 입력만 막는다.
const MAX_SWEEPS = 40

export const transposed = (a: Matrix): Matrix => a[0].map((_, c) => a.map((row) => row[c]))

export function matmul(a: Matrix, b: Matrix): Matrix {
    const out = zeros(a.length, b[0].length)
    for (let r = 0; r < a.length; r++)
        for (let c = 0; c < b[0].length; c++)
            for (let k = 0; k < b.length; k++) out[r][c] += a[r][k] * b[k][c]
    return out
}

// J P Jᵀ — Jacobian J를 거친 covariance P. 위쪽 삼각만 계산해 복사하므로 결과가 정확히 대칭이다.
export function congruence(j: Matrix, p: Matrix): Matrix {
    const n = j.length
    const jp = matmul(j, p)
    const out = zeros(n, n)
    for (let r = 0; r < n; r++) {
        for (let c = r; c < n; c++) {
            for (let k = 0; k < p.length; k++) out[r][c] += jp[r][k] * j[c][k]
            out[c][r] = out[r][c]
        }
    }
    return out
}

// rows를 행으로 갖는 행렬 A의 A Aᵀ. 정확히 대칭이다.
export const gramCovariance = (rows: Matrix): Matrix => {
    const out = zeros(rows.length, rows.length)
    for (let r = 0; r < rows.length; r++)
        for (let c = r; c < rows.length; c++) out[r][c] = out[c][r] = dot(rows[r], rows[c])
    return out
}

// symmetric positive definite 행렬의 역행렬.
export function spdInverse(a: Matrix): Matrix {
    const low = cholesky(a)
    if (!low) throw new Error("inverse: the matrix is not positive definite")
    return gramCovariance(a.map((_, r) => solveLower(low, a.map((_, c) => (r === c ? 1.0 : 0.0)))))
}

// row-major 3×3 배열과 행의 목록 사이의 변환.
export const rows3 = (m: Rotation): Matrix => [m.slice(0, 3), m.slice(3, 6), m.slice(6, 9)]

export const flat3 = (m: Matrix): Rotation =>
    [m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]]

export const determinant = (m: Rotation): number =>
    m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6])

// a = u diag(s) vᵀ (m × n). s는 내림차순 n개, v는 n × n, u는 m × min(m, n)이고 singular vector는 열이다. rank를 넘는
// s는 반올림 오차이거나 0이고, 그에 해당하는 u의 열은 orthonormal 집합을 채운다.
export interface Svd {
    u: Matrix;
    s: Vector;
    v: Matrix;
}

function dot(x: Vector, y: Vector): number {
    let total = 0.0
    for (let i = 0; i < x.length; i++) total += x[i] * y[i]
    return total
}

function rotatePair(x: Vector, y: Vector, c: number, s: number): void {
    for (let i = 0; i < x.length; i++) {
        const xi = x[i], yi = y[i]
        x[i] = c * xi - s * yi
        y[i] = s * xi + c * yi
    }
}

// basis에 직교하는 단위벡터. basis가 가장 적게 덮는 좌표축에서 시작하고, 한 번으로는 자릿수를 잃으므로 두 번 직교화한다.
function complete(basis: Vector[], size: number): Vector {
    let best = 0, covered = Infinity
    for (let i = 0; i < size; i++) {
        let weight = 0.0
        for (const b of basis) weight += b[i] * b[i]
        if (weight < covered) [best, covered] = [i, weight]
    }
    const out = new Array<number>(size).fill(0.0)
    out[best] = 1.0
    for (let pass = 0; pass < 2; pass++) {
        for (const b of basis) {
            const along = dot(b, out)
            for (let i = 0; i < size; i++) out[i] -= along * b[i]
        }
    }
    const norm = Math.sqrt(dot(out, out))
    return out.map((x) => x / norm)
}

// 열의 쌍을 모두 직교할 때까지 돌린다. 끝나면 열은 u_j s_j이고 회전의 곱은 v다.
export function svd(a: Matrix): Svd {
    const m = a.length, n = a[0].length
    const w = transposed(a)
    const v = w.map((_, j) => w.map((_, i) => i === j ? 1.0 : 0.0))
    let total = 0.0
    for (const column of w) total += dot(column, column)
    const noise = NEGLIGIBLE * NEGLIGIBLE * total
    for (let sweep = 0; sweep < MAX_SWEEPS; sweep++) {
        let rotated = false
        for (let p = 0; p < n - 1; p++) {
            for (let q = p + 1; q < n; q++) {
                const alpha = dot(w[p], w[p]), beta = dot(w[q], w[q]), gamma = dot(w[p], w[q])
                if (alpha <= noise || beta <= noise) continue
                if (Math.abs(gamma) <= NEGLIGIBLE * Math.sqrt(alpha) * Math.sqrt(beta)) continue
                rotated = true
                const tau = (beta - alpha) / (2.0 * gamma)
                const root = Math.sqrt(1.0 + tau * tau)
                const t = tau >= 0.0 ? 1.0 / (tau + root) : -1.0 / (root - tau)
                const c = 1.0 / Math.sqrt(1.0 + t * t)
                rotatePair(w[p], w[q], c, c * t)
                rotatePair(v[p], v[q], c, c * t)
            }
        }
        if (!rotated) break
    }
    const size = w.map((column) => Math.sqrt(dot(column, column)))
    const order = size.map((_, j) => j).sort((i, j) => size[j] - size[i])
    const s = order.map((j) => size[j])
    const left: Vector[] = []
    for (let k = 0; k < Math.min(m, n); k++) {
        left.push(s[k] * s[k] <= noise ? complete(left, m) : w[order[k]].map((x) => x / s[k]))
    }
    return {u: transposed(left), s, v: transposed(order.map((j) => v[j]))}
}

// 열보다 많은 행은 먼저 삼각행렬로 접는다. 긴 system의 비용이 행 수에 비례한다.
const folded = (a: Matrix): Svd =>
    svd(a.length > a[0].length ? householderQr(a, new Array<number>(a.length).fill(0.0))[0] : a)

export const singularValues = (a: Matrix): Vector => folded(a).s

// |a x|를 최소로 하는 단위벡터 x. 가장 작은 singular value의 right singular vector다.
export const nullVector = (a: Matrix): Vector => nullSpace(a, 1)[0]

// 작은 쪽부터 k개의 singular value에 해당하는 right singular vector. 가장 작은 것이 먼저다.
export function nullSpace(a: Matrix, k: number): Vector[] {
    const {v} = folded(a)
    return Array.from({length: k}, (_, j) => v.map((row) => row[row.length - 1 - j]))
}

// Frobenius norm |R − m|을 최소로 하는 회전: u diag(1, 1, d) vᵀ, d = det(u vᵀ). 반사를 배제한다.
export function nearestRotation(m: Rotation): Rotation {
    const f = svd(rows3(m))
    const vt = transposed(f.v)
    const sign = determinant(flat3(matmul(f.u, vt))) >= 0.0 ? 1.0 : -1.0
    vt[2] = vt[2].map((x) => sign * x)
    return flat3(matmul(f.u, vt))
}
