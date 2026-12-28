// python/slam/core/similarity.py의 미러 — 공간의 similarity transform x_a = s R x_b + t와 두 점 집합의 정렬,
// 그리고 노드가 similarity transform인 graph의 residual.
// 카메라 한 대로 만든 지도는 scale을 모르므로 두 지도의 차이는 6이 아니라 7자유도다. 대응하는 점 사이의 가장 좋은 변환은
// closed form으로 구한다(Horn, J. Opt. Soc. Am. A 4(4), 1987. Umeyama, PAMI 13(4), 1991).
import {Matrix, Residual, Retraction, Variable, Vector, zeros} from "./leastSquares"
import {flat3, nearestRotation} from "./linalg"
import {multiply, rotate, skew, so3Exp, so3LeftJacobianInverse, so3Log, transpose} from "./se3"
import {Pose3, Rotation, Vec3} from "./trace/types"

// x_a = s r x_b + t
export interface Similarity3 {
    s: number;
    r: Rotation;
    t: Vec3;
}

export function actSimilarity(a: Similarity3, p: Vec3): Vec3 {
    const [x, y, z] = rotate(a.r, p)
    return [a.s * x + a.t[0], a.s * y + a.t[1], a.s * z + a.t[2]]
}

// 회전과 translation이 같은 pose.
export const rigid = ({r, t}: Similarity3): Pose3 => ({r, t})

export const fromPose = ({r, t}: Pose3): Similarity3 => ({s: 1.0, r, t})

export const composeSimilarity = (a: Similarity3, b: Similarity3): Similarity3 =>
    ({s: a.s * b.s, r: multiply(a.r, b.r), t: actSimilarity(a, b.t)})

export function inverseSimilarity(a: Similarity3): Similarity3 {
    const s = 1.0 / a.s, r = transpose(a.r)
    const [x, y, z] = rotate(r, a.t)
    return {s, r, t: [-s * x, -s * y, -s * z]}
}

function mean(points: Vec3[]): Vec3 {
    let x = 0.0, y = 0.0, z = 0.0
    for (const p of points) {
        x += p[0]
        y += p[1]
        z += p[2]
    }
    return [x / points.length, y / points.length, z / points.length]
}

// Σ|target_i − (s R source_i + t)|²을 최소로 하는 변환. withScale이 아니면 s = 1이다. 한 직선 위에 있지 않은 세 쌍이면 정해진다.
export function alignPoints(source: Vec3[], target: Vec3[], withScale: boolean): Similarity3 {
    const a = mean(source), b = mean(target)
    const h = zeros(3, 3)
    let spread = 0.0
    source.forEach((p, i) => {
        const x = [p[0] - a[0], p[1] - a[1], p[2] - a[2]]
        for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) h[r][c] += (target[i][r] - b[r]) * x[c]
        spread += x[0] * x[0] + x[1] * x[1] + x[2] * x[2]
    })
    const turn = nearestRotation(flat3(h))
    let s = 1.0
    if (withScale && spread > 0.0) {
        let overlap = 0.0
        for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) overlap += turn[3 * r + c] * h[r][c]
        s = overlap / spread
    }
    const moved = rotate(turn, a)
    return {s, r: turn, t: [b[0] - s * moved[0], b[1] - s * moved[1], b[2] - s * moved[2]]}
}

// --- 변수로 쓰는 similarity transform ---

// 증분 (ρ, φ, σ): S는 S ∘ (exp(σ), Exp(φ), ρ)가 된다.
export const SIMILARITY_DOF = 7

const toValue = ({s, r, t}: Similarity3): Vector => [s, ...r, ...t]

export function toSimilarity([s, a, b, c, d, e, f, g, h, i, x, y, z]: Vector): Similarity3 {
    return {s, r: [a, b, c, d, e, f, g, h, i], t: [x, y, z]}
}

const retract: Retraction = (value, delta) => toValue(composeSimilarity(toSimilarity(value), {
    s: delta.length === SIMILARITY_DOF ? Math.exp(delta[6]) : 1.0,
    r: so3Exp([delta[3], delta[4], delta[5]]), t: [delta[0], delta[1], delta[2]],
}))

// withScale이 아니면 증분은 앞의 여섯 성분뿐이고 s는 그대로다.
export const similarityVariable = (a: Similarity3, fixed = false, withScale = true): Variable =>
    ({value: toValue(a), dim: withScale ? SIMILARITY_DOF : SIMILARITY_DOF - 1, retract, fixed})

// edge의 오차 변환 E = Z⁻¹ S_i⁻¹ S_j를 (E의 translation, 회전의 Log, scale의 log)로 쓴 것. 노드가 Z와 일치할 때만 0이다.
// withScale이 아니면 마지막 행과 열이 없다.
export function relativeSimilarityResidual(i: number, j: number, measured: Similarity3, information: Matrix,
                                           withScale = true): Residual {
    const back = inverseSimilarity(measured)
    const dof = withScale ? SIMILARITY_DOF : SIMILARITY_DOF - 1
    return {
        keys: [i, j], information,
        evaluate: ([first, second]) => {
            const between = composeSimilarity(inverseSimilarity(toSimilarity(first)), toSimilarity(second))
            const e = composeSimilarity(back, between)
            const turn = so3Log(e.r)
            // Log(R Exp(d)) = Log(R) + J_r⁻¹ d이고 J_r(φ) = J_l(−φ)다.
            const jr = so3LeftJacobianInverse([-turn[0], -turn[1], -turn[2]])
            const lever = multiply(back.r, skew(between.t))
            const along = rotate(back.r, between.t)
            const byTurn = multiply(jr, transpose(between.r))
            const byI = zeros(dof, dof), byJ = zeros(dof, dof)
            for (let r = 0; r < 3; r++) {
                for (let c = 0; c < 3; c++) {
                    byI[r][c] = -back.s * back.r[3 * r + c]
                    byI[r][3 + c] = back.s * lever[3 * r + c]
                    byI[3 + r][3 + c] = -byTurn[3 * r + c]
                    byJ[r][c] = e.s * e.r[3 * r + c]
                    byJ[3 + r][3 + c] = jr[3 * r + c]
                }
                if (withScale) byI[r][6] = -back.s * along[r]
            }
            const error = [...e.t, ...turn]
            if (withScale) {
                byI[6][6] = -1.0
                byJ[6][6] = 1.0
                error.push(Math.log(e.s))
            }
            return {e: error, jacobians: [byI, byJ]}
        },
    }
}
