// python/slam/visual_geometry/epipolar_geometry.py의 미러 — 대응점에서 두 카메라의 relative pose를 구한다. normalized image
// point p와 q는 qᵀ E p = 0을 만족하고 E = [t]ₓ R이다. (R, t)는 첫 카메라의 좌표를 둘째로 옮긴다(Longuet-Higgins,
// Nature 293, 1981). E는 정규화한 여덟 쌍 이상에서 linear하게 구하고(Hartley, PAMI 19(6), 1997), 네 pose로 분해한 뒤,
// Sampson distance로 다듬는다. t의 길이는 관측할 수 없으므로 돌려주는 translation은 단위벡터다.
import {toPose3} from "../factors"
import {Matrix, optimize, Residual, Retraction, Vector} from "../leastSquares"
import {determinant, flat3, matmul, nullVector, rows3, singularValues, svd, transposed} from "../linalg"
import {ransac, Trial} from "../ransac"
import {Rng} from "../rng"
import {multiply, rotate, skew, so3Exp, transpose} from "../se3"
import {Point, Pose3, Vec3} from "../trace/types"
import {Mat3, normalized, normalizingTransform, similarityMatrix, toMat3, unitNorm} from "./dlt"
import {inFrontOfBoth} from "./triangulation"

export const EIGHT_POINTS = 8
const MAX_REESTIMATIONS = 5
const AXES: Vec3[] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

export const essentialFromPose = (secondFromFirst: Pose3): Mat3 => multiply(skew(secondFromFirst.t), secondFromFirst.r)

// 둘째 영상에서 p의 대응점이 놓이는 직선 a x + b y + c = 0. 첫 영상의 직선은 E의 전치와 q를 넣어 구한다.
export const epipolarLine = (e: Mat3, p: Point): Vec3 => rotate(e, [p[0], p[1], 1.0])

// epipolar constraint를 만족하는 가장 가까운 쌍까지의 1차 거리. p와 q의 단위를 따르고 부호가 있다.
export function sampsonDistance(e: Mat3, p: Point, q: Point): number {
    const a = epipolarLine(e, p), b = epipolarLine(transpose(e), q)
    const n = q[0] * a[0] + q[1] * a[1] + a[2]
    const s = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1]
    return s === 0.0 ? 0.0 : n / Math.sqrt(s)
}

// --- eight-point algorithm ---

// 쌍마다 한 행: qᵀ E p = 0을 E의 원소(row-major)에 대한 linear equation으로 쓴다.
export const constraintRows = (p: Point[], q: Point[]): Matrix => p.map(([x, y], i) => {
    const [u, v] = q[i]
    return [u * x, u * y, u, v * x, v * y, v, x, y, 1.0]
})

const normalizedRows = (p: Point[], q: Point[]): Matrix =>
    constraintRows(normalized(p, normalizingTransform(p)), normalized(q, normalizingTransform(q)))

// 정규화한 system의 singular value. 쌍이 E를 정하면 아홉 중 하나가 작고, 점이 한 평면에 있거나 카메라가 회전만 하면
// 셋이 작다.
export const constraintSingularValues = (p: Point[], q: Point[]): Vector => singularValues(normalizedRows(p, q))

// singular vector는 그대로 두고 singular value만 바꾼 행렬.
export function withSingularValues(m: Mat3, s: Vec3): Mat3 {
    const f = svd(rows3(m))
    return flat3(matmul(f.u.map((row) => row.map((x, c) => x * s[c])), transposed(f.v)))
}

// qᵀ F p = 0이고 rank가 2인 F. 픽셀 좌표의 여덟 쌍 이상에서 구하고 norm이 1이다.
export function fundamentalMatrix(p: Point[], q: Point[]): Mat3 {
    const full = toMat3(nullVector(normalizedRows(p, q)))
    const {s} = svd(rows3(full))
    const rank2 = withSingularValues(full, [s[0], s[1], 0.0])
    const tp = similarityMatrix(normalizingTransform(p)), tq = similarityMatrix(normalizingTransform(q))
    return unitNorm(multiply(multiply(transpose(tq), rank2), tp))
}

// normalized image point의 fundamental matrix를, singular value가 단위 t의 [t]ₓ R과 같은 (1, 1, 0)인 가장 가까운 행렬로 옮긴다.
export const essentialMatrix = (p: Point[], q: Point[]): Mat3 =>
    withSingularValues(fundamentalMatrix(p, q), [1.0, 1.0, 0.0])

// --- E에서 pose로 ---

// [t]ₓ R = ±E이고 |t| = 1인 네 (R, t) — 회전 둘과 방향 둘.
export function decompose(e: Mat3): Pose3[] {
    const f = svd(rows3(e))
    const u = flat3(f.u), vt = flat3(transposed(f.v))
    // E와 −E는 같은 constraint이고, W의 부호를 바꾸면 곱이 회전이 된다.
    const w: Mat3 = determinant(u) * determinant(vt) < 0.0
        ? [0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0]
        : [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    return [w, transpose(w)].flatMap((turn): Pose3[] => {
        const r = multiply(multiply(u, turn), vt)
        return [{r, t: [u[2], u[5], u[8]]}, {r, t: [-u[2], -u[5], -u[8]]}]
    })
}

// pose마다, 두 카메라에서 모두 깊이가 양수인 쌍의 수.
export const pointsInFront = (poses: Pose3[], p: Point[], q: Point[]): number[] =>
    poses.map((pose) => p.filter((a, i) => inFrontOfBoth(pose, a, q[i])).length)

// --- refinement ---

// 단위벡터 t에 직교하는 평면을 이루는 두 단위벡터.
function tangentBasis(t: Vec3): [Vec3, Vec3] {
    const size = t.map(Math.abs)
    const [x, y, z] = rotate(skew(AXES[size.indexOf(Math.min(...size))]), t)
    const n = Math.sqrt(x * x + y * y + z * z)
    const b: Vec3 = [x / n, y / n, z / n]
    return [b, rotate(skew(t), b)]
}

// R Exp(φ), 그리고 단위구를 따라 옮긴 t — 자유도가 다섯이다.
const retract: Retraction = (value, delta) => {
    const {r, t} = toPose3(value)
    const [b1, b2] = tangentBasis(t)
    const [x, y, z] = t.map((v, k) => v + delta[3] * b1[k] + delta[4] * b2[k])
    const n = Math.sqrt(x * x + y * y + z * z)
    return [...multiply(r, so3Exp([delta[0], delta[1], delta[2]])), x / n, y / n, z / n]
}

const sampsonResidual = (p: Point, q: Point): Residual => ({
    keys: [0], information: [[1.0]],
    evaluate: ([value]) => {
        const pose = toPose3(value)
        const e = essentialFromPose(pose)
        const a = epipolarLine(e, p), b = epipolarLine(transpose(e), q)
        const n = q[0] * a[0] + q[1] * a[1] + a[2]
        const s2 = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1]
        if (s2 === 0.0) return {e: [0.0], jacobians: [[[0.0, 0.0, 0.0, 0.0, 0.0]]]}
        const s = Math.sqrt(s2)
        const changes = [
            ...AXES.map((axis) => multiply(e, skew(axis))),
            ...tangentBasis(pose.t).map((axis) => multiply(skew(axis), pose.r)),
        ]
        const row = changes.map((de) => {
            const da = epipolarLine(de, p), db = epipolarLine(transpose(de), q)
            const dn = q[0] * da[0] + q[1] * da[1] + da[2]
            const ds = (a[0] * da[0] + a[1] * da[1] + b[0] * db[0] + b[1] * db[1]) / s
            return (dn - n * ds / s) / s
        })
        return {e: [n / s], jacobians: [[row]]}
    },
})

// R과 t의 방향에 대해 Sampson distance의 제곱합을 최소화한다.
export function refinePose(start: Pose3, p: Point[], q: Point[]): Pose3 {
    const variable = {value: [...start.r, ...start.t], dim: 5, retract}
    const residuals = p.map((a, i) => sampsonResidual(a, q[i]))
    return toPose3(optimize([variable], residuals, {stepTolerance: 1e-9}).state[0])
}

// --- 전체 추정 ---

export interface RelativePose {
    linear: Pose3;       // RANSAC의 consensus set에 적용한 eight-point algorithm
    refined: Pose3;      // inliers의 Sampson distance를 최소화한 뒤
    inliers: number[];
    inFront: number[];   // consensus set에서 네 후보의 support
    trials: Trial[];
}

// eight-point 표본의 RANSAC, consensus set의 linear fit, 네 pose 가운데 선택, refinement. 노이즈가 있는 여덟 쌍의 모델은
// 좋은 쌍을 많이 놓치므로, 다듬은 pose로 inlier를 다시 정하는 일을 집합이 변하지 않을 때까지 되풀이한다(Hartley &
// Zisserman, Alg. 4.6). 점과 threshold는 normalized image coordinate다. 여덟 쌍이 지지하는 표본이 없으면 null.
export function estimateRelativePose(p: Point[], q: Point[], threshold: number, rng: Rng, confidence = 0.99,
                                     maxTrials = 1000): RelativePose | null {
    const pick = (points: Point[], which: number[]) => which.map((i) => points[i])
    const error = (e: Mat3, i: number) => Math.abs(sampsonDistance(e, p[i], q[i]))
    const found = ransac<Mat3>({
        count: p.length, sampleSize: EIGHT_POINTS, threshold, confidence, maxTrials, error,
        fit: (sample) => [essentialMatrix(pick(p, sample), pick(q, sample))],
    }, rng)
    if (!found) return null
    const a = pick(p, found.inliers), b = pick(q, found.inliers)
    const poses = decompose(essentialMatrix(a, b))
    const inFront = pointsInFront(poses, a, b)
    const linear = poses[inFront.indexOf(Math.max(...inFront))]
    let refined = linear, inliers = found.inliers
    for (let round = 0; round < MAX_REESTIMATIONS; round++) {
        refined = refinePose(refined, pick(p, inliers), pick(q, inliers))
        const e = essentialFromPose(refined)
        const again = p.map((_, i) => i).filter((i) => error(e, i) <= threshold)
        if (again.length < EIGHT_POINTS || again.join() === inliers.join()) break
        inliers = again
    }
    return {linear, refined, inliers, inFront, trials: found.trials}
}
