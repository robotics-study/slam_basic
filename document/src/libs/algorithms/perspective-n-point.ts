// python/slam/visual_geometry/perspective_n_point.py의 미러 — 위치를 아는 점들의 상에서 calibration된 카메라의 pose를 구한다.
// 점 세 개면 pose가 최대 네 개이고 quartic의 근이다(Grunert, 1841. Haralick et al., IJCV 13(3), 1994의 꼴). 점이 많으면 control
// point 네 개와 null space로 줄인다(Lepetit, Moreno-Noguer & Fua, EPnP, IJCV 81(2), 2009). 둘 다 reprojection error를
// 최소화할 initial guess이고, 틀린 match는 세 점을 뽑는 RANSAC으로 없앤다. pose는 모두 T_world_camera, ray는 normalized image point다.
import {backProject, poseJacobian, project} from "../camera"
import {pose3Variable, toPose3} from "../factors"
import {
    cholesky, householderQr, Matrix, optimize, Residual, solveUpper, Vector, zeros,
} from "../leastSquares"
import {nullSpace, spdInverse, svd} from "../linalg"
import {ransac, Trial} from "../ransac"
import {point3Variable, reprojectionResidual} from "../reprojection"
import {Rng} from "../rng"
import {actInverse, multiply, rotate, transpose} from "../se3"
import {alignPoints, rigid} from "../similarity"
import {CameraConfig, Point, Pose3, Rotation, Vec3} from "../trace/types"

export const SAMPLE_SIZE = 3
export const MIN_EPNP = 5   // 점 네 개면 null space가 4차원이고, 이 경우는 다루지 않는다
const MAX_REESTIMATIONS = 5
// 다항식 값을 반올림 오차로 보는 상대 크기. 중근은 부호가 바뀌지 않으므로 이렇게만 찾을 수 있다.
const ROOT_NOISE = 1e-12
// u의 분모가 이보다 작으면 분자와 함께 0이 되는 경우로 본다.
const SINGULAR = 1e-6
// law of cosines의 상대 오차가 이보다 크면 해가 아니다.
const CONSISTENT = 1e-9
// 거리의 상대 차이가 이보다 작으면 같은 해다.
const SAME = 1e-6
// 가장 잘 맞는 평면에 수직인 폭이 평면 방향의 폭에 비해 이보다 작으면 control point 세 개를 쓴다.
const FLAT = 1e-4

// --- 점 세 개 ---

// x에서의 다항식 값(높은 차수부터)과 그 반올림 오차의 크기.
function valueAt(c: Vector, x: number): [number, number] {
    let value = 0.0, size = 0.0
    for (const a of c) {
        value = value * x + a
        size = size * Math.abs(x) + Math.abs(a)
    }
    return [value, ROOT_NOISE * size]
}

// 다항식의 실근을 오름차순으로. 중근은 한 번만 넣는다. 도함수의 두 근 사이에서 다항식은 단조이므로 bisection으로 모두 찾는다.
export function realRoots(coefficients: Vector): Vector {
    let c = coefficients
    while (c.length && c[0] === 0.0) c = c.slice(1)
    const degree = c.length - 1
    if (degree < 1) return []
    if (degree === 1) return [-c[1] / c[0]]
    let bound = 0.0
    for (const a of c.slice(1)) bound = Math.max(bound, Math.abs(a / c[0]))
    bound += 1.0
    const nodes = [-bound, ...realRoots(c.slice(0, -1).map((a, k) => a * (degree - k))), bound]
    const values = nodes.map((x) => {
        const [value, noise] = valueAt(c, x)
        return Math.abs(value) <= noise ? 0.0 : value
    })
    const roots: Vector = []
    for (let k = 0; k < nodes.length; k++) {
        if (values[k] === 0.0) roots.push(nodes[k])
        if (k + 1 === nodes.length || !(values[k] * values[k + 1] < 0.0)) continue
        let low = nodes[k], high = nodes[k + 1]
        for (;;) {
            const middle = 0.5 * (low + high)
            if (!(low < middle && middle < high)) break
            if ((valueAt(c, middle)[0] < 0.0) === (values[k] < 0.0)) low = middle
            else high = middle
        }
        roots.push(low)
    }
    return roots
}

const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

const minus = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

const cross = (a: Vec3, b: Vec3): Vec3 =>
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

function unit(a: Vec3): Vec3 {
    const n = Math.sqrt(dot(a, a))
    return [a[0] / n, a[1] / n, a[2] / n]
}

// law of cosines에 필요한 값: 점 1, 2, 3을 마주 보는 변의 제곱과, 그 변의 양 끝을 향한 광선 사이 각의 cosine.
export interface Triangle {
    sides: Vec3;
    cosines: Vec3;
}

export function triangle(points: Vec3[], rays: Point[]): Triangle {
    const j = rays.map(([x, y]) => unit([x, y, 1.0]))
    const a = minus(points[1], points[2]), b = minus(points[0], points[2]), c = minus(points[0], points[1])
    return {sides: [dot(a, a), dot(b, b), dot(c, c)], cosines: [dot(j[1], j[2]), dot(j[0], j[2]), dot(j[0], j[1])]}
}

// v = s3/s1에 대한 quartic의 계수. 높은 차수부터.
export function quartic({sides: [a, b, c], cosines: [ca, cb, cg]}: Triangle): Vector {
    const q = (a - c) / b, r = c / b
    const n0 = q - 1.0, n1 = -2.0 * q * cb, n2 = 1.0 + q
    const d0 = -2.0 * ca, d1 = 2.0 * cg
    const e0 = d0 * d0, e1 = 2.0 * d0 * d1, e2 = d1 * d1
    const s = -2.0 * cb
    return [
        n0 * n0 - r * e0,
        2.0 * n0 * n1 - 2.0 * cg * (n0 * d0) - r * (e1 + s * e0),
        e0 + (n1 * n1 + 2.0 * n0 * n2) - 2.0 * cg * (n0 * d1 + n1 * d0) - r * (e2 + s * e1 + e0),
        e1 + 2.0 * n1 * n2 - 2.0 * cg * (n1 * d1 + n2 * d0) - r * (s * e2 + e1),
        e2 + n2 * n2 - 2.0 * cg * (n2 * d1) - r * e2,
    ]
}

// 이 거리에서 삼각형 변의 제곱에서 주어진 값을 뺀 것.
const lawOfCosines = ({sides: [a, b, c], cosines: [ca, cb, cg]}: Triangle, s: Vec3): Vec3 => [
    s[1] * s[1] + s[2] * s[2] - 2.0 * s[1] * s[2] * ca - a,
    s[0] * s[0] + s[2] * s[2] - 2.0 * s[0] * s[2] * cb - b,
    s[0] * s[0] + s[1] * s[1] - 2.0 * s[0] * s[1] * cg - c,
]

// 세 식에 대한 Newton step. u의 분자와 분모가 모두 작을 때 quartic이 잃은 자릿수를 되찾는다.
function polish(tri: Triangle, start: Vec3): Vec3 {
    const [ca, cb, cg] = tri.cosines
    let s = start
    for (let k = 0; k < 3; k++) {
        const [f1, f2, f3] = lawOfCosines(tri, s)
        const a = 2.0 * (s[1] - s[2] * ca), b = 2.0 * (s[2] - s[1] * ca)
        const c = 2.0 * (s[0] - s[2] * cb), e = 2.0 * (s[2] - s[0] * cb)
        const g = 2.0 * (s[0] - s[1] * cg), h = 2.0 * (s[1] - s[0] * cg)
        const det = a * e * g + b * c * h
        if (det === 0.0) break
        s = [
            s[0] - (b * h * f2 + a * e * f3 - e * h * f1) / det,
            s[1] - (e * g * f1 + b * c * f3 - b * g * f2) / det,
            s[2] - (c * h * f1 + a * g * f2 - a * c * f3) / det,
        ]
    }
    return s
}

// 카메라에서 점까지의 양수 거리 (s1, s2, s3)의 모든 조합.
export function distances(tri: Triangle): Vec3[] {
    const [a, b, c] = tri.sides, [ca, cb, cg] = tri.cosines
    const q = (a - c) / b, r = c / b
    const found: Vec3[] = []
    for (const v of realRoots(quartic(tri))) {
        if (!(v > 0.0)) continue
        const span = 1.0 + v * v - 2.0 * v * cb
        const numerator = (q - 1.0) * v * v - 2.0 * q * cb * v + 1.0 + q
        const denominator = 2.0 * (cg - v * ca)
        const half = Math.sqrt(Math.max(0.0, cg * cg - 1.0 + r * span))
        const ratios = Math.abs(denominator) > SINGULAR ? [numerator / denominator] : [cg - half, cg + half]
        for (const u of ratios) {
            const s1 = Math.sqrt(b / span)
            const s = polish(tri, [s1, u * s1, v * s1])
            const error = Math.max(...lawOfCosines(tri, s).map(Math.abs))
            if (!(Math.min(...s) > 0.0) || !(error <= CONSISTENT * (a + b + c))) continue
            const known = found.some((o) => Math.max(...s.map((x, k) => Math.abs(x - o[k]))) <= SAME * s[0])
            if (!known) found.push(s)
        }
    }
    return found
}

// 삼각형에 붙인 오른손 좌표축(열): 첫 변 방향, 평면 안의 방향, 법선 방향.
function axesOf(p: Vec3[]): Rotation {
    const x = unit(minus(p[1], p[0]))
    const z = unit(cross(x, minus(p[2], p[0])))
    const y = cross(z, x)
    return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]
}

// 세 world 점이 세 광선 위에 보이는 모든 pose. 최대 네 개이고, 점이 한 직선 위에 있으면 비어 있다.
export function p3p(points: Vec3[], rays: Point[]): Pose3[] {
    const normal = cross(minus(points[1], points[0]), minus(points[2], points[0]))
    const tri = triangle(points, rays)
    const longest = Math.max(...tri.sides)
    if (dot(normal, normal) <= ROOT_NOISE * longest * longest) return []
    const j = rays.map(([x, y]) => unit([x, y, 1.0]))
    const world = axesOf(points)
    return distances(tri).map((s) => {
        const seen = j.map((f, k): Vec3 => [s[k] * f[0], s[k] * f[1], s[k] * f[2]])
        const r = multiply(world, transpose(axesOf(seen)))
        return {r, t: minus(points[0], rotate(r, seen[0]))}
    })
}

// --- 점 n개 ---

export interface ControlPoints {
    points: Vec3[];     // centroid, 그리고 principal axis마다 점 하나
    weights: Vector[];  // 점마다의 barycentric coordinates. 합은 1이다
}

// control point 네 개. 점이 한 평면에 있으면 세 개.
export function controlPoints(points: Vec3[]): ControlPoints {
    const n = points.length
    const center = [0.0, 0.0, 0.0]
    for (const p of points) for (let k = 0; k < 3; k++) center[k] += p[k]
    const c: Vec3 = [center[0] / n, center[1] / n, center[2] / n]
    const offsets = points.map((p) => minus(p, c))
    const f = svd(offsets)
    const kept = (f.s[2] <= FLAT * f.s[0] ? [0, 1] : [0, 1, 2]).map((k) => ({
        axis: [f.v[0][k], f.v[1][k], f.v[2][k]] as Vec3, size: f.s[k] / Math.sqrt(n),
    }))
    return {
        points: [c, ...kept.map(({axis: a, size: m}): Vec3 => [c[0] + m * a[0], c[1] + m * a[1], c[2] + m * a[2]])],
        weights: offsets.map((d) => {
            const w = kept.map(({axis, size}) => dot(axis, d) / size)
            let rest = 1.0
            for (const x of w) rest -= x
            return [rest, ...w]
        }),
    }
}

// 점마다 두 개씩, control point의 camera 좌표에 대한 homogeneous 방정식.
export const controlSystem = (control: ControlPoints, rays: Point[]): Matrix =>
    control.weights.flatMap((w, i) => {
        const [x, y] = rays[i]
        return [w.flatMap((a) => [a, 0.0, -x * a]), w.flatMap((a) => [0.0, a, -y * a])]
    })

const difference = (v: Vector, a: number, b: number): Vec3 =>
    [v[3 * a] - v[3 * b], v[3 * a + 1] - v[3 * b + 1], v[3 * a + 2] - v[3 * b + 2]]

// control point 사이의 거리가 알려진 값이 되게 하는 null vector의 계수. 계수의 곱에 대해 linear하게 푼 뒤 Gauss–Newton으로 다듬는다.
function betas(control: ControlPoints, basis: Vector[]): Vector | null {
    const count = control.points.length, size = basis.length
    const d: Vec3[][] = [], squared: Vector = []
    for (let a = 0; a < count; a++) {
        for (let b = a + 1; b < count; b++) {
            d.push(basis.map((v) => difference(v, a, b)))
            const side = minus(control.points[a], control.points[b])
            squared.push(dot(side, side))
        }
    }
    const products = basis.flatMap((_, i) => basis.slice(i).map((__, j) => [i, i + j]))
    if (products.length > d.length) return null
    const rows = d.map((e) => products.map(([i, j]) => (i === j ? 1.0 : 2.0) * dot(e[i], e[j])))
    const [upper, rhs] = householderQr(rows, squared)
    if (products.some((_, k) => upper[k][k] === 0.0)) return null
    const solution = solveUpper(upper, rhs)
    const lead = Math.sqrt(Math.abs(solution[0]))
    if (lead === 0.0) return null
    const residual: Residual = {
        keys: [0], information: d.map((_, r) => d.map((__, c) => r === c ? 1.0 : 0.0)),
        evaluate: ([beta]) => {
            const e: Vector = [], jacobian: Matrix = []
            d.forEach((vectors, p) => {
                const x: Vec3 = [0.0, 0.0, 0.0]
                vectors.forEach((v, k) => {
                    for (let i = 0; i < 3; i++) x[i] += beta[k] * v[i]
                })
                e.push(squared[p] - (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]))
                jacobian.push(vectors.map((v) => -2.0 * dot(x, v)))
            })
            return {e, jacobians: [jacobian]}
        },
    }
    const start = basis.map((_, k) => k === 0 ? lead : solution[k] / lead)
    return optimize([{value: start, dim: size}], [residual]).state[0]
}

// 점 5개 이상에서 initial guess 없이 구하는 pose. 비용은 점의 수에 비례한다. null space를 1, 2, 3차원으로 두고
// reprojection error가 가장 작은 것을 고른다.
export function epnp(points: Vec3[], rays: Point[]): Pose3 | null {
    if (points.length < MIN_EPNP) throw new Error(`epnp: at least ${MIN_EPNP} points required`)
    const control = controlPoints(points)
    const basis = nullSpace(controlSystem(control, rays), 3)
    let best: Pose3 | null = null, smallest = Infinity
    for (const size of [1, 2, 3]) {
        const beta = betas(control, basis.slice(0, size))
        if (!beta) continue
        const x = new Array<number>(basis[0].length).fill(0.0)
        beta.forEach((b, j) => {
            for (let k = 0; k < x.length; k++) x[k] += b * basis[j][k]
        })
        let depth = 0.0
        let seen = control.weights.map((w): Vec3 => {
            const p: Vec3 = [0.0, 0.0, 0.0]
            w.forEach((a, j) => {
                for (let k = 0; k < 3; k++) p[k] += a * x[3 * j + k]
            })
            depth += p[2]
            return p
        })
        // null vector에는 부호가 없지만 점은 카메라 앞에 있다.
        if (depth < 0.0) seen = seen.map((p): Vec3 => [-p[0], -p[1], -p[2]])
        const pose = rigid(alignPoints(seen, points, false))
        let error = 0.0
        for (let i = 0; i < points.length; i++) {
            const q = actInverse(pose, points[i])
            if (!(q[2] > 0.0)) {
                error = Infinity
                break
            }
            const dx = rays[i][0] - q[0] / q[2], dy = rays[i][1] - q[1] / q[2]
            error += dx * dx + dy * dy
        }
        if (error < smallest) [best, smallest] = [pose, error]
    }
    return best
}

// --- refinement와 outlier ---

// start 근처에서 reprojection error의 제곱합이 가장 작은 pose.
export function refineCameraPose(camera: CameraConfig, points: Vec3[], pixels: Point[], start: Pose3): Pose3 {
    const variables = [pose3Variable(start), ...points.map((p) => point3Variable(p, true))]
    const residuals = pixels.map((pixel, k) => reprojectionResidual(0, k + 1, camera, [...pixel]))
    return toPose3(optimize(variables, residuals, {stepTolerance: 1e-9}).state[0])
}

// 픽셀 오차의 표준편차가 sigma일 때 camera frame에서 본 (ρ, φ)의 1차 covariance. 점들이 pose를 정하지 못하면 null.
export function poseCovariance(camera: CameraConfig, points: Vec3[], pose: Pose3, sigma: number): Matrix | null {
    const information = zeros(6, 6)
    for (const point of points) {
        for (const j of poseJacobian(camera, actInverse(pose, point))) {
            for (let r = 0; r < 6; r++)
                for (let c = 0; c < 6; c++) information[r][c] += j[r] * j[c] / (sigma * sigma)
        }
    }
    return cholesky(information) && spdInverse(information)
}

// 픽셀과, 점을 투영한 위치 사이의 영상 속 거리(px).
export function pixelError(camera: CameraConfig, pose: Pose3, point: Vec3, pixel: Point): number {
    const p = actInverse(pose, point)
    if (!(p[2] > 0.0)) return Infinity
    const [u, v] = project(camera, p)
    return Math.sqrt((pixel[0] - u) * (pixel[0] - u) + (pixel[1] - v) * (pixel[1] - v))
}

export interface CameraPose {
    minimal: Pose3;     // consensus set이 가장 큰 세 점의 해
    refined: Pose3;     // inliers의 reprojection error를 최소화한 뒤
    inliers: number[];
    trials: Trial[];
}

// 세 점 표본의 RANSAC과 consensus set의 refinement. refine한 pose로 inlier를 다시 정하기를 집합이 바뀌지 않을 때까지 반복한다.
// threshold의 단위는 픽셀이다. 점 네 개 이상이 동의하는 표본이 없으면 null.
export function estimateCameraPose(camera: CameraConfig, points: Vec3[], pixels: Point[], threshold: number, rng: Rng,
                                   confidence = 0.99, maxTrials = 1000): CameraPose | null {
    const rays = pixels.map(([u, v]): Point => {
        const [x, y] = backProject(camera, u, v)
        return [x, y]
    })
    const found = ransac<Pose3>({
        count: points.length, sampleSize: SAMPLE_SIZE, threshold, confidence, maxTrials,
        fit: (sample) => p3p(sample.map((i) => points[i]), sample.map((i) => rays[i])),
        error: (pose, i) => pixelError(camera, pose, points[i], pixels[i]),
    }, rng)
    // 표본은 자신의 세 점에 정확히 맞으므로 그것만으로는 확인된 것이 없다.
    if (!found || found.inliers.length <= SAMPLE_SIZE) return null
    let refined = found.model, inliers = found.inliers
    for (let k = 0; k < MAX_REESTIMATIONS; k++) {
        refined = refineCameraPose(camera, inliers.map((i) => points[i]), inliers.map((i) => pixels[i]), refined)
        const again = points.flatMap((p, i) => pixelError(camera, refined, p, pixels[i]) <= threshold ? [i] : [])
        const stable = again.length === inliers.length && again.every((i, n) => i === inliers[n])
        if (stable || again.length <= SAMPLE_SIZE) break
        inliers = again
    }
    return {minimal: found.model, refined, inliers, trials: found.trials}
}
