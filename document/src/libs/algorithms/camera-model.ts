// python/slam/visual_geometry/camera_model.py의 미러 — 렌즈 distortion과 카메라 calibration. libs/camera의 카메라에는 렌즈가 없다.
// 여기서는 normalized image point (x, y) = (X/Z, Y/Z)를 radial, tangential distortion(Brown, Photogrammetric Engineering
// 32(3), 1966)으로 먼저 옮기고 픽셀로 늘린다. calibration은 모서리 위치를 아는 평면을 여러 번 찍어 둘을 모두 구한다
// (Zhang, PAMI 22(11), 2000). skew는 두지 않는다.
import {diagonal, pose3Variable, toPose3} from "../factors"
import {buildSystem, factorize, Matrix, optimize, Residual, Variable, Vector} from "../leastSquares"
import {nearestRotation, nullVector} from "../linalg"
import {Rng} from "../rng"
import {act, multiply, skew} from "../se3"
import {Point, Pose3, Vec3} from "../trace/types"
import {homography, Mat3} from "./dlt"

// focal length와 principal point, 픽셀.
export interface Intrinsics {
    fx: number;
    fy: number;
    cx: number;
    cy: number;
}

export interface Distortion {
    k1: number;   // radial
    k2: number;
    p1: number;   // tangential
    p2: number;
}

export const NO_DISTORTION: Distortion = {k1: 0.0, k2: 0.0, p1: 0.0, p2: 0.0}

// 렌즈를 지난 normalized image point.
export function distort(d: Distortion, x: number, y: number): Point {
    const r2 = x * x + y * y
    const radial = 1.0 + r2 * (d.k1 + r2 * d.k2)
    return [
        x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x),
        y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y,
    ]
}

// distort의 미분. 대칭 2×2 행렬이라 [xx, xy, yy]로 낸다.
export function distortionJacobian(d: Distortion, x: number, y: number): Vec3 {
    const r2 = x * x + y * y
    const radial = 1.0 + r2 * (d.k1 + r2 * d.k2)
    const slope = 2.0 * (d.k1 + 2.0 * r2 * d.k2)
    return [
        radial + slope * x * x + 2.0 * d.p1 * y + 6.0 * d.p2 * x,
        slope * x * y + 2.0 * d.p1 * x + 2.0 * d.p2 * y,
        radial + slope * y * y + 6.0 * d.p1 * y + 2.0 * d.p2 * x,
    ]
}

// r (1 + k1 r² + k2 r⁴)가 증가하는 반지름의 한계. 그 밖에서는 두 방향이 한 픽셀에 맺혀 렌즈를 나타내지 못한다.
export function radiusLimit(d: Distortion): number {
    // q = r²에 대한 1 + 3 k1 q + 5 k2 q²의 근.
    const a = 5.0 * d.k2, b = 3.0 * d.k1
    if (a === 0.0) return b < 0.0 ? Math.sqrt(-1.0 / b) : Infinity
    const disc = b * b - 4.0 * a
    if (disc < 0.0) return Infinity
    const root = Math.sqrt(disc)
    // 2 / (−b ∓ root) 꼴은 상쇄가 없고 작은 k2로 나누지 않는다.
    const positive = [-b - root, -b + root].filter((den) => den !== 0.0).map((den) => 2.0 / den).filter((q) => q > 0.0)
    return Math.sqrt(Math.min(...positive))
}

// distort가 (xd, yd)로 보내는 점을 Newton's method로 구한다. 렌즈 모델이 덮는 영역 밖이면 null.
export function undistort(d: Distortion, xd: number, yd: number): Point | null {
    let x = xd, y = yd
    const limit = radiusLimit(d)
    if (x * x + y * y > limit * limit) {
        // 전환점 밖에서 시작하면 해에서 멀어진다.
        const shrink = 0.9 * limit / Math.sqrt(x * x + y * y)
        x = shrink * x
        y = shrink * y
    }
    for (let k = 0; k < 30; k++) {
        const [px, py] = distort(d, x, y)
        const ex = xd - px, ey = yd - py
        const [xx, xy, yy] = distortionJacobian(d, x, y)
        const det = xx * yy - xy * xy
        if (!(det > 0.0)) return null
        const dx = (yy * ex - xy * ey) / det
        const dy = (xx * ey - xy * ex) / det
        x += dx
        y += dy
        if (dx * dx + dy * dy <= 1e-24 * (1.0 + x * x + y * y)) return x * x + y * y <= limit * limit ? [x, y] : null
    }
    return null
}

// camera 좌표의 점 p(p[2] > 0)의 픽셀.
export function toPixel(k: Intrinsics, d: Distortion, p: Vec3): Point {
    const [x, y] = distort(d, p[0] / p[2], p[1] / p[2])
    return [k.fx * x + k.cx, k.fy * y + k.cy]
}

// --- calibration ---

// checkerboard의 안쪽 모서리. 원점이 중심이고 평면 z = 0에 있다.
export const boardCorners = (cols: number, rows: number, square: number): Point[] =>
    Array.from({length: rows * cols}, (_, i) =>
        [square * (i % cols - 0.5 * (cols - 1)), square * (Math.floor(i / cols) - 0.5 * (rows - 1))])

// 카메라가 본 모든 모서리의 픽셀과 Gaussian 오차. board는 T_camera_board다.
export const observeBoard = (k: Intrinsics, d: Distortion, board: Pose3, corners: Point[], sigma: number,
                             rng: Rng): Point[] => corners.map(([x, y]) => {
    const [u, v] = toPixel(k, d, act(board, [x, y, 0.0]))
    const noisy = u + rng.gaussian(0.0, sigma)
    return [noisy, v + rng.gaussian(0.0, sigma)]
})

// pᵀ B q를 (B11, B22, B13, B23, B33)에 작용하는 행으로.
const form = (p: Vec3, q: Vec3): Vector =>
    [p[0] * q[0], p[1] * q[1], p[0] * q[2] + p[2] * q[0], p[1] * q[2] + p[2] * q[1], p[2] * q[2]]

// skew가 없는 Zhang의 closed form. 평면을 한 번 볼 때마다 B = K⁻ᵀ K⁻¹의 방정식이 둘 나오고, B는 scale을 빼면 원소가 다섯이라
// 두 번 보면 된다. 평면들이 평행한 경우처럼 카메라가 정해지지 않으면 null.
export function intrinsicsFromHomographies(views: Mat3[]): Intrinsics | null {
    const rows: Matrix = []
    for (const h of views) {
        const a: Vec3 = [h[0], h[3], h[6]], b: Vec3 = [h[1], h[4], h[7]]
        const bb = form(b, b)
        rows.push(form(a, b), form(a, a).map((x, c) => x - bb[c]))
    }
    // B의 원소는 focal length의 제곱만큼 크기가 다르다. 열을 단위 norm으로 맞춰야 작은 원소가 묻히지 않는다.
    const scale = [0, 1, 2, 3, 4].map((c) => {
        let total = 0.0
        for (const row of rows) total += row[c] * row[c]
        return Math.sqrt(total)
    })
    if (scale.some((s) => s === 0.0)) return null
    const x = nullVector(rows.map((row) => row.map((v, c) => v / scale[c])))
    const [b11, b22, b13, b23, b33] = x.map((v, c) => v / scale[c])
    if (b11 === 0.0 || b22 === 0.0) return null
    const lam = b33 - b13 * b13 / b11 - b23 * b23 / b22
    if (!(lam / b11 > 0.0 && lam / b22 > 0.0)) return null
    return {fx: Math.sqrt(lam / b11), fy: Math.sqrt(lam / b22), cx: -b13 / b11, cy: -b23 / b22}
}

// H ~ K [r1 r2 t]에서 T_camera_board. 노이즈가 있으면 두 열이 직교하지 않으므로 가장 가까운 회전을 낸다.
export function boardPose(k: Intrinsics, h: Mat3): Pose3 {
    const ray = (c: number): Vec3 =>
        [(h[c] - k.cx * h[6 + c]) / k.fx, (h[3 + c] - k.cy * h[6 + c]) / k.fy, h[6 + c]]
    const norm = (v: Vec3) => Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    const first = ray(0), second = ray(1), t = ray(2)
    let s = 2.0 / (norm(first) + norm(second))
    if (t[2] < 0.0) s = -s
    const a = first.map((v) => s * v), b = second.map((v) => s * v)
    const r = nearestRotation([
        a[0], b[0], a[1] * b[2] - a[2] * b[1],
        a[1], b[1], a[2] * b[0] - a[0] * b[2],
        a[2], b[2], a[0] * b[1] - a[1] * b[0],
    ])
    return {r, t: [s * t[0], s * t[1], s * t[2]]}
}

// 측정한 픽셀에서 예측한 픽셀을 뺀 값. 변수 0은 (fx, fy, cx, cy, k1, k2), 변수 view는 오른쪽에 perturbation을 둔 T_camera_board다.
const cornerResidual = (view: number, corner: Point, pixel: Point): Residual => ({
    keys: [0, view], information: diagonal(1.0, 1.0),
    evaluate: ([[fx, fy, cx, cy, k1, k2], value]) => {
        const target: Vec3 = [corner[0], corner[1], 0.0]
        const pose = toPose3(value)
        const [px, py, pz] = act(pose, target)
        const x = px / pz, y = py / pz
        const d = {...NO_DISTORTION, k1, k2}
        const [xd, yd] = distort(d, x, y)
        const [xx, xy, yy] = distortionJacobian(d, x, y)
        const r2 = x * x + y * y
        const lens = [
            [-xd, 0.0, -1.0, 0.0, -(fx * x * r2), -(fx * x * r2 * r2)],
            [0.0, -yd, 0.0, -1.0, -(fy * y * r2), -(fy * y * r2 * r2)],
        ]
        // d(u, v)/d(camera 좌표의 점)에 점의 움직임 R ρ − R [X]ₓ φ를 곱한다.
        const turned = multiply(pose.r, skew(target))
        const motion = [[fx, xx, xy], [fy, xy, yy]].map(([f, gx, gy]) => {
            const g = [f * gx / pz, f * gy / pz, -(f * (gx * x + gy * y) / pz)]
            const along = (m: Mat3, c: number) => g[0] * m[c] + g[1] * m[3 + c] + g[2] * m[6 + c]
            return [-along(pose.r, 0), -along(pose.r, 1), -along(pose.r, 2),
                    along(turned, 0), along(turned, 1), along(turned, 2)]
        })
        return {e: [pixel[0] - (fx * xd + cx), pixel[1] - (fy * yd + cy)], jacobians: [lens, motion]}
    },
})

export interface Calibration {
    intrinsics: Intrinsics;
    distortion: Distortion;   // k1과 k2만
    boards: Pose3[];          // view마다 T_camera_board
    rms: number;              // residual 성분의 root mean square, 픽셀
    sigma: Vector;            // (fx, fy, cx, cy, k1, k2)의 표준편차
    closedForm: Intrinsics;   // refinement 전
    iterations: number;
}

// homography에서 closed form을 구한 뒤 intrinsic, k1, k2, 모든 board pose를 Levenberg-Marquardt로 함께 다듬는다(maximum
// likelihood). closed form이 없거나 측정이 모든 파라미터를 정하지 못하면 null.
export function calibrate(corners: Point[], views: Point[][]): Calibration | null {
    const maps = views.map((pixels) => homography(corners, pixels))
    const start = intrinsicsFromHomographies(maps)
    if (!start) return null
    const variables: Variable[] = [
        {value: [start.fx, start.fy, start.cx, start.cy, 0.0, 0.0], dim: 6},
        ...maps.map((h) => pose3Variable(boardPose(start, h))),
    ]
    const residuals = views.flatMap((pixels, i) => pixels.map((z, k) => cornerResidual(i + 1, corners[k], z)))
    const {state, history} = optimize(variables, residuals,
        {maxIterations: 60, stepTolerance: 1e-7})
    const factor = factorize(buildSystem(variables, residuals, state))
    const freedom = 2 * residuals.length - 6 - 6 * views.length
    if (!factor || freedom <= 0) return null
    const {cost} = history[history.length - 1]
    const covariance = factor.covariance(0, 0)
    const [fx, fy, cx, cy, k1, k2] = state[0]
    if (!(fx > 0.0 && fy > 0.0)) return null
    return {
        intrinsics: {fx, fy, cx, cy}, distortion: {...NO_DISTORTION, k1, k2}, boards: state.slice(1).map(toPose3),
        rms: Math.sqrt(cost / (2 * residuals.length)),
        sigma: covariance.map((row, i) => Math.sqrt(row[i] * (cost / freedom))),
        closedForm: start, iterations: history.length - 1,
    }
}
