// python/slam/visual_geometry/triangulation.py의 미러 — pose를 아는 여러 카메라의 상에서 3D 점과 그 불확실성을 구한다.
// linear triangulation은 null vector이고, maximum likelihood 추정은 reprojection error를 최소화한다(Hartley & Zisserman,
// 2판, 12장). inverse depth는 깊이가 Gaussian이 아닌 곳에서도 Gaussian에 가깝다(Civera, Davison & Montiel, T-RO 24(5), 2008).
import {project, projectionJacobian} from "../camera"
import {diagonal} from "../factors"
import {cholesky, Matrix, optimize, Residual, solveCholesky, zeros} from "../leastSquares"
import {nullVector, transposed} from "../linalg"
import {actInverse, inverse, rotate} from "../se3"
import {CameraConfig, Point, Pose3, Vec3} from "../trace/types"

// 단위 null vector에서 homogeneous scale이 이보다 작으면 두 광선은 계산 정밀도 안에서 평행하다.
const AT_INFINITY = 1e-12

// 두 대 이상의 카메라(T_world_camera)와 normalized image point에서 world 점을 구한다. algebraic error를 최소화하고,
// 광선이 평행하면 null이다.
export function triangulate(cameras: Pose3[], points: Point[]): Vec3 | null {
    const rows: Matrix = []
    cameras.forEach((camera, i) => {
        const {r, t} = inverse(camera)
        points[i].forEach((a, k) => {
            rows.push([a * r[6] - r[3 * k], a * r[7] - r[3 * k + 1], a * r[8] - r[3 * k + 2], a * t[2] - t[k]])
        })
    })
    const [x, y, z, w] = nullVector(rows)
    return Math.abs(w) < AT_INFINITY ? null : [x / w, y / w, z / w]
}

// world 점의 함수로 본, 측정한 픽셀에서 예측한 픽셀을 뺀 값.
const reprojection = (pose: Pose3, camera: CameraConfig, pixel: Point): Residual => ({
    keys: [0], information: diagonal(1.0, 1.0),
    evaluate: ([[x, y, z]]) => {
        const p = actInverse(pose, [x, y, z])
        const [u, v] = project(camera, p)
        const rows = projectionJacobian(camera, p).map(([a, b, c]) => rotate(pose.r, [-a, -b, -c]))
        return {e: [pixel[0] - u, pixel[1] - v], jacobians: [rows]}
    },
})

// start 근처에서 reprojection error의 제곱합이 가장 작은 점.
export function refine(cameras: Pose3[], camera: CameraConfig, pixels: Point[], start: Vec3): Vec3 {
    const residuals = cameras.map((pose, i) => reprojection(pose, camera, pixels[i]))
    const [[x, y, z]] = optimize([{value: [...start], dim: 3}], residuals,
        {stepTolerance: 1e-9}).state
    return [x, y, z]
}

// 픽셀 residual 성분의 root mean square.
export function reprojectionError(cameras: Pose3[], camera: CameraConfig, pixels: Point[], point: Vec3): number {
    let total = 0.0
    cameras.forEach((pose, i) => {
        const [u, v] = project(camera, actInverse(pose, point))
        const du = pixels[i][0] - u, dv = pixels[i][1] - v
        total += du * du + dv * dv
    })
    return Math.sqrt(total / (2 * cameras.length))
}

// 픽셀 오차의 표준편차가 sigma일 때 추정한 점의 1차 covariance, 곧 Σ JᵀJ/σ²의 역행렬. 광선이 평행하면 null.
export function pointCovariance(cameras: Pose3[], camera: CameraConfig, sigma: number, point: Vec3): Matrix | null {
    const information = zeros(3, 3)
    for (const pose of cameras) {
        for (const [a, b, c] of projectionJacobian(camera, actInverse(pose, point))) {
            const j = rotate(pose.r, [a, b, c])
            for (let row = 0; row < 3; row++)
                for (let col = 0; col < 3; col++) information[row][col] += j[row] * j[col] / (sigma * sigma)
        }
    }
    const low = cholesky(information)
    return low && transposed([0, 1, 2].map((c) => solveCholesky(low, [0, 1, 2].map((i) => i === c ? 1.0 : 0.0))))
}

// 두 카메라 중심에서 점까지 그은 광선 사이의 각(rad).
export function parallax(first: Pose3, second: Pose3, point: Vec3): number {
    const a = point.map((x, k) => x - first.t[k]), b = point.map((x, k) => x - second.t[k])
    const x = a[1] * b[2] - a[2] * b[1]
    const y = a[2] * b[0] - a[0] * b[2]
    const z = a[0] * b[1] - a[1] * b[0]
    return Math.atan2(Math.sqrt(x * x + y * y + z * z), a[0] * b[0] + a[1] * b[1] + a[2] * b[2])
}

// --- 깊이와 inverse depth ---

// 평행한 두 카메라에서 얻은 1/z의 표준편차. disparity f b/z의 표준편차가 √2 σ이고 1/z에 대해 linear이므로 z와 무관하다.
export const inverseDepthStd = (baseline: number, focal: number, sigma: number): number =>
    Math.sqrt(2.0) * sigma / (focal * baseline)

// 깊이 자체의 1차 표준편차.
export const depthStd = (depth: number, baseline: number, focal: number, sigma: number): number =>
    depth * depth * inverseDepthStd(baseline, focal, sigma)

// inverse depth가 rho에서 표준편차의 k배 안에 있는 깊이의 구간. 0을 포함하면 먼 끝은 무한대다.
export function depthInterval(rho: number, std: number, k: number): [number, number] {
    const near = rho + k * std, far = rho - k * std
    return [near > 0.0 ? 1.0 / near : Infinity, far > 0.0 ? 1.0 / far : Infinity]
}

// 첫 카메라의 점 (p, 1)/rho가 둘째 카메라의 q에 맺히는 rho. m = (p, 1)이면 R m + rho t의 상이 q이고 rho에 대해
// linear다. 0은 무한히 먼 점이다. epipole에서는 어느 깊이든 상이 같으므로 null이다.
export function inverseDepth(secondFromFirst: Pose3, p: Point, q: Point): number | null {
    const {r, t} = secondFromFirst
    const v = rotate(r, [p[0], p[1], 1.0])
    const ax = q[0] * t[2] - t[0], ay = q[1] * t[2] - t[1]
    const norm = ax * ax + ay * ay
    if (norm === 0.0) return null
    return (ax * (v[0] - q[0] * v[2]) + ay * (v[1] - q[1] * v[2])) / norm
}

// p와 q에 보이는 점의 깊이가 두 카메라에서 모두 양수인가.
export function inFrontOfBoth(secondFromFirst: Pose3, p: Point, q: Point): boolean {
    const rho = inverseDepth(secondFromFirst, p, q)
    if (rho === null || !(rho > 0.0)) return false
    // 점이 (p, 1)/rho이므로 둘째 카메라에서의 깊이에 rho를 곱한 값이다.
    return rotate(secondFromFirst.r, [p[0], p[1], 1.0])[2] + rho * secondFromFirst.t[2] > 0.0
}
