// python/slam/visual_geometry/dlt.py의 미러 — direct linear transformation. 점 쌍에서 projective map을 homogeneous linear
// system의 null vector로 구한다. 좌표를 먼저 옮기고 줄이지 않으면(Hartley, PAMI 19(6), 1997) system의 열마다 크기가
// 몇 자릿수씩 다르다.
import {Matrix} from "../leastSquares"
import {nullVector} from "../linalg"
import {multiply, rotate} from "../se3"
import {Point, Rotation} from "../trace/types"

// 임의의 3×3 행렬, row-major: homography, essential matrix, fundamental matrix.
export type Mat3 = Rotation
// x → s (x − m), [s, mx, my]
export type Similarity = [number, number, number]

// centroid를 원점으로, 원점까지의 평균 거리를 √2로 만드는 similarity.
export function normalizingTransform(points: Point[]): Similarity {
    let mx = 0.0, my = 0.0
    for (const [x, y] of points) {
        mx += x
        my += y
    }
    mx /= points.length
    my /= points.length
    let spread = 0.0
    for (const [x, y] of points) spread += Math.sqrt((x - mx) * (x - mx) + (y - my) * (y - my))
    // 겹친 점들은 퍼짐이 없어 어떤 scale이든 같다.
    return [spread === 0.0 ? 1.0 : Math.sqrt(2.0) * points.length / spread, mx, my]
}

export const normalized = (points: Point[], [s, mx, my]: Similarity): Point[] =>
    points.map(([x, y]) => [s * (x - mx), s * (y - my)])

export const similarityMatrix = ([s, mx, my]: Similarity): Mat3 => [s, 0.0, -s * mx, 0.0, s, -s * my, 0.0, 0.0, 1.0]

// 길이가 9인 벡터를 row-major 3×3 행렬로.
export const toMat3 = (h: number[]): Mat3 => [h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8]]

// homogeneous 행렬의 대표 — Frobenius norm이 1이다.
export function unitNorm(m: Mat3): Mat3 {
    let total = 0.0
    for (const x of m) total += x * x
    const n = Math.sqrt(total)
    return toMat3(m.map((x) => x / n))
}

// H p의 inhomogeneous 좌표.
export function transfer(h: Mat3, p: Point): Point {
    const [x, y, w] = rotate(h, [p[0], p[1], 1.0])
    return [x / w, y / w]
}

// target ~ H source. 네 쌍 이상이고 어느 셋도 한 직선 위에 있지 않아야 한다. algebraic error를 최소화한다.
// Frobenius norm이 1이고 첫 점의 깊이가 양수다.
export function homography(source: Point[], target: Point[]): Mat3 {
    const ts = normalizingTransform(source), tt = normalizingTransform(target)
    const to = normalized(target, tt)
    const rows: Matrix = []
    normalized(source, ts).forEach(([x, y], i) => {
        const [u, v] = to[i]
        rows.push([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u], [0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, -v])
    })
    const [s, mx, my] = tt
    const undo: Mat3 = [1.0 / s, 0.0, mx, 0.0, 1.0 / s, my, 0.0, 0.0, 1.0]
    const full = unitNorm(multiply(multiply(undo, toMat3(nullVector(rows))), similarityMatrix(ts)))
    const depth = full[6] * source[0][0] + full[7] * source[0][1] + full[8]
    return depth >= 0.0 ? full : toMat3(full.map((x) => -x))
}
