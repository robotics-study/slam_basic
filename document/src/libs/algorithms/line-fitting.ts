// python/slam/visual_geometry/line_fitting.py의 미러 — outlier가 섞인 평면 스캔 속의 벽. 직선은 [nx, ny, d]이고 n은
// 단위벡터, n · p = d다. 모든 점의 least squares는 Gaussian 오차에 맞는 추정이지만, 먼 점 하나가 직선을 얼마든지 돌릴 수 있다.
import {svd} from "../linalg"
import {ransac, RansacResult} from "../ransac"
import {Rng} from "../rng"
import {Point, Vec3} from "../trace/types"

export type Line = Vec3

export const distance = (line: Line, p: Point): number => Math.abs(line[0] * p[0] + line[1] * p[1] - line[2])

// 두 점이 겹치면 null.
export function lineThrough(p: Point, q: Point): Line | null {
    const dx = q[0] - p[0], dy = q[1] - p[1]
    const length = Math.sqrt(dx * dx + dy * dy)
    if (length === 0.0) return null
    const nx = -dy / length, ny = dx / length
    return [nx, ny, nx * p[0] + ny * p[1]]
}

// total least squares — centroid를 지나고, 점들이 가장 적게 퍼진 방향을 법선으로 갖는 직선. 서로 다른 두 점이 필요하다.
export function fitLine(points: Point[]): Line {
    let mx = 0.0, my = 0.0
    for (const [x, y] of points) {
        mx += x
        my += y
    }
    mx /= points.length
    my /= points.length
    let xx = 0.0, xy = 0.0, yy = 0.0
    for (const [x, y] of points) {
        const dx = x - mx, dy = y - my
        xx += dx * dx
        xy += dx * dy
        yy += dy * dy
    }
    const {v} = svd([[xx, xy], [xy, yy]])
    const nx = v[0][1], ny = v[1][1]
    return [nx, ny, nx * mx + ny * my]
}

// consensus set의 least-squares 직선과, 그 집합을 찾은 탐색.
export function ransacLine(points: Point[], threshold: number, rng: Rng, confidence = 0.99,
                           maxTrials = 1000): { line: Line; search: RansacResult<Line> } | null {
    const search = ransac<Line>({
        count: points.length, sampleSize: 2, threshold, confidence, maxTrials,
        fit: ([i, j]) => {
            const line = lineThrough(points[i], points[j])
            return line ? [line] : []
        },
        error: (line, i) => distance(line, points[i]),
    }, rng)
    return search && {line: fitLine(search.inliers.map((i) => points[i])), search}
}

// 점 count개. 앞의 outliers개는 상자 [low, high]에 균일하고, 나머지는 start에서 end까지의 벽 위에 있으며 벽에 수직인
// Gaussian 오차를 갖는다.
export function wallScan(start: Point, end: Point, count: number, outliers: number, sigma: number,
                         [low, high]: [Point, Point], rng: Rng): Point[] {
    const points: Point[] = []
    for (let k = 0; k < outliers; k++) {
        const x = low[0] + (high[0] - low[0]) * rng.uniform01()
        points.push([x, low[1] + (high[1] - low[1]) * rng.uniform01()])
    }
    const dx = end[0] - start[0], dy = end[1] - start[1]
    const length = Math.sqrt(dx * dx + dy * dy)
    for (let k = 0; k < count - outliers; k++) {
        const s = rng.uniform01()
        const e = rng.gaussian(0.0, sigma)
        points.push([start[0] + s * dx - e * dy / length, start[1] + s * dy + e * dx / length])
    }
    return points
}
