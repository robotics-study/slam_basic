// python/slam/core/lidar_features.py의 미러 — LiDAR scan의 edge feature와 plane feature, 그리고 그런 feature로 된 지도의 직선과 평면.
// 고르는 방법은 LOAM (Zhang & Singh, RSS 2014)을 따른다. ring을 sector로 나누고 sector마다 curvature가 큰 점을 edge로, 작은 점을 plane으로
// 고른다.
import {length, outer, shape, Symmetric, UNIT} from "./alignment"
import {NearestPoints, voxelFilter} from "./kdTree"
import {Vec3} from "./trace/types"

// 이웃한 return 사이의 거리 차이가 가까운 쪽 거리의 이 비율을 넘으면 센서가 쓸 만한 각도로 보는 표면이 아니다.
const GAP = 0.1
const SECTORS = 4
// sector마다 고르는 feature와 target의 수.
const EDGES = 2, EDGE_TARGETS = 10, PLANES = 4
// 가장 큰 두 eigenvalue의 비가 이보다 크면 점들을 직선으로 본다.
const LINE_RATIO = 3.0

// scan의 return을 가리키는 index이고 오름차순이다. edges와 planes는 정렬에 쓰는 적은 수의 점, edgeTargets와 planeTargets는 다음
// sweep과 짝짓고 지도에 넣는 더 많은 점이다.
export interface Features {
    edges: number[];
    planes: number[];
    edgeTargets: number[];
    planeTargets: number[];
    curvature: number[];
    ground: boolean[];
}

// ring마다 속한 return을 발사 순서로 모은다.
function ringsOf(ring: ArrayLike<number>): number[][] {
    const out: number[][] = []
    for (let i = 0; i < ring.length; i++) {
        while (out.length <= ring[i]) out.push([])
        out[ring[i]].push(i)
    }
    return out
}

// |Σ_j (x_i − x_j)| / (2 window |x_i|). j는 같은 ring에서 양쪽으로 window개씩이다. 한쪽이 모자라면 −1.
export function curvature(points: Vec3[], ring: ArrayLike<number>, window: number): number[] {
    const out = points.map(() => -1.0)
    for (const own of ringsOf(ring)) {
        for (let i = window; i < own.length - window; i++) {
            const center = points[own[i]]
            const total: Vec3 = [0, 0, 0]
            for (let k = -window; k <= window; k++) {
                if (k === 0) continue
                const p = points[own[i + k]]
                for (let a = 0; a < 3; a++) total[a] += center[a] - p[a]
            }
            out[own[i]] = length(total) / (2.0 * window * length(center))
        }
    }
    return out
}

// 거리가 크게 달라지는 곳에서 먼 쪽의 return window개. 가려진 표면의 끝은 센서를 따라 움직이고, 빔과 거의 나란한 표면에서도 거리 차이가 크다.
export function unreliable(points: Vec3[], ring: ArrayLike<number>, window: number): boolean[] {
    const out = points.map(() => false)
    for (const own of ringsOf(ring)) {
        for (let k = 0; k + 1 < own.length; k++) {
            const here = length(points[own[k]]), next = length(points[own[k + 1]])
            if (next - here > GAP * here)
                for (let i = k + 1; i < Math.min(own.length, k + 1 + window); i++) out[own[i]] = true
            if (here - next > GAP * next)
                for (let i = Math.max(0, k + 1 - window); i < k + 1; i++) out[own[i]] = true
        }
    }
    return out
}

// ordered의 앞에서부터, 허용되고 이미 고른 것에서 window보다 먼 위치를 count개까지 고른다. 고른 것의 둘레를 taken에 표시한다.
function pick(ordered: number[], own: number[], allowed: boolean[], taken: boolean[], window: number,
              count: number): number[] {
    const found: number[] = []
    for (const k of ordered) {
        if (found.length === count) break
        if (!allowed[own[k]] || taken[k]) continue
        found.push(own[k])
        for (let i = Math.max(0, k - window); i < Math.min(own.length, k + window + 1); i++) taken[i] = true
    }
    return found
}

// scan의 feature를 고른다. 가까운 세 점을 지나는 평면의 normal은 노이즈에 좌우되므로 plane target은 ring마다 한 변이 spacing인
// 정육면체에 하나씩만 남긴다. ground를 주면 plane은 ground에서만, edge는 나머지에서만 고른다.
export function extract(points: Vec3[], ring: ArrayLike<number>, window: number, threshold: number, spacing: number,
                        ground?: boolean[]): Features {
    const c = curvature(points, ring, window), bad = unreliable(points, ring, window)
    const usable = c.map((v, i) => v >= 0.0 && !bad[i])
    const edgeOk = usable.map((ok, i) => ok && c[i] > threshold && !ground?.[i])
    const planeOk = usable.map((ok, i) => ok && c[i] <= threshold && (ground?.[i] ?? true))
    const out: Features = {
        edges: [], planes: [], edgeTargets: [], planeTargets: [], curvature: c, ground: ground ?? points.map(() => false),
    }
    for (const own of ringsOf(ring)) {
        const taken = own.map(() => false)
        for (let sector = 0; sector < SECTORS; sector++) {
            const a = Math.floor(own.length * sector / SECTORS), b = Math.floor(own.length * (sector + 1) / SECTORS)
            const positions = Array.from({length: b - a}, (_, i) => a + i)
            const falling = [...positions].sort((i, j) => c[own[j]] - c[own[i]])
            const rising = positions.sort((i, j) => c[own[i]] - c[own[j]])
            const sharp = pick(falling, own, edgeOk, taken, window, EDGE_TARGETS)
            out.edges.push(...sharp.slice(0, EDGES))
            out.edgeTargets.push(...sharp)
            out.planes.push(...pick(rising, own, planeOk, taken, window, PLANES))
        }
        const flat = own.filter((i) => planeOk[i])
        out.planeTargets.push(...voxelFilter(flat.map((i) => points[i]), spacing).map((k) => flat[k]))
    }
    for (const found of [out.edges, out.planes, out.edgeTargets, out.planeTargets]) found.sort((i, j) => i - j)
    return out
}

// 변환된 feature y의 오차 y − q와, 오차에서 세는 방향으로의 projector.
export interface Pair {
    who: number;
    q: Vec3;
    projector: Symmetric;
}

// 직선이나 평면을 맞추는 지도 점.
export interface Neighborhood {
    count: number;
    radius: number; // feature에서 가장 먼 점까지의 거리
    spread: number; // 평면에 수직인 방향의 분산 (m²). 이 값 이상이면 평면으로 보지 않는다
}

export const DENSE_MAP: Neighborhood = {count: 5, radius: 1.0, spread: 0.01}

// I − u uᵀ
export const lineProjector = (u: Vec3): Symmetric => outer(u).map((v, k) => UNIT[k] - v) as Symmetric

// 가장 가까운 지도 점들에 맞춘 직선이나 평면.
export function mapPairs(y: Vec3[], tree: NearestPoints, line: boolean, near = DENSE_MAP): Pair[] {
    return y.flatMap((p, who) => {
        const found = tree.nearest(p, near.count, near.radius)
        if (found.length < near.count) return []
        const {mean, values, axes} = shape(tree.points, found)
        if (line) return values[0] > LINE_RATIO * values[1] ? [{who, q: mean, projector: lineProjector(axes[0])}] : []
        return values[2] < near.spread ? [{who, q: mean, projector: outer(axes[2])}] : []
    })
}
