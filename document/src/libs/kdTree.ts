// python/slam/core/kdtree.py의 미러 — 3D 점의 nearest neighbor 탐색과 point cloud 솎기.
// k-d tree(Bentley, CACM 18(9), 1975)는 점들이 가장 넓게 퍼진 축의 중앙값에서 점을 반으로 나눈다. 질의는 자기가 속한 leaf로 내려간 뒤,
// 나눈 평면이 지금까지 찾은 k번째 이웃보다 멀지 않을 때만 반대쪽을 본다.
// 이웃의 순서는 (제곱 거리, index)로 정하므로 답이 tree의 모양에 의존하지 않는다.
import {Vec3} from "./trace/types"

const LEAF = 16
// voxel 좌표를 축마다 17비트로 정수 하나에 담는다.
const VOXEL_OFFSET = 1 << 16
const VOXEL_SPAN = 1 << 17

export interface Neighbor {
    index: number;
    square: number; // 제곱 거리
}

// nearest neighbor 질의에 답하는 점들의 집합.
export interface NearestPoints {
    readonly points: Vec3[];
    nearest(query: Vec3, k: number, radius: number): Neighbor[];
}

// 지금까지 찾은 k개 이하의 이웃(정렬됨)에 후보를 넣는다.
export function keepNearest(best: Neighbor[], index: number, square: number, k: number): void {
    let at = best.length
    while (at > 0 && (square < best[at - 1].square
        || (square === best[at - 1].square && index < best[at - 1].index))) at--
    if (at >= k) return
    best.splice(at, 0, {index, square})
    if (best.length > k) best.pop()
}

type Node = { begin: number; end: number } | { axis: number; split: number; low: Node; high: Node }

export class KdTree implements NearestPoints {
    private readonly order: number[]
    private readonly root: Node | null

    constructor(readonly points: Vec3[]) {
        this.order = points.map((_, i) => i)
        this.root = points.length > 0 ? this.build(0, points.length) : null
    }

    // radius 안(경계 포함)에서 가장 가까운 점 k개. 가까운 순서다. radius 안에 점이 모자라면 더 적게 돌려준다.
    nearest(query: Vec3, k = 1, radius = Infinity): Neighbor[] {
        const best: Neighbor[] = []
        if (this.root) this.search(this.root, query, k, radius * radius, best)
        return best
    }

    private build(begin: number, end: number): Node {
        if (end - begin <= LEAF) return {begin, end}
        const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity]
        for (let i = begin; i < end; i++) {
            const p = this.points[this.order[i]]
            for (let k = 0; k < 3; k++) {
                if (p[k] < low[k]) low[k] = p[k]
                if (p[k] > high[k]) high[k] = p[k]
            }
        }
        let axis = 0
        for (let k = 1; k < 3; k++) if (high[k] - low[k] > high[axis] - low[axis]) axis = k
        const sorted = this.order.slice(begin, end).sort((a, b) => this.points[a][axis] - this.points[b][axis])
        for (let i = 0; i < sorted.length; i++) this.order[begin + i] = sorted[i]
        const middle = begin + ((end - begin) >> 1)
        const split = this.points[this.order[middle]][axis]
        return {axis, split, low: this.build(begin, middle), high: this.build(middle, end)}
    }

    private search(node: Node, q: Vec3, k: number, limit: number, best: Neighbor[]): void {
        if ("begin" in node) {
            for (let i = node.begin; i < node.end; i++) {
                const index = this.order[i], p = this.points[index]
                const x = p[0] - q[0], y = p[1] - q[1], z = p[2] - q[2]
                const square = x * x + y * y + z * z
                if (square <= limit) keepNearest(best, index, square, k)
            }
            return
        }
        const gap = q[node.axis] - node.split
        this.search(gap < 0.0 ? node.low : node.high, q, k, limit, best)
        const worst = best.length === k ? best[k - 1].square : limit
        if (gap * gap <= worst) this.search(gap < 0.0 ? node.high : node.low, q, k, limit, best)
    }
}

// 한 변이 size인 정육면체마다 처음 나온 점 하나의 index. 오름차순이다.
export function voxelFilter(points: Vec3[], size: number): number[] {
    const occupied = new Set<number>()
    const kept: number[] = []
    points.forEach((p, i) => {
        let key = 0
        for (let k = 0; k < 3; k++) key = key * VOXEL_SPAN + Math.floor(p[k] / size) + VOXEL_OFFSET
        if (occupied.has(key)) return
        occupied.add(key)
        kept.push(i)
    })
    return kept
}
