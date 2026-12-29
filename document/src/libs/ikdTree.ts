// python/slam/core/ikdtree.py의 미러 — LiDAR odometry의 지도로 쓰는 incremental k-d tree (Cai, Xu & Zhang, ikd-Tree, arXiv 2021. Xu et al.,
// FAST-LIO2, T-RO 38(4), 2022). 안쪽 node를 포함해 node마다 점 하나를 가진다. 점은 하나씩 넣고, 상자 안의 점은 label로 지우고, 균형을 잃었거나
// 지운 점이 많은 subtree만 다시 만든다.
//
// 점의 번호는 slot, 곧 points의 index다. 지운 점의 slot은 그 점을 걷어 내는 rebuild 뒤에 다시 쓴다.
import {keepNearest, NearestPoints, Neighbor} from "./kdTree"
import {Vec3} from "./trace/types"

const NONE = -1
// node가 이 수 이하인 subtree는 다시 만들지 않는다. node 두 개로는 균형 조건을 만족할 수 없고, 몇 개를 더 찾아보는 편이 다시 만드는 것보다 싸다.
const SMALL = 10

export interface IkdNode {
    axis: number;
    left: number;
    right: number;
    size: number; // subtree의 node 수
    invalid: number; // 그 가운데 지운 node 수
    deleted: boolean; // 이 node의 점을 지웠다
    gone: boolean; // subtree 전체를 지웠다
    push: boolean; // 자식이 아직 지워진 것을 모른다
    low: Vec3; // 남은 점의 bounding box
    high: Vec3;
}

const square = (a: Vec3, b: Vec3): number => {
    const x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2]
    return x * x + y * y + z * z
}

const inside = (p: Vec3, low: Vec3, high: Vec3): boolean =>
    low[0] <= p[0] && p[0] < high[0] && low[1] <= p[1] && p[1] < high[1] && low[2] <= p[2] && p[2] < high[2]

export class IkdTree implements NearestPoints {
    readonly points: Vec3[] = []
    readonly nodes: IkdNode[] = [] // nodes[i]의 점은 points[i]다
    root = NONE
    rebuilt = 0 // 지금까지 다시 만든 subtree의 점 수를 더한 값
    private readonly free: number[] = []

    constructor(points: Vec3[] = [], private readonly balance = 0.6, private readonly deletion = 0.5) {
        this.root = this.build(points.map((p) => this.slot(p)))
    }

    // 지우지 않은 점의 수.
    get size(): number {
        return this.root === NONE ? 0 : this.nodes[this.root].size - this.nodes[this.root].invalid
    }

    // 지우지 않은 점의 slot. 오름차순이다.
    slots(): number[] {
        const found: number[] = []
        const visit = (id: number): void => {
            if (id === NONE || this.nodes[id].gone) return
            if (!this.nodes[id].deleted) found.push(id)
            visit(this.nodes[id].left)
            visit(this.nodes[id].right)
        }
        visit(this.root)
        return found.sort((a, b) => a - b)
    }

    height(id = this.root): number {
        return id === NONE ? 0 : 1 + Math.max(this.height(this.nodes[id].left), this.height(this.nodes[id].right))
    }

    insert(point: Vec3): void {
        this.root = this.insertAt(this.root, this.slot(point), 0)
    }

    // point를 담는 한 변 edge의 정육면체에서 중심에 가장 가까운 점 하나만 남긴다. 그것이 새 점이면 true다.
    insertDownsampled(point: Vec3, edge: number): boolean {
        const cell = point.map((c) => Math.floor(c / edge))
        const low = cell.map((c) => c * edge) as Vec3, high = cell.map((c) => (c + 1) * edge) as Vec3
        const center = low.map((c, k) => 0.5 * (c + high[k])) as Vec3
        const own = square(point, center)
        const present = this.within(low, high)
        if (present.some((s) => square(this.points[s], center) <= own)) return false
        if (present.length > 0) this.deleteBox(low, high)
        this.insert(point)
        return true
    }

    // 모든 좌표에서 low <= p < high인 점을 지운다.
    deleteBox(low: Vec3, high: Vec3): void {
        this.root = this.remove(this.root, low, high)
    }

    within(low: Vec3, high: Vec3): number[] {
        const found: number[] = []
        const visit = (id: number): void => {
            if (id === NONE || this.nodes[id].gone || !this.meets(id, low, high)) return
            if (!this.nodes[id].deleted && inside(this.points[id], low, high)) found.push(id)
            visit(this.nodes[id].left)
            visit(this.nodes[id].right)
        }
        visit(this.root)
        return found
    }

    // KdTree.nearest와 같은 답이다. 남은 점의 bounding box가 지금까지 찾은 k번째 이웃보다 먼 subtree는 보지 않는다.
    nearest(query: Vec3, k: number, radius: number): Neighbor[] {
        const best: Neighbor[] = []
        const limit = radius * radius
        if (this.size > 0 && this.boxDistance(this.root, query) <= limit) this.search(this.root, query, k, limit, best)
        return best
    }

    private slot(point: Vec3): number {
        const id = this.free.pop() ?? this.points.length
        this.points[id] = point
        this.nodes[id] = {
            axis: 0, left: NONE, right: NONE, size: 1, invalid: 0, deleted: false, gone: false, push: false, low: point, high: point,
        }
        return id
    }

    // subtree에 대한 값을 자식에게서 다시 계산한다.
    private update(id: number): void {
        const node = this.nodes[id], p = this.points[id]
        node.size = 1
        node.invalid = node.deleted ? 1 : 0
        node.gone = node.deleted
        node.low = node.high = p
        for (const c of [node.left, node.right]) {
            if (c === NONE) continue
            const child = this.nodes[c]
            node.size += child.size
            node.invalid += child.invalid
            if (child.gone) continue
            if (node.gone) {
                node.low = child.low
                node.high = child.high
            } else {
                const {low, high} = node
                node.low = [Math.min(low[0], child.low[0]), Math.min(low[1], child.low[1]), Math.min(low[2], child.low[2])]
                node.high = [Math.max(high[0], child.high[0]), Math.max(high[1], child.high[1]), Math.max(high[2], child.high[2])]
            }
            node.gone = false
        }
    }

    private handDown(id: number): void {
        const node = this.nodes[id]
        if (!node.push) return
        for (const c of [node.left, node.right]) if (c !== NONE) this.markGone(c)
        node.push = false
    }

    private markGone(id: number): void {
        const node = this.nodes[id]
        node.deleted = node.gone = node.push = true
        node.invalid = node.size
    }

    private insertAt(id: number, slot: number, axis: number): number {
        if (id === NONE) {
            this.nodes[slot].axis = axis
            return slot
        }
        this.handDown(id)
        const node = this.nodes[id], next = (node.axis + 1) % 3
        if (this.points[slot][node.axis] < this.points[id][node.axis]) node.left = this.insertAt(node.left, slot, next)
        else node.right = this.insertAt(node.right, slot, next)
        this.update(id)
        return this.rebalanced(id)
    }

    private remove(id: number, low: Vec3, high: Vec3): number {
        if (id === NONE || this.nodes[id].gone || !this.meets(id, low, high)) return id
        const node = this.nodes[id]
        if (inside(node.low, low, high) && inside(node.high, low, high)) {
            this.markGone(id)
            return id
        }
        this.handDown(id)
        if (inside(this.points[id], low, high)) node.deleted = true
        node.left = this.remove(node.left, low, high)
        node.right = this.remove(node.right, low, high)
        this.update(id)
        return this.rebalanced(id)
    }

    private meets(id: number, low: Vec3, high: Vec3): boolean {
        const node = this.nodes[id]
        for (let k = 0; k < 3; k++) if (!(node.low[k] < high[k] && node.high[k] >= low[k])) return false
        return true
    }

    // 두 조건 가운데 하나를 어기면 subtree를 다시 만든다.
    private rebalanced(id: number): number {
        const {left, right, size, invalid} = this.nodes[id]
        if (size <= SMALL) return id
        const larger = Math.max(left === NONE ? 0 : this.nodes[left].size, right === NONE ? 0 : this.nodes[right].size)
        if (larger < this.balance * (size - 1) && invalid < this.deletion * size) return id
        const valid: number[] = []
        this.flatten(id, valid)
        this.rebuilt += valid.length
        return this.build(valid)
    }

    private flatten(id: number, valid: number[]): void {
        if (id === NONE) return
        this.handDown(id)
        const {left, right, deleted} = this.nodes[id]
        this.flatten(left, valid)
        ;(deleted ? this.free : valid).push(id)
        this.flatten(right, valid)
    }

    // 점들이 가장 넓게 퍼진 축의 중앙값이 root가 되는 균형 잡힌 subtree.
    private build(slots: number[]): number {
        if (slots.length === 0) return NONE
        const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity]
        for (const s of slots) {
            for (let k = 0; k < 3; k++) {
                low[k] = Math.min(low[k], this.points[s][k])
                high[k] = Math.max(high[k], this.points[s][k])
            }
        }
        let axis = 0
        for (let k = 1; k < 3; k++) if (high[k] - low[k] > high[axis] - low[axis]) axis = k
        const ordered = [...slots].sort((a, b) => this.points[a][axis] - this.points[b][axis] || a - b)
        const middle = ordered.length >> 1, id = ordered[middle], node = this.nodes[id]
        node.axis = axis
        node.left = this.build(ordered.slice(0, middle))
        node.right = this.build(ordered.slice(middle + 1))
        this.update(id)
        return id
    }

    private boxDistance(id: number, q: Vec3): number {
        if (id === NONE || this.nodes[id].gone) return Infinity
        const {low, high} = this.nodes[id]
        const x = Math.max(low[0] - q[0], q[0] - high[0], 0), y = Math.max(low[1] - q[1], q[1] - high[1], 0)
        const z = Math.max(low[2] - q[2], q[2] - high[2], 0)
        return x * x + y * y + z * z
    }

    private search(id: number, q: Vec3, k: number, limit: number, best: Neighbor[]): void {
        const {left, right, deleted} = this.nodes[id]
        if (!deleted) {
            const own = square(this.points[id], q)
            if (own <= limit) keepNearest(best, id, own, k)
        }
        const a = this.boxDistance(left, q), b = this.boxDistance(right, q)
        const order: [number, number][] = b < a ? [[b, right], [a, left]] : [[a, left], [b, right]]
        for (const [distance, child] of order) {
            const worst = best.length === k ? best[k - 1].square : limit
            if (distance <= worst && distance < Infinity) this.search(child, q, k, limit, best)
        }
    }
}
