// python/slam/graph_based/branch_and_bound.py의 미러 — branch-and-bound scan matching(Hess et al., ICRA 2016).
// 높이 h인 노드는 2^h × 2^h개의 이동을 묶는다. 끝점마다 그 이동으로 닿는 셀의 최댓값을 더하면 묶음 안 모든 후보의
// upper bound가 된다. 높이가 0이면 bound가 곧 점수다.
import {robotToWorld} from "../geometry"
import {Cell, Point, Pose} from "../trace/types"
import {P_MIN, Submap} from "./submap"

interface Level {
    row0: number;
    col0: number;
    height: number;
    width: number;
    values: Float64Array;
}

const valueAt = ({height, width, values}: Level, r: number, c: number): number =>
    r < 0 || r >= height || c < 0 || c >= width ? P_MIN : values[r * width + c]

// level h의 (r, c)는 (r, c)에서 시작하는 2^h × 2^h 셀의 최댓값이다. submap에서 관측한 부분만 저장한다.
export class ScorePyramid {
    readonly levels: Level[]

    constructor(submap: Submap, depth: number) {
        let [r0, r1, c0, c1] = [submap.size, 0, submap.size, 0]
        submap.known.forEach((known, k) => {
            if (!known) return
            const r = Math.floor(k / submap.size)
            const c = k % submap.size
            r0 = Math.min(r0, r)
            r1 = Math.max(r1, r + 1)
            c0 = Math.min(c0, c)
            c1 = Math.max(c1, c + 1)
        })
        const base: Level = {row0: r0, col0: c0, height: r1 - r0, width: c1 - c0, values: new Float64Array((r1 - r0) * (c1 - c0))}
        for (let k = 0; k < base.values.length; k++) base.values[k] = submap.at(r0 + Math.floor(k / base.width), c0 + k % base.width)
        this.levels = [base]
        for (let h = 0; h < depth; h++) {
            const w = 1 << h
            const below = this.levels[h]
            const height = below.height + w
            const width = below.width + w
            const values = new Float64Array(height * width)
            for (let r = 0; r < height; r++) {
                for (let c = 0; c < width; c++) {
                    values[r * width + c] = Math.max(valueAt(below, r - w, c - w), valueAt(below, r - w, c),
                        valueAt(below, r, c - w), valueAt(below, r, c))
                }
            }
            this.levels.push({row0: below.row0 - w, col0: below.col0 - w, height, width, values})
        }
    }

    get depth(): number {
        return this.levels.length - 1
    }

    // 끝점을 (di, dj) 셀만큼 옮겼을 때 level h의 합.
    score(h: number, cells: Cell[], di: number, dj: number): number {
        const level = this.levels[h]
        let total = 0.0
        for (const [row, col] of cells) total += valueAt(level, row + di - level.row0, col + dj - level.col0)
        return total
    }
}

export interface Match {
    pose: Pose;
    score: number;       // 끝점이 놓인 셀의 확률 평균
    evaluations: number; // 계산한 점수와 bound의 수
    candidates: number;  // 탐색 범위에 든 후보의 수
}

export interface SearchNode {
    bound: number;
    h: number;
    a: number;         // 회전의 번호
    i: number;         // 행 방향 이동
    j: number;         // 열 방향 이동
    expanded: boolean; // 자식을 계산했거나, h = 0에서 가장 좋은 후보를 바꾸었다
}
type NewNode = Omit<SearchNode, "bound" | "expanded">

// 가장 먼 끝점이 셀 하나만큼 움직이는 회전.
const angleStep = (scan: Point[], resolution: number): number => {
    const far = scan.reduce((most, [x, y]) => Math.max(most, x * x + y * y), 0.0)
    return Math.acos(1.0 - resolution * resolution / (2.0 * far))
}

// 점수가 가장 큰 후보. minScore를 넘는 후보가 없으면 null이다. bound가 큰 자식부터 depth-first로 탐색한다.
// visited를 주면 bound를 계산한 노드를 모두 거기에 담는다.
export function search(submap: Submap, pyramid: ScorePyramid, scan: Point[], guess: Pose,
                       window: {xy: number; theta: number}, minScore: number, visited?: SearchNode[]): Match | null {
    const step = angleStep(scan, submap.resolution)
    const turns = Math.ceil(window.theta / step)
    const reach = Math.ceil(window.xy / submap.resolution)
    const poses: Pose[] = Array.from({length: 2 * turns + 1}, (_, k) => [guess[0], guess[1], guess[2] + (k - turns) * step])
    const cells = poses.map((pose) => scan.map((z) => submap.cellOf(robotToWorld(z, pose))))

    let evaluations = 0
    let best = minScore * scan.length
    let found: SearchNode | null = null
    const stack: SearchNode[] = []
    const push = (nodes: NewNode[]) => {
        evaluations += nodes.length
        const scored = nodes.map((n) => ({...n, bound: pyramid.score(n.h, cells[n.a], n.i, n.j), expanded: false}))
        // 노드가 수만 개일 수 있어 spread로 넘기면 인자 수의 한계를 넘는다.
        if (visited) for (const node of scored) visited.push(node)
        // 가장 유망한 노드가 맨 위에 온다.
        for (const node of scored.sort((p, q) => q.bound - p.bound).reverse()) stack.push(node)
    }

    const root = 1 << pyramid.depth
    const roots: NewNode[] = []
    for (let a = 0; a < poses.length; a++) {
        for (let i = -reach; i <= reach; i += root) {
            for (let j = -reach; j <= reach; j += root) roots.push({h: pyramid.depth, a, i, j})
        }
    }
    push(roots)
    for (let node = stack.pop(); node; node = stack.pop()) {
        if (node.bound <= best) continue
        node.expanded = true
        if (node.h === 0) {
            best = node.bound
            found = node
            continue
        }
        const {h, a, i, j} = node
        const half = 1 << (h - 1)
        push([[0, 0], [0, half], [half, 0], [half, half]]
            .filter(([di, dj]) => i + di <= reach && j + dj <= reach)
            .map(([di, dj]) => ({h: h - 1, a, i: i + di, j: j + dj})))
    }
    if (!found) return null
    // 행이 하나 커지면 y는 셀 하나만큼 작아진다.
    const side = 2 * reach + 1
    return {
        pose: [guess[0] + found.j * submap.resolution, guess[1] - found.i * submap.resolution, poses[found.a][2]],
        score: best / scan.length, evaluations, candidates: poses.length * side * side,
    }
}
