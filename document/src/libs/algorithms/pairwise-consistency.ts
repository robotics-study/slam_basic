// python/slam/graph_based/pairwise_consistency.py의 미러 — pairwise consistent measurement set maximization
// (Mangelson et al., ICRA 2018). 두 loop closure와 그 사이의 odometry가 만드는 고리가 covariance 안에서 닫히면 서로
// 일관된 것으로 보고, 모든 쌍이 일관된 가장 큰 집합(maximum clique)을 최적화 전에 고른다.
import {poseCompose, poseMinus} from "../geometry"
import {cholesky, Matrix, solveLower, zeros} from "../leastSquares"
import {Pose, Twist} from "../trace/types"

export interface Loop {
    i: number;
    j: number;
    d: Twist;   // 노드 i의 프레임에서 측정한 노드 j의 pose
}

interface Relative {
    mean: Pose;
    covariance: Matrix;
}

const ORIGIN: Pose = [0.0, 0.0, 0.0]

// J C Jᵀ
function propagate(jacobian: Matrix, covariance: Matrix): Matrix {
    const jc = zeros(3, 3)
    const out = zeros(3, 3)
    for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
            let s = 0.0
            for (let k = 0; k < 3; k++) s += jacobian[r][k] * covariance[k][c]
            jc[r][c] = s
        }
    }
    for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
            let s = 0.0
            for (let k = 0; k < 3; k++) s += jc[r][k] * jacobian[c][k]
            out[r][c] = s
        }
    }
    return out
}

// 독립인 두 relative pose의 합성과 1차 근사 covariance (Smith, Self & Cheeseman, 1990).
function compound(a: Relative, b: Relative): Relative {
    const c = Math.cos(a.mean[2])
    const s = Math.sin(a.mean[2])
    const [dx, dy] = b.mean
    const left = propagate([[1.0, 0.0, -s * dx - c * dy], [0.0, 1.0, c * dx - s * dy], [0.0, 0.0, 1.0]], a.covariance)
    const right = propagate([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], b.covariance)
    return {mean: poseCompose(a.mean, b.mean), covariance: left.map((row, r) => row.map((v, k) => v + right[r][k]))}
}

function inverse(a: Relative): Relative {
    const c = Math.cos(a.mean[2])
    const s = Math.sin(a.mean[2])
    const d = poseMinus(a.mean, ORIGIN)
    return {mean: d, covariance: propagate([[-c, -s, d[1]], [s, -c, -d[0]], [0.0, 0.0, -1.0]], a.covariance)}
}

// 두 노드 사이의 odometry 합성. 시작 노드마다 한 번만 전파한다.
export class Odometry {
    private readonly steps: Relative[]
    private readonly from = new Map<number, Relative[]>()

    constructor(steps: Twist[], covariance: Matrix) {
        this.steps = steps.map((mean) => ({mean, covariance}))
    }

    between(i: number, j: number): Relative {
        if (i > j) return inverse(this.between(j, i))
        let reached = this.from.get(i)
        if (!reached) {
            reached = [{mean: ORIGIN, covariance: zeros(3, 3)}]
            this.from.set(i, reached)
        }
        while (reached.length <= j - i) reached.push(compound(reached[reached.length - 1], this.steps[i + reached.length - 1]))
        return reached[j - i]
    }
}

// ⊖z_a ⊕ x(a.i, b.i) ⊕ z_b ⊕ x(b.j, a.j)의 제곱 Mahalanobis norm. 옳은 측정이면 자유도 3인 chi-square 분포를 따른다.
export function loopError(a: Loop, b: Loop, odometry: Odometry, covariance: Matrix): number {
    const za: Relative = {mean: poseCompose(ORIGIN, a.d), covariance}
    const zb: Relative = {mean: poseCompose(ORIGIN, b.d), covariance}
    let around = compound(inverse(za), odometry.between(a.i, b.i))
    around = compound(compound(around, zb), odometry.between(b.j, a.j))
    const low = cholesky(around.covariance)
    if (!low) return Infinity
    let s = 0.0
    for (const v of solveLower(low, around.mean)) s += v * v
    return s
}

// 서로 모두 이어진 가장 큰 꼭짓점 집합. 후보를 greedy coloring한 색의 수로 한계를 잡는 branch and bound다
// (Tomita & Seki, 2003). 같은 색끼리는 이어져 있지 않다.
export function maximumClique(adjacent: boolean[][]): number[] {
    let best: number[] = []
    const colored = (candidates: number[]): Array<[number, number]> => {
        const out: Array<[number, number]> = []
        let rest = candidates
        for (let color = 1; rest.length > 0; color++) {
            const members: number[] = []
            const later: number[] = []
            for (const v of rest) (members.some((u) => adjacent[v][u]) ? later : members).push(v)
            for (const v of members) out.push([v, color])
            rest = later
        }
        return out
    }
    const expand = (clique: number[], candidates: number[]): void => {
        if (clique.length > best.length) best = clique
        let remaining = candidates
        for (const [v, color] of colored(candidates).reverse()) {
            if (clique.length + color <= best.length) return
            remaining = remaining.filter((u) => u !== v)
            expand([...clique, v], remaining.filter((u) => adjacent[v][u]))
        }
    }
    expand([], adjacent.map((_, v) => v))
    return [...best].sort((a, b) => a - b)
}

// 모든 쌍이 일관된 가장 큰 loop closure 집합의 번호.
export function consistentSet(loops: Loop[], odometry: Odometry, covariance: Matrix, threshold: number): number[] {
    const adjacent = loops.map(() => loops.map(() => false))
    for (let a = 0; a < loops.length; a++) {
        for (let b = a + 1; b < loops.length; b++) {
            adjacent[a][b] = adjacent[b][a] = loopError(loops[a], loops[b], odometry, covariance) <= threshold
        }
    }
    return maximumClique(adjacent)
}
