// python/slam/graph_based/variable_ordering.py에서 그래프만 다루는 부분의 미러. 변수를 소거할 때 0이 아닌 블록이
// 어디에 생기는지, 연산이 몇 번 필요한지, 어떤 순서가 좋은지를 숫자 없이 따진다. 변수 하나를 없애면 그 변수와 이어져
// 있던 변수들이 모두 서로 이어진다. 값이 우연히 상쇄되는 경우는 무시한다.
export type Pair = [number, number]

export interface Elimination {
    fill: Pair[]            // 소거하면서 새로 생긴 연결 (i < j)
    columns: Pair[]         // Cholesky factor의 off-diagonal 블록 (나중에 소거되는 변수, 소거한 변수)
}

export interface Cost {
    nnz: number             // triangular factor의 스칼라 원소 수
    operations: number      // Cholesky의 덧셈, 곱셈, 나눗셈, 제곱근
}

type Neighbors = Map<number, Set<number>>

function neighborsOf(links: Pair[]): Neighbors {
    const near: Neighbors = new Map()
    const join = (i: number, j: number) => near.set(i, (near.get(i) ?? new Set()).add(j))
    for (const [i, j] of links) {
        join(i, j)
        join(j, i)
    }
    return near
}

// v를 그래프에서 빼고 그 이웃을 모두 잇는다. 이웃과 새로 생긴 연결을 돌려준다.
function remove(near: Neighbors, v: number): {rest: number[]; fill: Pair[]} {
    const rest = [...near.get(v) ?? []].sort((a, b) => a - b)
    const fill: Pair[] = []
    rest.forEach((u, k) => {
        const mine = near.get(u)!
        mine.delete(v)
        for (const w of rest.slice(k + 1)) {
            if (mine.has(w)) continue
            mine.add(w)
            near.get(w)!.add(u)
            fill.push([u, w])
        }
    })
    near.delete(v)
    return {rest, fill}
}

// order에 있는 변수를 차례로 소거한다. 일부만 적으면 나머지는 남는다.
export function eliminate(links: Pair[], order: number[]): Elimination {
    const near = neighborsOf(links)
    const out: Elimination = {fill: [], columns: []}
    for (const v of order) {
        const {rest, fill} = remove(near, v)
        for (const u of rest) out.columns.push([u, v])
        out.fill.push(...fill)
    }
    return out
}

// diagonal까지 원소가 k개인 스칼라 열에는 연산이 k²번 필요하다.
export function costOf({columns}: Elimination, order: number[], dims: number[]): Cost {
    const below = dims.map(() => 0)
    for (const [u, v] of columns) below[v] += dims[u]
    const out: Cost = {nnz: 0, operations: 0}
    for (const v of order) {
        for (let c = 0; c < dims[v]; c++) {
            const k = dims[v] - c + below[v]
            out.nnz += k
            out.operations += k * k
        }
    }
    return out
}

// 남은 이웃이 가장 적은 변수부터 소거한다. 같으면 번호가 작은 것이 먼저다.
export function minimumDegree(count: number, links: Pair[]): number[] {
    const near = neighborsOf(links)
    const left = Array.from({length: count}, (_, k) => k)
    const degree = (v: number) => near.get(v)?.size ?? 0
    const order: number[] = []
    while (left.length > 0) {
        const v = left.reduce((best, u) => (degree(u) < degree(best) ? u : best))
        left.splice(left.indexOf(v), 1)
        order.push(v)
        remove(near, v)
    }
    return order
}

// separator로 그래프를 둘로 나누고, 두 부분을 먼저, separator를 마지막에 소거한다. 변수의 위치로 나눌 곳을 정한다.
export function nestedDissection(links: Pair[], positions: Array<[number, number]>): number[] {
    const near = neighborsOf(links)
    const split = (part: number[]): number[] => {
        if (part.length < 4) return part
        const sorted = [0, 1].map((axis) => part.map((v) => positions[v][axis]).sort((a, b) => a - b))
        const [spanX, spanY] = sorted.map((s) => s[s.length - 1] - s[0])
        for (const axis of spanX >= spanY ? [0, 1] : [1, 0]) {
            const cut = sorted[axis][Math.floor(part.length / 2)]
            const low = part.filter((v) => positions[v][axis] < cut)
            if (low.length === 0) continue
            const high = part.filter((v) => positions[v][axis] >= cut)
            const separator = high.filter((v) => low.some((u) => near.get(v)?.has(u)))
            const rest = high.filter((v) => !separator.includes(v))
            return [...split(low), ...split(rest), ...separator]
        }
        return part
    }
    return split(positions.map((_, k) => k))
}
