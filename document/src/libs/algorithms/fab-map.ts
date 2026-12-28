// python/slam/place_recognition/fab_map.py의 미러 — 두 영상이 같은 장소일 확률 (FAB-MAP, Cummins & Newman, IJRR 2008).
// 한 물체에 속한 word는 함께 나타나므로 독립인 증거가 아니다. 그 joint distribution을 mutual information의 합이 가장 큰
// tree로 근사한다 (Chow & Liu 1968). 지도에 없는 장소는 학습 영상들이 대표한다. 영상 하나를 장소 하나로 본다.

// mutual information의 차이가 이보다 작으면 반올림 오차 안에서 같은 값이다.
const TIE = 1e-12
// 아직 아무것도 보지 못한 장소에 word가 있을 확률의 하한.
const RARE = 1e-3

// p(z₁ … zₙ) = ∏ p(z_q | z_parent(q)). root의 parent는 −1이다.
export interface DependenceTree {
    parent: number[]
    marginal: number[]                  // p(z_q = 1)
    given: Array<[number, number]>      // p(z_q = 1 | z_parent = 0), p(z_q = 1 | z_parent = 1)
}

// binary 변수 두 개의 mutual information (nat). 네 조합의 횟수에서 구한다.
export function mutualInformation(n11: number, n10: number, n01: number, n00: number): number {
    const n = n11 + n10 + n01 + n00
    const terms: Array<[number, number, number]> =
        [[n11, n11 + n10, n11 + n01], [n10, n11 + n10, n10 + n00], [n01, n01 + n00, n11 + n01], [n00, n01 + n00, n10 + n00]]
    return terms.reduce((sum, [joint, a, b]) => joint > 0 ? sum + joint / n * Math.log(joint * n / (a * b)) : sum, 0.0)
}

// 두 word가 함께 있는 영상의 수(대각선은 그 word가 있는 영상의 수)와, 성공과 실패를 하나씩 더해 0과 1을 피한 marginal.
function count(images: number[][], size: number): {both: number[][]; marginal: number[]} {
    const both = Array.from({length: size}, () => new Array<number>(size).fill(0))
    for (const words of images) {
        const seen = [...new Set(words)]
        for (const a of seen) for (const b of seen) both[a][b]++
    }
    return {both, marginal: both.map((row, q) => (row[q] + 1.0) / (images.length + 2.0))}
}

// 의존성이 하나도 없는 모델 (naive Bayes). 비교에 쓴다.
export function independentWords(images: number[][], size: number): DependenceTree {
    const {marginal} = count(images, size)
    return {parent: marginal.map(() => -1), marginal, given: marginal.map((m) => [m, m])}
}

// mutual information의 maximum spanning tree. word 0에서 자란다 (Prim). 조건부 확률은 관측한 빈도이고 marginal을 관측
// 하나로 더한다.
export function chowLiu(images: number[][], size: number): DependenceTree {
    const n = images.length
    const {both, marginal} = count(images, size)
    const information = (a: number, b: number) => {
        const n11 = both[a][b]
        const n10 = both[a][a] - n11, n01 = both[b][b] - n11
        return mutualInformation(n11, n10, n01, n - n11 - n10 - n01)
    }
    const parent = new Array<number>(size).fill(-1)
    const link = marginal.map((_, q) => information(q, 0))
    const nearest = new Array<number>(size).fill(0)
    let outside = Array.from({length: size - 1}, (_, k) => k + 1)
    while (outside.length > 0) {
        const chosen = outside.reduce((best, q) => link[q] > link[best] + TIE ? q : best, outside[0])
        parent[chosen] = nearest[chosen]
        outside = outside.filter((q) => q !== chosen)
        for (const q of outside) {
            const value = information(q, chosen)
            if (value > link[q] + TIE) [link[q], nearest[q]] = [value, chosen]
        }
    }
    const given = parent.map((p, q): [number, number] => {
        const m = marginal[q]
        if (p < 0) return [m, m]
        const together = both[q][p]
        return [(both[q][q] - together + m) / (n - both[p][p] + 1.0), (together + m) / (both[p][p] + 1.0)]
    })
    return {parent, marginal, given}
}

// 장소에 있는 word가 영상에 나타나는 확률.
export interface Detector {
    seen: number        // p(z = 1 | e = 1)
    false: number       // p(z = 1 | e = 0)
}

export const DETECTOR: Detector = {seen: 0.8, false: 0.07}

// p(z_q = z | z_parent, L). 장소 L의 영상에서는 z_q = zPlace였다. word가 그 장소에 있는지(e_q)에 대해 더하며, z_q가 주어지면
// e_q와 z_parent가 독립이라고 본다.
export function wordLikelihood(z: number, zParent: number, zPlace: number, marginal: number,
                               given: [number, number], detector: Detector): number {
    const prior = (marginal - detector.false) / (detector.seen - detector.false)
    const exists = Math.min(1.0 - RARE, Math.max(RARE, prior))
    const hit = zPlace ? detector.seen : 1.0 - detector.seen
    const miss = zPlace ? detector.false : 1.0 - detector.false
    const here = hit * exists / (hit * exists + miss * (1.0 - exists))
    const conditional = given[zParent]
    const term = (pZ1: number, pE: number) => {
        const yes = pZ1 * conditional / marginal
        const no = (1.0 - pZ1) * (1.0 - conditional) / (1.0 - marginal)
        return pE * (z ? yes : no) / (yes + no)
    }
    return term(detector.seen, here) + term(detector.false, 1.0 - here)
}

// 영상의 순서로 장소를 더한다. posterior는 앞의 count개 장소와 지도에 없는 장소를 영상 하나와 비교한다.
export class FabMap {
    // log p(z_q | z_parent, z_place). 번호는 4 z + 2 z_parent + z_place다.
    private readonly table: number[][]
    private readonly elsewhere: Uint8Array[]
    private readonly places: Uint8Array[] = []

    constructor(private readonly tree: DependenceTree, training: number[][], detector: Detector = DETECTOR,
                private readonly pNew = 0.9) {
        this.table = tree.marginal.map((m, q) => Array.from({length: 8},
            (_, k) => Math.log(wordLikelihood(k >> 2, (k >> 1) & 1, k & 1, m, tree.given[q], detector))))
        this.elsewhere = training.map((words) => this.occurrence(words))
    }

    private occurrence(words: number[]): Uint8Array {
        const out = new Uint8Array(this.tree.parent.length)
        for (const w of words) out[w] = 1
        return out
    }

    add(words: number[]): void {
        this.places.push(this.occurrence(words))
    }

    private logLikelihood(z: Uint8Array, place: Uint8Array): number {
        let out = 0.0
        this.tree.parent.forEach((p, q) => { out += this.table[q][4 * z[q] + 2 * (p >= 0 ? z[p] : 0) + place[q]] })
        return out
    }

    // prior는 새 장소에 pNew, 나머지 장소에 균일하게 나눈 값이다.
    posterior(words: number[], count: number): {places: number[]; fresh: number} {
        if (count === 0) return {places: [], fresh: 1.0}
        const z = this.occurrence(words)
        const old = this.places.slice(0, count).map((place) => this.logLikelihood(z, place))
        const fresh = this.elsewhere.map((place) => this.logLikelihood(z, place))
        const largest = Math.max(...old, ...fresh)
        const average = fresh.reduce((sum, x) => sum + Math.exp(x - largest), 0.0) / fresh.length
        const weights = old.map((x) => Math.exp(x - largest) * (1.0 - this.pNew) / count)
        const total = weights.reduce((sum, w) => sum + w, average * this.pNew)
        return {places: weights.map((w) => w / total), fresh: average * this.pNew / total}
    }
}

// 가장 그럴듯한 장소와, 거기서 near장 안에 있는 장소들의 확률의 합. 이웃한 영상은 같은 곳을 보여 주어 확률을 나누어 갖는다.
// 장소가 없으면 [−1, 0]이다.
export function strongestNeighborhood(probabilities: number[], near = 3): [number, number] {
    if (probabilities.length === 0) return [-1, 0.0]
    const best = probabilities.indexOf(Math.max(...probabilities))
    return [best, probabilities.slice(Math.max(0, best - near), best + near + 1).reduce((sum, p) => sum + p, 0.0)]
}
