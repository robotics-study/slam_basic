// python/slam/core/bag_of_words.py의 미러 — 영상을 visual word의 sparse vector로 나타내는 bag of words. vocabulary tree
// (Nistér & Stewénius, CVPR 2006)가 descriptor를 word로 바꾸고, inverted index가 저장한 모든 영상과의 점수를 한 번에 구한다.
import {DESCRIPTOR_BITS, DescriptorWords, hamming} from "./points"
import {Rng} from "./rng"

// 대부분 이보다 적은 반복에서 median이 멈춘다. 상한이 있어야 학습 시간이 descriptor 수에 비례한다.
const MAX_ROUNDS = 12

// [word, weight]의 목록. word의 오름차순이고 weight는 양수이며 합이 1이다.
export type BowVector = Array<[number, number]>

export interface VocabularyNode {
    center: DescriptorWords
    children: number[]      // node 번호. word이면 비어 있다
    word: number            // 안쪽 node이면 −1
}

function closest(x: DescriptorWords, centers: DescriptorWords[]): number {
    let best = 0, distance = DESCRIPTOR_BITS + 1
    centers.forEach((c, i) => {
        const h = hamming(x, c)
        if (h < distance) [best, distance] = [i, h]
    })
    return best
}

export class Vocabulary {
    // nodes[0]은 root이고 그 center는 쓰지 않는다. size는 word의 수다.
    constructor(readonly nodes: VocabularyNode[], readonly size: number) {}

    // 첫 단계부터 word까지 지나는 node. node마다 가장 가까운 자식으로 내려가고, 거리가 같으면 먼저 나온 자식을 고른다.
    path(descriptor: DescriptorWords): number[] {
        const out: number[] = []
        let children = this.nodes[0].children
        while (children.length > 0) {
            const next = children[closest(descriptor, children.map((c) => this.nodes[c].center))]
            out.push(next)
            children = this.nodes[next].children
        }
        return out
    }

    word(descriptor: DescriptorWords): number {
        return this.nodes[this.path(descriptor).at(-1) ?? 0].word
    }

    words(descriptors: DescriptorWords[]): number[] {
        return descriptors.map((d) => this.word(d))
    }
}

// k-means++ (Arthur & Vassilvitskii, SODA 2007). 다음 center는 가장 가까운 center까지 거리의 제곱에 비례하는 확률로 뽑는다.
// 서로 다른 descriptor가 k개보다 적으면 center도 그만큼 적다.
function seeds(items: DescriptorWords[], k: number, rng: Rng): DescriptorWords[] {
    const centers = [items[rng.below(items.length)]]
    let gap = items.map((x) => hamming(x, centers[0]))
    while (centers.length < k) {
        const total = gap.reduce((sum, g) => sum + g * g, 0)
        if (total === 0) break
        const target = rng.uniform01() * total
        let reached = 0, chosen = 0
        for (let i = 0; i < items.length; i++) {
            reached += gap[i] * gap[i]
            if (gap[i] > 0) chosen = i
            if (reached > target) break
        }
        const added = items[chosen]
        centers.push(added)
        gap = gap.map((g, i) => Math.min(g, hamming(items[i], added)))
    }
    return centers
}

// 묶음 안의 거리의 합이 가장 작은 비트열. 비트마다 다수인 값이고, 0과 1이 같은 수이면 0이다.
function median(items: DescriptorWords[]): DescriptorWords {
    return Array.from({length: DESCRIPTOR_BITS / 32}, (_, w) => {
        let word = 0
        for (let bit = 0; bit < 32; bit++) {
            let ones = 0
            for (const x of items) ones += (x[w] >>> bit) & 1
            if (2 * ones > items.length) word |= 1 << bit
        }
        return word >>> 0
    })
}

// center와 그 center에 속한 descriptor. 빈 묶음은 뺀다.
function cluster(items: DescriptorWords[], k: number, rng: Rng): Array<{center: DescriptorWords; inside: DescriptorWords[]}> {
    let centers = seeds(items, k, rng)
    let member = items.map((x) => closest(x, centers))
    for (let round = 0; round < MAX_ROUNDS; round++) {
        centers = centers.map((center, c) => {
            const inside = items.filter((_, i) => member[i] === c)
            return inside.length > 0 ? median(inside) : center
        })
        const again = items.map((x) => closest(x, centers))
        const same = again.every((m, i) => m === member[i])
        member = again
        if (same) break
    }
    return centers.map((center, c) => ({center, inside: items.filter((_, i) => member[i] === c)}))
        .filter(({inside}) => inside.length > 0)
}

// word가 많아야 branching^depth개인 tree. descriptor가 모두 같은 node는 더 나누지 않는다. node와 word의 번호는 깊이 우선 순서다.
export function trainVocabulary(descriptors: DescriptorWords[], branching: number, depth: number, rng: Rng): Vocabulary {
    if (branching < 2 || depth < 1 || descriptors.length === 0) {
        throw new Error("vocabulary: branching >= 2, depth >= 1 and descriptors required")
    }
    const nodes: VocabularyNode[] = []
    let size = 0
    const grow = (center: DescriptorWords, items: DescriptorWords[], level: number): number => {
        const at = nodes.length
        const node: VocabularyNode = {center, children: [], word: -1}
        nodes.push(node)
        if (level === depth || items.every((x) => x.every((w, k) => w === items[0][k]))) node.word = size++
        else node.children = cluster(items, branching, rng).map((c) => grow(c.center, c.inside, level + 1))
        return at
    }
    grow(new Array<number>(DESCRIPTOR_BITS / 32).fill(0), descriptors, 0)
    return new Vocabulary(nodes, size)
}

// word마다 ln(N / n). n은 N장 가운데 그 word가 있는 영상의 수다. 어느 영상에도 없는 word는 빈도를 모르므로 0이다.
export function idf(images: number[][], size: number): number[] {
    const counts = new Array<number>(size).fill(0)
    for (const words of images) for (const w of new Set(words)) counts[w]++
    return counts.map((n) => n > 0 ? Math.log(images.length / n) : 0.0)
}

// word마다 나온 횟수에 idf를 곱하고 합으로 나눈 것. weight가 0인 word는 뺀다.
export function bowVector(words: number[], weights: number[]): BowVector {
    const counts = new Map<number, number>()
    for (const w of words) counts.set(w, (counts.get(w) ?? 0) + 1)
    const raw = [...counts].sort(([a], [b]) => a - b)
        .flatMap(([w, n]): BowVector => weights[w] > 0.0 ? [[w, n * weights[w]]] : [])
    const total = raw.reduce((sum, [, x]) => sum + x, 0.0)
    return raw.map(([w, x]) => [w, x / total])
}

// 1 − |a − b|₁ / 2. 두 영상에 모두 있는 word에서 작은 쪽 weight를 더한 것과 같다.
export function similarity(a: BowVector, b: BowVector): number {
    const other = new Map(b)
    let total = 0.0
    for (const [w, x] of a) {
        const y = other.get(w)
        if (y !== undefined) total += Math.min(x, y)
    }
    return total
}

// word마다 그 word가 있는 영상과 거기서의 weight.
export class InvertedIndex {
    private readonly postings: Array<Array<[number, number]>>
    private stored = 0

    constructor(size: number) {
        this.postings = Array.from({length: size}, () => [])
    }

    get images(): number {
        return this.stored
    }

    // 영상을 저장하고 그 번호를 돌려준다.
    add(vector: BowVector): number {
        for (const [w, x] of vector) this.postings[w].push([this.stored, x])
        return this.stored++
    }

    // 저장한 모든 영상과의 similarity. 같은 word가 있는 영상만 건드린다.
    scores(vector: BowVector): number[] {
        const out = new Array<number>(this.stored).fill(0.0)
        for (const [w, x] of vector) for (const [image, y] of this.postings[w]) out[image] += Math.min(x, y)
        return out
    }

    // scores가 읽는 항목의 수.
    visited(vector: BowVector): number {
        return vector.reduce((n, [w]) => n + this.postings[w].length, 0)
    }
}
