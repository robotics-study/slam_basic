// python/slam/visual_slam/orb_slam.py의 미러 — 주어진 feature로 하는 ORB-SLAM의 세 작업(Mur-Artal, Montiel & Tardós, T-RO 31(5),
// 2015. stereo는 Mur-Artal & Tardós, T-RO 33(5), 2017)을 차례로 실행한다. tracking은 등속도로 예측한 픽셀 둘레에서 local map의 점을
// 찾아 pose를 구한다. local mapping은 점을 더하고, 확인하는 keyframe이 적은 점을 없애고, 점을 공유하는 keyframe을 보정한다. loop
// closing은 bag of words로 후보를 고르고, 두 점 집합 사이의 similarity transform으로 검증한 뒤 essential graph에 오차를 나눈다.
import {BowVector, bowVector, InvertedIndex, similarity, trainVocabulary, Vocabulary} from "../bagOfWords"
import {diagonal} from "../factors"
import {poseMinus} from "../geometry"
import {GridMap} from "../grid"
import {optimize} from "../leastSquares"
import {nearest} from "../matching"
import {drawDescriptor} from "../points"
import {ransac} from "../ransac"
import {predictPixel} from "../reprojection"
import {Rng} from "../rng"
import {actInverse} from "../se3"
import {
    actSimilarity, alignPoints, composeSimilarity, fromPose, inverseSimilarity, relativeSimilarityResidual, rigid, Similarity3,
    SIMILARITY_DOF, similarityVariable, toSimilarity,
} from "../similarity"
import {ScenarioJson} from "../trace/load"
import {Pose3, TraceEvent, Vec3} from "../trace/types"
import {firstSeen, Located, Matches, Params, Seen, VisualEstimator} from "../visualMap"
import {runVisual} from "../visualRun"

// 새 점을 봐야 하는 keyframe의 수와, 이를 검사하기까지 지나는 keyframe의 수(논문의 값).
const MIN_VIEWS = 3
const TRIAL_KEYFRAMES = 2
// similarity transform을 정하는 점 쌍의 수.
const SAMPLE = 3

// keyframe newest가 earlier 근처를 다시 보았다. corrected는 지도의 earlier 쪽에서 본 newest의 카메라이고, s는 newest 쪽 지도가 거기서
// 갖는 scale이다.
export interface Loop {
    earlier: number;
    newest: number;
    corrected: Similarity3;
    pairs: Array<[number, number]>;     // [newest 쪽의 점, earlier 쪽의 점]
}

// Σ|target − s source|²을 최소로 하는 s.
function ratio(target: Vec3[], source: Vec3[]): number {
    let above = 0.0, below = 0.0
    target.forEach((a, i) => {
        const b = source[i]
        above += a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
        below += b[0] * b[0] + b[1] * b[1] + b[2] * b[2]
    })
    return above / below
}

export class OrbSlam extends VisualEstimator {
    readonly loops: Loop[] = []
    readonly parents: number[] = []                     // spanning tree에서 keyframe마다의 부모, 뿌리는 −1
    private readonly born = new Map<number, number>()   // 점을 만든 keyframe
    private readonly bows: BowVector[] = []
    private readonly vocabulary: Vocabulary | null = null
    private readonly index = new InvertedIndex(0)
    private readonly radius: number
    private readonly shared: number
    private readonly strong: number
    private readonly local: number
    private readonly maxCandidates: number
    private readonly full: boolean

    constructor(params: Params, bodyCamera: Pose3) {
        super(params, bodyCamera)
        const n = (key: string) => Number(params[key])
        this.radius = n("search_radius")
        this.shared = n("covisibility_min")
        this.strong = n("essential_min")
        this.local = n("local_keyframes")
        this.maxCandidates = n("loop_candidates")
        this.full = params["full_adjustment"] === true
        if (params["loop_closing"] !== true) return
        // 시뮬레이터의 descriptor는 무작위 비트이고 여기서도 그렇다. vocabulary는 영상을 보기 전에 훈련하므로 시나리오의 seed를 쓰지 않는다.
        const rng = new Rng(n("vocabulary_seed"))
        const drawn = Array.from({length: n("vocabulary_descriptors")}, () => drawDescriptor(rng))
        this.vocabulary = trainVocabulary(drawn, n("vocabulary_branching"), n("vocabulary_depth"), rng)
        this.index = new InvertedIndex(this.vocabulary.size)
    }

    // --- covisibility graph ---

    // k와 점을 least개 이상 공유하는 keyframe의 [공유하는 점의 수, keyframe]. 많은 것부터.
    covisible(k: number, least: number): Array<[number, number]> {
        const counts = new Map<number, number>()
        for (const p of this.map.keyframes[k].points) {
            if (p < 0) continue
            for (const other of this.map.point(p).seen.keys()) if (other !== k) counts.set(other, (counts.get(other) ?? 0) + 1)
        }
        return [...counts].filter(([, n]) => n >= least).map(([i, n]): [number, number] => [n, i])
            .sort((a, b) => b[0] - a[0] || a[1] - b[1])
    }

    // k와, k와 점을 가장 많이 공유하는 keyframe. 오름차순.
    neighborhood(k: number): number[] {
        return [k, ...this.covisible(k, this.shared).slice(0, this.local).map(([, i]) => i)].sort((a, b) => a - b)
    }

    // k의 neighborhood와 그 keyframe들의 neighborhood(논문의 K1과 K2). 오름차순.
    localMap(k: number): number[] {
        return [...new Set(this.neighborhood(k).flatMap((i) => this.neighborhood(i)))].sort((a, b) => a - b)
    }

    // --- tracking ---

    protected track(features: Seen[], predicted: Pose3): Located | null {
        const ids = this.map.pointsOf(this.localMap(this.map.keyframes.length - 1))
        // 논문은 예측한 pose를 모든 match로 바로 보정한다. match가 서른 개쯤이면 틀린 몇 개가 해를 끌고 가므로 먼저 RANSAC으로 없앤다.
        return this.map.locateFrom(features, this.search(predicted, features, ids), this.rng)
            ?? this.map.locate(features, ids, this.rng)
    }

    // 점마다, 예측한 픽셀에서 search radius 안에 있는 feature 가운데 descriptor가 가장 닮은 것. feature는 가장 닮은 점 하나만 갖는다.
    private search(pose: Pose3, features: Seen[], ids: number[]): Matches {
        const s = this.settings, best = new Map<number, [number, number]>()
        for (const p of ids) {
            const point = this.map.point(p), x = actInverse(pose, point.position)
            if (!(x[2] > 0.0)) continue
            const [u, v] = predictPixel(s.camera, x, false)
            const near = features.flatMap((f, i) =>
                (f.u - u) * (f.u - u) + (f.v - v) * (f.v - v) <= this.radius * this.radius ? [i] : [])
            for (const m of nearest([point.words], near.map((i) => features[i].words))) {
                const f = near[m.train]
                if (m.distance > s.maxHamming || !(m.distance < s.matchRatio * m.second)) continue
                const held = best.get(f)
                if (!held || m.distance < held[0]) best.set(f, [m.distance, p])
            }
        }
        return [...best].sort(([a], [b]) => a - b).map(([f, [, p]]) => [f, p])
    }

    // --- local mapping ---

    protected grow(k: number): void {
        this.join(k)
        const near = this.neighborhood(k).filter((i) => i !== k)
        this.map.associate(k, this.map.pointsOf(this.localMap(k).filter((i) => i !== k)))
        if (this.settings.stereo) this.map.addStereoPoints(k)
        for (const other of near) this.map.triangulatePair(other, k)
        for (const p of this.map.points.keys()) if (!this.born.has(p)) this.born.set(p, k)
        this.cull(k)
        this.map.adjust(this.neighborhood(k))
        if (this.vocabulary) this.close(k, this.vocabulary)
    }

    // k까지의 keyframe을, 점을 가장 많이 공유하는 앞선 keyframe에 잇는다.
    private join(k: number): void {
        for (let i = this.parents.length; i <= k; i++) {
            const earlier = this.covisible(i, 1).find(([, j]) => j < i)
            this.parents.push(earlier ? earlier[1] : i - 1)
        }
    }

    private cull(k: number): void {
        for (const [p, born] of [...this.born]) {
            if (born + TRIAL_KEYFRAMES > k) continue
            const point = this.map.points.get(p)
            if (point && point.seen.size < MIN_VIEWS) this.map.remove(p)
            this.born.delete(p)
        }
    }

    // --- loop closing ---

    private close(k: number, vocabulary: Vocabulary): void {
        for (let i = this.bows.length; i <= k; i++) {
            const words = vocabulary.words(this.map.keyframes[i].features.map((f) => f.words))
            // 무작위로 훈련한 vocabulary에서는 word의 빈도를 알 수 없다.
            this.bows.push(bowVector(words, new Array<number>(vocabulary.size).fill(1.0)))
            this.index.add(this.bows[i])
        }
        for (const earlier of this.candidates(k)) {
            const loop = this.verify(earlier, k)
            if (!loop) continue
            this.loops.push(loop)
            const a = this.map.keyframes[earlier], b = this.map.keyframes[k]
            this.constraints.push({i: a.step, j: b.step, d: poseMinus(this.body(a.pose), this.body(rigid(loop.corrected)))})
            this.correct(loop)
            this.fuse(loop)
            if (this.full) this.map.adjust(this.map.keyframes.map((_, i) => i))
            return
        }
    }

    // local map 밖의 앞선 keyframe 가운데, covisibility graph에서 k의 이웃 중 가장 덜 닮은 것보다 k와 더 닮은 것. 닮은 순서다.
    candidates(k: number): number[] {
        const linked = new Set([...this.localMap(k), ...this.covisible(k, 1).map(([, i]) => i)])
        const near = this.covisible(k, this.shared)
        if (near.length === 0) return []
        const least = Math.min(...near.map(([, i]) => similarity(this.bows[k], this.bows[i])))
        const scores = this.index.scores(this.bows[k])
        const found = Array.from({length: k}, (_, i) => i).filter((i) => !linked.has(i) && scores[i] > 0.0 && scores[i] >= least)
        return found.sort((a, b) => scores[b] - scores[a] || a - b).slice(0, this.maxCandidates)
    }

    // keyframe k가 보는 점과 earlier 근처의 점. RANSAC으로 similarity transform을 구하고, 그 뒤 earlier 쪽의 점으로 카메라 k의 pose를 구한다.
    private verify(earlier: number, k: number): Loop | null {
        const s = this.settings, frame = this.map.keyframes[k]
        const mine = frame.points.flatMap((p, f): Matches => p >= 0 ? [[f, p]] : [])
        const pairs = this.map.matchPoints(mine.map(([f]) => frame.features[f]), this.map.pointsOf(this.neighborhood(earlier)))
            .map(([i, q]) => ({feature: mine[i][0], own: mine[i][1], other: q}))
        const source = pairs.map(({own}) => actInverse(frame.pose, this.map.point(own).position))
        const target = pairs.map(({other}) => this.map.point(other).position)
        const found = ransac<Similarity3>({
            count: pairs.length, sampleSize: SAMPLE, threshold: 2.0 * s.threshold, confidence: s.confidence, maxTrials: s.maxTrials,
            fit: (sample) => [alignPoints(sample.map((i) => source[i]), sample.map((i) => target[i]), !s.stereo)],
            // 두 방향의 오차 가운데 큰 것: keyframe k에 투영한 앞쪽 점과, 앞쪽 점을 처음 본 keyframe에 투영한 k의 점.
            error: (a, i) => {
                const point = this.map.point(pairs[i].other), j = firstSeen(point), other = this.map.keyframes[j]
                return Math.max(this.map.error(rigid(a), target[i], frame.features[pairs[i].feature]),
                    this.map.error(other.pose, actSimilarity(a, source[i]), other.features[point.seen.get(j) ?? 0]))
            },
        }, this.rng)
        if (!found || found.inliers.length < s.minInliers) return null
        const located = this.map.refine(rigid(found.model), frame.features,
            found.inliers.map((i) => [pairs[i].feature, pairs[i].other]))
        if (!located) return null
        const kept = new Set(located.matches.map(([f]) => f))
        const inliers = found.inliers.filter((i) => kept.has(pairs[i].feature))
        const scale = s.stereo ? 1.0
            : ratio(inliers.map((i) => actInverse(located.pose, target[i])), inliers.map((i) => source[i]))
        return {earlier, newest: k, corrected: {s: scale, ...located.pose}, pairs: inliers.map((i) => [pairs[i].own, pairs[i].other])}
    }

    // spanning tree, 점을 많이 공유하는 쌍, 지금까지의 loop. [앞선 keyframe, 뒤의 keyframe]의 사전순이다.
    essentialGraph(): Array<[number, number]> {
        const edges = new Map<string, [number, number]>()
        const add = (i: number, j: number) => edges.set(`${i}:${j}`, [i, j])
        this.parents.forEach((j, i) => j >= 0 && add(j, i))
        this.map.keyframes.forEach((_, i) => this.covisible(i, this.strong).forEach(([, j]) => j < i && add(j, i)))
        this.loops.forEach(({earlier, newest}) => add(earlier, newest))
        return [...edges.values()].sort((a, b) => a[0] - b[0] || a[1] - b[1])
    }

    // essential graph로 keyframe을 최적화한다. 새 loop를 뺀 모든 edge는 지금 지도의 relative pose를 지킨다. 점과 frame은 자신이 속한
    // keyframe을 따라 움직인다.
    private correct(loop: Loop): void {
        const withScale = !this.settings.stereo
        const old = this.map.keyframes.map(({pose}) => fromPose(pose))
        const start = [...old]
        const shift = composeSimilarity(loop.corrected, inverseSimilarity(old[loop.newest]))
        // keyframe 0은 world frame을 정한다.
        for (const i of this.neighborhood(loop.newest)) if (i > 0) start[i] = composeSimilarity(shift, old[i])
        const weight = diagonal(...new Array<number>(withScale ? SIMILARITY_DOF : SIMILARITY_DOF - 1).fill(1.0))
        const residuals = this.essentialGraph().map(([i, j]) => relativeSimilarityResidual(i, j,
            composeSimilarity(inverseSimilarity(old[i]), i === loop.earlier && j === loop.newest ? loop.corrected : old[j]),
            weight, withScale))
        const now = optimize(start.map((a, i) => similarityVariable(a, i === 0, withScale)), residuals,
            {maxIterations: this.settings.maxIterations, stepTolerance: 1e-6}).state.map(toSimilarity)
        for (const point of this.map.points.values()) {
            const i = firstSeen(point)
            point.position = actSimilarity(now[i], actSimilarity(inverseSimilarity(old[i]), point.position))
        }
        now.forEach((a, i) => this.map.keyframes[i].pose = rigid(a))
        this.frames = this.frames.map(([i, {r, t}]) =>
            [i, i < 0 ? {r, t} : {r, t: [now[i].s * t[0], now[i].s * t[1], now[i].s * t[2]]}])
    }

    // 같은 landmark를 나타내는 두 점을 하나로 만든다. loop를 확인한 쌍부터 하고, 그다음 최신 keyframe 근처의 모든 점을 본다.
    private fuse(loop: Loop): void {
        const ids = this.map.pointsOf(this.neighborhood(loop.earlier))
        for (const [p, q] of loop.pairs) this.map.merge(p, q)
        for (const i of this.neighborhood(loop.newest)) this.map.mergeSimilar(i, ids.filter((q) => this.map.points.has(q)))
    }
}

export const runOrbSlam = (grid: GridMap, scenario: ScenarioJson, params: Params): TraceEvent[] =>
    runVisual("orb_slam", grid, scenario, params, (camera) => new OrbSlam(params, camera))
