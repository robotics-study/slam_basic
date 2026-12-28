// python/slam/core/loops.py의 미러 — GT로부터 loop closure front end의 출력을 만든다. 올바른 제약, 구별되지
// 않는 장소 사이의 잘못된 제약, 무관한 장소 사이의 잘못된 제약이 각자 하위 스트림을 쓴다. 잘못된 제약의 비율을 바꿔도
// 올바른 제약과 관측, odometry는 그대로다.
import {poseCompose, poseMinus, wrap} from "./geometry"
import {Rng, STREAM, substream} from "./rng"
import {LoopClosure, LoopClosureConfig, Pose} from "./trace/types"

type Labeled = { loop: LoopClosure; correct: boolean }

function distance(a: Pose, b: Pose): number {
    const dx = a[0] - b[0]
    const dy = a[1] - b[1]
    return Math.sqrt(dx * dx + dy * dy)
}

// yaml의 각도는 도 단위다. x·(π/180)의 연산 순서까지 Python math.radians와 같다.
const place = (p: Pose): Pose => [p[0], p[1], p[2] * (Math.PI / 180.0)]

// at(j)는 j = 0, 1, 2, … 순서로 불러야 한다. 부를 때마다 하위 스트림이 진행한다.
export class LoopClosureSimulator {
    private readonly rngTrue: Rng
    private readonly rngAlias: Rng
    private readonly rngRandom: Rng
    private readonly aliases: Array<{ a: Pose; b: Pose; radius: number; p: number }>

    constructor(private readonly config: LoopClosureConfig, private readonly poses: Pose[], seed: number) {
        this.rngTrue = substream(seed, STREAM.LOOP_TRUE)
        this.rngAlias = substream(seed, STREAM.LOOP_ALIAS)
        this.rngRandom = substream(seed, STREAM.LOOP_RANDOM)
        this.aliases = (config.aliases ?? []).map(
            ({a, b, radius, p}) => ({a: place(a), b: place(b), radius, p: p ?? 1.0}))
    }

    // 스텝 j의 제약과 정답 — 과거 스텝 i의 오름차순.
    at(j: number): { loops: LoopClosure[]; loop_inliers: boolean[] } {
        const nPast = j - this.config.min_gap + 1 // 후보는 i = 0 … nPast − 1
        const found = [...this.correct(j, nPast), ...this.aliased(j, nPast), ...this.random(j, nPast)]
        found.sort((a, b) => a.loop.i - b.loop.i) // 안정 정렬 — 같은 i는 종류의 순서를 유지한다
        return {loops: found.map((f) => f.loop), loop_inliers: found.map((f) => f.correct)}
    }

    // 목표 위치에 가장 가까운 후보 스텝 (같으면 작은 인덱스).
    private nearest(target: Pose, candidates: number[]): number | null {
        let best: number | null = null
        let bestDist = Infinity
        for (const i of candidates) {
            const dist = distance(this.poses[i], target)
            if (dist < bestDist) {
                best = i
                bestDist = dist
            }
        }
        return best
    }

    // 스텝 i의 프레임에서 본 target의 pose에 노이즈를 더한 측정.
    private measure(rng: Rng, i: number, target: Pose): LoopClosure {
        const d = poseMinus(this.poses[i], target)
        const ex = rng.gaussian(0.0, this.config.sigma_xy)
        const ey = rng.gaussian(0.0, this.config.sigma_xy)
        const etheta = rng.gaussian(0.0, this.config.sigma_theta)
        return {i, d: [d[0] + ex, d[1] + ey, wrap(d[2] + etheta)]}
    }

    private past(nPast: number, keep: (p: Pose) => boolean): number[] {
        const out: number[] = []
        for (let i = 0; i < nPast; i++) if (keep(this.poses[i])) out.push(i)
        return out
    }

    private correct(j: number, nPast: number): Labeled[] {
        const here = this.poses[j]
        const i = this.nearest(here, this.past(nPast, () => true))
        if (i === null || distance(this.poses[i], here) > this.config.radius) return []
        if (!this.rngTrue.bernoulli(this.config.p_detect ?? 1.0)) return []
        return [{loop: this.measure(this.rngTrue, i, here), correct: true}]
    }

    private aliased(j: number, nPast: number): Labeled[] {
        const here = this.poses[j]
        const found: Labeled[] = []
        for (const {a, b, radius, p} of this.aliases) {
            for (const [origin, twin] of [[a, b], [b, a]]) {
                // 로봇은 twin 근처에 있으면서 origin 근처라고 판단한다.
                if (distance(here, twin) > radius) continue
                const apparent = poseCompose(origin, poseMinus(twin, here))
                const i = this.nearest(apparent, this.past(nPast, (q) => distance(q, origin) <= radius))
                if (i === null || !this.rngAlias.bernoulli(p)) continue
                found.push({loop: this.measure(this.rngAlias, i, apparent), correct: false})
            }
        }
        return found
    }

    private random(j: number, nPast: number): Labeled[] {
        const here = this.poses[j]
        const {radius} = this.config
        const elsewhere = this.past(nPast, (q) => distance(q, here) > radius)
        const rng = this.rngRandom
        if (elsewhere.length === 0 || !rng.bernoulli(this.config.p_false ?? 0.0)) return []
        const i = elsewhere[rng.below(elsewhere.length)]
        const dx = radius * (2.0 * rng.uniform01() - 1.0)
        const dy = radius * (2.0 * rng.uniform01() - 1.0)
        return [{loop: {i, d: [dx, dy, rng.gaussian(0.0, this.config.sigma_theta)]}, correct: false}]
    }
}
