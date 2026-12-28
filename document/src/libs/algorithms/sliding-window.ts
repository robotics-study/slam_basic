// python/slam/graph_based/sliding_window.py의 미러. 최근 pose 몇 개와 landmark만 최적화하고, 창을 벗어난 pose는
// marginalize한다. prior는 다시 선형화할 수 없다. prior에 들어 있는 변수를 나머지 residual에서 새 추정값으로
// 선형화하면 두 선형화 점이 달라져, 어떤 측정에도 없는 heading 정보가 생긴다.
import {
    bearingRangeResidual, betweenResidual, diagonal, pointVariable, poseInformation, poseVariable, priorResidual, toPose,
} from "../factors"
import {poseCompose, robotToWorld, wrap} from "../geometry"
import {
    buildSystem, cholesky, DEFAULT_OPTIONS, factorize, householderQr, Matrix, optimize, Residual, Variable, Vector,
} from "../leastSquares"
import {GridMap} from "../grid"
import {ateRmse} from "../metrics"
import {Rng} from "../rng"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Point, Pose, Twist} from "../trace/types"

// fixed: 창을 벗어난 pose의 측정을 버리고 다음 pose를 그때의 추정값에 고정한다.
// marginalized: prior를 만들고, 나머지 residual은 현재 추정값에서 선형화한다.
// first_estimates: prior에 들어간 변수는 그때의 선형화 점을 계속 쓴다.
export type Strategy = "fixed" | "marginalized" | "first_estimates"

export interface Settings {
    window: number
    strategy: Strategy
    start: Pose
    prior: Matrix
    motion: Matrix
    sensor: Matrix
    maxIterations?: number
    stepTolerance?: number
}

export interface WindowStep {
    odom: Twist | null
    obs: Array<{id: number; bearing: number; range: number}>
}

export interface Frame {
    poses: Pose[]                   // 창 안의 pose. 오래된 것부터
    landmarks: Array<[number, Point]>
    covariance: Matrix              // 가장 새 pose의 covariance
    iterations: number
}

// 변수 keys에 대한 |e + A (x - x0)|²
export interface Prior {
    keys: number[]
    a: Matrix
    e: Vector
    at: Vector[]
}

export function difference(value: Vector, origin: Vector): Vector {
    const out = value.map((x, k) => x - origin[k])
    if (out.length === 3) out[2] = wrap(out[2])
    return out
}

export function priorAsResidual(prior: Prior): Residual {
    const rows = prior.a.length
    return {
        keys: prior.keys,
        information: prior.a.map((_, r) => prior.a.map((__, c) => (r === c ? 1.0 : 0.0))),
        evaluate: (x) => {
            const delta = x.flatMap((value, k) => difference(value, prior.at[k]))
            const e: Vector = []
            for (let r = 0; r < rows; r++) {
                let s = prior.e[r]
                for (let c = 0; c < delta.length; c++) s += prior.a[r][c] * delta[c]
                e.push(s)
            }
            let start = 0
            const jacobians = x.map((value) => {
                const from = start
                start += value.length
                return prior.a.map((row) => row.slice(from, from + value.length))
            })
            return {e, jacobians}
        },
    }
}

// 변수 gone이 들어 있는 residual들을 gone이 없는 선형 residual 하나로 바꾼다.
export function marginalize(residuals: Residual[], state: Vector[], gone: number): Prior {
    const others = [...new Set(residuals.flatMap((r) => r.keys))].filter((k) => k !== gone).sort((a, b) => a - b)
    const offset = new Map<number, number>()
    let size = 0
    for (const v of [gone, ...others]) {
        offset.set(v, size)
        size += state[v].length
    }
    const a: Matrix = []
    const b: Vector = []
    for (const res of residuals) {
        const {e, jacobians} = res.evaluate(res.keys.map((k) => state[k]))
        const low = cholesky(res.information)
        if (!low) throw new Error("sliding window: the information of a residual is singular")
        // Ω = L Lᵀ이므로 Lᵀ J와 Lᵀ e를 쌓는다.
        for (let r = 0; r < e.length; r++) {
            const row = new Array<number>(size).fill(0.0)
            res.keys.forEach((key, k) => {
                for (let c = 0; c < state[key].length; c++) {
                    let s = 0.0
                    for (let m = r; m < e.length; m++) s += low[m][r] * jacobians[k][m][c]
                    row[offset.get(key)! + c] = s
                }
            })
            let s = 0.0
            for (let m = r; m < e.length; m++) s += low[m][r] * e[m]
            a.push(row)
            b.push(s)
        }
    }
    // reflection에는 열보다 적지 않은 행이 필요하다. 0인 행은 아무 정보도 더하지 않는다.
    while (a.length < size) {
        a.push(new Array<number>(size).fill(0.0))
        b.push(0.0)
    }
    const [upper, qtb] = householderQr(a, b)
    const first = state[gone].length
    return {
        keys: others, a: upper.slice(first).map((row) => row.slice(first)), e: qtb.slice(first, size),
        at: others.map((v) => [...state[v]]),
    }
}

// error는 그대로 두고, 점이 주어진 변수의 Jacobian만 그 점에서 계산한다.
export const held = (residual: Residual, points: Array<Vector | undefined>): Residual => ({
    ...residual,
    evaluate: (x) => ({
        e: residual.evaluate(x).e,
        jacobians: residual.evaluate(x.map((value, k) => points[k] ?? value)).jacobians,
    }),
})

export class SlidingWindow {
    private values: Vector[] = []           // 나타난 순서로 번호를 매긴 변수
    private window: number[] = []           // pose의 변수 번호
    private slots = new Map<number, number>()       // landmark id → 변수 번호
    private residuals: Residual[] = []
    private points = new Map<number, Vector>()      // 고정한 선형화 점
    private anchor: number | null = null

    constructor(private settings: Settings) {
        if (settings.window < 2) throw new Error("sliding window: a window has at least 2 poses")
    }

    update(step: WindowStep): Frame {
        const {start, prior, motion, sensor, window} = this.settings
        const number = this.values.length
        let pose = start
        if (!step.odom) {
            this.residuals.push(priorResidual(number, pose, prior))
        } else {
            const last = this.window[this.window.length - 1]
            pose = poseCompose(toPose(this.values[last]), step.odom)
            this.residuals.push(betweenResidual(last, number, step.odom, motion))
        }
        this.values.push([...pose])
        this.window.push(number)
        for (const z of step.obs) {
            let slot = this.slots.get(z.id)
            if (slot === undefined) {
                slot = this.values.length
                this.slots.set(z.id, slot)
                this.values.push([...robotToWorld([z.range * Math.cos(z.bearing), z.range * Math.sin(z.bearing)], pose)])
            }
            this.residuals.push(bearingRangeResidual(number, slot, z.range, z.bearing, sensor))
        }
        if (this.window.length > window) this.dropOldest()
        return this.solve()
    }

    private linearized(): Residual[] {
        if (this.points.size === 0) return this.residuals
        return this.residuals.map((r) => held(r, r.keys.map((k) => this.points.get(k))))
    }

    private dropOldest() {
        const gone = this.window.shift()!
        const touching = this.linearized().filter((r) => r.keys.includes(gone))
        this.residuals = this.residuals.filter((r) => !r.keys.includes(gone))
        if (this.settings.strategy === "fixed") {
            this.anchor = this.window[0]
            const seen = new Set(this.residuals.flatMap((r) => r.keys))
            for (const [id, v] of this.slots) if (!seen.has(v)) this.slots.delete(id)
            return
        }
        const prior = marginalize(touching, this.values, gone)
        this.residuals.push(priorAsResidual(prior))
        if (this.settings.strategy === "first_estimates") {
            this.points.delete(gone)
            prior.keys.forEach((key, k) => { if (!this.points.has(key)) this.points.set(key, prior.at[k]) })
        }
    }

    private solve(): Frame {
        const {maxIterations = 20, stepTolerance = 1e-6} = this.settings
        const free = [...this.window, ...this.slots.values()]
        const number = new Map(free.map((v, k) => [v, k]))
        const variables: Variable[] = [
            ...this.window.map((v) => poseVariable(toPose(this.values[v]), v === this.anchor)),
            ...[...this.slots.values()].map((v) => pointVariable(this.values[v][0], this.values[v][1])),
        ]
        const residuals = this.linearized().map((r) => ({...r, keys: r.keys.map((k) => number.get(k)!)}))
        const result = optimize(variables, residuals, {...DEFAULT_OPTIONS, method: "gn", maxIterations, stepTolerance})
        free.forEach((v, k) => { this.values[v] = result.state[k] })
        const factor = factorize(buildSystem(variables, residuals, result.state))
        if (!factor) throw new Error("sliding window: the measurements do not determine the window")
        const newest = this.window.length - 1
        return {
            poses: this.window.map((v) => toPose(this.values[v])),
            landmarks: [...this.slots].map(([id, v]) => [id, [this.values[v][0], this.values[v][1]]]),
            covariance: factor.covariance(newest, newest),
            iterations: result.history.length - 1,
        }
    }
}

// --- 데모용 실행 ---

export const STRATEGIES: Strategy[] = ["fixed", "marginalized", "first_estimates"]
export const SWEEP = [2, 4, 8, 15, 30, 59]
// 시작 heading의 오차를 주행의 노이즈와 따로 뽑는다.
const START_SEED = 5000

export interface WindowRun {
    truth: Pose[]
    frames: Frame[]
    msPerStep: number
}

export interface SweepRow {
    strategy: Strategy
    window: number
    rmse: number            // 스텝마다 가장 새 pose의 위치 오차
    msPerStep: number
}

const episode = (grid: GridMap, scenario: ScenarioJson, seed: number) => episodeOf(grid, {...scenario, seed}).steps

function smooth(steps: ReturnType<typeof episode>, scenario: ScenarioJson, window: number, strategy: Strategy,
                sigmaStart: number, seed: number): WindowRun {
    const {sensor, odom_noise: {sigma_xy, sigma_theta}} = scenario
    const [x, y, theta] = steps[0].gt
    const inverse = (sigma: number) => 1 / (sigma * sigma)
    const smoother = new SlidingWindow({
        window, strategy,
        start: [x, y, wrap(theta + sigmaStart * new Rng(START_SEED + seed).gaussian())],
        prior: diagonal(1e4, 1e4, inverse(sigmaStart)),
        motion: poseInformation(sigma_xy, sigma_theta),
        sensor: diagonal(inverse(sensor.sigma_range), inverse(sensor.sigma_bearing!)),
    })
    const began = performance.now()
    const frames = steps.map(({odom = null, obs = []}) => smoother.update({odom, obs}))
    return {truth: steps.map(({gt}) => gt), frames, msPerStep: (performance.now() - began) / steps.length}
}

export function runWindow(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): WindowRun {
    const seed = Number(params.seed)
    return smooth(episode(grid, scenario, seed), scenario, Number(params.window), params.strategy as Strategy,
        Number(params.sigma_start), seed)
}

export function sweepWindows(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): SweepRow[] {
    const [seed, sigmaStart] = [Number(params.seed), Number(params.sigma_start)]
    const steps = episode(grid, scenario, seed)
    const measure = (window: number, strategy: Strategy): SweepRow => {
        const {truth, frames, msPerStep} = smooth(steps, scenario, window, strategy, sigmaStart, seed)
        return {strategy, window, rmse: ateRmse(frames.map((f) => f.poses[f.poses.length - 1]), truth), msPerStep}
    }
    // 처음 실행은 코드를 컴파일하느라 느리므로 시간을 재기 전에 한 번 돌린다.
    measure(SWEEP[2], "marginalized")
    return STRATEGIES.flatMap((strategy) => SWEEP.map((window) => measure(window, strategy)))
}
