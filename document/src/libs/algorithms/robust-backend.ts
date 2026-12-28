// python/slam/graph_based/robust_backend.py의 미러. 그래프와 solver는 spa와 같고 loop closure의 오차를 다루는 방식만
// 다르다. odometry에는 outlier가 없으므로 항상 제곱 오차를 쓴다.
import {GridMap} from "../grid"
import {evaluate} from "../metrics"
import {betweenError, betweenJacobians, diagonal, poseInformation, toPose} from "../factors"
import {Matrix, optimize, Residual, Result, Variable, WeightFn} from "../leastSquares"
import {Emitted, PoseGraph} from "../poseGraph"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, TraceEvent} from "../trace/types"
import {consistentSet, Loop, Odometry} from "./pairwise-consistency"
import {cauchy, dynamicCovarianceScaling, graduatedNonConvexity, huber, maxMixture} from "./robust-loss"

export const ROBUST_METHODS = [
    "quadratic", "huber", "cauchy", "switchable", "dcs", "max_mixture", "gnc", "pcm",
] as const
export type RobustMethod = typeof ROBUST_METHODS[number]

const covarianceOf = (sigmaXy: number, sigmaTheta: number): Matrix =>
    diagonal(sigmaXy * sigmaXy, sigmaXy * sigmaXy, sigmaTheta * sigmaTheta)

// switch 변수 s는 loop closure의 error에 곱해지고, prior (1 − s)²·threshold가 s를 1로 당긴다.
const switchedResidual = ({i, j, d}: Loop, slot: number, information: Matrix): Residual => ({
    keys: [i, j, slot], information,
    evaluate: ([xi, xj, [s]]) => {
        const e = betweenError(xi, xj, d)
        const scaled = betweenJacobians(xi, xj).map((block) => block.map((row) => row.map((v) => s * v)))
        return {e: e.map((v) => s * v), jacobians: [...scaled, e.map((v) => [v])]}
    },
})
const switchVariable: Variable = {
    value: [1.0], dim: 1, retract: ([s], [d]) => [Math.min(1.0, Math.max(0.0, s + d))],
}
const switchPrior = (slot: number, information: number): Residual => ({
    keys: [slot], information: [[information]], evaluate: ([[s]]) => ({e: [1.0 - s], jacobians: [[[-1.0]]]}),
})

export function runRobustBackend(grid: GridMap, scenario: ScenarioJson,
                                 params: Record<string, ParamValue>): TraceEvent[] {
    const p = (key: string): number => params[key] as number
    const method = params.method as RobustMethod
    const threshold = p("threshold")
    const episode = episodeOf(grid, scenario)
    const loopInformation = poseInformation(p("loop_sigma_xy"), p("loop_sigma_theta"))
    const graph = new PoseGraph([p("x0"), p("y0"), p("theta_deg") * (Math.PI / 180)],
        poseInformation(p("sigma_xy"), p("sigma_theta")), loopInformation)
    const events: Emitted[] = [{
        event: "run_started", algorithm: "robust_backend", params: {...params}, seed: scenario.seed,
        sensor: scenario.sensor, ...(scenario.landmarks !== undefined ? {landmarks: scenario.landmarks} : {}),
    }]
    for (const step of episode.steps) events.push({event: "step_observed", ...step}, ...graph.addStep(step))
    const loops: Loop[] = episode.steps.flatMap((step) => (step.loops ?? []).map(({i, d}) => ({i, j: step.t, d})))
    const n = graph.poses.length
    const options = {method: "gn" as const, maxIterations: p("max_iterations"), stepTolerance: p("step_tolerance")}

    const perLoop = (weight: (chi2: number) => number): WeightFn => (_k, chi2) => chi2.map(weight)
    const loopWeights = (): WeightFn => {
        switch (method) {
            case "huber": return perLoop((c) => huber(c, threshold))
            case "cauchy": return perLoop((c) => cauchy(c, threshold))
            case "dcs": return perLoop((c) => dynamicCovarianceScaling(c, threshold))
            case "max_mixture": return perLoop((c) => maxMixture(c, p("null_weight"), p("null_scale")))
            case "gnc": return graduatedNonConvexity(threshold)
            case "pcm": {
                const odometry = new Odometry(episode.steps.flatMap(({odom}) => (odom ? [odom] : [])),
                    covarianceOf(p("sigma_xy"), p("sigma_theta")))
                const kept = new Set(consistentSet(loops, odometry,
                    covarianceOf(p("loop_sigma_xy"), p("loop_sigma_theta")), threshold))
                return (_k, chi2) => chi2.map((_, slot) => (kept.has(slot) ? 1.0 : 0.0))
            }
            default: return perLoop(() => 1.0)
        }
    }

    const reweighted = (): Result => {
        const ofLoops = loopWeights()
        const result = optimize(graph.variables(), graph.residuals, options, (k, chi2) => {
            const w = ofLoops(k, graph.loops.map((index) => chi2[index]))
            const out = chi2.map(() => 1.0)
            graph.loops.forEach((index, slot) => { out[index] = w[slot] })
            return out
        })
        events.push(...graph.iterates(result.history, (it) => graph.loops.map((index) => it.weights[index])))
        return result
    }
    const switchable = (): Result => {
        const residuals = [...graph.residuals]
        loops.forEach((loop, slot) => {
            residuals[graph.loops[slot]] = switchedResidual(loop, n + slot, loopInformation)
            residuals.push(switchPrior(n + slot, threshold))
        })
        // switch는 loop closure 하나에만 닿으므로 먼저 소거하면 그래프에 없던 fill-in이 생기지 않는다.
        const order = [...loops.map((_, slot) => n + slot), ...graph.poses.slice(1).map((_, k) => k + 1)]
        const result = optimize([...graph.variables(), ...loops.map(() => switchVariable)], residuals, {...options, order})
        events.push(...graph.iterates(result.history, (it) => it.state.slice(n).map(([s]) => s * s)))
        return result
    }

    const {state} = method === "switchable" ? switchable() : reweighted()
    events.push({event: "run_finished", metrics: evaluate({poses: state.slice(0, n).map(toPose)}, episode)})
    return events.map((event, seq) => ({seq, ...event}))
}
