// python/slam/graph_based/spa.py의 미러 — Sparse Pose Adjustment(Konolige et al., IROS 2010).
// 전체 trajectory의 pose를 노드로, odometry와 loop closure를 edge로 두고 제곱 Mahalanobis 오차의 합을 최소화한다.
import {GridMap} from "../grid"
import {evaluate} from "../metrics"
import {poseInformation, toPose} from "../factors"
import {optimize} from "../leastSquares"
import {Emitted, PoseGraph} from "../poseGraph"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, TraceEvent} from "../trace/types"

export function runSpa(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const p = (key: string): number => params[key] as number
    const episode = episodeOf(grid, scenario)
    const graph = new PoseGraph([p("x0"), p("y0"), p("theta_deg") * (Math.PI / 180)],
        poseInformation(p("sigma_xy"), p("sigma_theta")), poseInformation(p("loop_sigma_xy"), p("loop_sigma_theta")))
    const events: Emitted[] = [{
        event: "run_started", algorithm: "spa", params: {...params}, seed: scenario.seed, sensor: scenario.sensor,
        ...(scenario.landmarks !== undefined ? {landmarks: scenario.landmarks} : {}),
    }]
    for (const step of episode.steps) events.push({event: "step_observed", ...step}, ...graph.addStep(step))
    const result = optimize(graph.variables(), graph.residuals, {
        method: params.method === "lm" ? "lm" : "gn", maxIterations: p("max_iterations"),
        stepTolerance: p("step_tolerance"), lambdaInit: p("lambda_init"),
    })
    events.push(...graph.iterates(result.history))
    events.push({event: "run_finished", metrics: evaluate({poses: result.state.map(toPose)}, episode)})
    return events.map((event, seq) => ({seq, ...event}))
}
