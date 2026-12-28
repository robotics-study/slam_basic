// python/slam/graph_based/graphslam.py의 미러 — GraphSLAM(Thrun & Montemerlo, IJRR 2006).
// pose와 landmark 전체의 posterior를 factor의 곱으로 두고 최대화한다. landmark를 먼저 소거하면 pose만 남은
// 연립방정식이 되고, 후진 대입으로 landmark를 되찾는다.
import {GridMap} from "../grid"
import {EstimateResult, evaluate} from "../metrics"
import {
    bearingRangeResidual, betweenResidual, diagonal, pointVariable, poseInformation, poseVariable, priorResidual, toPose,
} from "../factors"
import {poseCompose, robotToWorld} from "../geometry"
import {buildSystem, factorize, optimize, Residual, Vector} from "../leastSquares"
import {Emitted} from "../poseGraph"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Point, Pose, TraceEvent} from "../trace/types"

type Landmarks = NonNullable<EstimateResult["landmarks"]>

export function runGraphSlam(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const p = (key: string): number => params[key] as number
    const episode = episodeOf(grid, scenario)
    const start: Pose = [p("x0"), p("y0"), p("theta_deg") * (Math.PI / 180)]
    const motion = poseInformation(p("sigma_xy"), p("sigma_theta"))
    const sensor = diagonal(1.0 / (p("sigma_range") * p("sigma_range")), 1.0 / (p("sigma_bearing") * p("sigma_bearing")))
    const n = episode.steps.length

    const poses: Pose[] = []
    const landmarks: Point[] = []   // 초기값. 처음 관측한 순서다
    const ids: number[] = []
    const odometry: Residual[] = []
    const observations: Residual[] = []
    const events: Emitted[] = [{
        event: "run_started", algorithm: "graphslam", params: {...params}, seed: scenario.seed, sensor: scenario.sensor,
        ...(scenario.landmarks !== undefined ? {landmarks: scenario.landmarks} : {}),
    }]
    for (const step of episode.steps) {
        const {t, odom} = step
        const pose = odom === undefined ? start : poseCompose(poses[t - 1], odom)
        poses.push(pose)
        events.push({event: "step_observed", ...step}, {event: "pose_estimated", t, pose})
        if (odom !== undefined) {
            odometry.push(betweenResidual(t - 1, t, odom, motion))
            events.push({event: "constraint_added", i: t - 1, j: t, d: odom})
        }
        for (const {id, range, bearing} of step.obs ?? []) {
            if (!ids.includes(id)) {
                ids.push(id)
                landmarks.push(robotToWorld([range * Math.cos(bearing), range * Math.sin(bearing)], pose))
            }
            observations.push(bearingRangeResidual(t, n + ids.indexOf(id), range, bearing, sensor))
        }
    }

    const variables = [...poses.map((pose) => poseVariable(pose)), ...landmarks.map(([x, y]) => pointVariable(x, y))]
    const residuals = [priorResidual(0, start, poseInformation(p("prior_sigma_xy"), p("prior_sigma_theta"))),
                       ...odometry, ...observations]
    const landmarksFirst = [...landmarks.map((_, k) => n + k), ...poses.map((_, t) => t)]
    const result = optimize(variables, residuals, {
        maxIterations: p("max_iterations"), stepTolerance: p("step_tolerance"), order: landmarksFirst,
    })

    const estimatesOf = (state: Vector[], sigmas?: (variable: number) => { sx: number; sy: number }): Landmarks =>
        ids.map((id, slot) => ({id, x: state[n + slot][0], y: state[n + slot][1], ...sigmas?.(n + slot)}))
            .sort((a, b) => a.id - b.id)
    for (const {accepted, state} of result.history) {
        if (!accepted) continue
        events.push({event: "landmarks_updated", t: n - 1, estimated: estimatesOf(state)},
            {event: "trajectory_found", poses: state.slice(0, n).map(toPose)})
    }
    const factor = factorize(buildSystem(variables, residuals, result.state), landmarksFirst)
    if (!factor) throw new Error("graphslam: the information matrix is singular")
    const estimated = estimatesOf(result.state, (v) => {
        const cov = factor.covariance(v, v)
        return {sx: Math.sqrt(cov[0][0]), sy: Math.sqrt(cov[1][1])}
    })
    events.push({event: "landmarks_updated", t: n - 1, estimated}, {
        event: "run_finished",
        metrics: evaluate({poses: result.state.slice(0, n).map(toPose), landmarks: estimated}, episode),
    })
    return events.map((event, seq) => ({seq, ...event}))
}
