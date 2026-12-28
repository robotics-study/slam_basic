// visual_slam 섹션의 추정기를 시나리오 전체에 실행해 Python demo와 같은 순서의 trace를 만든다.
import {GridMap} from "./grid"
import {evaluate} from "./metrics"
import {toTrace} from "./se3"
import {episodeOf} from "./sim"
import {ScenarioJson} from "./trace/load"
import {Pose, Pose3, TraceEvent} from "./trace/types"
import {Params, VisualEstimator} from "./visualMap"

export function runVisual(algorithm: string, grid: GridMap, scenario: ScenarioJson, params: Params,
                          make: (bodyCamera: Pose3) => VisualEstimator): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    if (!episode.body_camera) throw new Error(`${algorithm} needs a camera scenario`)
    const estimator = make(episode.body_camera)
    let seq = 0
    const events: TraceEvent[] = [
        {seq: seq++, event: "run_started", algorithm, params: {...params}, seed: scenario.seed, sensor: scenario.sensor},
    ]
    for (const step of episode.steps) {
        const known = estimator.constraints.length
        const inserted = estimator.update(step)
        events.push(
            {seq: seq++, event: "step_observed", ...step},
            ...estimator.constraints.slice(known).map((c): TraceEvent => ({seq: seq++, event: "constraint_added", ...c, loop: true})),
            {seq: seq++, event: "pose_estimated", t: step.t, pose: estimator.body(estimator.pose)},
            {seq: seq++, event: "pose3_estimated", t: step.t, pose3: toTrace(estimator.pose)},
        )
        if (!inserted) continue
        const points3 = [...estimator.map.points].map(([id, {position: [x, y, z]}]) => ({id, x, y, z}))
        events.push({seq: seq++, event: "points_updated", t: step.t, points3})
    }
    const poses: Pose[] = estimator.cameraPoses().map((p) => estimator.body(p))
    events.push({seq: seq++, event: "trajectory_found", poses})
    events.push({seq, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}
