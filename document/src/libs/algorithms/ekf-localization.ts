// python/slam/filtering/ekf_localization.py의 미러. 위치를 아는 landmark의 관측으로 pose를 추정하는 EKF다(Leonard &
// Durrant-Whyte, T-RA 1991). 예측과 보정은 libs/poseGaussian이 맡고, 한 스텝의 관측은 모두 같은 예측에서 선형화해 한 번에 쓴다.
import {GridMap} from "../grid"
import {Matrix} from "../leastSquares"
import {evaluate} from "../metrics"
import {correct, deviations, innovation, PoseEstimate, propagate} from "../poseGaussian"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose, TraceEvent} from "../trace/types"

const diagonal = (sigmaXy: number, sigmaTheta: number): Matrix => {
    const xy = sigmaXy * sigmaXy
    return [[xy, 0, 0], [0, xy, 0], [0, 0, sigmaTheta * sigmaTheta]]
}

export function runEkfLocalization(grid: GridMap, scenario: ScenarioJson,
                                   params: Record<string, ParamValue>): TraceEvent[] {
    const {landmarks} = scenario
    if (!landmarks) throw new Error("ekf_localization needs a scenario with a landmark map")
    const value = (key: string) => Number(params[key])
    let estimate: PoseEstimate = {
        pose: [value("x0"), value("y0"), value("theta_deg") * Math.PI / 180],
        covariance: diagonal(value("start_sigma_xy"), value("start_sigma_theta")),
    }
    const q = diagonal(value("sigma_xy"), value("sigma_theta"))
    const r = [value("sigma_range") ** 2, value("sigma_bearing") ** 2]

    const episode = episodeOf(grid, scenario)
    const poses: Pose[] = []
    const events: TraceEvent[] = []
    let seq = 0
    events.push({
        seq: seq++, event: "run_started", algorithm: "ekf_localization", params: {...params}, seed: scenario.seed,
        sensor: scenario.sensor, landmarks,
    })
    for (const step of episode.steps) {
        events.push({seq: seq++, event: "step_observed", ...step})
        if (step.odom) estimate = propagate(estimate, step.odom, q)
        const {pose} = estimate
        estimate = correct(estimate, (step.obs ?? []).map((o) => innovation(pose, landmarks[o.id], o.range, o.bearing)), r)
        poses.push(estimate.pose)
        events.push({seq: seq++, event: "pose_estimated", t: step.t, pose: estimate.pose, ...deviations(estimate.covariance)})
    }
    events.push({seq, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}
