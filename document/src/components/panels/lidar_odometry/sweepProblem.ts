import {moved, pointsOf} from "../../../libs/alignment";
import {corrected, correction, Correction, METHODS, truePose} from "../../../libs/algorithms/motion-distortion";
import {deskew} from "../../../libs/deskew";
import {GridMap} from "../../../libs/grid";
import {ScenarioJson} from "../../../libs/trace/load";
import {ImuSample, ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {Session, sessionOf} from "./session";

// sweep 하나를 네 방법으로 보정한 결과와 실제 운동으로 보정한 결과. worker에서 돌린다.

export const FIRST = 2      // 직전 sweep의 운동과 그 앞의 pose가 있는 첫 스텝

export interface SweepRun {
    step: number
    pose: Pose3                                     // sweep이 끝날 때의 body pose (world)
    walked: number                                  // 그때까지 걸은 거리(m)
    right: Vec3[]                                   // 실제 운동으로 보정한 점 (world)
    age: number[]                                   // 점마다 sweep의 끝에서 잰 시각(초, ≤ 0)
    ring: number[]
    found: Record<Correction, {points: Vec3[]; errors: number[]; rms: number}>      // points는 world
}

interface Sweep {
    points: Vec3[]
    offset: Float64Array
    ring: Int32Array
    samples: ImuSample[]
    time: number
}

function sweepOf({episode: {steps}, lidar}: Session, step: number): Sweep {
    const {cloud, stamp, imu} = steps[step]
    if (!cloud || stamp === undefined || !imu) throw new Error(`step ${step} has no sweep with IMU samples`)
    const {xyz, ring, offset} = lidar.decode(cloud)
    // 직전 스텝의 마지막 sample이 sweep의 시작에 있다.
    return {points: moved(lidar.mount, pointsOf(xyz)), offset, ring, time: stamp, samples: [...(steps[step - 1].imu ?? []).slice(-1), ...imu]}
}

const biasOf = ({imu}: ScenarioJson): Vec3 => imu?.gyro_bias ?? [0, 0, 0]

export function correctSweep(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): SweepRun {
    const step = Number(params["step"])
    const session = sessionOf(grid, scenario)
    const {trajectory, period} = session
    const {points, offset, ring, samples, time} = sweepOf(session, step)
    const pose = session.truth[step], truth = truePose(trajectory, time)
    const found = Object.fromEntries(METHODS.map((method) => {
        const run = corrected(points, offset, correction(method, trajectory, time, period, samples, biasOf(scenario)), truth)
        return [method, {...run, points: moved(pose, run.points)}]
    })) as SweepRun["found"]
    return {step, pose, walked: session.walked[step], right: moved(pose, deskew(points, offset, truth)), age: Array.from(offset), ring: Array.from(ring), found}
}

// 스텝마다, 방법마다의 RMS 오차(m). 앞의 FIRST개 스텝은 없다.
export function sweepErrors(grid: GridMap, scenario: ScenarioJson): Record<Correction, number[]> {
    const session = sessionOf(grid, scenario)
    const {trajectory, period, episode} = session
    const out: Record<Correction, number[]> = {none: [], previous: [], current: [], gyro: []}
    for (let step = FIRST; step < episode.steps.length; step++) {
        const {points, offset, samples, time} = sweepOf(session, step)
        const truth = truePose(trajectory, time)
        for (const method of METHODS)
            out[method].push(corrected(points, offset, correction(method, trajectory, time, period, samples, biasOf(scenario)), truth).rms)
    }
    return out
}
