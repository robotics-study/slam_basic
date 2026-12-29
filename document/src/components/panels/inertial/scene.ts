import {useEffect, useState} from "react";
import {Segment, SpaceItem} from "../../3d/Space";
import {GridMap} from "../../../libs/grid";
import {fromTrace, multiply, rotate, transpose} from "../../../libs/se3";
import {Episode, episodeOf} from "../../../libs/sim";
import {ImuNoise} from "../../../libs/strapdown";
import {loadScenario, ScenarioJson} from "../../../libs/trace/load";
import {Pose3, Vec3} from "../../../libs/trace/types";
import {walkedAlong} from "../../../libs/trajectory";

// inertial 데모들이 함께 쓰는 것: room03을 걷는 Go2의 episode, 그 로봇과 추정 pose의 그림.

export const GRAVITY: Vec3 = [0, 0, -9.81]

export interface Walk {
    grid: GridMap
    scenario: ScenarioJson
    episode: Episode
    truth: Pose3[]          // 스텝마다
    walked: number[]        // 지금까지 걸은 거리(m)
}

// IMU의 sample 수천 개를 만드는 데 수십 ms가 걸리므로 시나리오마다 한 번만 만든다.
const walks = new Map<string, Promise<Walk>>()

async function build(name: string, silent: boolean): Promise<Walk> {
    const {grid, scenario: recorded} = await loadScenario(name)
    const {imu} = recorded
    if (!imu) throw new Error(`${name} has no IMU`)
    const quiet = {sigma_gyro: 0, sigma_accel: 0, sigma_gyro_walk: 0, sigma_accel_walk: 0}
    const scenario = silent ? {...recorded, imu: {...imu, ...quiet}} : recorded
    const episode = episodeOf(grid, scenario)
    const truth = episode.steps.map(({gt3}): Pose3 => {
        if (!gt3) throw new Error(`${name} has no 3D trajectory`)
        return fromTrace(gt3)
    })
    return {grid, scenario, episode, truth, walked: walkedAlong(truth)}
}

export function useWalk(name: string, silent = false): {walk: Walk | null; error: string | null} {
    const [walk, setWalk] = useState<Walk | null>(null)
    const [error, setError] = useState<string | null>(null)
    useEffect(() => {
        let cancelled = false
        const key = `${name}:${silent}`
        const pending = walks.get(key) ?? build(name, silent)
        walks.set(key, pending)
        pending.then((w) => { if (!cancelled) setWalk(w) }).catch((e: unknown) => {
            walks.delete(key)
            if (!cancelled) setError(e instanceof Error ? e.message : String(e))
        })
        return () => { cancelled = true }
    }, [name, silent])
    return {walk, error}
}

export function noiseOf({imu}: ScenarioJson): ImuNoise {
    if (!imu) throw new Error("the scenario has no IMU")
    return {gyro: imu.sigma_gyro, accel: imu.sigma_accel, gyroWalk: imu.sigma_gyro_walk, accelWalk: imu.sigma_accel_walk}
}

// body의 바로 아래 바닥에 서 있는 자세. IMU의 높이와 작은 기울기는 그리지 않는다.
export function standing({r, t}: Pose3): Pose3 {
    const yaw = Math.atan2(r[3], r[0])
    const c = Math.cos(yaw), s = Math.sin(yaw)
    return {r: [c, -s, 0, s, c, 0, 0, 0, 1], t: [t[0], t[1], 0]}
}

// 추정 pose의 로봇. 실제 로봇을 바닥에 세운 만큼 똑같이 옮겨, 둘 사이의 차이가 추정의 오차가 되게 한다.
// 바닥 아래로 내려간 추정은 바닥에 가려 보이지 않으므로 바닥 위에 그린다.
export function estimated(truth: Pose3, estimate: Pose3): Pose3 {
    const floor = standing(truth)
    return {
        r: multiply(floor.r, multiply(transpose(truth.r), estimate.r)),
        t: [estimate.t[0], estimate.t[1], Math.max(0, estimate.t[2] - truth.t[2])],
    }
}

export const robotItem = (pose: Pose3, walked: number, color: string, ghost = false, mast?: Vec3): SpaceItem =>
    ({kind: "robot", pose, walked, color, ghost, mast})

// LiDAR를 단 기둥의 끝. 시나리오에서 IMU의 높이가 truth의 z이고 LiDAR는 그 0.1 m 위에 있다.
export const lidarMast = (truth: Pose3): Vec3 => [0.05, 0, truth.t[2] + 0.1]

// 바닥에서 height만큼 띄운 화살표. body의 x축을 가리킨다.
export function headingArrow({r, t}: Pose3, length: number, height: number): Segment[] {
    const at = (x: number, y: number): Vec3 => {
        const p = rotate(r, [x, y, 0])
        return [t[0] + p[0], t[1] + p[1], height]
    }
    const tip = at(length, 0)
    return [[at(0, 0), tip], [tip, at(0.82 * length, 0.1 * length)], [tip, at(0.82 * length, -0.1 * length)]]
}
