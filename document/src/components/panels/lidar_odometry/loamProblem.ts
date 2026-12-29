import {length, minus} from "../../../libs/alignment";
import {Loam} from "../../../libs/algorithms/loam";
import {GridMap} from "../../../libs/grid";
import {compose, inverse, so3Log} from "../../../libs/se3";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue, Pose3} from "../../../libs/trace/types";
import {flat} from "./packed";
import {sessionOf} from "./session";

// 시나리오 전체에 LOAM을 돌린 기록. worker에서 돌린다.

export interface SweepRow {
    truth: Pose3
    walked: number          // 지금까지 걸은 거리(m)
    pose: Pose3             // mapping까지 거친 pose
    odometry: Pose3         // odometry만 이은 pose
    cloud: Float32Array     // 보정한 sweep. body 좌표의 x, y, z가 이어진다
    edges: number[]         // cloud의 점 번호
    planes: number[]
    ground: number[]
    map: number             // 이 sweep까지 만든 마지막 지도의 번호
    error: number           // 위치 오차(m)
    odometryError: number
    turned: number          // 회전 오차(rad)
    rank: number            // 마지막 mapping이 고친 방향의 수
}

export interface LoamRun {
    rows: SweepRow[]
    maps: {edges: Float32Array; planes: Float32Array}[]
}

export function trackLoam(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): LoamRun {
    const {episode, truth, walked} = sessionOf(grid, scenario)
    const loam = new Loam(params, episode)
    const rows: SweepRow[] = [], maps: LoamRun["maps"] = []
    let rank = 0
    episode.steps.forEach((step, k) => {
        const map = loam.map
        const record = loam.update(step)
        if (!record) return
        if (loam.map !== map) {
            maps.push({edges: flat(loam.map[0]), planes: flat(loam.map[1])})
            rank = record.mapping?.rank ?? 6
        }
        const {features, corrected} = record
        rows.push({
            truth: truth[k], walked: walked[k], pose: loam.pose, odometry: loam.odometryPose, cloud: flat(corrected), edges: features.edges,
            planes: features.planes, ground: features.ground.flatMap((is, i) => is ? [i] : []), map: maps.length - 1, rank,
            error: length(minus(loam.pose.t, truth[k].t)), odometryError: length(minus(loam.odometryPose.t, truth[k].t)),
            turned: length(so3Log(compose(inverse(truth[k]), loam.pose).r)),
        })
    })
    return {rows, maps}
}
