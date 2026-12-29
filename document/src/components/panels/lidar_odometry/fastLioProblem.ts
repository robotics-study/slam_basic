import {length, minus, moved, pointsOf} from "../../../libs/alignment";
import {FastLio} from "../../../libs/algorithms/fast-lio";
import {deskew} from "../../../libs/deskew";
import {GridMap} from "../../../libs/grid";
import {compose, inverse, so3Log} from "../../../libs/se3";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {flat} from "./packed";
import {sessionOf} from "./session";

// 시나리오 전체에 FAST-LIO를 돌린 기록. worker에서 돌린다.

export interface FastLioRow {
    truth: Pose3
    walked: number          // 지금까지 걸은 거리(m)
    pose: Pose3
    cloud: Float32Array     // 필터가 보정한 sweep 전체, body 좌표
    features: Float32Array  // 평면과 짝지은 feature, body 좌표
    unused: Float32Array    // 짝짓지 못한 feature
    iterations: number
    map: number             // 이 sweep까지 저장한 마지막 지도의 번호
    error: number           // 위치 오차(m)
    turned: number          // 회전 오차(rad)
    rate: number            // sweep 동안의 실제 평균 각속도(rad/s)
}

export interface FastLioRun {
    rows: FastLioRow[]
    maps: Float32Array[]
}

// 지도는 sweep마다 조금씩만 자라므로 이만큼마다 하나씩 보낸다.
const MAP_EVERY = 5

export function trackFastLio(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): FastLioRun {
    const {episode, lidar, period, truth, walked} = sessionOf(grid, scenario)
    const filter = new FastLio(params, episode)
    const rows: FastLioRow[] = [], maps: Float32Array[] = []
    let last = truth[0]
    episode.steps.forEach((step, k) => {
        const record = filter.update(step)
        if (!record || !step.cloud) return
        if (rows.length % MAP_EVERY === 0) maps.push(flat(filter.map))
        const {xyz, offset} = lidar.decode(step.cloud)
        const seen: Vec3[] = moved(lidar.mount, pointsOf(xyz))
        const used = new Set(record.used)
        const turn = (from: Pose3, to: Pose3) => length(so3Log(compose(inverse(from), to).r))
        rows.push({
            truth: truth[k], walked: walked[k], pose: filter.pose, map: maps.length - 1,
            cloud: flat(params["compensation"] === "backward" ? deskew(seen, offset, record.poseAt) : seen),
            features: flat(record.features.filter((_, i) => used.has(i))),
            unused: flat(record.features.filter((_, i) => !used.has(i))),
            iterations: record.update ? record.update.iterates.length - 1 : 0,
            error: length(minus(filter.pose.t, truth[k].t)), turned: turn(truth[k], filter.pose), rate: turn(last, truth[k]) / period,
        })
        last = truth[k]
    })
    return {rows, maps}
}
