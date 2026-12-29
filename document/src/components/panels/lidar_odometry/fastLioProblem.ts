import {length, minus, moved, pointsOf} from "../../../libs/alignment";
import {FastLio} from "../../../libs/algorithms/fast-lio";
import {Box, FastLio2} from "../../../libs/algorithms/fast-lio2";
import {deskew} from "../../../libs/deskew";
import {GridMap} from "../../../libs/grid";
import {SweepRecord} from "../../../libs/lidarInertial";
import {compose, inverse, so3Log} from "../../../libs/se3";
import {Episode, Step} from "../../../libs/sim";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {flat} from "./packed";
import {sessionOf} from "./session";

// 시나리오 전체에 FAST-LIO나 FAST-LIO2를 돌린 기록. worker에서 돌린다.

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
    tree?: TreeState        // FAST-LIO2의 지도
}

export interface TreeState {
    size: number            // 지우지 않은 점의 수
    height: number
    rebuilt: number         // 이 sweep에 다시 만든 subtree의 점 수
    region: Box             // 지도가 덮는 영역
    deleted: Box[]          // 이 sweep에 지운 상자
}

export interface FastLioRun {
    rows: FastLioRow[]
    maps: Float32Array[]
}

// 지도는 sweep마다 조금씩만 자라므로 이만큼마다 하나씩 보낸다.
const MAP_EVERY = 5

interface Estimator {
    readonly pose: Pose3
    readonly map: Vec3[]
    update(step: Step): SweepRecord | null
}

function track<E extends Estimator>(grid: GridMap, scenario: ScenarioJson, start: (episode: Episode) => E, compensated: boolean,
                                    treeOf?: (filter: E) => TreeState): FastLioRun {
    const {episode, lidar, period, truth, walked} = sessionOf(grid, scenario)
    const filter = start(episode)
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
            cloud: flat(compensated ? deskew(seen, offset, record.poseAt) : seen),
            features: flat(record.features.filter((_, i) => used.has(i))),
            unused: flat(record.features.filter((_, i) => !used.has(i))),
            iterations: record.update ? record.update.iterates.length - 1 : 0,
            error: length(minus(filter.pose.t, truth[k].t)), turned: turn(truth[k], filter.pose), rate: turn(last, truth[k]) / period,
            tree: treeOf?.(filter),
        })
        last = truth[k]
    })
    return {rows, maps}
}

export const trackFastLio = (grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): FastLioRun =>
    track(grid, scenario, (episode) => new FastLio(params, episode), params["compensation"] === "backward")

export function trackFastLio2(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): FastLioRun {
    let before = 0
    return track(grid, scenario, (episode) => new FastLio2(params, episode), true, ({tree, region, deleted}): TreeState => {
        const rebuilt = tree.rebuilt - before
        before = tree.rebuilt
        return {size: tree.size, height: tree.height(), rebuilt, region: [region.low, region.high], deleted}
    })
}
