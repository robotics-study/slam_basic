// python/slam/lidar_odometry/fast_lio2.py의 미러 — raw point를 ikd-Tree의 지도에 registration하는 LiDAR-inertial odometry (Xu, Cai, He, Lin &
// Zhang, FAST-LIO2, T-RO 38(4), 2022). filter는 FAST-LIO와 같다. feature를 고르지 않고 return을 stride개마다 하나씩 그대로 쓰며, 지도는 한 변이
// resolution인 정육면체마다 중심에 가장 가까운 점 하나를 가진다. 지도가 덮는 정육면체 영역은 LiDAR를 따라 옮겨 가고, 벗어난 점은 지운다.
// LiDAR와 IMU 사이의 extrinsic은 논문에서는 상태와 함께 추정하지만 여기서는 주어진다.
import {moved, pointsOf} from "../alignment"
import {deskew} from "../deskew"
import {GridMap} from "../grid"
import {IkdTree} from "../ikdTree"
import {Lidar, PointCloud} from "../lidar"
import {LidarInertialFilter, runLidarInertial, SweepRecord} from "../lidarInertial"
import {act} from "../se3"
import {Episode, episodeOf, Step} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose3, TraceEvent, Vec3} from "../trace/types"

export type Box = [low: Vec3, high: Vec3]

// 지도가 덮는 정육면체 영역.
export class MapRegion {
    low: Vec3
    high: Vec3
    private readonly ball: number
    private readonly shift: number

    constructor(center: Vec3, side: number, reach: number, relaxation: number) {
        if (side <= 2 * relaxation * reach) throw new Error("map_side must exceed 2 * relaxation * range_max")
        this.ball = relaxation * reach
        this.shift = (relaxation - 1) * reach
        const half = 0.5 * side
        this.low = center.map((c) => c - half) as Vec3
        this.high = center.map((c) => c + half) as Vec3
    }

    // center를 둘러싼 구가 면에 닿은 축마다 영역을 옮긴다. 더는 덮지 않는 상자를 돌려준다.
    follow(center: Vec3): Box[] {
        const left: Box[] = []
        for (let k = 0; k < 3; k++) {
            const low: Vec3 = [...this.low], high: Vec3 = [...this.high]
            const toLow = center[k] - this.low[k] <= this.ball
            if (!toLow && !(this.high[k] - center[k] <= this.ball)) continue
            const shift = toLow ? -this.shift : this.shift
            this.low = this.low.map((c, i) => i === k ? c + shift : c) as Vec3
            this.high = this.high.map((c, i) => i === k ? c + shift : c) as Vec3
            if (toLow) low[k] = this.high[k]
            else high[k] = this.low[k]
            left.push([low, high])
        }
        return left
    }
}

export interface MapRecord extends SweepRecord {
    deleted: Box[]; // 이번 sweep에 지도에서 지운 상자
}

export class FastLio2 {
    private readonly lidar: Lidar
    private readonly stride: number
    private readonly resolution: number
    private readonly filter: LidarInertialFilter
    readonly region: MapRegion
    readonly tree: IkdTree

    constructor(params: Record<string, ParamValue>, episode: Episode) {
        const {lidar, start, tick} = episode
        if (!lidar || !start || tick === null) throw new Error("fast_lio2 needs a lidar scenario")
        const get = (name: string): number => Number(params[name])
        this.lidar = new Lidar(lidar, tick)
        this.stride = get("stride")
        this.resolution = get("resolution")
        this.filter = new LidarInertialFilter(params, start)
        this.region = new MapRegion(this.center, get("map_side"), lidar.range_max, get("relaxation"))
        this.tree = new IkdTree([], get("balance"), get("deletion"))
    }

    get belief() {
        return this.filter.belief
    }

    get pose(): Pose3 {
        return this.filter.pose
    }

    get map(): Vec3[] {
        return this.tree.slots().map((s) => this.tree.points[s])
    }

    // world에서 LiDAR의 위치.
    private get center(): Vec3 {
        return act(this.pose, this.lidar.mount.t)
    }

    update(step: Step): MapRecord | null {
        this.filter.propagate(step.imu ?? [])
        if (!step.cloud) return null
        const deleted = this.region.follow(this.center)
        for (const [low, high] of deleted) this.tree.deleteBox(low, high)
        return {...this.add(this.lidar.decode(step.cloud)), deleted}
    }

    private add({xyz, offset}: PointCloud): SweepRecord {
        const raw = pointsOf(xyz), kept = raw.map((_, i) => i).filter((i) => i % this.stride === 0)
        const poseAt = this.filter.endSweep()
        const features = deskew(moved(this.lidar.mount, kept.map((i) => raw[i])), kept.map((i) => offset[i]), poseAt)
        const prior = this.belief
        const {update, used} = this.tree.size > 0 ? this.filter.correct(features, this.tree) : {update: null, used: []}
        for (const p of moved(this.pose, features)) this.tree.insertDownsampled(p, this.resolution)
        return {features, used, prior, update, poseAt}
    }
}

export function runFastLio2(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    return runLidarInertial("fast_lio2", new FastLio2(params, episode), episode, scenario, params)
}
