// python/slam/lidar_odometry/fast_lio.py의 미러 — iterated error-state Kalman filter로 하는 tightly coupled LiDAR-inertial odometry
// (Xu & Zhang, FAST-LIO, RA-L 6(2), 2021). sweep마다 IMU로 상태를 forward propagation하고, 같은 sample을 뒤로 적분해 점을 sweep의 끝으로
// 옮긴 뒤, 지도의 평면까지의 거리로 상태를 보정하고 지도에 점을 더한다. motion이 constant_velocity이면 IMU 없이 직전 sweep의 운동이
// 이어진다고 보는 정렬이고, 비교에 쓴다.
import {moved, pointsOf} from "../alignment"
import {constantVelocity, deskew, firstMotion} from "../deskew"
import {GridMap} from "../grid"
import {KdTree, voxelFilter} from "../kdTree"
import {Matrix} from "../leastSquares"
import {Lidar, PointCloud} from "../lidar"
import {extract} from "../lidarFeatures"
import {diagonal, LidarInertialFilter, runLidarInertial, SweepRecord} from "../lidarInertial"
import {compose, inverse, se3Exp, se3Log} from "../se3"
import {Episode, episodeOf, Step} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose3, TraceEvent, Vec3} from "../trace/types"

export class FastLio {
    private readonly lidar: Lidar
    private readonly period: number
    private readonly inertial: boolean
    private readonly compensated: boolean
    private readonly assumedCov: Matrix
    private readonly window: number
    private readonly threshold: number
    private readonly voxel: number
    private readonly filter: LidarInertialFilter
    private motion: Pose3
    map: Vec3[] = []

    constructor(params: Record<string, ParamValue>, episode: Episode) {
        const {lidar, start, tick} = episode
        if (!lidar || !start || tick === null) throw new Error("fast_lio needs a lidar scenario")
        const get = (name: string): number => Number(params[name])
        this.lidar = new Lidar(lidar, tick)
        this.period = (lidar.every ?? 1) * tick
        this.inertial = params["motion"] === "imu"
        this.compensated = params["compensation"] === "backward"
        this.assumedCov = diagonal([get("sigma_turn"), get("sigma_step"), 0, 0, 0, 0])
        this.window = get("window")
        this.threshold = get("curvature")
        this.voxel = get("voxel")
        this.motion = firstMotion(start, this.period)
        this.filter = new LidarInertialFilter(params, start)
    }

    get belief() {
        return this.filter.belief
    }

    get pose(): Pose3 {
        return this.filter.pose
    }

    update(step: Step): SweepRecord | null {
        if (this.inertial) this.filter.propagate(step.imu ?? [])
        return step.cloud ? this.add(this.lidar.decode(step.cloud)) : null
    }

    private add({xyz, ring, offset}: PointCloud): SweepRecord {
        const previous = this.pose
        if (!this.inertial) this.assumeConstantVelocity()
        const raw = pointsOf(xyz)
        const found = extract(raw, ring, this.window, this.threshold, this.voxel).planeTargets
        const poseAt = this.inertial ? this.filter.endSweep() : constantVelocity(this.motion, this.period)
        let features = moved(this.lidar.mount, found.map((i) => raw[i]))
        if (this.compensated) features = deskew(features, found.map((i) => offset[i]), poseAt)
        const prior = this.belief
        const {update, used} = this.map.length > 0
            ? this.filter.correct(features, new KdTree(this.map)) : {update: null, used: []}
        // 로그를 거치지 않으면 회전 행렬의 반올림 오차가 다음 예측으로 되돌아가 지수적으로 커진다.
        if (!this.inertial) this.motion = se3Exp(...se3Log(compose(inverse(previous), this.pose)))
        const grown = [...this.map, ...moved(this.pose, features)]
        this.map = voxelFilter(grown, this.voxel).map((i) => grown[i])
        return {features, used, prior, update, poseAt}
    }

    // IMU를 적분하는 대신 직전 운동을 되풀이한다.
    private assumeConstantVelocity(): void {
        const {state} = this.belief
        const {r, t} = compose(this.pose, this.motion)
        this.filter.belief = {state: {...state, nav: {...state.nav, r, p: t}}, cov: this.assumedCov}
    }
}

export function runFastLio(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    return runLidarInertial("fast_lio", new FastLio(params, episode), episode, scenario, params)
}
