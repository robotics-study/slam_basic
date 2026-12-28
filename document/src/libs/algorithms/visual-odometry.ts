// python/slam/visual_slam/visual_odometry.py의 미러 — keyframe을 쓰는 feature 기반 visual odometry. frame마다 최근 keyframe이 보는
// 점과 match해 P3P와 RANSAC으로 pose를 구하고(Nistér, Naroditsky & Bergen, CVPR 2004의 3D-to-2D), 보이는 점이 줄면 keyframe과 새
// 점을 더한 뒤 최근 keyframe을 bundle adjustment로 보정한다. 전에 지나간 곳을 알아보지 않으므로 오차가 계속 커진다.
import {GridMap} from "../grid"
import {ScenarioJson} from "../trace/load"
import {Pose3, TraceEvent} from "../trace/types"
import {Located, Params, Seen, VisualEstimator} from "../visualMap"
import {runVisual} from "../visualRun"

export class VisualOdometry extends VisualEstimator {
    private readonly window: number

    constructor(params: Params, bodyCamera: Pose3) {
        super(params, bodyCamera)
        this.window = Number(params["window"])
    }

    private latest(): number[] {
        const n = this.map.keyframes.length, first = Math.max(0, n - this.window)
        return Array.from({length: n - first}, (_, i) => first + i)
    }

    protected track(features: Seen[]): Located | null {
        return this.map.locate(features, this.map.pointsOf(this.latest()), this.rng)
    }

    protected grow(k: number): void {
        const others = this.latest().filter((i) => i !== k)
        this.map.associate(k, this.map.pointsOf(others))
        if (this.settings.stereo) this.map.addStereoPoints(k)
        for (const other of others) this.map.triangulatePair(other, k)
        this.map.adjust(this.latest())
    }
}

export const runVisualOdometry = (grid: GridMap, scenario: ScenarioJson, params: Params): TraceEvent[] =>
    runVisual("visual_odometry", grid, scenario, params, (camera) => new VisualOdometry(params, camera))
