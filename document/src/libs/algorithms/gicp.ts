// python/slam/registration/gicp.py의 미러 — 연속한 LiDAR scan 사이의 Generalized ICP(Segal, Haehnel & Thrun, RSS 2009).
// 짝지은 두 점의 차이 e의 비용은 eᵀ M e이고, M을 바꾸면 point-to-point ICP와 point-to-plane ICP가 된다.
//   point_to_point  M = I / σ²
//   point_to_plane  M = n nᵀ / σ²  (n은 target의 normal)
//   gicp            M = (C_B + R C_A Rᵀ)⁻¹,  C = I − (1 − σ²) n nᵀ
// 반복마다 현재 pose에서 점을 다시 짝짓고, M을 고정한 채 T ← Exp(ξ) T로 Gauss-Newton 갱신을 한 번 한다.
import {
    largest, minus, moved, NormalEquations, outer, pointsOf, shape, solveDetermined, squaredError,
    stepPose, Symmetric, symmetricInverse, UNIT,
} from "../alignment"
import {firstMotion} from "../deskew"
import {GridMap} from "../grid"
import {KdTree} from "../kdTree"
import {Matrix} from "../leastSquares"
import {Lidar} from "../lidar"
import {evaluate} from "../metrics"
import {cauchy} from "../robustLoss"
import {act, compose, planarPose, rotate, toTrace} from "../se3"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose, Pose3, TraceEvent, Vec3} from "../trace/types"

export type ResidualKind = "point_to_point" | "point_to_plane" | "gicp"

// 점마다 표면의 unit normal을 갖는 point cloud. normal은 가장 가까운 점 neighbors개(자기 포함)가 가장 적게 퍼진 방향이다.
export class Surface {
    readonly tree: KdTree
    readonly normals: Vec3[]

    constructor(readonly points: Vec3[], neighbors: number) {
        this.tree = new KdTree(points)
        this.normals = points.map((p) => shape(points, this.tree.nearest(p, neighbors)).axes[2])
    }
}

export interface Settings {
    residual: ResidualKind;
    sigma: number;
    dMax: number;
    threshold: number; // Cauchy loss의 문턱값 (eᵀMe 단위). 0이면 제곱 오차
    minInformation: number;
    eps: number;
    maxIterations: number;
}

// pose에서 한 번 선형화한 기록.
export interface Iteration {
    pose: Pose3;
    cost: number;
    pairs: number;
    information: Matrix;
    rank: number; // 갱신에 쓴 방향의 수
}

export interface Alignment {
    pose: Pose3;
    history: Iteration[];
}

// source의 normal(자기 좌표)과 target의 normal에서 정한 M.
export function pairInformation(kind: ResidualKind, sigma: number, pose: Pose3, na: Vec3, nb: Vec3): Symmetric {
    const variance = sigma * sigma
    if (kind !== "gicp")
        return (kind === "point_to_point" ? UNIT : outer(nb)).map((v) => v / variance) as Symmetric
    const flat = 1.0 - variance
    const turned = outer(rotate(pose.r, na)), own = outer(nb)
    return symmetricInverse(UNIT.map((u, k) => 2.0 * u - flat * (own[k] + turned[k])) as Symmetric)
}

// target 좌표로 나타낸 source의 pose. 쌍이 여섯보다 적으면 pose를 그대로 둔다.
export function align(source: Vec3[], normals: Vec3[], target: Surface, start: Pose3, s: Settings): Alignment {
    let pose = start
    const history: Iteration[] = []
    for (let it = 0; it < s.maxIterations; it++) {
        const equations = new NormalEquations()
        let cost = 0.0, total = 0.0, pairs = 0
        for (let i = 0; i < source.length; i++) {
            const y = act(pose, source[i])
            const [found] = target.tree.nearest(y, 1, s.dMax)
            if (!found) continue
            const e = minus(y, target.points[found.index])
            const m = pairInformation(s.residual, s.sigma, pose, normals[i], target.normals[found.index])
            const square = squaredError(e, m)
            const weight = s.threshold > 0.0 ? cauchy(square, s.threshold) : 1.0
            equations.add(y, e, m, weight)
            cost += weight * square
            total += weight
            pairs++
        }
        if (pairs < 6) break
        const information = equations.h
        const {x, rank} = solveDetermined(information, equations.b, s.minInformation * total / (s.sigma * s.sigma))
        history.push({pose, cost, pairs, information, rank})
        pose = compose(stepPose(x), pose)
        if (largest(x) <= s.eps) break
    }
    return {pose, history}
}

export const settingsOf = (params: Record<string, ParamValue>): Settings => ({
    residual: params["residual"] as ResidualKind, sigma: Number(params["sigma"]), dMax: Number(params["d_max"]),
    threshold: Number(params["threshold"]), minInformation: Number(params["min_information"]),
    eps: Number(params["eps"]), maxIterations: Number(params["max_iterations"]),
})

// 데모와 같은 계약: (맵, 시나리오, 파라미터) → 완전한 이벤트 스트림.
export function runGicp(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const settings = settingsOf(params)
    const neighbors = Number(params["neighbors"]), stride = Number(params["stride"])
    const episode = episodeOf(grid, scenario)
    if (!episode.lidar || !episode.start || episode.tick === null) throw new Error("gicp needs a lidar scenario")
    const lidar = new Lidar(episode.lidar, episode.tick)
    let pose = episode.start.pose
    let motion = firstMotion(episode.start, (episode.lidar.every ?? 1) * episode.tick)
    let previous: Surface | null = null
    const poses: Pose[] = []
    const events: TraceEvent[] = [
        {seq: 0, event: "run_started", algorithm: "gicp", params: {...params}, seed: scenario.seed, sensor: scenario.sensor},
    ]
    for (const step of episode.steps) {
        events.push({seq: events.length, event: "step_observed", ...step})
        if (step.cloud) {
            const scan: Surface = new Surface(moved(lidar.mount, pointsOf(lidar.decode(step.cloud).xyz)), neighbors)
            if (previous) {
                const chosen = (_: Vec3, i: number): boolean => i % stride === 0
                motion = align(scan.points.filter(chosen), scan.normals.filter(chosen), previous, motion, settings).pose
            }
            // 첫 scan은 앞의 scan이 없으므로 출발 속도의 운동을 그대로 쓴다.
            pose = compose(pose, motion)
            previous = scan
        }
        poses.push(planarPose(pose))
        events.push(
            {seq: events.length, event: "pose_estimated", t: step.t, pose: planarPose(pose)},
            {seq: events.length + 1, event: "pose3_estimated", t: step.t, pose3: toTrace(pose)},
        )
    }
    events.push({seq: events.length, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}
