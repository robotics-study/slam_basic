// python/slam/lidar_odometry/loam.py의 미러 — edge feature와 plane feature로 하는 LiDAR odometry와 mapping (Zhang & Singh, LOAM,
// RSS 2014), 그리고 ground를 먼저 나누는 변형 (Shan & Englot, LeGO-LOAM, IROS 2018).
// point-to-line 거리와 point-to-plane 거리의 제곱은 projector P = I − u uᵀ, P = n nᵀ로 eᵀ P e라고 쓸 수 있으므로 odometry와 mapping이
// 같은 normal equation을 쓴다.
import {
    cross, divided, largest, length, minus, moved, NormalEquations, outer, pointsOf, solveDetermined, squaredError, stepPose,
} from "../alignment"
import {constantVelocity, deskew, firstMotion} from "../deskew"
import {GridMap} from "../grid"
import {KdTree, voxelFilter} from "../kdTree"
import {Matrix, Vector, zeros} from "../leastSquares"
import {Lidar, PointCloud} from "../lidar"
import {extract, Features, lineProjector, mapPairs, Pair} from "../lidarFeatures"
import {evaluate} from "../metrics"
import {act, compose, IDENTITY, inverse, multiply, planarPose, toTrace} from "../se3"
import {Episode, episodeOf, Step} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Pose, Pose3, TraceEvent, Vec3} from "../trace/types"

// tan²(10°). 위아래로 이웃한 두 return을 ground로 보는 가장 큰 경사다.
const GROUND_SLOPE = 0.031091204125763377
// 직선의 둘째 점과 평면의 셋째 점을 찾는 ring의 범위.
const RING_REACH = 2

// 센서보다 아래에 있고, 같은 column에서 한 ring 위나 아래의 return과 잇는 선이 10° 이하로 기운 return.
export function groundReturns(points: Vec3[], ring: ArrayLike<number>, column: number[], rings: number): boolean[] {
    const at = new Map<number, number>()
    points.forEach((_, i) => at.set(column[i] * rings + ring[i], i))
    const out = points.map(() => false)
    for (const [key, low] of at) {
        const high = key % rings === rings - 1 ? undefined : at.get(key + 1)
        if (high === undefined || points[high][2] >= 0.0) continue
        const [x, y, z] = minus(points[high], points[low])
        if (z * z <= GROUND_SLOPE * (x * x + y * y)) out[low] = out[high] = true
    }
    return out
}

// ring[first]에서 low개 이상 high개 이하 떨어진 ring에 있는, y에서 가장 가까운 target.
function nearestOnRings(y: Vec3, targets: Vec3[], ring: number[], first: number, low: number, high: number): number {
    let best = -1, nearest = Infinity
    for (let i = 0; i < targets.length; i++) {
        const apart = Math.abs(ring[i] - ring[first])
        if (apart < low || apart > high || i === first) continue
        const p = targets[i]
        const x = y[0] - p[0], v = y[1] - p[1], z = y[2] - p[2]
        const square = x * x + v * v + z * z
        if (square < nearest) {
            nearest = square
            best = i
        }
    }
    return best
}

// 직전 sweep에서 가장 가까운 edge 점과, 가까운 다른 ring의 가장 가까운 edge 점을 지나는 직선.
export function linePairs(y: Vec3[], ring: number[], tree: KdTree, dMax: number): Pair[] {
    const targets = tree.points
    return y.flatMap((p, who) => {
        const [found] = tree.nearest(p, 1, dMax)
        if (!found) return []
        const second = nearestOnRings(p, targets, ring, found.index, 1, RING_REACH)
        if (second < 0) return []
        const u = minus(targets[second], targets[found.index])
        return [{who, q: targets[found.index], projector: lineProjector(divided(u, length(u)))}]
    })
}

// 직전 sweep에서 가장 가까운 plane 점, 같은 ring의 다음 점, 가까운 다른 ring의 가장 가까운 점을 지나는 평면.
export function planePairs(y: Vec3[], ring: number[], tree: KdTree, dMax: number): Pair[] {
    const targets = tree.points
    return y.flatMap((p, who) => {
        const [found] = tree.nearest(p, 1, dMax)
        if (!found) return []
        const second = nearestOnRings(p, targets, ring, found.index, 0, 0)
        const third = nearestOnRings(p, targets, ring, found.index, 1, RING_REACH)
        if (second < 0 || third < 0) return []
        const q = targets[found.index]
        const normal = cross(minus(targets[second], q), minus(targets[third], q))
        const size = length(normal)
        return size > 0.0 ? [{who, q, projector: outer(divided(normal, size))}] : []
    })
}

export interface Solver {
    sigma: [number, number]; // 직선까지, 평면까지의 거리의 표준편차
    cutoff: number; // bisquare 가중치가 0이 되는 거리 (표준편차의 배수)
    minInformation: number;
    eps: number;
    maxIterations: number;
}

export interface Solution {
    pose: Pose3;
    poses: Pose3[]; // 반복마다 그 앞의 pose
    pairs: [number, number]; // 마지막 반복의 직선과 평면의 수
    rank: number;
    information: Matrix; // 마지막 반복의 H를 가중치의 합으로 나눈 것
}

// [edge feature, plane feature]
export type Clouds = [Vec3[], Vec3[]]

const ALL = [{free: [0, 1, 2, 3, 4, 5], used: [true, true]}]
// LeGO-LOAM: ground로 z, roll, pitch를 구한 뒤 edge로 x, y, yaw를 구한다.
const TWO_STEPS = [{free: [2, 3, 4], used: [false, true]}, {free: [0, 1, 5], used: [true, false]}]

// 성분 free만 구한다. 나머지는 0이다.
function restricted(h: Matrix, b: Vector, free: number[], minimum: number): { x: Vector; rank: number } {
    const {x, rank} = solveDetermined(free.map((r) => free.map((c) => h[r][c])), free.map((r) => b[r]), minimum)
    const out = [0, 0, 0, 0, 0, 0]
    free.forEach((r, k) => (out[r] = x[k]))
    return {x: out, rank}
}

// 갱신 x를 적용한다. 회전의 중심은 pivot이다.
function movedAbout(pivot: Vec3, x: Vector, pose: Pose3): Pose3 {
    const step = stepPose(x)
    const t = act(step, minus(pose.t, pivot))
    return {r: multiply(step.r, pose.r), t: [t[0] + pivot[0], t[1] + pivot[1], t[2] + pivot[2]]}
}

// start에서 반복한다. place는 feature를 pose로 옮기고 pair는 직선이나 평면을 찾는다. 반복마다 다시 짝짓는다. share는 feature가 sweep의 어느
// 비율에서 측정됐는지다. 운동이 ξ만큼 바뀌면 그 점은 share · ξ만큼 움직인다. 회전의 중심은 처음 위치다. 중심이 멀면 작은 회전이 점을
// 병진처럼 옮겨 H에서 둘을 구별할 수 없다.
export function align(start: Pose3, place: (pose: Pose3) => Clouds, pair: (y: Vec3[], line: boolean) => Pair[],
                      share: [number[], number[]], solver: Solver, twoSteps = false): Solution {
    const out: Solution = {pose: start, poses: [], pairs: [0, 0], rank: 0, information: zeros(6, 6)}
    for (const {free, used} of twoSteps ? TWO_STEPS : ALL) {
        for (let it = 0; it < solver.maxIterations; it++) {
            const clouds = place(out.pose)
            const found = clouds.map((y, kind) => used[kind] ? pair(y, kind === 0) : [])
            out.pairs = [found[0].length, found[1].length]
            if (out.pairs[0] + out.pairs[1] < free.length) break
            const equations = new NormalEquations()
            let total = 0.0
            found.forEach((pairs, kind) => {
                const scale = 1.0 / (solver.sigma[kind] * solver.sigma[kind])
                for (const {who, q, projector} of pairs) {
                    const y = clouds[kind][who], e = minus(y, q)
                    const near = 1.0 - scale * squaredError(e, projector) / (solver.cutoff * solver.cutoff)
                    // sweep의 비율 s에서 측정한 점의 Jacobian은 s J다. H에는 s², b에는 s가 곱해진다.
                    const s = share[kind][who]
                    const weight = scale * (near > 0.0 ? near * near : 0.0) * s * s
                    equations.add(minus(y, start.t), divided(e, s), projector, weight)
                    total += weight
                }
            })
            if (total === 0.0) break
            out.poses.push(out.pose)
            const h = equations.h
            const {x, rank} = restricted(h, equations.b, free, solver.minInformation * total)
            out.rank = rank
            out.information = h.map((row) => row.map((v) => v / total))
            out.pose = movedAbout(start.t, x, out.pose)
            if (largest(x) <= solver.eps) break
        }
    }
    return out
}

// 직전 sweep의 target. 그 sweep이 끝날 때의 body 좌표로 보정돼 있다.
interface Sweep {
    trees: [KdTree, KdTree];
    rings: [number[], number[]];
}

// sweep 하나를 처리한 기록. 데모가 그린다.
export interface SweepRecord {
    features: Features;
    corrected: Vec3[];
    odometry: Solution | null;
    mapping: Solution | null;
}

export class Loam {
    private readonly lidar: Lidar
    private readonly period: number
    private readonly lego: boolean
    private readonly joint: boolean
    private readonly window: number
    private readonly threshold: number
    private readonly dMax: number
    private readonly mapEvery: number
    private readonly voxel: [number, number]
    private readonly odometrySolver: Solver
    private readonly mapSolver: Solver
    private motion: Pose3
    private odometry: Pose3 = {r: IDENTITY, t: [0, 0, 0]} // odometry만으로 구한, 출발 좌표에서의 pose
    private readonly start: Pose3
    private correction: Pose3 // 출발 좌표의 world pose. mapping이 고친다
    private previous: Sweep | null = null
    private sweeps = 0
    map: Clouds = [[], []]

    constructor(params: Record<string, ParamValue>, episode: Episode) {
        const {lidar, start, tick} = episode
        if (!lidar || !start || tick === null) throw new Error("loam needs a lidar scenario")
        this.lidar = new Lidar(lidar, tick)
        this.period = (lidar.every ?? 1) * tick
        this.lego = params["variant"] === "lego_loam"
        this.joint = params["distortion"] === "joint"
        this.window = Number(params["window"])
        this.threshold = Number(params["curvature"])
        this.dMax = Number(params["d_max"])
        this.mapEvery = Number(params["map_every"])
        this.voxel = [Number(params["voxel_edge"]), Number(params["voxel_plane"])]
        this.odometrySolver = {
            sigma: [Number(params["sigma_edge"]), Number(params["sigma_plane"])], cutoff: Number(params["cutoff"]),
            minInformation: Number(params["min_information_odometry"]), eps: Number(params["eps"]),
            maxIterations: Number(params["max_iterations"]),
        }
        this.mapSolver = {...this.odometrySolver, minInformation: Number(params["min_information_map"])}
        this.motion = firstMotion(start, this.period)
        this.start = this.correction = start.pose
    }

    get pose(): Pose3 {
        return compose(this.correction, this.odometry)
    }

    // mapping의 보정 없이 odometry만 이어 붙인 pose.
    get odometryPose(): Pose3 {
        return compose(this.start, this.odometry)
    }

    update(step: Step): SweepRecord | null {
        return step.cloud ? this.add(this.lidar.decode(step.cloud)) : null
    }

    private add({xyz, ring, offset}: PointCloud): SweepRecord {
        const {mount, config, offsets} = this.lidar
        const raw = pointsOf(xyz)
        const column = this.lego ? Array.from(offset, (o) => offsets.indexOf(o)) : []
        const ground = this.lego ? groundReturns(raw, ring, column, config.rings) : undefined
        const features = extract(raw, ring, this.window, this.threshold, this.voxel[1], ground)
        const points = moved(mount, raw)
        const odometry = this.previous && this.align(this.previous, points, offset, features)
        if (odometry) this.motion = odometry.pose
        // 첫 sweep은 앞의 sweep이 없으므로 출발 속도의 운동을 그대로 쓴다.
        this.odometry = compose(this.odometry, this.motion)
        const corrected = deskew(points, offset, constantVelocity(this.motion, this.period))
        const rows = [features.edgeTargets, features.planeTargets]
        const [edges, planes] = rows.map((own) => new KdTree(own.map((i) => corrected[i])))
        this.previous = {
            trees: [edges, planes], rings: [rows[0].map((i) => ring[i]), rows[1].map((i) => ring[i])],
        }
        const mapping = this.sweeps % this.mapEvery === 0 ? this.mapping(corrected, features) : null
        this.sweeps++
        return {features, corrected, odometry, mapping}
    }

    private align({trees, rings}: Sweep, points: Vec3[], offset: Float64Array, features: Features): Solution {
        const rows = [features.edges, features.planes]
        const own = rows.map((r) => r.map((i) => points[i])), times = rows.map((r) => r.map((i) => offset[i]))
        const share = times.map((t) => t.map((o) => this.joint ? 1.0 + o / this.period : 1.0))
        const place = (motion: Pose3): Clouds => {
            const poseAt = constantVelocity(this.joint ? motion : this.motion, this.period)
            return [moved(motion, deskew(own[0], times[0], poseAt)), moved(motion, deskew(own[1], times[1], poseAt))]
        }
        const pair = (y: Vec3[], line: boolean): Pair[] =>
            line ? linePairs(y, rings[0], trees[0], this.dMax) : planePairs(y, rings[1], trees[1], this.dMax)
        return align(this.motion, place, pair, [share[0], share[1]], this.odometrySolver, this.lego)
    }

    private mapping(corrected: Vec3[], features: Features): Solution | null {
        let pose = this.pose
        let solution: Solution | null = null
        if (this.map[0].length + this.map[1].length > 0) {
            const trees = this.map.map((part) => new KdTree(part))
            const edges = features.edges.map((i) => corrected[i]), planes = features.planes.map((i) => corrected[i])
            solution = align(pose, (t) => [moved(t, edges), moved(t, planes)],
                             (y, line) => mapPairs(y, trees[line ? 0 : 1], line),
                             [edges.map(() => 1.0), planes.map(() => 1.0)], this.mapSolver)
            pose = solution.pose
            this.correction = compose(pose, inverse(this.odometry))
        }
        this.map = [features.edgeTargets, features.planeTargets].map((rows, kind) => {
            const grown = [...this.map[kind], ...moved(pose, rows.map((i) => corrected[i]))]
            return voxelFilter(grown, this.voxel[kind]).map((i) => grown[i])
        }) as Clouds
        return solution
    }
}

// 데모와 같은 계약: (맵, 시나리오, 파라미터) → 완전한 이벤트 스트림.
export function runLoam(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const episode = episodeOf(grid, scenario)
    const loam = new Loam(params, episode)
    const poses: Pose[] = []
    const events: TraceEvent[] = [
        {seq: 0, event: "run_started", algorithm: "loam", params: {...params}, seed: scenario.seed, sensor: scenario.sensor},
    ]
    for (const step of episode.steps) {
        loam.update(step)
        const pose = planarPose(loam.pose)
        poses.push(pose)
        events.push(
            {seq: events.length, event: "step_observed", ...step},
            {seq: events.length + 1, event: "pose_estimated", t: step.t, pose},
            {seq: events.length + 2, event: "pose3_estimated", t: step.t, pose3: toTrace(loam.pose)},
        )
    }
    events.push({seq: events.length, event: "run_finished", metrics: evaluate({poses}, episode)})
    return events
}
