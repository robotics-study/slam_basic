import {length, minus, moved, pointsOf} from "../../../libs/alignment";
import {align, ResidualKind, Settings, Surface} from "../../../libs/algorithms/gicp";
import {GridMap} from "../../../libs/grid";
import {nullVector, singularValues} from "../../../libs/linalg";
import {compose, inverse, se3Exp, so3Log} from "../../../libs/se3";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {Session, sessionOf} from "./session";

// 연속한 두 scan을 세 residual로 정렬한 기록. worker에서 돌린다.

export const KINDS: ResidualKind[] = ["point_to_point", "point_to_plane", "gicp"]
const SIGMA = 0.03
const NEIGHBORS = 20
const STRIDE = 4            // source에서 정렬에 쓰는 점의 간격
const MAX_ITERATIONS = 60

export interface PairFit {
    kind: ResidualKind
    poses: Pose3[]          // iterate마다 target 좌표에서 본 source의 pose. 첫 원소는 시작 pose다
    position: number[]      // 실제 운동과의 위치 차이(m)
    rotation: number[]      // 실제 운동과의 회전 차이(rad)
    rank: number            // 마지막 iterate에서 갱신한 방향의 수
    weakest: number         // Σw/σ²로 나눈 H의 가장 작은 eigenvalue
    direction: Vec3         // 그 eigenvector의 병진 성분. target 좌표
}

export interface PairRun {
    target: Vec3[]          // 직전 scan. 그때의 body 좌표
    source: Vec3[]          // 이번 scan. 자기 body 좌표
    before: Pose3           // target을 잰 때의 body pose (world)
    after: Pose3
    fits: PairFit[]
}

const surfaces = new WeakMap<Session, Map<number, Surface>>()

function surfaceOf(session: Session, step: number): Surface {
    const own = surfaces.get(session) ?? new Map<number, Surface>()
    surfaces.set(session, own)
    const known = own.get(step)
    if (known) return known
    const {cloud} = session.episode.steps[step]
    if (!cloud) throw new Error(`step ${step} has no scan`)
    const made = new Surface(moved(session.lidar.mount, pointsOf(session.lidar.decode(cloud).xyz)), NEIGHBORS)
    own.set(step, made)
    return made
}

// step의 scan을 직전 scan에 맞춘다. 시작 pose는 실제 운동에서 forward(m)와 yaw(도)만큼 벗어난다.
export function alignPair(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): PairRun {
    const step = Number(params["step"]), forward = Number(params["forward"]), yaw = Number(params["yaw"]) * Math.PI / 180
    const session = sessionOf(grid, scenario)
    const target = surfaceOf(session, step - 1), source = surfaceOf(session, step)
    const before = session.truth[step - 1], after = session.truth[step]
    const motion = compose(inverse(before), after)
    const start = compose(motion, {r: se3Exp([0, 0, 0], [0, 0, yaw]).r, t: [forward, 0, 0]})
    const chosen = <V>(all: V[]): V[] => all.filter((_, i) => i % STRIDE === 0)
    const points = chosen(source.points), normals = chosen(source.normals)
    const fits = KINDS.map((kind): PairFit => {
        const settings: Settings = {
            residual: kind, sigma: SIGMA, dMax: Math.max(1, 2 * Math.abs(forward)), threshold: 0,
            minInformation: Number(params["min_information"]), eps: 1e-5, maxIterations: MAX_ITERATIONS,
        }
        const {pose, history} = align(points, normals, target, start, settings)
        const poses = [...history.map((h) => h.pose), pose]
        const errors = poses.map((p) => compose(inverse(motion), p))
        const last = history.at(-1)
        const vector = last ? nullVector(last.information) : [0, 0, 0, 0, 0, 0]
        return {
            kind, poses, position: poses.map((p) => length(minus(p.t, motion.t))),
            rotation: errors.map(({r}) => length(so3Log(r))),
            rank: last?.rank ?? 0,
            weakest: last ? (singularValues(last.information).at(-1) ?? 0) * SIGMA * SIGMA / last.pairs : 0,
            direction: [vector[0], vector[1], vector[2]],
        }
    })
    return {target: target.points, source: source.points, before, after, fits}
}
