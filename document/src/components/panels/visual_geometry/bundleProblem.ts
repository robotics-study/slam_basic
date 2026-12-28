import {Bundle, bundleAdjust, bundleAt, normalEquations, Observation, reducedSystem} from "../../../libs/algorithms/bundle-adjustment";
import {cameraPose, disparity} from "../../../libs/camera";
import {GridMap} from "../../../libs/grid";
import {System} from "../../../libs/leastSquares";
import {Rng} from "../../../libs/rng";
import {compose, fromDegrees, se3Exp} from "../../../libs/se3";
import {ScenarioJson} from "../../../libs/trace/load";
import {CameraConfig, ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {furnish, Room, sightsOf} from "./scene";

// bundle adjustment 데모의 문제와 풀이. 카메라가 많으면 100 ms가 넘게 걸리므로 worker에서 돌린다.

const CENTER = [4, 3.25]
const RADIUS = 1.9          // 가운데 기둥을 도는 원(m)
const TURN = 15             // 이웃한 카메라 사이의 각도
const START_ERROR = {position: 0.12, rotation: 0.05, point: 0.25}   // 처음 추정의 σ(m, rad, m)
const HUBER = 2
const BASELINE = 0.12       // room03_camera_loop의 stereo 카메라와 같은 간격(m)
const MAX_ITERATIONS = 40

export interface Knobs {
    cameras: number
    noise: number
    wrong: number
    stereo: boolean
    robust: boolean
    seed: number
}

export const START: Knobs = {cameras: 7, noise: 1, wrong: 0, stereo: true, robust: false, seed: 1}

interface Problem {
    truth: Bundle
    start: Bundle
    observations: Observation[]
    wrong: boolean[]        // 관측마다
}

export function pose(k: number): Pose3 {
    const angle = -90 + TURN * k, a = angle * Math.PI / 180
    return fromDegrees([CENTER[0] + RADIUS * Math.cos(a), CENTER[1] + RADIUS * Math.sin(a), 0, 0, 0, angle + 90])
}

const cameraOf = ({camera}: Room): CameraConfig => ({...camera, baseline: BASELINE})

function problemOf(room: Room, {cameras, noise, wrong, stereo, seed}: Knobs): Problem {
    const camera = cameraOf(room)
    const poses = Array.from({length: cameras}, (_, k) => cameraPose(pose(k), camera))
    const sights = poses.map((p) => sightsOf(room, camera, p))
    // 카메라 한 대에만 보이는 점은 pose에 대해 알려 주는 것이 없다.
    const times = new Map<number, number>()
    for (const {id} of sights.flat()) times.set(id, (times.get(id) ?? 0) + 1)
    const ids = [...times].filter(([, n]) => n > 1).map(([id]) => id).sort((a, b) => a - b)
    const index = new Map(ids.map((id, j) => [id, j]))
    const rng = new Rng(seed)
    const isWrong: boolean[] = []
    const observations = sights.flatMap((seen, i) => seen.flatMap(({id, pixel, p}): Observation[] => {
        const j = index.get(id)
        if (j === undefined) return []
        const u = pixel[0] + rng.gaussian(0, noise), v = pixel[1] + rng.gaussian(0, noise)
        const right = pixel[0] - disparity(camera, p[2]) + rng.gaussian(0, noise)
        const bad = rng.uniform01() < wrong
        const elsewhere = [rng.uniform01() * camera.width, rng.uniform01() * camera.height]
        isWrong.push(bad)
        // 틀린 match는 오른쪽 영상에서 짝을 찾지 못한다.
        return [{pose: i, point: j, pixel: bad ? elsewhere : stereo ? [u, v, right] : [u, v]}]
    }))
    const away = (sigma: number): Vec3 => {
        const x = rng.gaussian(0, sigma), y = rng.gaussian(0, sigma)
        return [x, y, rng.gaussian(0, sigma)]
    }
    const points = ids.map((id) => room.points[id])
    const start = {
        poses: poses.map((p, k) => {
            const rho = away(START_ERROR.position), phi = away(START_ERROR.rotation)
            return k === 0 ? p : compose(p, se3Exp(rho, phi))
        }),
        points: points.map((x): Vec3 => {
            const d = away(START_ERROR.point)
            return [x[0] + d[0], x[1] + d[1], x[2] + d[2]]
        }),
    }
    return {truth: {poses, points}, start, observations, wrong: isWrong}
}

export type BundleRun = ReturnType<typeof solveBundle>

// worker와 주고받는 parameter는 이름마다 값 하나인 표다.
export const paramsOf = (knobs: Knobs): Record<string, ParamValue> => ({...knobs})

function knobsOf(params: Record<string, ParamValue>): Knobs {
    const number = (key: string) => Number(params[key])
    return {
        cameras: number("cameras"), noise: number("noise"), wrong: number("wrong"), seed: number("seed"),
        stereo: params.stereo === true, robust: params.robust === true,
    }
}

export function solveBundle(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>) {
    const room = furnish({grid, scenario}), knobs = knobsOf(params), camera = cameraOf(room)
    const problem = problemOf(room, knobs)
    const {result} = bundleAdjust(camera, problem.start, problem.observations, {
        huber: knobs.robust ? HUBER : null, maxIterations: MAX_ITERATIONS, sigma: Math.max(knobs.noise, 0.5),
    })
    const steps = result.history.filter((h) => h.accepted)
    const count = problem.truth.poses.length
    const system = normalEquations(camera, problem.truth, problem.observations)
    return {...problem, steps, bundles: steps.map((h) => bundleAt(count, h.state)), pattern: patternOf(system, count)}
}

// 변수의 블록 가운데 0이 아닌 것. S의 블록은 두 카메라가 같은 점을 볼 때만 0이 아니다.
function patternOf(system: System, count: number) {
    const free = system.free
    const place = new Map(free.map((v, k) => [v, k]))
    const at = (v: number): number => place.get(v) ?? 0
    const h: Cell[] = [...free.map((v, k): Cell => [k, k, v < count ? "pose" : "point"]),
        ...system.pairs().flatMap(([i, j]): Cell[] => [[at(i), at(j), "shared"], [at(j), at(i), "shared"]])]
    const {poses, s} = reducedSystem(system, count)
    const reduced = poses.flatMap((_, a) => poses.flatMap((__, b): Cell[] =>
        s.slice(6 * a, 6 * a + 6).some((row) => row.slice(6 * b, 6 * b + 6).some((x) => x !== 0)) ? [[a, b, a === b ? "pose" : "filled"]] : []))
    return {size: free.length, h, cameras: poses.length, reduced}
}

export type Cell = [number, number, "pose" | "point" | "shared" | "filled"]
