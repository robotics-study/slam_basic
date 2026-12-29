import {OrbSlam} from "../../../libs/algorithms/orb-slam";
import {VisualOdometry} from "../../../libs/algorithms/visual-odometry";
import {GridMap} from "../../../libs/grid";
import {relativeError} from "../../../libs/metrics";
import {fromTrace} from "../../../libs/se3";
import {Episode, episodeOf} from "../../../libs/sim";
import {actSimilarity, alignPoints, Similarity3} from "../../../libs/similarity";
import {ScenarioJson} from "../../../libs/trace/load";
import {ParamValue, Pose, Pose3, Vec3} from "../../../libs/trace/types";

// visual_slam 데모의 실행. 추정기를 시나리오 전체에 돌리며 스텝마다 지도의 모습을 남긴다. 1초쯤 걸리므로 worker에서 부른다.

export type Algorithm = "visual_odometry" | "orb_slam"

export interface Knobs {
    stereo: boolean
    noise: number       // px
    wrong: number       // feature의 픽셀이 틀릴 확률
    window: number      // visual odometry의 keyframe 수
    first: number       // monocular의 첫 translation(m). 0이면 wheel odometry에서 얻는다
    loops: boolean
    full: boolean
    seed: number
}

export const START: Knobs = {stereo: true, noise: 1, wrong: 0.05, window: 5, first: 0, loops: true, full: true, seed: 42}

// configs/visual_slam/의 기본값.
const COMMON = {
    keyframe_ratio: 0.9, max_hamming: 64, match_ratio: 0.8, reprojection_threshold: 5, confidence: 0.99, max_trials: 200,
    min_inliers: 8, min_parallax_deg: 1.5, start_parallax_deg: 3, min_disparity: 5, huber: 2, max_iterations: 10,
}
const ORB = {
    search_radius: 40, covisibility_min: 8, essential_min: 20, local_keyframes: 8, loop_candidates: 3,
    vocabulary_branching: 10, vocabulary_depth: 3, vocabulary_descriptors: 2000, vocabulary_seed: 1,
}

// reprojection error의 threshold(px). 노이즈가 커지면 맞는 match도 기본값 5 px를 넘으므로 표준편차의 세 배까지 허용한다.
const thresholdFor = (noise: number): number => Math.max(COMMON.reprojection_threshold, 3 * noise)

export const paramsOf = (algorithm: Algorithm, knobs: Knobs): Record<string, ParamValue> => ({algorithm, ...knobs})

export interface Snapshot {
    path: Pose3[]                       // 이 스텝까지의 카메라 pose, 최신 지도로 고친 값
    keyframes: number[]                 // keyframe마다의 스텝
    points: Vec3[]
    edges: Array<[number, number]>      // essential graph (keyframe 번호). visual odometry는 비어 있다
    closures: Array<[number, number]>   // 그 가운데 loop closure
    lost: boolean
}

export interface VisualRun {
    truth: Pose3[]
    bodies: Pose[]
    distance: number[]      // 달린 거리(m)
    steps: Snapshot[]
    live: Vec3[]            // frame이 들어왔을 때 추정한 카메라 중심
    drift: {translation: number; rotation: number} | null   // 1 m마다의 상대 오차
    finite: boolean         // 발산해 숫자가 넘치면 그 앞까지만 담고 false
}

const episodes = new Map<string, Episode>()

function episodeFor(grid: GridMap, scenario: ScenarioJson): Episode {
    const key = JSON.stringify(scenario.camera) + scenario.seed
    const held = episodes.get(key)
    if (held) return held
    const made = episodeOf(grid, scenario)
    episodes.clear()
    episodes.set(key, made)
    return made
}

export function trackVisual(grid: GridMap, scenario: ScenarioJson, knobs: Record<string, ParamValue>): VisualRun {
    const {camera} = scenario
    if (!camera) throw new Error("visual_slam needs a camera scenario")
    const seed = Number(knobs["seed"]), noise = Number(knobs["noise"])
    const episode = episodeFor(grid, {...scenario, seed, camera: {...camera, sigma_pixel: noise, p_outlier: Number(knobs["wrong"])}})
    const {steps, body_camera: bodyCamera} = episode
    if (!bodyCamera) throw new Error("visual_slam needs a camera scenario")
    const [x0, y0, theta] = steps[0].gt
    const params: Record<string, ParamValue> = {
        ...COMMON, ...ORB, reprojection_threshold: thresholdFor(noise), camera_mode: knobs["stereo"] ? "stereo" : "monocular", window: Number(knobs["window"]),
        first_translation: Number(knobs["first"]), loop_closing: knobs["loops"] === true, full_adjustment: knobs["full"] === true,
        width: camera.width, height: camera.height, fx: camera.fx, fy: camera.fy, cx: camera.cx, cy: camera.cy,
        sigma_pixel: noise, baseline: camera.baseline ?? 0, x0, y0, theta_deg: theta * 180 / Math.PI, seed,
    }
    const slam = knobs["algorithm"] === "orb_slam" ? new OrbSlam(params, bodyCamera) : new VisualOdometry(params, bodyCamera)
    const run: VisualRun = {truth: [], bodies: [], distance: [], steps: [], live: [], drift: null, finite: true}
    for (const step of steps) {
        slam.update(step)
        const path = slam.cameraPoses(), points = [...slam.map.points.values()].map((p) => p.position)
        if (![...path.flatMap((p) => p.t), ...points.flat()].every(Number.isFinite)) return {...run, finite: false}
        if (!step.camera_gt) throw new Error("the scenario has no true camera poses")
        const previous = run.bodies[run.bodies.length - 1] ?? step.gt
        run.truth.push(fromTrace(step.camera_gt))
        run.distance.push((run.distance[run.distance.length - 1] ?? 0) + Math.hypot(step.gt[0] - previous[0], step.gt[1] - previous[1]))
        run.bodies.push(step.gt)
        run.live.push(slam.pose.t)
        const orb = slam instanceof OrbSlam
        run.steps.push({
            path, points, keyframes: slam.map.keyframes.map((k) => k.step), lost: slam.lost.includes(step.t),
            edges: orb ? slam.essentialGraph() : [],
            closures: orb ? slam.loops.map(({earlier, newest}): [number, number] => [earlier, newest]) : [],
        })
    }
    const {translation, rotation} = relativeError(slam.cameraPoses().map((p) => slam.body(p)), run.bodies, 1)
    return {...run, drift: {translation, rotation}}
}

// 실제 경로에 맞추는 변환. 카메라 한 대의 추정은 scale까지 맞춘다. 아직 한 점에 모여 있으면 맞출 수 없다.
export function fitTo(path: Pose3[], truth: Pose3[], withScale: boolean): Similarity3 | null {
    if (path.length < 3) return null
    const fit = alignPoints(path.map((p) => p.t), truth.slice(0, path.length).map((p) => p.t), withScale)
    return Number.isFinite(fit.s) && fit.s > 1e-3 && fit.s < 1e3 ? fit : null
}

export const errorsOf = (centers: Vec3[], truth: Pose3[], fit: Similarity3 | null): number[] => centers.map((c, k) => {
    const [x, y, z] = fit ? actSimilarity(fit, c) : c, t = truth[k].t
    return Math.hypot(x - t[0], y - t[1], z - t[2])
})

export const rmsOf = (values: number[]): number =>
    Math.sqrt(values.reduce((s, v) => s + v * v, 0) / Math.max(values.length, 1))
