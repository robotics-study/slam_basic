import {judge, roomCorner} from "../../../libs/algorithms/feature-matching";
import {extract, ORB_OPTIONS} from "../../../libs/algorithms/orb";
import {match} from "../../../libs/matching";
import {Facet, PLAIN, render, surfacePoint} from "../../../libs/render";
import {Rng} from "../../../libs/rng";
import {fromRpy, IDENTITY} from "../../../libs/se3";
import {CameraConfig, Point, Pose3, Vec3} from "../../../libs/trace/types";

// 같은 장면의 두 영상을 만들고, feature를 match하고, 알고 있는 기하로 채점한다.

export const LENS: CameraConfig =
    {width: 240, height: 180, fx: 200, fy: 200, cx: 120, cy: 90, depth_min: 0.1, depth_max: 20, sigma_pixel: 0}
export const FIRST: Pose3 = {r: IDENTITY, t: [0, 0, 0]}
export const RATIOS = Array.from({length: 11}, (_, k) => (50 + 5 * k) / 100)
export const NO_RATIO = 1.05
const NOISE = 3             // 첫 영상의 노이즈 (gray value)
// 3D로 보일 때 texture를 이 크기(m)의 색 조각으로 나눈다.
const PATCH = 0.125

export interface ViewsRequest {
    repeated: boolean
    seed: number
    sideways: number        // m
    forward: number
    turn: number            // °
    roll: number
    gain: number
    noise: number
    oriented: boolean
    levels: number
    maxDistance: number
    ratio: number           // NO_RATIO이면 ratio test를 하지 않는다
    mutual: boolean
}

export interface ShownMatch {
    a: Point
    b: Point
    correct: boolean
    distance: number
    from: Vec3 | null       // 두 feature가 놓인 표면 점
    to: Vec3 | null
}

export interface ViewsResult {
    images: [Float64Array, Float64Array]
    second: Pose3
    features: [Point[], Point[]]
    matches: ShownMatch[]
    possible: number
    visible: number
    curve: Array<{ratio: number; precision: number; recall: number}>
    patches: Array<{corners: Vec3[]; gray: number}>
}

export function secondPose({sideways, forward, turn, roll}: Pick<ViewsRequest, "sideways" | "forward" | "turn" | "roll">): Pose3 {
    const rad = Math.PI / 180
    // y축이 아래를 향하므로 −y 둘레의 회전이 왼쪽으로 도는 것이다.
    return {r: fromRpy(0, -turn * rad, roll * rad), t: [sideways, 0, forward]}
}

function patchesOf(scene: Facet[]): ViewsResult["patches"] {
    return scene.flatMap(({corner, right, down, width, height, texture}) => {
        const across = Math.round(width / PATCH), along = Math.round(height / PATCH)
        const at = (i: number, j: number) => corner.map((c, axis) =>
            c + right[axis] * width * i / across + down[axis] * height * j / along) as Vec3
        return Array.from({length: across * along}, (_, n) => {
            const i = n % across, j = Math.floor(n / across)
            const row = Math.floor((j + 0.5) / along * texture.rows), col = Math.floor((i + 0.5) / across * texture.cols)
            return {corners: [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)], gray: texture.data[row * texture.cols + col]}
        })
    })
}

const share = (part: number, whole: number) => whole > 0 ? part / whole : NaN

export function compareViews(request: ViewsRequest): ViewsResult {
    const {repeated, seed, gain, noise, oriented, levels, maxDistance, ratio, mutual} = request
    const rng = new Rng(seed)
    const scene = roomCorner(rng, repeated)
    const second = secondPose(request)
    const images = [
        render(scene, LENS, FIRST, {...PLAIN, sigma: NOISE}, rng),
        render(scene, LENS, second, {...PLAIN, gain, sigma: noise}, rng),
    ]
    const [a, b] = images.map((image) => extract(image, {...ORB_OPTIONS, oriented, levels}))
    const [da, db] = [a, b].map((features) => features.map((f) => f.descriptor))
    const matches = match(da, db, {maxDistance, ratio, mutual})
    const {correct, possible, visible} = judge(scene, LENS, FIRST, second, a, b, matches)

    // ratio마다 다시 match하지 않는다. mutual까지 통과한 쌍을 한 번 채점하고, 쌍이 통과하는 가장 작은 ratio로 나눈다.
    const loose = match(da, db, {maxDistance, ratio: 2, mutual})
    const judged = judge(scene, LENS, FIRST, second, a, b, loose).correct
    const curve = RATIOS.map((limit) => {
        const kept = loose.map((m, i) => m.distance < limit * m.second ? judged[i] : null).filter((c) => c !== null)
        const right = kept.filter(Boolean).length
        return {ratio: limit, precision: share(right, kept.length), recall: share(right, possible)}
    })
    return {
        images: [images[0].data, images[1].data], second,
        features: [a.map((f): Point => [f.u, f.v]), b.map((f): Point => [f.u, f.v])],
        matches: matches.map((m, i) => {
            const p: Point = [a[m.query].u, a[m.query].v], q: Point = [b[m.train].u, b[m.train].v]
            return {
                a: p, b: q, correct: correct[i], distance: m.distance,
                from: surfacePoint(scene, LENS, FIRST, p), to: surfacePoint(scene, LENS, second, q),
            }
        }),
        possible, visible, curve, patches: patchesOf(scene),
    }
}
