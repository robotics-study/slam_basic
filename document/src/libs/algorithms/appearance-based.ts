// python/slam/place_recognition/appearance_based.py의 미러 — 영상으로 찾는 loop closure 후보. 새 영상을 bag of words로 이전
// 영상들과 비교하고, 이어진 영상들이 같은 장소를 찾았는지와 match가 relative pose 하나에 맞는지를 확인한다
// (Gálvez-López & Tardós, T-RO 2012).
//
// 영상은 시뮬레이션이다. 로봇이 정사각형 복도를 돌고, 벽에는 물체(descriptor를 가진 점의 묶음)가 있다. 물체의 일부는 여러 곳에
// 되풀이된다. descriptor는 정해진 수의 prototype 둘레의 무작위 비트열이고 관측마다 비트가 뒤집힌다. 픽셀, 시야, 가림은 카메라
// 모델에서 나온다.
import {BowVector, InvertedIndex, similarity} from "../bagOfWords"
import {CameraSimulator, backProject, cameraPose, flipBits} from "../camera"
import {match} from "../matching"
import {DescriptorWords, drawDescriptor, fromHex} from "../points"
import {Rng} from "../rng"
import {lift} from "../se3"
import {CameraConfig, Feature, Point, Pose, Vec3} from "../trace/types"
import {World} from "../world"
import {estimateRelativePose} from "./epipolar-geometry"

// --- 시뮬레이션한 건물 ---

// 정사각형 복도의 바깥 벽과 안쪽 벽까지의 거리 (m).
export const OUTER = 8.0, INNER = 5.0
export const CENTER_LINE = 0.5 * (OUTER + INNER)
const SPACING = 1.0             // 한 벽에서 이웃한 물체의 간격
const GAP = 0.01                // 점과 벽 사이
const POINTS_PER_OBJECT = 8
const VARIATION = 0.08          // 점의 descriptor가 prototype과 다른 비트의 비율
const LOOK_AHEAD = 1.5          // 로봇은 경로에서 이만큼 앞의 점을 바라본다 (m)
// 진행 방향, 반시계. 바깥 벽은 오른쪽, 곧 (dy, −dx)에 있다.
const DIRECTIONS: Point[] = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]]

export const CAMERA: CameraConfig = {
    width: 320, height: 240, fx: 200.0, fy: 200.0, cx: 160.0, cy: 120.0, depth_min: 0.5, depth_max: 7.0,
    sigma_pixel: 0.5, mount: [0.2, 0.0, 1.1, 0.0, 0.0, 0.0], p_detect: 0.8, false_rate: 8.0, ids: "hidden", descriptor_flip: 0.05,
}

// 벽 위의 점들: 벽을 따라 잰 위치, 높이, descriptor.
export interface WallObject {
    offsets: Point[]
    descriptors: DescriptorWords[]
}

// 모든 건물이 함께 쓰는 것: prototype과 되풀이되는 물체.
export interface Style {
    prototypes: DescriptorWords[]
    common: WallObject[]
}

export function drawObject(prototypes: DescriptorWords[], rng: Rng): WallObject {
    const out: WallObject = {offsets: [], descriptors: []}
    for (let k = 0; k < POINTS_PER_OBJECT; k++) {
        const along = 0.8 * rng.uniform01() - 0.4
        out.offsets.push([along, 0.2 + 2.0 * rng.uniform01()])
        const kind = prototypes[rng.below(prototypes.length)]
        out.descriptors.push(flipBits(rng, kind, VARIATION))
    }
    return out
}

export function drawStyle(nPrototypes: number, nCommon: number, rng: Rng): Style {
    const prototypes = Array.from({length: nPrototypes}, () => drawDescriptor(rng))
    return {prototypes, common: Array.from({length: nCommon}, () => drawObject(prototypes, rng))}
}

export interface Building {
    points: Vec3[]
    descriptors: DescriptorWords[]
}

interface Placed {
    along: number
    wall: number
    object: WallObject
}

// 네 변의 두 벽에 놓은 물체들. 물체마다 확률 repeated로 되풀이되는 물체에서 뽑고, 아니면 하나뿐인 물체를 만든다. twin이면 셋째
// 변이 첫째 변과 같은 물체를 가져서 두 곳이 똑같이 보인다.
export function build(style: Style, repeated: number, twin: boolean, rng: Rng): Building {
    const sides: Placed[][] = []
    for (let side = 0; side < 4; side++) {
        if (twin && side === 2) {
            sides.push(sides[0])
            continue
        }
        const objects: Placed[] = []
        for (const [reach, wall] of [[OUTER, OUTER - GAP], [INNER, INNER + GAP]]) {
            for (let k = 0; k < Math.floor(2.0 * reach / SPACING); k++) {
                const along = -reach + (k + 0.5) * SPACING
                const object = rng.uniform01() < repeated
                    ? style.common[rng.below(style.common.length)]
                    : drawObject(style.prototypes, rng)
                objects.push({along, wall, object})
            }
        }
        sides.push(objects)
    }
    const out: Building = {points: [], descriptors: []}
    sides.forEach((objects, side) => {
        const [dx, dy] = DIRECTIONS[side]
        for (const {along, wall, object} of objects) {
            object.offsets.forEach(([offset, z], k) => {
                const s = along + offset
                out.points.push([dx * s + dy * wall, dy * s - dx * wall, z])
                out.descriptors.push(object.descriptors[k])
            })
        }
    })
    return out
}

// 중심선을 따라 s만큼 간 위치를 오른쪽으로 shift만큼 옮긴 점.
export function ringPoint(s: number, shift: number): Point {
    const side = 2.0 * CENTER_LINE
    const turns = Math.floor(s / side)
    const [dx, dy] = DIRECTIONS[turns % 4]
    const a = s - turns * side - CENTER_LINE
    const wall = CENTER_LINE + shift
    return [dx * a + dy * wall, dy * a - dx * wall]
}

export function ringPose(s: number, shift: number): Pose {
    const [x, y] = ringPoint(s, shift)
    const [ax, ay] = ringPoint(s + LOOK_AHEAD, shift)
    return [x, y, Math.atan2(ay - y, ax - x)]
}

export interface View {
    pose: Pose
    features: Feature[]
}

export const descriptorsOf = (features: Feature[]): DescriptorWords[] =>
    features.flatMap((f) => f.descriptor === undefined ? [] : [fromHex(f.descriptor)])

// step 미터 간격으로 찍은 영상 count장. 둘째 바퀴부터 처음 경로보다 shift만큼 오른쪽으로 간다.
export function drive(building: Building, camera: CameraConfig, count: number, step: number, shift: number, seed: number): View[] {
    const world = new World({boxes: [{min: [-INNER, -INNER, 0.0], max: [INNER, INNER, 3.0]}]})
    const simulator = new CameraSimulator(camera, building.points, building.descriptors, (eye, point) => world.blocked(eye, point), seed)
    return Array.from({length: count}, (_, k) => {
        const s = k * step
        const pose = ringPose(s, s >= 8.0 * CENTER_LINE ? shift : 0.0)
        return {pose, features: simulator.observe(cameraPose(lift(pose), camera)).features}
    })
}

// 정답: 서로 가깝고 거의 같은 쪽을 보는가.
export function samePlace(a: Pose, b: Pose, radius = 4.0, minCosine = 0.8): boolean {
    const dx = a[0] - b[0], dy = a[1] - b[1]
    const turn = Math.cos(a[2]) * Math.cos(b[2]) + Math.sin(a[2]) * Math.sin(b[2])
    return dx * dx + dy * dy <= radius * radius && turn >= minCosine
}

// --- detection ---

// 두 영상의 match 가운데 RANSAC이 찾은 essential matrix 하나에 맞는 것의 수. threshold는 픽셀 단위의 거리다. relative pose를
// 찾지 못하면 0이다.
export function geometricInliers(a: Feature[], b: Feature[], camera: CameraConfig, rng: Rng, threshold = 2.0, maxTrials = 100): number {
    const left = a.filter((f) => f.descriptor !== undefined), right = b.filter((f) => f.descriptor !== undefined)
    const ray = ({u, v}: Feature): Point => {
        const [x, y] = backProject(camera, u, v)
        return [x, y]
    }
    const pairs = match(descriptorsOf(left), descriptorsOf(right))
    const found = estimateRelativePose(pairs.map((m) => ray(left[m.query])), pairs.map((m) => ray(right[m.train])),
        threshold / camera.fx, rng, 0.99, maxTrials)
    return found ? found.inliers.length : 0
}

export interface Candidate {
    image: number           // 가장 비슷한 이전 영상. 없으면 −1
    score: number           // bag of words의 similarity
    normalized: number      // 바로 앞 영상과의 similarity로 나눈 값
    streak: number          // streaks 참고
}

// query마다, 가장 비슷한 영상의 번호가 near 이하로 움직이며 여기까지 이어진 query의 수. 영상이 없는(−1) query는 0이다.
export function streaks(images: number[], near = 3): number[] {
    const out: number[] = []
    images.forEach((image, t) => {
        const steady = t > 0 && images[t - 1] >= 0 && Math.abs(image - images[t - 1]) <= near
        out.push(image < 0 ? 0 : steady ? out[t - 1] + 1 : 1)
    })
    return out
}

// 영상마다 exclude(≥ 1)장 이상 오래된 영상 가운데 가장 비슷한 것. 점수가 같으면 먼저 나온 영상을 고른다.
export function candidates(vectors: BowVector[], size: number, exclude = 15, near = 3): Candidate[] {
    const index = new InvertedIndex(size)
    const best = vectors.map((vector, t) => {
        if (t >= exclude) index.add(vectors[t - exclude])
        const scores = index.scores(vector)
        const score = scores.reduce((a, b) => Math.max(a, b), 0.0)
        if (score <= 0.0) return {image: -1, score: 0.0, normalized: 0.0}
        // 앞 영상이 흐리거나 비어 있으면 모든 후보가 좋아 보인다.
        const reference = Math.max(similarity(vector, vectors[t - 1]), 0.05)
        return {image: scores.indexOf(score), score, normalized: score / reference}
    })
    const lengths = streaks(best.map((b) => b.image), near)
    return best.map((b, t) => ({...b, streak: lengths[t]}))
}

// --- 평가 ---

export interface Operating {
    threshold: number
    precision: number
    recall: number
}

// 서로 다른 점수마다 그것을 threshold로 쓴 점 하나, 높은 점수부터. scores와 correct는 보고한 loop closure의 것이고, positives는
// loop closure가 있는 영상의 수다.
export function precisionRecall(scores: number[], correct: boolean[], positives: number): Operating[] {
    const order = scores.map((_, i) => i).sort((a, b) => scores[b] - scores[a])
    const out: Operating[] = []
    let right = 0
    order.forEach((i, k) => {
        if (correct[i]) right++
        if (k + 1 < order.length && scores[order[k + 1]] === scores[i]) return
        out.push({threshold: scores[i], precision: right / (k + 1), recall: positives ? right / positives : 0.0})
    })
    return out
}

// 틀린 loop closure가 하나도 없는 가장 큰 recall.
export const recallAtFullPrecision = (curve: Operating[]): number =>
    curve.reduce((best, {precision, recall}) => precision === 1.0 ? Math.max(best, recall) : best, 0.0)
