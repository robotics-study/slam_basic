// python/slam/visual_slam/feature_map.py와 front_end.py의 미러 — keyframe과 지도 점, 그것을 만드는 단계, 그리고 이 섹션의 추정기가
// frame마다 똑같이 하는 일. keyframe은 feature를 보관하는 frame이고, 지도 점은 위치와 descriptor 하나, 그 점을 보는 keyframe의 목록이다.
// pose는 T_world_camera다.
import {length as norm} from "./alignment"
import {Bundle, bundleAdjust, huberWeights, Observation} from "./algorithms/bundle-adjustment"
import {estimateRelativePose} from "./algorithms/epipolar-geometry"
import {estimateCameraPose} from "./algorithms/perspective-n-point"
import {parallax, triangulate} from "./algorithms/triangulation"
import {backProject} from "./camera"
import {pose3Variable, toPose3} from "./factors"
import {poseCompose} from "./geometry"
import {optimize, Vector} from "./leastSquares"
import {match, nearest} from "./matching"
import {DescriptorWords, fromHex} from "./points"
import {point3Variable, predictPixel, reprojectionResidual} from "./reprojection"
import {Rng} from "./rng"
import {act, actInverse, compose, IDENTITY, interpolate, inverse, lift, planarPose} from "./se3"
import {Step} from "./sim"
import {CameraConfig, Feature, ParamValue, Point, Pose, Pose3, Twist, Vec3} from "./trace/types"

export type Params = Record<string, ParamValue>

const DEGREE = Math.PI / 180.0
// 카메라 앞으로 이보다 가까운 점은 믿을 만하게 투영할 수 없다(m).
const NEAR = 0.05
// 해를 구하고 inlier를 다시 고르는 횟수의 상한. 집합은 보통 두 번 만에 정해진다.
const MAX_ROUNDS = 4

export interface Settings {
    camera: CameraConfig;
    stereo: boolean;            // false면 오른쪽 영상의 열을 읽지 않는다
    maxHamming: number;
    matchRatio: number;
    threshold: number;          // inlier의 최대 reprojection error(px)
    confidence: number;
    maxTrials: number;
    minInliers: number;
    minParallax: number;        // 새 점의 두 광선 사이(rad)
    startParallax: number;      // 처음 두 keyframe의 점들에서 본 중앙값(rad)
    minDisparity: number;       // stereo 관측 하나로 만드는 점(px)
    huber: number;              // Huber loss의 폭(px)
    maxIterations: number;
}

export function settingsOf(params: Params): Settings {
    const n = (key: string) => Number(params[key])
    return {
        camera: {
            width: n("width"), height: n("height"), fx: n("fx"), fy: n("fy"), cx: n("cx"), cy: n("cy"),
            depth_min: 0.0, depth_max: Infinity, sigma_pixel: n("sigma_pixel"), baseline: n("baseline"),
        },
        stereo: params["camera_mode"] === "stereo",
        maxHamming: n("max_hamming"), matchRatio: n("match_ratio"), threshold: n("reprojection_threshold"),
        confidence: n("confidence"), maxTrials: n("max_trials"), minInliers: n("min_inliers"),
        minParallax: n("min_parallax_deg") * DEGREE, startParallax: n("start_parallax_deg") * DEGREE,
        minDisparity: n("min_disparity"), huber: n("huber"), maxIterations: n("max_iterations"),
    }
}

// descriptor를 한 번만 풀어 둔 feature.
export interface Seen {
    u: number;
    v: number;
    uRight: number | null;
    words: DescriptorWords;
}

export function seenOf({u, v, u_right, descriptor}: Feature): Seen {
    if (descriptor === undefined) throw new Error("a visual estimator needs features with descriptors")
    return {u, v, uRight: u_right ?? null, words: fromHex(descriptor)}
}

export interface MapPoint {
    position: Vec3;
    words: DescriptorWords;
    seen: Map<number, number>;  // keyframe → feature의 번호
}

export interface Keyframe {
    step: number;
    pose: Pose3;
    features: Seen[];
    points: number[];           // feature마다의 지도 점, 없으면 −1
}

export type Matches = Array<[number, number]>   // [feature의 번호, 지도 점]

export interface Located {
    pose: Pose3;
    matches: Matches;
}

export interface Frame {
    step: number;
    features: Seen[];
}

export const firstSeen = (point: MapPoint): number => Math.min(...point.seen.keys())

const same = (a: Matches, b: Matches): boolean =>
    a.length === b.length && a.every(([f, p], i) => f === b[i][0] && p === b[i][1])

const distance = (a: Vec3, b: Vec3): number => norm([a[0] - b[0], a[1] - b[1], a[2] - b[2]])

// after를 카메라 fixed의 중심에서 확대하거나 축소해, 카메라 reference까지의 거리를 before와 같게 한다. reprojection error는 변하지 않는다.
function withLengthOf(before: Bundle, after: Bundle, fixed: number, reference: number): Bundle {
    const c = after.poses[fixed].t
    const scale = distance(before.poses[reference].t, c) / distance(after.poses[reference].t, c)
    const scaled = (v: Vec3): Vec3 => [c[0] + scale * (v[0] - c[0]), c[1] + scale * (v[1] - c[1]), c[2] + scale * (v[2] - c[2])]
    return {poses: after.poses.map(({r, t}) => ({r, t: scaled(t)})), points: after.points.map(scaled)}
}

export class FeatureMap {
    readonly keyframes: Keyframe[] = []
    readonly points = new Map<number, MapPoint>()   // 만든 순서
    private next = 0
    // 카메라 한 대로 시작한 지도의 마지막 keyframe. 없으면 -1. keyframe 0과의 거리가 지도를 만들 때 정한 길이다.
    private reference = -1
    // 닮은 점과 어긋나는 feature "keyframe:번호".
    private readonly rejected = new Set<string>()

    constructor(readonly settings: Settings) {}

    point(p: number): MapPoint {
        const found = this.points.get(p)
        if (!found) throw new Error(`map point ${p} does not exist`)
        return found
    }

    // --- 측정 ---

    pixel(f: Seen): Vector {
        return this.settings.stereo && f.uRight !== null ? [f.u, f.v, f.uRight] : [f.u, f.v]
    }

    // reprojection error의 길이(px). 카메라 뒤면 무한대다.
    error(pose: Pose3, position: Vec3, feature: Seen): number {
        const p = actInverse(pose, position)
        if (!(p[2] > NEAR)) return Infinity
        const measured = this.pixel(feature)
        const predicted = predictPixel(this.settings.camera, p, measured.length === 3)
        let total = 0.0
        for (let i = 0; i < measured.length; i++) total += (measured[i] - predicted[i]) * (measured[i] - predicted[i])
        return Math.sqrt(total)
    }

    private ray(f: Seen): Point {
        const [x, y] = backProject(this.settings.camera, f.u, f.v)
        return [x, y]
    }

    // --- 새 frame과 지도 ---

    // 주어진 keyframe 가운데 어느 하나라도 보는 점의 번호, 오름차순.
    pointsOf(keyframes: number[]): number[] {
        const out = new Set<number>()
        for (const k of keyframes) for (const p of this.keyframes[k].points) if (p >= 0) out.add(p)
        return [...out].sort((a, b) => a - b)
    }

    matchPoints(features: Seen[], ids: number[]): Matches {
        const {maxHamming, matchRatio} = this.settings
        return match(features.map((f) => f.words), ids.map((i) => this.point(i).words),
            {maxDistance: maxHamming, ratio: matchRatio, mutual: true}).map((m) => [m.query, ids[m.train]])
    }

    confirmed(pose: Pose3, features: Seen[], matches: Matches): Matches {
        return matches.filter(([f, p]) =>
            this.error(pose, this.point(p).position, features[f]) <= this.settings.threshold)
    }

    // 예측 없이 ids의 점에서 구한 카메라 pose.
    locate(features: Seen[], ids: number[], rng: Rng): Located | null {
        return this.locateFrom(features, this.matchPoints(features, ids), rng)
    }

    // 틀린 것이 섞인 match에서 구한 카메라 pose. 동의하는 match가 minInliers보다 적으면 null.
    locateFrom(features: Seen[], matches: Matches, rng: Rng): Located | null {
        const s = this.settings
        const found = estimateCameraPose(s.camera, matches.map(([, p]) => this.point(p).position),
            matches.map(([f]): Point => [features[f].u, features[f].v]), s.threshold, rng, s.confidence, s.maxTrials)
        return found && this.refine(found.refined, features, matches)
    }

    // 점을 고정하고, 맞는 match들의 robust reprojection error를 가장 작게 하는 pose. 해를 구할 때마다 맞는 match를 다시 정한다.
    refine(start: Pose3, features: Seen[], matches: Matches): Located | null {
        const s = this.settings
        let pose = start, kept = this.confirmed(start, features, matches)
        for (let round = 0; round < MAX_ROUNDS; round++) {
            if (kept.length < s.minInliers) return null
            const variables = [pose3Variable(pose), ...kept.map(([, p]) => point3Variable(this.point(p).position, true))]
            const residuals = kept.map(([f], n) => reprojectionResidual(0, n + 1, s.camera, this.pixel(features[f])))
            pose = toPose3(optimize(variables, residuals, {maxIterations: s.maxIterations, stepTolerance: 1e-6},
                huberWeights(s.huber)).state[0])
            const again = this.confirmed(pose, features, matches)
            if (same(again, kept)) break
            kept = again
        }
        return kept.length >= s.minInliers ? {pose, matches: kept} : null
    }

    // --- 지도의 성장 ---

    addKeyframe(step: number, pose: Pose3, features: Seen[], matches: Matches): number {
        const k = this.keyframes.length
        this.keyframes.push({step, pose, features, points: features.map(() => -1)})
        for (const [f, p] of matches) this.observe(k, f, p)
        return k
    }

    observe(k: number, f: number, p: number): void {
        this.keyframes[k].points[f] = p
        this.point(p).seen.set(k, f)
    }

    private create(position: Vec3, words: DescriptorWords): number {
        this.points.set(this.next, {position, words, seen: new Map()})
        return this.next++
    }

    // keyframe k에서 점이 없는 feature 가운데 ids의 점과 닮은 것을 본다. 맞으면 관측으로 더한다. 맞지 않을 때 그 점을 본 것이 한 번뿐이면
    // 점을 버리고, 아니면 feature가 틀렸다고 보아 새 점을 만드는 데 쓰지 않는다. descriptor가 같은 점이 둘 있으면 뒤의 모든 frame에서
    // ratio test를 통과하지 못한다.
    associate(k: number, ids: number[]): void {
        const {pose, features, points} = this.keyframes[k]
        const free = points.flatMap((p, f) => p < 0 ? [f] : [])
        for (const m of nearest(free.map((f) => features[f].words), ids.map((i) => this.point(i).words))) {
            const f = free[m.query], p = ids[m.train], point = this.points.get(p)
            if (m.distance > this.settings.maxHamming || !point) continue
            if (point.seen.has(k)) this.rejected.add(`${k}:${f}`)
            else if (this.error(pose, point.position, features[f]) <= this.settings.threshold) this.observe(k, f, p)
            else if (point.seen.size === 1) this.remove(p)
            else this.rejected.add(`${k}:${f}`)
        }
    }

    // keyframe k에서 새 점을 만들어도 되는 feature.
    private free(k: number): number[] {
        return this.keyframes[k].points.flatMap((p, f) => p < 0 && !this.rejected.has(`${k}:${f}`) ? [f] : [])
    }

    // 점이 없는 feature마다 disparity에서 만든 점.
    addStereoPoints(k: number): number {
        const {pose, features} = this.keyframes[k], {camera, minDisparity} = this.settings
        let created = 0
        for (const f of this.free(k)) {
            const feature = features[f]
            if (feature.uRight === null) continue
            const d = feature.u - feature.uRight
            if (d < minDisparity) continue
            const z = camera.fx * (camera.baseline ?? 0) / d
            const [x, y] = this.ray(feature)
            this.observe(k, f, this.create(act(pose, [x * z, y * z, z]), feature.words))
            created++
        }
        return created
    }

    // keyframe a와 b에서 서로 match되고 아직 지도 점이 없는 feature의 점. parallax와 error 검사를 통과한 수를 돌려준다.
    triangulatePair(a: number, b: number): number {
        const s = this.settings, first = this.keyframes[a], second = this.keyframes[b]
        const freeA = this.free(a), freeB = this.free(b)
        const found = match(freeB.map((f) => second.features[f].words), freeA.map((f) => first.features[f].words),
            {maxDistance: s.maxHamming, ratio: s.matchRatio, mutual: true})
        let created = 0
        for (const m of found) {
            const fa = freeA[m.train], fb = freeB[m.query]
            const inA = first.features[fa], inB = second.features[fb]
            const position = triangulate([first.pose, second.pose], [this.ray(inA), this.ray(inB)])
            if (!position || parallax(first.pose, second.pose, position) < s.minParallax
                || this.error(first.pose, position, inA) > s.threshold
                || this.error(second.pose, position, inB) > s.threshold) continue
            const p = this.create(position, inB.words)
            this.observe(a, fa, p)
            this.observe(b, fb, p)
            created++
        }
        return created
    }

    // 카메라 한 대의 영상 여럿에서 만든 지도. 처음과 마지막 영상의 relative pose로 점을 만들고, 그 사이의 frame은 이 점들에서 위치를 구한 뒤
    // 모두 bundle adjustment로 보정한다. 처음과 마지막 중심 사이의 거리는 영상으로 정해지지 않으므로 length로 정한다. parallax가 작으면
    // 지도를 비우고 false를 낸다.
    startFrom(frames: Frame[], origin: Pose3, length: number, rng: Rng): boolean {
        const s = this.settings, first = frames[0], last = frames[frames.length - 1]
        const found = match(last.features.map((f) => f.words), first.features.map((f) => f.words),
            {maxDistance: s.maxHamming, ratio: s.matchRatio, mutual: true})
        const relative = estimateRelativePose(found.map((m) => this.ray(first.features[m.train])),
            found.map((m) => this.ray(last.features[m.query])), s.threshold / s.camera.fx, rng, s.confidence, s.maxTrials)
        if (!relative || relative.inliers.length < s.minInliers) return false
        const moved = inverse(relative.refined)
        const end = compose(origin, {r: moved.r, t: [length * moved.t[0], length * moved.t[1], length * moved.t[2]]})
        const newest = frames.length - 1
        this.reference = newest
        frames.forEach(({step, features}, n) => this.addKeyframe(step, interpolate(origin, end, n / newest), features, []))
        this.triangulatePair(0, newest)
        const angles = [...this.points.values()].map((p) => parallax(origin, end, p.position)).sort((a, b) => a - b)
        if (angles.length < s.minInliers || angles[Math.floor(angles.length / 2)] < s.startParallax) {
            this.keyframes.length = 0
            this.points.clear()
            this.reference = -1
            return false
        }
        const ids = [...this.points.keys()], all = frames.map((_, k) => k)
        for (let k = 1; k < newest; k++) {
            const seen = this.locate(this.keyframes[k].features, ids, rng)
            if (!seen) continue
            this.keyframes[k].pose = seen.pose
            for (const [f, p] of seen.matches) this.observe(k, f, p)
        }
        this.adjust(all)
        for (let b = 1; b <= newest; b++) for (let a = 0; a < b; a++) this.triangulatePair(a, b)
        this.adjust(all)
        return true
    }

    // --- bundle adjustment ---

    // free의 keyframe과 그것이 보는 점의 bundle adjustment. 이 점을 보는 다른 keyframe은 pose를 고정하고, keyframe 0은 늘 고정한다.
    // 카메라가 한 대이고 고정한 pose가 하나뿐이면 영상만으로 scale이 정해지지 않으므로, 결과를 원래 길이로 되돌린다.
    // 그 뒤에 error가 큰 관측을 없앤다.
    adjust(free: number[]): void {
        const s = this.settings, ids = this.pointsOf(free)
        const moving = new Set(free.filter((k) => k > 0))
        const cameras = [...new Set([...moving, ...ids.flatMap((p) => [...this.point(p).seen.keys()])])].sort((a, b) => a - b)
        const row = new Map(cameras.map((k, i) => [k, i]))
        const observations = ids.flatMap((p, j): Observation[] =>
            [...this.point(p).seen].sort((a, b) => a[0] - b[0]).map(([k, f]) =>
                ({pose: row.get(k) ?? 0, point: j, pixel: this.pixel(this.keyframes[k].features[f])})))
        const start = {poses: cameras.map((k) => this.keyframes[k].pose), points: ids.map((p) => this.point(p).position)}
        const fixedPoses = cameras.flatMap((k, i) => moving.has(k) ? [] : [i])
        const found = bundleAdjust(s.camera, start, observations,
            {fixedPoses, huber: s.huber, maxIterations: s.maxIterations, stepTolerance: 1e-4}).bundle
        const bundle = fixedPoses.length === 1 && moving.has(this.reference)
            ? withLengthOf(start, found, fixedPoses[0], row.get(this.reference) ?? 0) : found
        cameras.forEach((k, i) => this.keyframes[k].pose = bundle.poses[i])
        ids.forEach((p, j) => this.point(p).position = bundle.points[j])
        this.removeOutliers(ids)
    }

    private removeOutliers(ids: number[]): void {
        for (const p of ids) {
            const point = this.point(p)
            for (const [k, f] of [...point.seen]) {
                const frame = this.keyframes[k]
                if (this.error(frame.pose, point.position, frame.features[f]) > this.settings.threshold) {
                    point.seen.delete(k)
                    frame.points[f] = -1
                }
            }
            if (!this.supported(point)) this.remove(p)
        }
    }

    // 점은 두 영상이면 정해지고, stereo 관측은 하나로도 정해진다.
    private supported({seen}: MapPoint): boolean {
        return seen.size >= 2 || [...seen].some(([k, f]) => this.pixel(this.keyframes[k].features[f]).length === 3)
    }

    // 점 p의 관측을 q에 넘기고 p를 없앤다.
    merge(p: number, q: number): void {
        const from = this.points.get(p)
        if (p === q || !from) return
        for (const [k, f] of from.seen) {
            if (this.point(q).seen.has(k)) this.keyframes[k].points[f] = -1
            else this.observe(k, f, q)
        }
        this.points.delete(p)
    }

    // keyframe k의 점을, 닮았고 예측이 같은 feature에 맞는 ids의 점에 합친다.
    mergeSimilar(k: number, ids: number[]): void {
        const {pose, features, points} = this.keyframes[k]
        const mine = points.flatMap((p, f): Matches => p >= 0 ? [[f, p]] : [])
        for (const [i, q] of this.matchPoints(mine.map(([f]) => features[f]), ids)) {
            const [f, p] = mine[i]
            if (this.error(pose, this.point(q).position, features[f]) <= this.settings.threshold) this.merge(p, q)
        }
    }

    remove(p: number): void {
        for (const [k, f] of this.point(p).seen) this.keyframes[k].points[f] = -1
        this.points.delete(p)
    }
}

// stereo 카메라는 바로 시작하고, 카메라 한 대는 parallax가 충분한 두 번째 frame을 기다린다. 그 뒤로는 frame마다 tracking하고, 마지막
// keyframe의 점 가운데 아직 보이는 것이 적으면 keyframe으로 삼는다. frame의 pose는 기준 keyframe에 대한 값으로 저장하므로, 나중에
// keyframe을 보정하면 그 사이의 frame도 함께 보정된다(Mur-Artal, Montiel & Tardós, T-RO 31(5), 2015).
export abstract class VisualEstimator {
    readonly settings: Settings
    readonly map: FeatureMap
    readonly lost: number[] = []
    // 지금까지의 loop closure: 두 keyframe의 스텝과, 앞의 body에서 본 뒤의 body.
    readonly constraints: Array<{i: number; j: number; d: Twist}> = []
    protected readonly rng: Rng
    // 스텝마다 기준 keyframe(지도가 생기기 전이면 −1)과 그에 대한 pose.
    protected frames: Array<[number, Pose3]> = []
    private readonly keyframeRatio: number
    private readonly firstTranslation: number
    private last: Pose3
    private motion: Pose3 = {r: IDENTITY, t: [0.0, 0.0, 0.0]}   // 앞 frame에서 이 frame까지
    private readonly waiting: Frame[] = []
    private odometry: Pose = [0.0, 0.0, 0.0]                    // 기다리는 첫 frame부터

    constructor(params: Params, private readonly bodyCamera: Pose3) {
        const n = (key: string) => Number(params[key])
        this.settings = settingsOf(params)
        this.map = new FeatureMap(this.settings)
        this.rng = new Rng(n("seed"))
        this.keyframeRatio = n("keyframe_ratio")
        this.firstTranslation = n("first_translation")
        this.last = compose(lift([n("x0"), n("y0"), n("theta_deg") * DEGREE]), bodyCamera)
    }

    // frame의 pose와 지도 점과의 match. 잃었으면 null.
    protected abstract track(features: Seen[], predicted: Pose3): Located | null

    // keyframe k를 넣은 뒤 지도를 늘리고 보정한다.
    protected abstract grow(k: number): void

    get pose(): Pose3 {
        return this.last
    }

    // 한 스텝을 처리하고, 새 keyframe이 생겼는지 돌려준다.
    update({t, features, odom}: Pick<Step, "t" | "features" | "odom">): boolean {
        if (!features) throw new Error("a visual estimator needs image features in every step")
        const seen = features.map(seenOf)
        if (this.map.keyframes.length > 0) return this.follow(t, seen)
        if (!this.settings.stereo) return this.wait(t, seen, odom)
        this.map.addKeyframe(t, this.last, seen, [])
        this.map.addStereoPoints(0)
        this.remember(t, 0, this.last)
        return true
    }

    private follow(t: number, features: Seen[]): boolean {
        const predicted = compose(this.last, this.motion)
        let found = this.track(features, predicted)
        let reference = this.map.keyframes.length - 1, insert: boolean
        if (!found) {
            this.lost.push(t)
            found = {pose: predicted, matches: []}
            // 보이지 않는 지도는 카메라 한 대로 늘릴 수 없고, stereo는 늘릴 수 있다.
            insert = this.settings.stereo
        } else {
            const known = this.map.keyframes[reference].points.filter((p) => p >= 0).length
            insert = found.matches.length < this.keyframeRatio * known
        }
        let pose = found.pose
        if (insert) {
            reference = this.map.addKeyframe(t, pose, features, found.matches)
            this.grow(reference)
            pose = this.map.keyframes[reference].pose
        }
        const before = this.poseOf(this.frames.length - 1)
        this.remember(t, reference, pose)
        // 움직임은 tracking에 성공한 두 frame에서만 잰다. 예측한 pose에서 다시 구하면 회전의 반올림 오차가 되먹임되어 지수적으로 커진다.
        if (!(this.lost[this.lost.length - 1] >= t - 1)) this.motion = compose(inverse(before), pose)
        return insert
    }

    // 카메라 한 대의 시작. 지도가 생겼는지 돌려준다.
    private wait(t: number, features: Seen[], odom?: Twist): boolean {
        if (odom) this.odometry = poseCompose(this.odometry, odom)
        this.waiting.push({step: t, features})
        const origin = this.last
        this.frames.push([-1, origin])
        if (this.waiting.length < 2 || !this.map.startFrom(this.waiting, origin, this.length(), this.rng)) return false
        this.waiting.forEach(({step}, k) => this.setFrame(step, k, this.map.keyframes[k].pose))
        this.last = this.poseOf(t)
        this.motion = compose(inverse(this.poseOf(t - 1)), this.last)
        return true
    }

    // 카메라 한 대의 첫 translation에 주는 길이.
    private length(): number {
        if (this.firstTranslation > 0.0) return this.firstTranslation
        const a = this.bodyCamera.t, b = act(lift(this.odometry), a)
        return Math.sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]))
    }

    private setFrame(t: number, k: number, pose: Pose3): void {
        this.frames[t] = [k, compose(inverse(this.map.keyframes[k].pose), pose)]
    }

    private remember(t: number, k: number, pose: Pose3): void {
        this.setFrame(t, k, pose)
        this.last = pose
    }

    private poseOf(t: number): Pose3 {
        const [k, relative] = this.frames[t]
        return k < 0 ? relative : compose(this.map.keyframes[k].pose, relative)
    }

    body(camera: Pose3): Pose {
        return planarPose(compose(camera, inverse(this.bodyCamera)))
    }

    // 최신 keyframe pose로 구한, 스텝마다의 카메라 pose.
    cameraPoses(): Pose3[] {
        return this.frames.map((_, t) => this.poseOf(t))
    }
}
