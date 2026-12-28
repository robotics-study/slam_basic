// python/slam/core/camera.py의 미러 — 시나리오의 3D 점을 보는 pinhole camera. project가 알고리즘과 함께 쓰는 측정 모델이고,
// CameraSimulator는 여기에 시야, 가림, 픽셀 노이즈, 놓친 점, 잘못된 match, 점과 무관한 feature, descriptor의 비트 오류를 더한다.
// 드로는 모두 하위 스트림 하나에서 나오므로 카메라를 켜도 다른 입력은 그대로다.
import {Matrix, Vector} from "./leastSquares"
import {DESCRIPTOR_BITS, DescriptorWords, drawDescriptor, toHex} from "./points"
import {Rng, STREAM, substream} from "./rng"
import {act, actInverse, compose, fromDegrees} from "./se3"
import {CameraConfig, Feature, Pose3, Vec3, Vec6} from "./trace/types"

const NO_MOUNT: Vec6 = [0, 0, 0, 0, 0, 0]

// camera 축(x 오른쪽, y 아래, z 앞)을 body 축(x 앞, y 왼쪽, z 위)으로.
export const OPTICAL: Pose3 = {r: [0, 0, 1, -1, 0, 0, 0, -1, 0], t: [0, 0, 0]}

// eye에서 point가 환경에 가려지는가.
export type Blocked = (eye: Vec3, point: Vec3) => boolean

// body에 단 카메라의 T_world_camera.
export function cameraPose(body: Pose3, camera: CameraConfig): Pose3 {
    return compose(compose(body, fromDegrees(camera.mount ?? NO_MOUNT)), OPTICAL)
}

// camera 좌표의 점 p가 맺히는 픽셀 [u, v]. p[2]는 양수여야 한다.
export function project(camera: CameraConfig, p: Vec3): [number, number] {
    return [camera.fx * p[0] / p[2] + camera.cx, camera.fy * p[1] / p[2] + camera.cy]
}

// 픽셀의 광선 위에서 깊이가 1인 점. 깊이를 빼면 project의 역이다.
export const backProject = (camera: CameraConfig, u: number, v: number): Vec3 =>
    [(u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy, 1.0]

// camera 좌표의 점에 대한 픽셀의 미분 (2×3).
export const projectionJacobian = (camera: CameraConfig, [x, y, z]: Vec3): Matrix => [
    [camera.fx / z, 0.0, -(camera.fx * x) / (z * z)],
    [0.0, camera.fy / z, -(camera.fy * y) / (z * z)],
]

// 카메라 pose가 T_world_camera Exp(ξ)가 될 때 ξ = (ρ, φ)에 대한 픽셀의 미분 (2×6). 점은 −ρ + p × φ만큼 움직인다.
export const poseJacobian = (camera: CameraConfig, p: Vec3): Matrix =>
    projectionJacobian(camera, p).map((row) => poseRow(row, p))

// 점에 대한 미분의 한 행을 ξ에 대한 미분으로 바꾸는 chain rule.
export const poseRow = ([a, b, c]: Vector, p: Vec3): Vector =>
    [-a, -b, -c, b * p[2] - c * p[1], c * p[0] - a * p[2], a * p[1] - b * p[0]]

// rectified stereo에서 이 깊이의 점이 갖는 u − u_right.
export function disparity(camera: CameraConfig, depth: number): number {
    if (camera.baseline === undefined) throw new Error("disparity needs a stereo camera")
    return camera.fx * camera.baseline / depth
}

// 비트마다 독립으로 확률 p(< 1)로 뒤집는다. 비트마다 드로하지 않고, 뒤집힌 비트 사이의 간격(기하 분포)을 드로한다.
export function flipBits(rng: Rng, bits: DescriptorWords, p: number): DescriptorWords {
    if (p <= 0.0) return bits
    const words = [...bits]
    const logKeep = Math.log(1.0 - p)
    let k = -1
    for (;;) {
        k += 1 + Math.floor(Math.log(1.0 - rng.uniform01()) / logKeep)
        if (k >= DESCRIPTOR_BITS) return words
        words[k >> 5] = (words[k >> 5] ^ (1 << (k & 31))) >>> 0
    }
}

type Labeled = { feature: Feature; trueId: number }

// observe는 frame마다 한 번씩 순서대로 불러야 한다. 부를 때마다 하위 스트림이 진행한다.
export class CameraSimulator {
    private readonly rng: Rng

    constructor(private readonly config: CameraConfig, private readonly points: Vec3[],
                private readonly descriptors: DescriptorWords[] | null, private readonly blocked: Blocked,
                seed: number) {
        this.rng = substream(seed, STREAM.CAMERA)
    }

    // T_world_camera = pose에서 보이는 feature와 정답 점 id (−1 = 그 점의 상이 아니다).
    observe(pose: Pose3): { features: Feature[]; feature_ids: number[] } {
        const rightEye = act(pose, [this.config.baseline ?? 0.0, 0.0, 0.0])
        const found: Labeled[] = []
        for (let id = 0; id < this.points.length; id++) {
            const labeled = this.observePoint(id, pose, rightEye)
            if (labeled) found.push(labeled)
        }
        const nFalse = this.rng.poisson(this.config.false_rate ?? 0.0)
        for (let k = 0; k < nFalse; k++) found.push({feature: this.falseFeature(), trueId: -1})
        if (this.config.ids === "hidden") this.rng.shuffle(found) // 섞지 않으면 목록의 순서가 id를 드러낸다
        return {features: found.map((f) => f.feature), feature_ids: found.map((f) => f.trueId)}
    }

    private inImage(u: number, v: number): boolean {
        return 0.0 <= u && u < this.config.width && 0.0 <= v && v < this.config.height
    }

    private randomPixel(): [number, number] {
        const u = this.config.width * this.rng.uniform01()
        return [u, this.config.height * this.rng.uniform01()]
    }

    private observePoint(id: number, pose: Pose3, rightEye: Vec3): Labeled | null {
        const {config, rng} = this
        const point = this.points[id]
        const p = actInverse(pose, point)
        if (!(config.depth_min <= p[2] && p[2] <= config.depth_max)) return null
        const [u, v] = project(config, p)
        if (!this.inImage(u, v) || this.blocked(pose.t, point)) return null
        if (!rng.bernoulli(config.p_detect ?? 1.0)) return null
        const outlier = rng.bernoulli(config.p_outlier ?? 0.0)
        let feature: Feature
        if (outlier) {
            const [ou, ov] = this.randomPixel()
            feature = {u: ou, v: ov}
        } else {
            const nu = u + rng.gaussian(0.0, config.sigma_pixel)
            feature = {u: nu, v: v + rng.gaussian(0.0, config.sigma_pixel)}
            if (!this.inImage(feature.u, feature.v)) return null
        }
        if (config.ids !== "hidden") feature.id = id
        if (config.baseline !== undefined && !outlier) {
            const right = this.observeRight(u - disparity(config, p[2]), v, rightEye, point)
            if (right !== null) feature.u_right = right
        }
        if (this.descriptors && config.descriptor_flip !== undefined) {
            feature.descriptor = toHex(flipBits(rng, this.descriptors[id], config.descriptor_flip))
        }
        return {feature, trueId: outlier ? -1 : id}
    }

    // 오른쪽 영상에서의 열. 거기서 보이지 않으면 null.
    private observeRight(u: number, v: number, eye: Vec3, point: Vec3): number | null {
        if (!this.inImage(u, v) || this.blocked(eye, point)) return null
        const seen = u + this.rng.gaussian(0.0, this.config.sigma_pixel)
        return this.inImage(seen, v) ? seen : null
    }

    private falseFeature(): Feature {
        const [u, v] = this.randomPixel()
        return this.config.descriptor_flip === undefined ? {u, v} : {u, v, descriptor: toHex(drawDescriptor(this.rng))}
    }
}
