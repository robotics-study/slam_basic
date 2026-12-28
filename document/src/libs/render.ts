// python/slam/core/render.py의 미러 — texture를 입힌 사각형들을 pinhole camera로 본 grayscale 영상 (spec "렌더링한 영상").
// 픽셀마다 광선 네 개를 쏘고 맞은 곳의 texture 값을 평균한다. 기하를 알기 때문에 같은 표면 점이 두 번째 카메라의 어느 픽셀에
// 맺히는지도 안다. 픽셀마다 하는 계산에는 sin, log, exp가 없어 언어마다 같은 byte가 나온다.
import {backProject, project} from "./camera"
import {GrayImage, bilinear, blank, toByte} from "./image"
import {Rng} from "./rng"
import {actInverse, rotate} from "./se3"
import {CameraConfig, Point, Pose3, Vec3} from "./trace/types"

export const BACKGROUND = 128.0
// 픽셀 안에서 광선 네 개의 위치 (축마다).
const SUBPIXEL = [0.25, 0.75]
// 이 비율보다 더 앞에 다른 면이 있으면 가려진 점이다.
const OCCLUSION = 1e-6

// 사각형 corner + a right + b down (0 ≤ a < width, 0 ≤ b < height, 단위 m). right와 down은 직교하는 단위 vector다.
export interface Facet {
    corner: Vec3
    right: Vec3
    down: Vec3
    width: number
    height: number
    texture: GrayImage
}

// 센서가 texture 값 x에 더하는 것: gain · x + offset + noise.
export interface Light {
    gain: number
    offset: number
    sigma: number
}

export const PLAIN: Light = {gain: 1.0, offset: 0.0, sigma: 0.0}

// 서로 겹친 회색 사각형과 타원. 도형마다 드로가 일곱 번이다: 중심, 크기, 값, 종류.
export function mosaic(width: number, height: number, shapes: number, rng: Rng): GrayImage {
    const out = blank(height, width, BACKGROUND)
    const largest = Math.max(4, Math.floor(Math.min(width, height) / 3))
    for (let k = 0; k < shapes; k++) {
        const col = rng.below(width), row = rng.below(height)
        const halfW = 2 + rng.below(largest - 2), halfH = 2 + rng.below(largest - 2)
        const coarse = rng.below(16)
        const value = 16 * coarse + rng.below(16)
        const round = rng.below(3) === 0
        for (let r = Math.max(0, row - halfH); r <= Math.min(height - 1, row + halfH); r++) {
            for (let c = Math.max(0, col - halfW); c <= Math.min(width - 1, col + halfW); c++) {
                const x = c - col, y = r - row
                const outside = round && x * x * halfH * halfH + y * y * halfW * halfW > (halfW * halfH) ** 2
                if (!outside) out.data[r * width + c] = value
            }
        }
    }
    return out
}

// 같은 타일의 반복. 어느 타일인지 구별할 수 없는 texture다.
export function tiled(tile: GrayImage, across: number, down: number): GrayImage {
    const out = blank(tile.rows * down, tile.cols * across)
    for (let r = 0; r < out.rows; r++) {
        for (let c = 0; c < out.cols; c++) out.data[r * out.cols + c] = tile.data[(r % tile.rows) * tile.cols + c % tile.cols]
    }
    return out
}

interface Hit {
    t: number
    a: number
    b: number
}

// 광선 eye + t d가 면에 닿는 깊이 t와 면 위의 위치 (a, b). 닿지 않으면 t = ∞.
function hit(facet: Facet, eye: Vec3, d: Vec3): Hit {
    const {corner, right, down} = facet
    const n0 = right[1] * down[2] - right[2] * down[1]
    const n1 = right[2] * down[0] - right[0] * down[2]
    const n2 = right[0] * down[1] - right[1] * down[0]
    const o0 = corner[0] - eye[0], o1 = corner[1] - eye[1], o2 = corner[2] - eye[2]
    const t = (n0 * o0 + n1 * o1 + n2 * o2) / (n0 * d[0] + n1 * d[1] + n2 * d[2])
    // 면과 나란한 광선은 0으로 나눈다. NaN과 ∞는 아래 비교를 통과하지 못한다.
    const x = t * d[0] - o0, y = t * d[1] - o1, z = t * d[2] - o2
    const a = x * right[0] + y * right[1] + z * right[2]
    const b = x * down[0] + y * down[1] + z * down[2]
    const inside = t > 0.0 && a >= 0.0 && a < facet.width && b >= 0.0 && b < facet.height
    return {t: inside ? t : Infinity, a, b}
}

function shade(scene: Facet[], eye: Vec3, d: Vec3): number {
    let nearest: Hit = {t: Infinity, a: 0.0, b: 0.0}
    let shown: Facet | null = null
    for (const facet of scene) {
        const found = hit(facet, eye, d)
        if (found.t < nearest.t) [nearest, shown] = [found, facet]
    }
    if (!shown) return BACKGROUND
    const {texture, width, height} = shown
    return bilinear(texture, nearest.a * (texture.cols / width), nearest.b * (texture.rows / height))
}

// T_world_camera = pose에서 본 byte 영상. sigma > 0이면 픽셀마다 드로가 한 번이고(행 우선), 노이즈는 균일한 수 네 개의
// 합이며 variance가 sigma²다.
export function render(scene: Facet[], camera: CameraConfig, pose: Pose3, light: Light, rng: Rng): GrayImage {
    const out = blank(camera.height, camera.width)
    const {r} = pose
    for (let row = 0; row < camera.height; row++) {
        for (let col = 0; col < camera.width; col++) {
            let total = 0.0
            for (const dv of SUBPIXEL) {
                for (const du of SUBPIXEL) {
                    const x = (col + du - camera.cx) / camera.fx
                    const y = (row + dv - camera.cy) / camera.fy
                    // 이 방향의 camera z가 1이므로 광선의 매개변수가 곧 깊이다.
                    total += shade(scene, pose.t, [
                        r[0] * x + r[1] * y + r[2], r[3] * x + r[4] * y + r[5], r[6] * x + r[7] * y + r[8]])
                }
            }
            let value = light.gain * (total / 4.0) + light.offset
            if (light.sigma > 0.0) {
                const z = rng.nextU64()
                const low = Number(z & 0xFFFFFFFFn), high = Number(z >> 32n)
                const parts = (low & 0xFFFF) + (low >>> 16) + (high & 0xFFFF) + (high >>> 16)
                value = value + light.sigma * ((parts - 131070.0) / 65536.0 * Math.sqrt(3.0))
            }
            out.data[row * camera.width + col] = toByte(value)
        }
    }
    return out
}

const firstDepth = (scene: Facet[], eye: Vec3, d: Vec3): number =>
    scene.reduce((depth, facet) => Math.min(depth, hit(facet, eye, d).t), Infinity)

// 픽셀이 보여 주는 표면 점의 world 좌표. 배경이면 null.
export function surfacePoint(scene: Facet[], camera: CameraConfig, pose: Pose3, [u, v]: Point): Vec3 | null {
    const d = rotate(pose.r, backProject(camera, u, v))
    const depth = firstDepth(scene, pose.t, d)
    if (depth === Infinity) return null
    return [pose.t[0] + depth * d[0], pose.t[1] + depth * d[1], pose.t[2] + depth * d[2]]
}

// 첫 영상의 픽셀에 보이는 표면 점이 두 번째 영상에서 맺히는 픽셀. 배경이거나, 가려지거나, 영상 밖이면 null.
export function correspondingPixel(scene: Facet[], camera: CameraConfig, first: Pose3, second: Pose3, pixel: Point): Point | null {
    const point = surfacePoint(scene, camera, first, pixel)
    if (!point) return null
    const p = actInverse(second, point)
    if (p[2] <= 0.0) return null
    const [u, v] = project(camera, p)
    if (!(0.0 <= u && u < camera.width && 0.0 <= v && v < camera.height)) return null
    const direction: Vec3 = [point[0] - second.t[0], point[1] - second.t[1], point[2] - second.t[2]]
    // 점 자신의 광선 매개변수는 1이다.
    return firstDepth(scene, second.t, direction) < 1.0 - OCCLUSION ? null : [u, v]
}
