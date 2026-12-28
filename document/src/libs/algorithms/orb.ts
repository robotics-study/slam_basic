// python/slam/visual_geometry/orb.py의 미러 — oriented FAST corner와 회전한 BRIEF descriptor (Rublee et al., ICCV 2011).
// 비교하는 픽셀 쌍은 학습으로 고르지 않고 BRIEF처럼 Gaussian에서 뽑으며, 회전은 12° 단위로 반올림한다.
import {GrayImage, gaussianWindow, pyramid, smoothed} from "../image"
import {DESCRIPTOR_BITS, DescriptorWords} from "../points"
import {Rng} from "../rng"
import {fastResponse, harrisResponse, localMaxima, strongest, structureTensor} from "./corner-detection"

export const RADIUS = 15    // patch의 반지름 (그 단계의 픽셀)
export const BINS = 30      // 12° 간격으로 회전한 pattern의 수
const MARGIN = RADIUS + 1   // 회전한 위치를 반올림하면 한 픽셀 커질 수 있다
const PATTERN_SEED = 2011
const PATTERN_SIGMA = 31.0 / 5.0
const SMOOTHING = 2.0
const TENSOR_SIGMA = 1.5
const FIXED = 16384.0

// 첫 픽셀과 둘째 픽셀의 (x, y).
export type TestPair = [number, number, number, number]

export interface OrbOptions {
    count: number       // 영상 하나의 feature 수의 상한
    levels: number
    scale: number       // 이웃한 두 단계의 비
    threshold: number   // segment test의 threshold (gray value)
    oriented: boolean   // false이면 BRIEF처럼 pattern을 회전하지 않는다
}

export const ORB_OPTIONS: OrbOptions = {count: 300, levels: 4, scale: 1.2, threshold: 15.0, oriented: true}

export interface OrbFeature {
    u: number           // 0단계의 영상 좌표
    v: number
    level: number
    angle: number       // +u에서 +v 쪽으로 (rad)
    response: number    // 그 단계의 Harris response
    descriptor: DescriptorWords
}

const round = (x: number) => Math.floor(x + 0.5)

// 좌표마다 Gaussian에서 뽑아 반올림한 위치의 쌍 256개. 모두 patch 안에 있다.
export function briefPattern(): TestPair[] {
    const rng = new Rng(PATTERN_SEED)
    const offset = (): [number, number] => {
        for (;;) {
            const x = round(rng.gaussian(0.0, PATTERN_SIGMA))
            const y = round(rng.gaussian(0.0, PATTERN_SIGMA))
            if (x * x + y * y <= (RADIUS - 1) * (RADIUS - 1)) return [x, y]
        }
    }
    return Array.from({length: DESCRIPTOR_BITS}, () => [...offset(), ...offset()])
}

// turn × 12°만큼 회전한 pattern. cos과 sin을 먼저 정수로 반올림해 언어마다 다르게 반올림되는 위치가 없게 한다.
export function rotatedPattern(pattern: TestPair[], turn: number): TestPair[] {
    const angle = 2.0 * Math.PI * turn / BINS
    const c = round(FIXED * Math.cos(angle)), s = round(FIXED * Math.sin(angle))
    const rotate = (x: number, y: number): [number, number] => [round((c * x - s * y) / FIXED), round((s * x + c * y) / FIXED)]
    return pattern.map(([x1, y1, x2, y2]) => [...rotate(x1, y1), ...rotate(x2, y2)])
}

let patterns: TestPair[][] | null = null

function patternOf(turn: number): TestPair[] {
    if (!patterns) {
        const upright = briefPattern()
        patterns = Array.from({length: BINS}, (_, k) => rotatedPattern(upright, k))
    }
    return patterns[turn]
}

// 픽셀에서 둘레 원판의 intensity centroid로 향하는 각도, (−π, π].
export function orientation({cols, data}: GrayImage, row: number, col: number): number {
    let m10 = 0.0, m01 = 0.0
    for (let y = -RADIUS; y <= RADIUS; y++) {
        for (let x = -RADIUS; x <= RADIUS; x++) {
            if (x * x + y * y > RADIUS * RADIUS) continue
            const value = data[(row + y) * cols + col + x]
            m10 += value * x
            m01 += value * y
        }
    }
    return Math.atan2(m01, m10)
}

// 회전 30개 가운데 가장 가까운 것.
export const angleBin = (angle: number): number => (round(angle * BINS / (2.0 * Math.PI)) + BINS) % BINS

// 쌍 k의 첫 픽셀이 둘째 픽셀보다 어두우면 비트 k가 1이다.
export function describe({cols, data}: GrayImage, row: number, col: number, turn: number): DescriptorWords {
    const words = new Array<number>(DESCRIPTOR_BITS / 32).fill(0)
    const at = row * cols + col
    patternOf(turn).forEach(([x1, y1, x2, y2], k) => {
        if (data[at + y1 * cols + x1] < data[at + y2 * cols + x2]) words[k >> 5] |= 1 << (k & 31)
    })
    return words.map((w) => w >>> 0)
}

// 단계마다 넓이에 비례해 나눈 feature 수.
export function featuresPerLevel({count, levels, scale}: OrbOptions): number[] {
    const areas = [1.0]
    for (let level = 1; level < levels; level++) areas.push(areas[level - 1] / (scale * scale))
    const total = areas.reduce((sum, a) => sum + a, 0.0)
    return areas.map((a) => round(count * a / total))
}

// 모든 단계의 feature. 단계 안에서는 Harris response가 큰 순서다.
export function extract(image: GrayImage, options: OrbOptions = ORB_OPTIONS): OrbFeature[] {
    const quota = featuresPerLevel(options)
    return pyramid(image, options.levels, options.scale).flatMap((picture, level) => {
        const corners = localMaxima(fastResponse(picture), options.threshold, MARGIN)
        const harris = harrisResponse(structureTensor(picture, TENSOR_SIGMA))
        const smooth = smoothed(picture, gaussianWindow(SMOOTHING))
        const toU = image.cols / picture.cols, toV = image.rows / picture.rows
        return strongest(corners, harris, quota[level]).map(([row, col]): OrbFeature => {
            const angle = orientation(picture, row, col)
            return {
                u: (col + 0.5) * toU, v: (row + 0.5) * toV, level, angle, response: harris.data[row * harris.cols + col],
                descriptor: describe(smooth, row, col, options.oriented ? angleBin(angle) : 0),
            }
        })
    })
}
