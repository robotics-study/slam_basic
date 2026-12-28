// python/slam/core/points.py의 미러 — 시나리오의 3D 점과 descriptor. 점은 직접 적거나, 벽면 위나 상자 안에 무작위로 놓는다.
// 세계의 성질이므로 하위 스트림이 trajectory와 무관하다.
import {GridMap, cellToWorld, inBounds, occupiedAt} from "./grid"
import {Rng, STREAM, substream} from "./rng"
import {Descriptor, PointsConfig, Vec3} from "./trace/types"

export const DESCRIPTOR_BITS = 256

// 벽 위의 점과 벽 사이의 거리. 벽 위에 정확히 두면 벽이 점을 가린다.
const WALL_OFFSET = 0.01

// occupied cell과 free cell이 맞닿은 면을 free 쪽으로 WALL_OFFSET 옮긴 것: 시작점 (x, y)와 방향 (dx, dy).
// occupied cell의 row-major 순서, 이웃은 위, 아래, 왼쪽, 오른쪽.
function wallFaces(map: GridMap): Array<[number, number, number, number]> {
    const res = map.resolution
    const reach = 0.5 * res + WALL_OFFSET
    const free = (r: number, c: number) => inBounds(map, r, c) && !occupiedAt(map, r, c)
    const faces: Array<[number, number, number, number]> = []
    for (let r = 0; r < map.height; r++) {
        for (let c = 0; c < map.width; c++) {
            if (!occupiedAt(map, r, c)) continue
            const [x, y] = cellToWorld(map, [r, c])
            const left = x - 0.5 * res, low = y - 0.5 * res
            if (free(r - 1, c)) faces.push([left, y + reach, res, 0.0])
            if (free(r + 1, c)) faces.push([left, y - reach, res, 0.0])
            if (free(r, c - 1)) faces.push([x - reach, low, 0.0, res])
            if (free(r, c + 1)) faces.push([x + reach, low, 0.0, res])
        }
    }
    return faces
}

// 모든 점의 world 좌표. 인덱스가 점 id다.
export function placePoints(config: PointsConfig, map: GridMap, seed: number): Vec3[] {
    const rng = substream(seed, STREAM.WORLD)
    const between = (low: number, high: number) => low + (high - low) * rng.uniform01()
    const points: Vec3[] = [...(config.list ?? [])]
    const {walls, box} = config
    if (walls) {
        const faces = wallFaces(map)
        if (faces.length === 0) throw new Error("points.walls needs a map with a wall next to free space")
        for (let k = 0; k < walls.count; k++) {
            const [x, y, dx, dy] = faces[rng.below(faces.length)]
            const s = rng.uniform01()
            points.push([x + s * dx, y + s * dy, between(walls.z_min, walls.z_max)])
        }
    }
    if (box) {
        const {min, max} = box
        for (let k = 0; k < box.count; k++) {
            points.push([between(min[0], max[0]), between(min[1], max[1]), between(min[2], max[2])])
        }
    }
    return points
}

// 비트 연산에 쓰는 꼴 — 32비트 단어 8개. 비트 k는 단어 k >> 5의 k & 31번째 비트다.
export type DescriptorWords = number[]

// 무작위 비트열.
export function drawDescriptor(rng: Rng): DescriptorWords {
    return Array.from({length: DESCRIPTOR_BITS / 32}, () => Number(rng.nextU64() >> 32n))
}

export function toHex(words: DescriptorWords): Descriptor {
    return words.map((w) => w.toString(16).padStart(8, "0")).join("")
}

export function fromHex(descriptor: Descriptor): DescriptorWords {
    return Array.from({length: DESCRIPTOR_BITS / 32}, (_, k) => parseInt(descriptor.slice(8 * k, 8 * k + 8), 16))
}

export function placeDescriptors(nPoints: number, seed: number): DescriptorWords[] {
    const rng = substream(seed, STREAM.DESCRIPTOR)
    return Array.from({length: nPoints}, () => drawDescriptor(rng))
}

// 1인 비트의 개수. 이웃한 비트, 두 비트, 네 비트의 묶음끼리 차례로 더한다. 수만 쌍을 비교하는 match가 비트마다 도는 loop를 쓸 수 없다.
function popcount(x: number): number {
    x -= (x >>> 1) & 0x55555555
    x = (x & 0x33333333) + ((x >>> 2) & 0x33333333)
    return Math.imul((x + (x >>> 4)) & 0x0F0F0F0F, 0x01010101) >>> 24
}

// 서로 다른 비트의 개수 — binary descriptor 사이의 거리. 여러 쌍을 비교할 때는 fromHex를 feature마다 한 번만 부른다.
export function hamming(a: DescriptorWords, b: DescriptorWords): number {
    let distance = 0
    for (let k = 0; k < a.length; k++) distance += popcount(a[k] ^ b[k])
    return distance
}
