import {GridMap} from "../../libs/grid"
import {Vec3, WorldConfig} from "../../libs/trace/types"

// 벽과 장애물의 겉면. 다각형은 보이는 쪽에서 볼 때 반시계 방향이고, 뒤에서는 그리지 않는다. 방의 벽은 안쪽에서만
// 보이므로 카메라에 가까운 벽은 저절로 사라지고 먼 벽과 장애물만 남는다.

type XY = [number, number]
type Face = Vec3[]

const box = (x0: number, y0: number, x1: number, y1: number): XY[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]

// 반시계 방향으로 도는 밑면의 옆면들. 바깥에서 보인다.
const sides = (base: XY[], low: number, high: number): Face[] => base.map(([x, y], i) => {
    const [u, v] = base[(i + 1) % base.length]
    return [[x, y, low], [u, v, low], [u, v, high], [x, y, high]]
})

const cap = (base: XY[], z: number): Face => base.map(([x, y]) => [x, y, z])

const pillar = (base: XY[], low: number, high: number): Face[] => [...sides(base, low, high), cap(base, high)]

// 같은 벽을 방 안에서 본 면들.
const room = (base: XY[], high: number): Face[] => sides([...base].reverse(), 0, high)

const POLE_SIDES = 16

// 3D world의 벽, 상자, 기둥. 천장은 그리지 않고 limit보다 높은 곳은 자른다.
export function worldFaces({planes = [], boxes = [], poles = []}: WorldConfig, limit: number): Face[] {
    const along = (axis: 0 | 1) => planes.filter((p) => p.normal[axis] !== 0).map((p) => p.offset / p.normal[axis])
    const [xs, ys] = [along(0), along(1)]
    const walls = xs.length > 1 && ys.length > 1
        ? room(box(Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys)), limit) : []
    return [
        ...walls,
        ...boxes.flatMap(({min, max}) => pillar(box(min[0], min[1], max[0], max[1]), min[2], Math.min(max[2], limit))),
        ...poles.flatMap(({x, y, radius, z_min, z_max}) => pillar(Array.from({length: POLE_SIDES}, (_, k): XY => {
            const a = 2 * Math.PI * k / POLE_SIDES
            return [x + radius * Math.cos(a), y + radius * Math.sin(a)]
        }), z_min, Math.min(z_max, limit))),
    ]
}

// occupied cell의 덩어리. 빈 cell과 맞닿은 옆면만 그리고, 지도의 가장자리를 두른 벽에는 윗면을 두지 않는다.
export function gridFaces({width, height, resolution: d, origin, occupied}: GridMap, high: number): Face[] {
    const free = (row: number, col: number) =>
        row >= 0 && row < height && col >= 0 && col < width && !occupied[row * width + col]
    return occupied.flatMap((taken, k): Face[] => {
        if (!taken) return []
        const row = Math.floor(k / width), col = k % width
        const base = box(origin[0] + col * d, origin[1] + (height - row - 1) * d, origin[0] + (col + 1) * d, origin[1] + (height - row) * d)
        // sides의 순서대로 남쪽, 동쪽, 북쪽, 서쪽 이웃.
        const open = [free(row + 1, col), free(row, col + 1), free(row - 1, col), free(row, col - 1)]
        const edge = row === 0 || col === 0 || row === height - 1 || col === width - 1
        return [...sides(base, 0, high).filter((_, i) => open[i]), ...(edge ? [] : [cap(base, high)])]
    })
}

// 축에 나란한 면들을 [-half, half]의 정사각형 안으로 자른다.
export const clipped = (faces: Face[], half: number): Face[] => faces
    .filter((f) => [0, 1].every((k) => f.some((p) => p[k] > -half) && f.some((p) => p[k] < half)))
    .map((f) => f.map(([x, y, z]) => [Math.max(-half, Math.min(half, x)), Math.max(-half, Math.min(half, y)), z]))
