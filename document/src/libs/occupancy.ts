// python/slam/core/occupancy.py의 미러 — 빔 하나가 지나는 grid cell. occupancy grid를 만드는 알고리즘이 함께 쓴다.
import {GridMap, inBounds, worldToCell} from "./grid"
import {robotToWorld} from "./geometry"
import {Cell, Point, Pose} from "./trace/types"

// from_pt → to_pt 닫힌 선분이 지나는 셀들을 근접→원거리 순으로 — 마지막이 착지 셀(hit).
// core/sim raycast 와 같은 DDA 보행 규칙을 세그먼트 벡터 위에 그대로 쓴다: tMax는 다음 grid line
// 교차의 ray 파라미터에서 시작해 res/|d| 만큼 전진하고, delta 가 0인 축은 절대 스텝하지 않으며,
// tie(tMaxX == tMaxY)는 Y 를 택한다. 보행이 래스터를 벗어나면 마지막 경계 내 셀이 hit 을 흡수하고,
// 시작 셀 자체가 경계 밖이면 아무것도 갱신하지 않는다.
export function cellsAlong(grid: GridMap, fromPt: Point, toPt: Point): Cell[] {
    const [x0, y0] = fromPt
    const dx = toPt[0] - x0
    const dy = toPt[1] - y0
    const h = grid.height // row 인덱스는 아래로 커진다 — height 만 tMax 에 들어간다
    let rc = worldToCell(grid, [x0, y0])
    if (!inBounds(grid, rc[0], rc[1])) return [] // 시작이 래스터 밖 — 바깥엔 셀이 없다
    const target = worldToCell(grid, [toPt[0], toPt[1]])
    const cells: Cell[] = [[rc[0], rc[1]]]
    if (rc[0] === target[0] && rc[1] === target[1]) return cells // 퇴화 세그먼트 — 시작이 곧 hit

    const [ox, oy] = grid.origin
    const res = grid.resolution
    let stepX: number, tMaxX: number
    if (dx > 0.0) {
        stepX = 1
        tMaxX = (ox + (rc[1] + 1) * res - x0) / dx
    } else if (dx < 0.0) {
        stepX = -1
        tMaxX = (ox + rc[1] * res - x0) / dx
    } else {
        stepX = 0
        tMaxX = Infinity
    }
    let stepY: number, tMaxY: number
    if (dy > 0.0) {
        stepY = -1 // row 인덱스는 아래로 커진다
        tMaxY = (oy + (h - rc[0]) * res - y0) / dy
    } else if (dy < 0.0) {
        stepY = 1
        tMaxY = (oy + (h - 1 - rc[0]) * res - y0) / dy
    } else {
        stepY = 0
        tMaxY = Infinity
    }
    const deltaX = dx !== 0.0 ? res / Math.abs(dx) : Infinity
    const deltaY = dy !== 0.0 ? res / Math.abs(dy) : Infinity

    for (;;) {
        if (tMaxX < tMaxY) {
            rc = [rc[0], rc[1] + stepX]
            tMaxX += deltaX
        } else {
            rc = [rc[0] + stepY, rc[1]]
            tMaxY += deltaY
        }
        if (!inBounds(grid, rc[0], rc[1])) return cells // 래스터를 벗어났다 — 마지막 셀이 hit 를 흡수
        cells.push([rc[0], rc[1]])
        if (rc[0] === target[0] && rc[1] === target[1]) return cells
    }
}

// 스캔 하나의 증거를 log-odds field에 더한다. 끝점의 셀에 +logit, 그 앞의 셀에 −logit. 건드린 셀과 새 값을 row-major로 돌려준다.
export function addScan(field: Float64Array, grid: GridMap, pose: Pose, scan: Point[], logit: number): Array<[number, number, number]> {
    const touched = new Set<number>()
    for (const z of scan) {
        const cells = cellsAlong(grid, [pose[0], pose[1]], robotToWorld(z, pose))
        cells.forEach(([r, c], i) => {
            const at = r * grid.width + c
            field[at] += i === cells.length - 1 ? logit : -logit
            touched.add(at)
        })
    }
    return [...touched].sort((a, b) => a - b).map((at) => [Math.floor(at / grid.width), at % grid.width, field[at]])
}
