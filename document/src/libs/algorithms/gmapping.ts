// python/slam/filter_based/gmapping.py의 라이브 미러 — GMapping(Grisetti, Stachniss & Burgard, T-RO 2007). trajectory는
// particle로 나타내고, particle마다 occupancy grid를 하나씩 가진다. 새 pose는 스캔 매칭으로 구한 Gaussian proposal에서
// 뽑고, N_eff가 작을 때만 resampling한다.
//
// 드로 순서(계약): t = 0에는 드로가 없다. t ≥ 1에서는 particle 오름차순으로 gaussian 세 개씩, 그 스텝에 resampling을
// 할 때만 uniform 하나를 더 뽑는다. 연산 순서는 Python과 같다(parity 허용 오차 1e-9).
import {poseCompose, poseMinus, robotToWorld, wrap} from "../geometry"
import {GridMap, inBounds, worldToCell} from "../grid"
import {cholesky} from "../leastSquares"
import {EstimateResult, evaluate} from "../metrics"
import {cellsAlong} from "../occupancy"
import {effectiveSampleSize, poseStatistics, systematic} from "../particles"
import {STREAM, substream} from "../rng"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Point, Pose, TraceEvent, Twist} from "../trace/types"

const TILE = 8                      // 타일 한 변의 셀 수
const CELLS = TILE * TILE
const LATTICE = [-2, -1, 0, 1, 2]   // 축마다의 offset. 간격의 배수

// TILE × TILE 셀의 log-odds, 끝점의 수, 끝점 좌표의 합
interface Tile {
    logOdds: Float64Array
    hits: Int32Array
    sumX: Float64Array
    sumY: Float64Array
}

const blank = (): Tile => ({
    logOdds: new Float64Array(CELLS), hits: new Int32Array(CELLS), sumX: new Float64Array(CELLS), sumY: new Float64Array(CELLS),
})
const copyOf = (t: Tile): Tile => ({logOdds: t.logOdds.slice(), hits: t.hits.slice(), sumX: t.sumX.slice(), sumY: t.sumY.slice()})

// particle 하나의 지도. 만든 뒤에는 고치지 않으므로 여러 particle이 타일을 공유한다.
type TileMap = ReadonlyArray<Tile | null>

const columnsOf = (grid: GridMap) => Math.ceil(grid.width / TILE)
const emptyMap = (grid: GridMap): TileMap => new Array<Tile | null>(columnsOf(grid) * Math.ceil(grid.height / TILE)).fill(null)

function updated(grid: GridMap, map: TileMap, pose: Pose, scan: Point[], logit: number): TileMap {
    const tiles = [...map], fresh = new Set<number>(), columns = columnsOf(grid)
    for (const z of scan) {
        const end = robotToWorld(z, pose)
        const cells = cellsAlong(grid, [pose[0], pose[1]], end)
        cells.forEach(([r, c], i) => {
            const t = Math.floor(r / TILE) * columns + Math.floor(c / TILE), k = (r % TILE) * TILE + c % TILE
            const old = tiles[t]
            const tile = old && fresh.has(t) ? old : old ? copyOf(old) : blank()
            fresh.add(t)
            tiles[t] = tile
            if (i < cells.length - 1) {
                tile.logOdds[k] -= logit
            } else {
                tile.logOdds[k] += logit
                tile.hits[k] += 1
                tile.sumX[k] += end[0]
                tile.sumY[k] += end[1]
            }
        })
    }
    return tiles
}

// 두 지도에서 log-odds가 다른 셀을 row-major로. 공유하는 타일은 볼 필요가 없다.
function changes(grid: GridMap, map: TileMap, before: TileMap): Array<[number, number, number]> {
    const out: Array<[number, number, number]> = [], columns = columnsOf(grid)
    map.forEach((tile, t) => {
        const old = before[t]
        if (tile === old) return
        for (let k = 0; k < CELLS; k++) {
            const l = tile ? tile.logOdds[k] : 0.0
            if (l !== (old ? old.logOdds[k] : 0.0))
                out.push([Math.floor(t / columns) * TILE + Math.floor(k / TILE), (t % columns) * TILE + k % TILE, l])
        }
    })
    return out.sort((a, b) => a[0] - b[0] || a[1] - b[1])
}

// 점 (x, y) + s·(dx, dy), 0 ≤ s ≤ 1과 dx² + dy². 마지막 값이 0이면 점 하나다.
type Segment = [number, number, number, number, number]

// 스캔 하나의 log p(z | m, x). 상수는 뺀다. 둘째 값은 벽 가까이에서 끝난 빔의 수다.
function scanLikelihood(grid: GridMap, map: TileMap, scan: Point[], sigma: number): (pose: Pose) => [number, number] {
    const cap = grid.resolution * grid.resolution, scale = -0.5 / (sigma * sigma), columns = columnsOf(grid)
    const near = new Map<number, Segment[]>()

    // occupied cell에 떨어진 끝점들의 평균
    const surface = (r: number, c: number): Point | null => {
        if (!inBounds(grid, r, c)) return null
        const tile = map[Math.floor(r / TILE) * columns + Math.floor(c / TILE)], k = (r % TILE) * TILE + c % TILE
        return tile && tile.logOdds[k] > 0.0 ? [tile.sumX[k] / tile.hits[k], tile.sumY[k] / tile.hits[k]] : null
    }

    const walls = (r: number, c: number): Segment[] => {
        const key = r * 1000003 + c
        const known = near.get(key)
        if (known) return known
        const block = Array.from({length: 9}, (_, k) => surface(r + Math.floor(k / 3) - 1, c + k % 3 - 1))
        const joined = new Array<boolean>(9).fill(false)
        const found: Segment[] = []
        block.forEach((p, k) => {
            if (!p) return
            for (const [n, inside] of [[k + 1, k % 3 < 2], [k + 3, k < 6]] as Array<[number, boolean]>) {
                const q = inside ? block[n] : null
                if (!q) continue
                const dx = q[0] - p[0], dy = q[1] - p[1]
                found.push([p[0], p[1], dx, dy, dx * dx + dy * dy])
                joined[k] = joined[n] = true
            }
            if (!joined[k]) found.push([p[0], p[1], 0.0, 0.0, 0.0])
        })
        near.set(key, found)
        return found
    }

    return (pose) => {
        const cos = Math.cos(pose[2]), sin = Math.sin(pose[2])
        let total = 0.0, matched = 0
        for (const [zx, zy] of scan) {
            const x = pose[0] + (cos * zx - sin * zy), y = pose[1] + (sin * zx + cos * zy)
            const [r, c] = worldToCell(grid, [x, y])
            let best = cap
            for (const [px, py, dx, dy, square] of walls(r, c)) {
                let ex = x - px, ey = y - py
                const along = ex * dx + ey * dy
                if (along > 0.0) {      // 아니면 선분의 첫 끝점이 가장 가깝다
                    const part = along < square ? along / square : 1.0
                    ex -= part * dx
                    ey -= part * dy
                }
                const d2 = ex * ex + ey * ey
                if (d2 < best) best = d2
            }
            total += best
            if (best < cap) matched += 1
        }
        return [scale * total, matched]
    }
}

export function runGMapping(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const value = (name: string) => Number(params[name])
    const m = value("n_particles"), threshold = value("resample_threshold"), improvedProposal = params["improved_proposal"] === true
    const sigmaXy = value("sigma_xy"), sigmaTheta = value("sigma_theta"), sigmaHit = value("sigma_hit"), minMatch = value("min_match")
    const spacing = [value("lattice_xy"), value("lattice_xy"), value("lattice_theta")]
    // lattice의 합에는 motion model의 normalizer가 빠져 있다. 한 칸의 부피를 곱하고 normalizer로 나누면 적분이 되어,
    // motion model에서 뽑은 particle의 weight인 likelihood와 척도가 같아진다.
    const tau = 2.0 * Math.PI
    const logVolume = Math.log(spacing[0] * spacing[1] * spacing[2] / (tau * Math.sqrt(tau) * (sigmaXy * sigmaXy * sigmaTheta)))
    const logit = Math.log(value("p_hit") / (1.0 - value("p_hit")))
    const rng = substream(value("seed"), STREAM.ESTIMATOR)

    const episode = episodeOf(grid, scenario)
    const start: Pose = [value("x0"), value("y0"), value("theta_deg") * (Math.PI / 180.0)]
    let particles: Pose[] = new Array<Pose>(m).fill(start)
    let w: number[] = new Array<number>(m).fill(1.0 / m)
    let maps: TileMap[] = []
    let reported = emptyMap(grid)
    const poses: Pose[] = []

    // log p(x | x', u). 노이즈는 odometry에 더해진다.
    function logMotion(before: Pose, u: Twist, pose: Pose): number {
        const d = poseMinus(before, pose)
        const ex = (d[0] - u[0]) / sigmaXy, ey = (d[1] - u[1]) / sigmaXy, et = wrap(d[2] - u[2]) / sigmaTheta
        return -0.5 * (ex * ex + ey * ey + et * et)
    }

    // p(z|m,x)·p(x|x',u)의 mode. odometry로 예측한 pose에서 시작해, 나아지지 않으면 스텝을 반으로 줄인다.
    function climb(before: Pose, u: Twist, fitOf: (p: Pose) => [number, number]): [Pose, number] {
        let pose = poseCompose(before, u)
        let [fit, matched] = fitOf(pose)
        let best = fit + logMotion(before, u, pose)
        let xy = value("search_xy"), theta = value("search_theta")
        for (let round = 0; round <= value("search_halvings"); round++) {
            for (let improved = true; improved;) {
                improved = false
                const center = pose
                const moves: Twist[] = [[xy, 0, 0], [-xy, 0, 0], [0, xy, 0], [0, -xy, 0], [0, 0, theta], [0, 0, -theta]]
                for (const move of moves) {
                    const trial = poseCompose(center, move)
                    const [trialFit, count] = fitOf(trial)
                    fit = trialFit + logMotion(before, u, trial)
                    if (fit > best) [best, pose, matched, improved] = [fit, trial, count, true]
                }
            }
            xy = 0.5 * xy
            theta = 0.5 * theta
        }
        return [pose, matched]
    }

    // 새 pose와 weight에 곱할 값의 log
    function draw(before: Pose, u: Twist, scan: Point[], map: TileMap, eps: number[]): [Pose, number] {
        const fitOf = scanLikelihood(grid, map, scan, sigmaHit)
        if (improvedProposal) {
            const [mode, matched] = climb(before, u, fitOf)
            if (matched >= minMatch * scan.length) return improvedDraw(before, u, fitOf, mode, eps)
        }
        const pose = poseCompose(before, [u[0] + sigmaXy * eps[0], u[1] + sigmaXy * eps[1], u[2] + sigmaTheta * eps[2]])
        return [pose, fitOf(pose)[0]]
    }

    function improvedDraw(before: Pose, u: Twist, fitOf: (p: Pose) => [number, number], mode: Pose, eps: number[]): [Pose, number] {
        const offsets: number[][] = [], logs: number[] = []
        for (const i of LATTICE) for (const j of LATTICE) for (const k of LATTICE) {
            const o: Twist = [i * spacing[0], j * spacing[1], k * spacing[2]]
            const pose = poseCompose(mode, o)
            offsets.push(o)
            logs.push(fitOf(pose)[0] + logMotion(before, u, pose))
        }
        const top = logs.reduce((a, b) => Math.max(a, b))
        const q = logs.map((v) => Math.exp(v - top))
        let eta = 0.0
        for (const v of q) eta += v
        const mean = [0.0, 0.0, 0.0]
        q.forEach((v, n) => {
            for (let a = 0; a < 3; a++) mean[a] += v * offsets[n][a]
        })
        for (let a = 0; a < 3; a++) mean[a] /= eta
        const cov = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        q.forEach((v, n) => {
            const o = offsets[n]
            for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) cov[a][b] += v * ((o[a] - mean[a]) * (o[b] - mean[b]))
        })
        for (let a = 0; a < 3; a++) {
            for (let b = 0; b < 3; b++) cov[a][b] /= eta
            // lattice의 점 하나가 이 폭의 구간을 대신하므로 구간 안의 분산을 더한다. covariance도 positive definite로 유지된다.
            cov[a][a] += spacing[a] * spacing[a] / 12.0
        }
        const l = cholesky(cov)
        if (!l) throw new Error("gmapping: covariance of the proposal is not positive definite")
        const drawn: Twist = [
            mean[0] + l[0][0] * eps[0],
            mean[1] + (l[1][0] * eps[0] + l[1][1] * eps[1]),
            mean[2] + ((l[2][0] * eps[0] + l[2][1] * eps[1]) + l[2][2] * eps[2]),
        ]
        return [poseCompose(mode, drawn), top + Math.log(eta) + logVolume]
    }

    function advance(u: Twist, scan: Point[]): void {
        const logs: number[] = []
        for (let i = 0; i < m; i++) {
            const eps = [rng.gaussian(), rng.gaussian(), rng.gaussian()]
            const [pose, factor] = draw(particles[i], u, scan, maps[i], eps)
            particles[i] = pose
            maps[i] = updated(grid, maps[i], pose, scan, logit)
            logs.push(w[i] > 0.0 ? Math.log(w[i]) + factor : -Infinity)
        }
        // 최댓값을 먼저 빼서, 모든 particle의 exp가 한꺼번에 underflow하지 않게 한다.
        const top = logs.reduce((a, b) => Math.max(a, b))
        const raw = logs.map((v) => Math.exp(v - top))
        let total = 0.0
        for (const v of raw) total += v
        w = raw.map((v) => v / total)
    }

    function resample(): number[] | undefined {
        if (effectiveSampleSize(w) >= threshold * m) return undefined
        const ancestors = systematic(w, rng.uniform01())
        particles = ancestors.map((a) => particles[a])
        maps = ancestors.map((a) => maps[a])
        w = new Array<number>(m).fill(1.0 / m)
        return ancestors
    }

    const events: TraceEvent[] = []
    let seq = 0
    events.push({
        seq: seq++, event: "run_started", algorithm: "gmapping", params: {...params}, seed: scenario.seed, sensor: scenario.sensor,
    })
    for (const step of episode.steps) {
        events.push({seq: seq++, event: "step_observed", ...step})
        const scan = step.scan ?? []
        if (step.odom === undefined) maps = new Array<TileMap>(m).fill(updated(grid, reported, start, scan, logit))
        else advance(step.odom, scan)
        const {cov} = poseStatistics(particles, w)
        const best = w.indexOf(w.reduce((a, b) => Math.max(a, b)))
        const pose = particles[best], bestMap = maps[best]
        const ancestors = resample()
        poses.push(pose)
        events.push({seq: seq++, event: "pose_estimated", t: step.t, pose, cov})
        events.push({
            seq: seq++, event: "particles_updated", t: step.t,
            particles: particles.map((p, i): [number, number, number, number] => [p[0], p[1], p[2], w[i]]),
            ...(ancestors !== undefined ? {ancestors} : {}),
        })
        events.push({seq: seq++, event: "map_updated", t: step.t, cells: changes(grid, bestMap, reported)})
        reported = bestMap
    }

    const logOdds = new Float64Array(grid.width * grid.height)
    for (const [r, c, l] of changes(grid, reported, emptyMap(grid))) logOdds[r * grid.width + c] = l
    const result: EstimateResult = {poses, grid: {resolution: grid.resolution, origin: grid.origin, logOdds}}
    events.push({seq, event: "run_finished", metrics: evaluate(result, episode)})
    return events
}
