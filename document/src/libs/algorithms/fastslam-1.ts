// python/slam/filter_based/fastslam_1.py의 라이브 미러 — FastSLAM 1.0(Montemerlo, Thrun, Koller & Wegbreit,
// AAAI 2002). trajectory는 particle로, landmark는 particle마다 따로 가진 2×2 EKF로 추정한다. id가 있는 관측은
// association이 주어진 것이고, id가 없는 관측(detections)은 particle마다 likelihood가 가장 큰 landmark를 고른다.
//
// 드로 순서(계약): t = 0에는 드로가 없다. t ≥ 1에서는 particle 오름차순으로 (ε_x, ε_y, ε_θ)를 뽑고, 그 스텝에
// resampling을 할 때만 uniform 하나를 더 뽑는다. 연산 순서는 Python과 같다(parity 허용 오차 1e-9).
import {GridMap} from "../grid"
import {poseCompose, robotToWorld, wrap} from "../geometry"
import {EstimateResult, evaluate} from "../metrics"
import {Rng} from "../rng"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {Detection, LandmarkObs, ParamValue, Pose, TraceEvent, Twist} from "../trace/types"

// 지도의 잎 하나: 평균과 2×2 covariance의 서로 다른 세 원소.
interface LandmarkGaussian {
    x: number
    y: number
    s00: number
    s01: number
    s11: number
}

interface Branch {
    left: Node
    right: Node
}

type Node = LandmarkGaussian | Branch | null

// particle 하나의 지도: slot → Gaussian인 persistent balanced binary tree. 잎을 바꾸면 거기까지의 inner node만
// 새로 만들고 나머지는 이전 tree와 공유한다. 그래서 갱신이 O(log N)이고, resampling에서 지도를 복사하는 비용이 O(1)이다.
interface LandmarkTree {
    root: Node
    depth: number
    size: number
}

const EMPTY: LandmarkTree = {root: null, depth: 0, size: 0}

const isBranch = (node: Node): node is Branch => node !== null && "left" in node

function leafAt({root, depth}: LandmarkTree, slot: number): LandmarkGaussian {
    let node = root
    for (let level = depth - 1; level >= 0; level--) {
        const {left, right} = node as Branch
        node = (slot >> level) & 1 ? right : left
    }
    return node as LandmarkGaussian
}

function withLeaf(node: Node, level: number, slot: number, leaf: LandmarkGaussian): Node {
    if (level === 0) return leaf
    const {left, right} = isBranch(node) ? node : {left: null, right: null}
    return (slot >> (level - 1)) & 1
        ? {left, right: withLeaf(right, level - 1, slot, leaf)}
        : {left: withLeaf(left, level - 1, slot, leaf), right}
}

const replaced = (tree: LandmarkTree, slot: number, leaf: LandmarkGaussian): LandmarkTree =>
    ({...tree, root: withLeaf(tree.root, tree.depth, slot, leaf)})

function appended({root, depth, size}: LandmarkTree, leaf: LandmarkGaussian): LandmarkTree {
    // 가득 찼으면 이전 tree가 새 tree의 왼쪽 절반이 된다.
    const [base, d] = size === 1 << depth ? [{left: root, right: null}, depth + 1] : [root, depth]
    return {root: withLeaf(base, d, size, leaf), depth: d, size: size + 1}
}

export function runFastSlam1(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] {
    const m = Number(params["n_particles"])
    const threshold = Number(params["resample_threshold"])
    const sigmaXy = Number(params["sigma_xy"]), sigmaTheta = Number(params["sigma_theta"])
    const sigmaRange = Number(params["sigma_range"]), sigmaBearing = Number(params["sigma_bearing"])
    const rr = sigmaRange * sigmaRange, rb = sigmaBearing * sigmaBearing
    // corrected()가 밀도의 상수 1/(2π)를 빼고 계산하므로 문턱도 같은 상수를 뺀다.
    const logNew = Math.log(2.0 * Math.PI * Number(params["new_landmark_likelihood"]))
    const rng = new Rng(Number(params["seed"]))
    const invM = 1.0 / m

    const episode = episodeOf(grid, scenario)
    const start: Pose = [Number(params["x0"]), Number(params["y0"]), Number(params["theta_deg"]) * (Math.PI / 180.0)]
    let particles: Pose[] = new Array<Pose>(m).fill(start)
    let w: number[] = new Array<number>(m).fill(invM)
    let maps: LandmarkTree[] = new Array<LandmarkTree>(m).fill(EMPTY)
    const ids: number[] = []        // slot → landmark id, 처음 관측한 순서. id가 있는 관측에서만 쓴다
    let associating = false
    const poses: Pose[] = []

    function move(u: Twist): void {
        particles = particles.map((p) => {
            const ex = rng.gaussian(0.0, sigmaXy)
            const ey = rng.gaussian(0.0, sigmaXy)
            const et = rng.gaussian(0.0, sigmaTheta)
            return poseCompose(p, [u[0] + ex, u[1] + ey, u[2] + et])
        })
    }

    // 새 landmark: back-projection. B⁻¹RB⁻ᵀ의 분산은 시선 방향으로 σ_r², 그에 수직으로 r²σ_b²이다.
    function initial(pose: Pose, z: Detection): LandmarkGaussian {
        const [x, y] = robotToWorld([z.range * Math.cos(z.bearing), z.range * Math.sin(z.bearing)], pose)
        const phi = pose[2] + z.bearing
        const c = Math.cos(phi), s = Math.sin(phi)
        const across = (z.range * z.range) * rb
        return {x, y, s00: rr * (c * c) + across * (s * s), s01: (rr - across) * (c * s), s11: rr * (s * s) + across * (c * c)}
    }

    // 주어진 pose에서 landmark 하나의 EKF update. 반환값의 둘째 원소는 log N(z; ẑ, S)에서 상수 −log 2π를 뺀 값이다.
    function corrected(pose: Pose, lm: LandmarkGaussian, z: Detection): [LandmarkGaussian, number] {
        const dx = lm.x - pose[0], dy = lm.y - pose[1]
        const r = Math.sqrt(dx * dx + dy * dy)
        const b00 = dx / r, b01 = dy / r
        const b10 = -b01 / r, b11 = b00 / r
        const yr = z.range - r
        const yb = wrap(z.bearing - wrap(Math.atan2(dy, dx) - pose[2]))
        const g00 = lm.s00 * b00 + lm.s01 * b01, g01 = lm.s00 * b10 + lm.s01 * b11
        const g10 = lm.s01 * b00 + lm.s11 * b01, g11 = lm.s01 * b10 + lm.s11 * b11
        const s00 = (b00 * g00 + b01 * g10) + rr
        const s01 = b00 * g01 + b01 * g11
        const s11 = (b10 * g01 + b11 * g11) + rb
        const det = s00 * s11 - s01 * s01
        const k00 = (g00 * s11 - g01 * s01) / det, k01 = (g01 * s00 - g00 * s01) / det
        const k10 = (g10 * s11 - g11 * s01) / det, k11 = (g11 * s00 - g10 * s01) / det
        // Joseph 형식: A = I − KB.
        const a00 = 1.0 - (k00 * b00 + k01 * b10), a01 = -(k00 * b01 + k01 * b11)
        const a10 = -(k10 * b00 + k11 * b10), a11 = 1.0 - (k10 * b01 + k11 * b11)
        const m00 = a00 * lm.s00 + a01 * lm.s01, m01 = a00 * lm.s01 + a01 * lm.s11
        const m10 = a10 * lm.s00 + a11 * lm.s01, m11 = a10 * lm.s01 + a11 * lm.s11
        const d2 = ((s11 * (yr * yr) - 2.0 * (s01 * (yr * yb))) + s00 * (yb * yb)) / det
        return [{
            x: lm.x + (k00 * yr + k01 * yb),
            y: lm.y + (k10 * yr + k11 * yb),
            s00: (m00 * a00 + m01 * a01) + (rr * (k00 * k00) + rb * (k01 * k01)),
            s01: (m00 * a10 + m01 * a11) + (rr * (k00 * k10) + rb * (k01 * k11)),
            s11: (m10 * a10 + m11 * a11) + (rr * (k10 * k10) + rb * (k11 * k11)),
        }, -0.5 * (d2 + Math.log(det))]
    }

    // weight가 달라질 수 있었으면 true.
    function observe(observations: LandmarkObs[]): boolean {
        const logLike = new Array<number>(m).fill(0.0)
        let weighted = false
        for (const z of observations) {
            const slot = ids.indexOf(z.id)
            if (slot < 0) {
                ids.push(z.id)
                for (let i = 0; i < m; i++) maps[i] = appended(maps[i], initial(particles[i], z))
                continue
            }
            weighted = true
            for (let i = 0; i < m; i++) {
                const [leaf, ll] = corrected(particles[i], leafAt(maps[i], slot), z)
                maps[i] = replaced(maps[i], slot, leaf)
                logLike[i] += ll
            }
        }
        if (weighted) reweight(logLike)
        return weighted
    }

    // observe와 같되, 각 관측이 어느 landmark인지 particle마다 스스로 정한다.
    function associate(detections: Detection[]): boolean {
        associating = true
        const logLike = new Array<number>(m).fill(0.0)
        let weighted = false
        for (let i = 0; i < m; i++) {
            let tree = maps[i]
            const candidates = tree.size
            weighted = weighted || (candidates > 0 && detections.length > 0)
            for (const z of detections) {
                let best = logNew
                let match = -1
                let updated: LandmarkGaussian | null = null
                for (let slot = 0; slot < candidates; slot++) {
                    const [leaf, ll] = corrected(particles[i], leafAt(tree, slot), z)
                    if (ll > best) {
                        best = ll
                        match = slot
                        updated = leaf
                    }
                }
                tree = updated === null ? appended(tree, initial(particles[i], z)) : replaced(tree, match, updated)
                logLike[i] += best
            }
            maps[i] = tree
        }
        if (weighted) reweight(logLike)
        return weighted
    }

    // 최댓값을 먼저 빼서, 모든 particle의 exp가 한꺼번에 underflow하지 않게 한다.
    function reweight(logLike: number[]): void {
        const top = logLike.reduce((a, b) => Math.max(a, b))
        const raw = w.map((v, i) => v * Math.exp(logLike[i] - top))
        let total = 0.0
        for (const v of raw) total += v
        if (total > 0.0) w = raw.map((v) => v / total)
    }

    // systematic resampling. 새 particle마다 조상의 번호를 돌려주고, 하지 않았으면 undefined.
    function resample(): number[] | undefined {
        let square = 0.0
        for (const v of w) square += v * v
        if (1.0 / square >= threshold * m) return undefined
        let u = rng.uniform01() * invM
        let c = w[0], i = 0
        const ancestors: number[] = []
        for (let k = 0; k < m; k++) {
            while (i < m - 1 && u > c) {
                i += 1
                c += w[i]
            }
            ancestors.push(i)
            u += invM
        }
        particles = ancestors.map((a) => particles[a])
        maps = ancestors.map((a) => maps[a])
        w = new Array<number>(m).fill(invM)
        return ancestors
    }

    function readPose(): { pose: Pose; cov: [number, number, number] } {
        let x = 0.0, y = 0.0, sSin = 0.0, sCos = 0.0
        particles.forEach((p, i) => {
            x += w[i] * p[0]
            y += w[i] * p[1]
            sSin += w[i] * Math.sin(p[2])
            sCos += w[i] * Math.cos(p[2])
        })
        const theta = Math.atan2(sSin, sCos)
        let varX = 0.0, varY = 0.0, varT = 0.0
        particles.forEach((p, i) => {
            const dx = p[0] - x, dy = p[1] - y, dt = wrap(p[2] - theta)
            varX += w[i] * (dx * dx)
            varY += w[i] * (dy * dy)
            varT += w[i] * (dt * dt)
        })
        return {pose: [x, y, theta], cov: [Math.sqrt(varX), Math.sqrt(varY), Math.sqrt(varT)]}
    }

    // particle 지도들의 mixture의 평균과 표준편차. id가 없으면 공통된 landmark가 없으므로 weight가 가장 큰 particle의 지도.
    function readLandmarks(): NonNullable<TraceEvent["estimated"]> {
        if (associating) {
            const best = maps[w.indexOf(w.reduce((a, b) => Math.max(a, b)))]
            return Array.from({length: best.size}, (_, slot) => {
                const lm = leafAt(best, slot)
                return {id: slot, x: lm.x, y: lm.y, sx: Math.sqrt(lm.s00), sy: Math.sqrt(lm.s11)}
            })
        }
        return ids.map((id, slot) => {
            const leaves = maps.map((tree) => leafAt(tree, slot))
            let x = 0.0, y = 0.0
            leaves.forEach((lm, i) => {
                x += w[i] * lm.x
                y += w[i] * lm.y
            })
            let varX = 0.0, varY = 0.0
            leaves.forEach((lm, i) => {
                const dx = lm.x - x, dy = lm.y - y
                varX += w[i] * (lm.s00 + dx * dx)
                varY += w[i] * (lm.s11 + dy * dy)
            })
            return {id, x, y, sx: Math.sqrt(varX), sy: Math.sqrt(varY)}
        })
    }

    const events: TraceEvent[] = []
    let seq = 0
    events.push({
        seq: seq++, event: "run_started", algorithm: "fastslam_1", params: {...params}, seed: scenario.seed,
        sensor: scenario.sensor, ...(scenario.landmarks !== undefined ? {landmarks: scenario.landmarks} : {}),
    })
    for (const step of episode.steps) {
        events.push({seq: seq++, event: "step_observed", ...step})
        if (step.odom !== undefined) move(step.odom)
        const weighted = step.detections !== undefined ? associate(step.detections) : observe(step.obs ?? [])
        const ancestors = weighted ? resample() : undefined
        const {pose, cov} = readPose()
        poses.push(pose)
        events.push({seq: seq++, event: "pose_estimated", t: step.t, pose, cov})
        events.push({
            seq: seq++, event: "particles_updated", t: step.t,
            particles: particles.map((p, i): [number, number, number, number] => [p[0], p[1], p[2], w[i]]),
            ...(ancestors !== undefined ? {ancestors} : {}),
        })
        events.push({
            seq: seq++, event: "particle_maps_updated", t: step.t,
            maps: maps.map((tree) => Array.from({length: tree.size}, (_, slot): [number, number, number] => {
                const lm = leafAt(tree, slot)
                return [associating ? slot : ids[slot], lm.x, lm.y]
            })),
        })
        events.push({seq: seq++, event: "landmarks_updated", t: step.t, estimated: readLandmarks()})
    }

    // slot은 정답 id가 아니므로, id가 없는 실행은 landmark 오차를 재지 않는다.
    const result: EstimateResult = {poses, ...(associating ? {} : {landmarks: readLandmarks()})}
    events.push({seq, event: "run_finished", metrics: evaluate(result, episode)})
    return events
}
