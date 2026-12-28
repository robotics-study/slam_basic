// python/slam/core/metrics.py의 미러 — 언어 공용 지표 계약. 데모가 run_finished로 실어
// 보내는 값들의 정의이며, 라이브 엔진이 같은 키·같은 순서(사전순 아님 — 계산 순서)로
// 지표를 채우는 근거다. 라이브 실행은 JS 산술이라 ulp 수준 차이는 허용 오차 계약(패리티
// 체커의 tol) 안에 있다; 정수 지표(IoU 카운트)는 여전히 사실상 exact하다.
import {GridMap} from "./grid";
import {poseMinus, wrap} from "./geometry";
import {cholesky, Matrix, solveLower, Vector} from "./leastSquares";
import {Episode} from "./sim";
import {chi2Quantile} from "./stats";
import {Point, Pose} from "./trace/types";

// 추정기가 뱉은 결과 — poses는 스텝별(인덱스 = t), landmarks는 선택, grid는 mapping 계열이
// 시나리오 래스터 위에 직접 짓는 log-odds 맵(같은 resolution/origin 계약).
export interface EstimateResult {
    poses: Pose[];
    landmarks?: Array<{ id: number; x: number; y: number; sx?: number; sy?: number }>;
    grid?: { resolution: number; origin: [number, number]; logOdds: Float64Array | number[] };
}

// ate_rmse — 전 스텝 위치 오차의 RMS (미터).
export function ateRmse(poses: Pose[], gts: Pose[]): number {
    if (poses.length !== gts.length) throw new Error("ATE needs one estimate per ground-truth step")
    let total = 0.0
    for (let t = 0; t < poses.length; t++) {
        const dx = poses[t][0] - gts[t][0]
        const dy = poses[t][1] - gts[t][1]
        total += dx * dx + dy * dy
    }
    return Math.sqrt(total / poses.length)
}

// rpe_rmse — 연속 스텝의 relative pose 오차. 고정 규범: 노름은 sqrt(dx²+dy²+dθ²) — 미터와
// 라디안이 하나의 노름을 공유하는 것은 계약이지 물리가 아니다.
export function rpeRmse(poses: Pose[], gts: Pose[]): number {
    if (poses.length !== gts.length) throw new Error("RPE needs one estimate per ground-truth step")
    if (poses.length < 2) return 0.0
    let total = 0.0
    for (let t = 1; t < poses.length; t++) {
        const eHat = poseMinus(poses[t - 1], poses[t])
        const eGt = poseMinus(gts[t - 1], gts[t])
        const dx = eHat[0] - eGt[0]
        const dy = eHat[1] - eGt[1]
        const dt = wrap(eHat[2] - eGt[2])
        total += dx * dx + dy * dy + dt * dt
    }
    return Math.sqrt(total / (poses.length - 1))
}

// map_iou — 추정 log-odds 맵(l > 0이 점유; 미지는 절대 점유로 취급)과 GT grid의 셀 IoU.
// 양쪽 모두 비어 있으면 1.0으로 정의한다.
export function mapIou(est: EstimateResult["grid"], gt: GridMap): number {
    if (!est) throw new Error("map_iou needs an estimated grid")
    if (est.resolution !== gt.resolution || est.origin[0] !== gt.origin[0] || est.origin[1] !== gt.origin[1]) {
        throw new Error("map_iou: estimate grid must share the ground-truth raster")
    }
    const n = gt.width * gt.height
    if (est.logOdds.length !== n) throw new Error("map_iou: estimate grid must share the ground-truth raster")
    let inter = 0, union = 0
    for (let i = 0; i < n; i++) {
        const estOcc = est.logOdds[i] > 0.0
        const gtOcc = gt.occupied[i]
        if (estOcc && gtOcc) inter++
        if (estOcc || gtOcc) union++
    }
    if (union === 0) return 1.0
    return inter / union
}

// landmark_rmse — 양쪽에 모두 있는 id에 대한 위치 RMSE; 하나도 없으면 생략.
export function landmarkRmse(estimated: Array<{ id: number; x: number; y: number }>,
                             gts: Point[]): number | null {
    let total = 0.0, n = 0
    for (const e of estimated) {
        if (e.id < gts.length) {
            const dx = e.x - gts[e.id][0]
            const dy = e.y - gts[e.id][1]
            total += dx * dx + dy * dy
            n++
        }
    }
    if (n === 0) return null
    return Math.sqrt(total / n)
}

// 한 실행의 지표 묶음 — python evaluate()와 같은 키, 같은 삽입 순서.
export function evaluate(result: EstimateResult, episode: Episode): Record<string, number> {
    const gts = episode.steps.map((s) => s.gt)
    const metrics: Record<string, number> = {
        ate_rmse: ateRmse(result.poses, gts),
        rpe_rmse: rpeRmse(result.poses, gts),
    }
    if (result.grid) metrics["map_iou"] = mapIou(result.grid, episode.grid)
    if (result.landmarks && episode.landmarks) {
        const lm = landmarkRmse(result.landmarks, episode.landmarks)
        if (lm !== null) metrics["landmark_rmse"] = lm
    }
    return metrics
}

// 아래 함수들은 evaluate의 묶음에 들지 않는다. 기준 좌표계가 정해지지 않는 trajectory를 정렬해 평가하고, 이동과 회전의
// 오차를 나누어 구하고, covariance를 검정한다.

// x → scale R(theta) x + (x, y)
export interface Similarity {
    scale: number
    theta: number
    x: number
    y: number
}

// 위치 사이 거리의 제곱합을 최소로 하는 변환. Umeyama (TPAMI 1991)의 평면 경우다. 위치가 모두 같으면 어떤 회전도 최적이므로
// 항등 회전을 쓴다.
export function align(poses: Pose[], gts: Pose[], withScale = false): Similarity {
    if (poses.length !== gts.length || poses.length === 0) throw new Error("alignment needs one estimate per ground-truth step")
    const mean = [0.0, 0.0, 0.0, 0.0]
    poses.forEach((p, i) => [p[0], p[1], gts[i][0], gts[i][1]].forEach((value, k) => { mean[k] += value / poses.length }))
    let along = 0.0, across = 0.0, spread = 0.0
    poses.forEach((p, i) => {
        const [px, py, qx, qy] = [p[0] - mean[0], p[1] - mean[1], gts[i][0] - mean[2], gts[i][1] - mean[3]]
        along += px * qx + py * qy
        across += px * qy - py * qx
        spread += px * px + py * py
    })
    const length = Math.sqrt(along * along + across * across)
    const theta = length > 0.0 ? Math.atan2(across, along) : 0.0
    const scale = withScale && length > 0.0 ? length / spread : 1.0
    const c = scale * Math.cos(theta), s = scale * Math.sin(theta)
    return {scale, theta, x: mean[2] - (c * mean[0] - s * mean[1]), y: mean[3] - (s * mean[0] + c * mean[1])}
}

export function transformed(t: Similarity, p: Pose): Pose {
    const c = t.scale * Math.cos(t.theta), s = t.scale * Math.sin(t.theta)
    return [c * p[0] - s * p[1] + t.x, s * p[0] + c * p[1] + t.y, wrap(p[2] + t.theta)]
}

export function alignedAteRmse(poses: Pose[], gts: Pose[], withScale = false): number {
    const t = align(poses, gts, withScale)
    return ateRmse(poses.map((p) => transformed(t, p)), gts)
}

export interface RelativeError {
    translation: number     // RMSE (m)
    rotation: number        // RMSE (rad)
    pairs: number
}

// 실제 trajectory가 distance(m)만큼 움직인 구간마다 relative pose의 오차를 구한다 (Zhang & Scaramuzza, IROS 2018).
export function relativeError(poses: Pose[], gts: Pose[], distance: number): RelativeError {
    if (poses.length !== gts.length) throw new Error("relative errors need one estimate per ground-truth step")
    const traveled = [0.0]
    for (let i = 1; i < gts.length; i++) {
        const dx = gts[i][0] - gts[i - 1][0], dy = gts[i][1] - gts[i - 1][1]
        traveled.push(traveled[i - 1] + Math.sqrt(dx * dx + dy * dy))
    }
    let square = 0.0, angle = 0.0, pairs = 0, end = 0
    for (let start = 0; start < gts.length; start++) {
        // 같은 길이의 스텝을 더한 값은 반올림 오차 안에서만 distance와 같다.
        while (end < gts.length && traveled[end] - traveled[start] < distance - 1e-9) end++
        if (end === gts.length) break
        const moved = poseMinus(poses[start], poses[end]), truth = poseMinus(gts[start], gts[end])
        const dx = moved[0] - truth[0], dy = moved[1] - truth[1], turn = wrap(moved[2] - truth[2])
        square += dx * dx + dy * dy
        angle += turn * turn
        pairs++
    }
    if (pairs === 0) throw new Error(`the trajectory is shorter than ${distance} m`)
    return {translation: Math.sqrt(square / pairs), rotation: Math.sqrt(angle / pairs), pairs}
}

// normalized estimation error squared, eᵀ P⁻¹ e
export function nees(error: Vector, covariance: Matrix): number {
    const low = cholesky(covariance)
    if (!low) throw new Error("NEES needs a positive definite covariance")
    return solveLower(low, error).reduce((sum, w) => sum + w * w, 0.0)
}

// consistent한 추정기를 독립적으로 runs번 실행한 평균 NEES가 confidence의 확률로 드는 양쪽 구간.
export function neesBounds(dof: number, runs: number, confidence = 0.95): [number, number] {
    const tail = 0.5 * (1.0 - confidence), total = dof * runs
    return [chi2Quantile(tail, total) / runs, chi2Quantile(1.0 - tail, total) / runs]
}
