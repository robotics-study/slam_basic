// python/slam/graph_based/cartographer.py의 미러 — Cartographer(Hess et al., ICRA 2016)의 2D 알고리즘. 스캔을 submap에 맞춰
// 쌓고, 지난 submap에서 branch-and-bound로 loop closure를 찾아 pose graph를 최적화한다.
import {poseInformation} from "../factors"
import {poseCompose, poseMinus, robotToWorld} from "../geometry"
import {GridMap} from "../grid"
import {evaluate} from "../metrics"
import {addScan} from "../occupancy"
import {Emitted, PoseGraph} from "../poseGraph"
import {huber} from "../robustLoss"
import {episodeOf} from "../sim"
import {ScenarioJson} from "../trace/load"
import {ParamValue, Point, Pose, TraceEvent} from "../trace/types"
import {Match, ScorePyramid, search, SearchNode} from "./branch-and-bound"
import {logOdds, match, Submap} from "./submap"

export interface CartographerRun {
    events: TraceEvent[];
    matches: Match[]; // 받아들인 loop closure. 다듬기 전의 pose다
    searches: Array<{t: number; submap: Submap; pyramid: ScorePyramid; scan: Point[]; guess: Pose}>; // matches를 찾은 탐색
}

export function cartographerRun(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): CartographerRun {
    const p = (key: string): number => params[key] as number
    const episode = episodeOf(grid, scenario)
    const prior = poseInformation(p("sigma_xy"), p("sigma_theta"))
    const hit = logOdds(p("p_hit"))
    const miss = logOdds(p("p_miss"))
    const start: Pose = [p("x0"), p("y0"), p("theta_deg") * (Math.PI / 180)]
    const graph = new PoseGraph(start, poseInformation(p("submap_sigma_xy"), p("submap_sigma_theta")),
        poseInformation(p("loop_sigma_xy"), p("loop_sigma_theta")))
    const active: Submap[] = []
    const finished: Array<{submap: Submap; pyramid: ScorePyramid}> = []
    const matches: Match[] = []
    const searches: CartographerRun["searches"] = []
    const map = new Float64Array(grid.height * grid.width) // 시나리오 grid 위의 log-odds
    const events: Emitted[] = [{
        event: "run_started", algorithm: "cartographer", params: {...params}, seed: scenario.seed, sensor: scenario.sensor,
        ...(scenario.landmarks !== undefined ? {landmarks: scenario.landmarks} : {}),
    }]

    const frame = (submap: Submap): Pose => graph.poses[submap.first]
    const near = (submap: Submap, pose: Pose): boolean =>
        graph.poses.slice(submap.first, submap.first + submap.scans).some(([x, y]) =>
            (pose[0] - x) * (pose[0] - x) + (pose[1] - y) * (pose[1] - y) <= p("loop_radius") * p("loop_radius"))

    const searchLoops = (t: number, pose: Pose, scan: Point[]) => {
        for (const {submap, pyramid} of finished) {
            // 방금 떠난 submap은 drift에 대해 알려 주는 것이 없다.
            if (t - (submap.first + submap.scans - 1) < p("loop_min_gap") || !near(submap, pose)) continue
            const guess = poseMinus(frame(submap), pose)
            const found = search(submap, pyramid, scan, guess, {xy: p("window_xy"), theta: p("window_theta")}, p("min_score"))
            if (!found) continue
            matches.push(found)
            searches.push({t, submap, pyramid, scan, guess})
            events.push(graph.addLoop(submap.first, t, match(submap, scan, found.pose, prior, p("match_sigma"))))
        }
    }

    for (const step of episode.steps) {
        events.push({event: "step_observed", ...step})
        const scan = step.scan ?? []
        let pose = start
        if (step.odom !== undefined) {
            const predicted = poseCompose(graph.poses[graph.poses.length - 1], step.odom)
            const guess = poseMinus(frame(active[0]), predicted)
            pose = poseCompose(frame(active[0]), match(active[0], scan, guess, prior, p("match_sigma")))
        }
        graph.poses.push(pose)
        if (active.length === 0 || active[active.length - 1].scans === p("submap_scans")) {
            active.push(new Submap(step.t, p("resolution"), p("submap_half_extent")))
        }
        for (const submap of active) submap.insert(poseMinus(frame(submap), pose), scan, hit, miss)
        events.push({event: "pose_estimated", t: step.t, pose},
            {event: "map_updated", t: step.t, cells: addScan(map, grid, pose, scan, hit)})
        for (const submap of active) {
            if (submap.first !== step.t) events.push(graph.addEdge(submap.first, step.t, poseMinus(frame(submap), pose)))
        }
        if (params.close_loops) searchLoops(step.t, pose, scan)
        if (active[0].scans === 2 * p("submap_scans")) {
            const submap = active.shift()!
            finished.push({submap, pyramid: new ScorePyramid(submap, p("branch_depth"))})
        }
    }

    const threshold = p("huber_threshold")
    const solved = graph.solveWeighted({maxIterations: p("max_iterations"), stepTolerance: p("step_tolerance")},
        (_k, chi2) => chi2.map((c) => huber(c, threshold)))
    const field = new Float64Array(map.length)
    episode.steps.forEach((step, t) => addScan(field, grid, solved.poses[t], step.scan ?? [], hit))
    const cells: Array<[number, number, number]> = []
    field.forEach((value, k) => {
        if (value !== map[k]) cells.push([Math.floor(k / grid.width), k % grid.width, value])
    })
    const result = {
        poses: solved.poses,
        grid: {resolution: grid.resolution, origin: [grid.origin[0], grid.origin[1]] as [number, number], logOdds: field},
    }
    events.push(...solved.events, {event: "map_updated", t: solved.poses.length - 1, cells},
        {event: "run_finished", metrics: evaluate(result, episode)})
    return {events: events.map((event, seq) => ({seq, ...event})), matches, searches}
}

export const runCartographer = (grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): TraceEvent[] =>
    cartographerRun(grid, scenario, params).events

// loop closure 하나를 찾은 탐색을 가장 좋은 회전의 단면에서 본 것. 점수와 bound는 끝점마다의 평균이다.
export interface SearchSlice {
    t: number;             // 스캔을 얻은 스텝
    reach: number;         // 이동은 두 방향 모두 −reach..reach 셀이다
    resolution: number;
    depth: number;
    scores: number[];      // 이동 (i, j)의 점수. row-major
    nodes: SearchNode[];   // 이 회전에서 bound를 계산한 노드
    best: Match;
    rotations: number;
    perHeight: number[];   // 모든 회전에서 bound를 계산한 노드 수. index가 높이다
}

export function closureSearch(grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>): SearchSlice[] {
    const p = (key: string): number => params[key] as number
    const window = {xy: p("window_xy"), theta: p("window_theta")}
    return cartographerRun(grid, scenario, params).searches.map(({t, submap, pyramid, scan, guess}) => {
        const visited: SearchNode[] = []
        const best = search(submap, pyramid, scan, guess, window, p("min_score"), visited)!
        const a = visited.filter(({h, expanded}) => h === 0 && expanded).at(-1)!.a
        const reach = Math.ceil(p("window_xy") / submap.resolution)
        const side = 2 * reach + 1
        const cells = scan.map((z) => submap.cellOf(robotToWorld(z, [guess[0], guess[1], best.pose[2]])))
        const scores = Array.from({length: side * side}, (_, k) =>
            pyramid.score(0, cells, Math.floor(k / side) - reach, k % side - reach) / scan.length)
        const perHeight = Array.from({length: pyramid.depth + 1}, (_, h) => visited.filter((n) => n.h === h).length)
        return {
            t, reach, resolution: submap.resolution, depth: pyramid.depth, scores, best, perHeight,
            nodes: visited.filter((n) => n.a === a).map((n) => ({...n, bound: n.bound / scan.length})),
            rotations: best.candidates / (side * side),
        }
    })
}
