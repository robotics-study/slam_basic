import {useCallback, useMemo, useState} from "react";
import Space, {chain, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {moved} from "../../../libs/alignment";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {PALETTES} from "../../../libs/trace/timeline";
import {ParamValue} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {estimated, lidarMast, robotItem, standing} from "../inertial/scene";
import {LoamRun} from "./loamProblem";
import {pointsIn} from "./packed";
import {CEILING, dotSize, mapItem, PERIOD, Place, placeItems, useLidar, viewOf} from "./useLidar";

// sweep마다 고른 feature, 자라는 지도, odometry와 mapping의 trajectory를 함께 재생한다.

// configs/lidar_odometry/loam.yaml의 기본값.
const PARAMS: Record<string, ParamValue> = {
    distortion: "predicted", window: 5, curvature: 0.05, d_max: 1, voxel_edge: 0.2, voxel_plane: 0.4, sigma_edge: 0.15, sigma_plane: 0.03,
    cutoff: 5, min_information_odometry: 0.04, min_information_map: 0.01, eps: 1e-4, max_iterations: 20,
}
const NEVER = 1000
const EVERY = [5, 10, NEVER]

const runInWorker = inWorker("loam")

interface Knobs {
    place: Place
    variant: "loam" | "lego_loam"
    every: number
}

const LoamDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [knobs, setKnobs] = useState<Knobs>({place: "hall", variant: "loam", every: 10})
    const [showMap, setShowMap] = useState(true)
    const [follow, setFollow] = useState(false)
    const size = dotSize(follow)
    const change = (part: Partial<Knobs>) => setKnobs((old) => ({...old, ...part}))
    const {loaded, missing} = useLidar(knobs.place)
    const request = useMemo(() => loaded && {loaded, knobs}, [loaded, knobs])
    const track = useCallback(async (q: typeof request): Promise<LoamRun | null> =>
        q && runInWorker(q.loaded.grid, q.loaded.scenario, {...PARAMS, variant: q.knobs.variant, map_every: q.knobs.every}), [])
    const {request: done, result, error} = useWorkerResult(track, request)
    const run = done && done.knobs === knobs ? result : null
    const {box, shown, playing, toggle, seek} = usePlayback(run ? run.rows.length - 1 : 0, 160)
    const row = run?.rows[Math.min(shown, run.rows.length - 1)]

    const paths = useMemo<SpaceItems>(() => run ? {
        truth: {kind: "lines", width: 0.06 * size, color: palette.gt, opacity: 0.6, pairs: chain(run.rows.map((r) => standing(r.truth).t))},
    } : {}, [run, size, palette])
    const place = useMemo(() => loaded ? placeItems(loaded, palette.wall) : {}, [loaded, palette])
    const mapNumber = row?.map
    const map = useMemo<SpaceItems>(() => {
        const part = showMap && run && mapNumber !== undefined ? run.maps[mapNumber] : undefined
        return part ? {mapPlanes: mapItem(part.planes, palette, 0.05 * size), mapEdges: mapItem(part.edges, palette, 0.05 * size)} : {}
    }, [showMap, run, mapNumber, size, palette])
    const moving = useMemo<SpaceItems>(() => {
        if (!run || !row) return {}
        const cloud = pointsIn(row.cloud)
        const placed = (rows: number[]) => moved(row.pose, rows.map((i) => cloud[i])).filter((p) => p[2] < CEILING)
        const picked = new Set([...row.edges, ...row.planes])
        const ground = new Set(row.ground)
        const rest = cloud.flatMap((_, i) => picked.has(i) || ground.has(i) ? [] : [i])
        const past = run.rows.slice(0, shown + 1)
        const ghost = estimated(row.truth, row.pose)
        return {
            rest: {kind: "points", points: placed(rest), radius: 0.028 * size, color: palette.mark, opacity: 0.8},
            ground: row.ground.length > 0 && {kind: "points", points: placed(row.ground), radius: 0.035 * size, color: palette.landmark},
            planes: {kind: "points", points: placed(row.planes), radius: 0.07 * size, color: palette.particle},
            edges: {kind: "points", points: placed(row.edges), radius: 0.1 * size, color: palette.pick},
            odometry: {kind: "lines", width: 0.07 * size, color: palette.wrong, pairs: chain(past.map((r) => estimated(r.truth, r.odometry).t))},
            estimate: knobs.every !== NEVER && {kind: "lines", width: 0.09 * size, color: palette.est, pairs: chain(past.map((r) => estimated(r.truth, r.pose).t))},
            robot: robotItem(standing(row.truth), row.walked, palette.gt, false, lidarMast(row.truth)),
            ghost: robotItem(ghost, row.walked, palette.est, true, lidarMast(row.truth)),
        }
    }, [run, row, shown, knobs.every, size, palette])

    const problem = missing ?? error
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    const view = viewOf(knobs.place, run?.rows[0]?.truth.t, follow)
    const last = run ? run.rows.length - 1 : 0
    // 첫 행은 첫 sweep이 끝난 시각이다.
    const at = (k: number) => PERIOD * (k + 1)
    const stamps = (value: (k: number) => number) => (run?.rows ?? []).map((_, k): [number, number] => [at(k), value(k)])
    const mapping = knobs.every !== NEVER
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Space items={{...place, ...paths, ...map, ...moving}} ground={groundOf(loaded.grid)} {...view} width={620}
                              label={t("the features of a LiDAR sweep, the map, and the estimated trajectories", "LiDAR sweep의 feature와 지도, 추정한 trajectory")}/>}
            <Legend items={[
                ["●", palette.pick, t("edge features", "edge feature")], ["●", palette.particle, t("plane features", "plane feature")],
                ...(showMap ? [["●", palette.map, t("map built so far", "지금까지 만든 지도")] as [string, string, string]] : []),
                ...(knobs.variant === "lego_loam" ? [["●", palette.landmark, "ground"] as [string, string, string]] : []),
                ["■", palette.wall, t("walls and obstacles", "벽과 장애물")],
                ["━", palette.gt, t("true path", "실제 경로")], ["━", palette.wrong, t("odometry alone", "odometry만")],
                ...(mapping ? [["━", palette.est, t("odometry and mapping", "odometry와 mapping")] as [string, string, string]] : []),
            ]}/>
            <div className="text-center tabular-nums min-h-[3em]">
                {row ? t(
                    `time ${at(shown).toFixed(1)} s, ${row.edges.length} edge and ${row.planes.length} plane features. Position error ${row.error.toFixed(3)} m, odometry alone ${row.odometryError.toFixed(3)} m`,
                    `시각 ${at(shown).toFixed(1)} s, edge ${row.edges.length}개, plane ${row.planes.length}개. 위치 오차 ${row.error.toFixed(3)} m, odometry만으로는 ${row.odometryError.toFixed(3)} m`)
                    : t("computing the whole run", "전체 실행을 계산하는 중")}
                {row && mapping && <><br/>{t(`directions updated by the last mapping: ${row.rank} of 6`, `마지막 mapping이 갱신한 방향 6개 중 ${row.rank}개`)}</>}
                {knobs.place === "corridor" && <><br/>{t("Between the ends of the corridor no surface fixes the motion along it.", "복도 가운데에서는 복도 방향의 움직임을 정해 주는 면이 보이지 않는다.")}</>}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="sweep" value={shown} max={last} step={1} shown={`${at(shown).toFixed(1)} s`} onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={showMap} onClick={() => setShowMap(!showMap)}>{t("map", "지도")}</Choice>
                <Choice chosen={follow} onClick={() => setFollow(!follow)}>{t("follow the robot", "로봇 따라가기")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {(["hall", "corridor"] as const).map((place) => (
                    <Choice key={place} chosen={place === knobs.place} onClick={() => change({place})}>
                        {place === "hall" ? t("hall", "홀") : t("corridor", "복도")}
                    </Choice>
                ))}
                <Choice chosen={knobs.variant === "loam"} onClick={() => change({variant: "loam"})}>LOAM</Choice>
                <Choice chosen={knobs.variant === "lego_loam"} onClick={() => change({variant: "lego_loam"})}>LeGO-LOAM</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>mapping</span>
                {EVERY.map((v) => (
                    <Choice key={v} chosen={v === knobs.every} onClick={() => change({every: v})}>
                        {v === NEVER ? t("never", "하지 않음") : t(`every ${v} sweeps`, `sweep ${v}개마다`)}
                    </Choice>
                ))}
            </div>
            <LineChart height={200} at={at(shown)} label={t("position error of odometry and of mapping over time", "시간에 따른 odometry와 mapping의 위치 오차")}
                       x={{range: [0, at(last)], ticks: [0, 5, 10, 15, 20].filter((v) => v <= at(last)), label: t("time (s)", "시간 (s)")}}
                       y={{range: [0.001, 100], ticks: [0.001, 0.01, 0.1, 1, 10, 100], label: t("position error (m)", "위치 오차 (m)"), log: true}}
                       series={[
                           {color: palette.wrong, dash: "6 4", points: stamps((k) => run?.rows[k].odometryError ?? 0)},
                           {color: palette.est, points: mapping ? stamps((k) => run?.rows[k].error ?? 0) : []},
                       ]}/>
        </div>
    )
}

export default LoamDemo
