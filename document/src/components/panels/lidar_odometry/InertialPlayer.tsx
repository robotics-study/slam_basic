import {ReactNode, useCallback, useMemo, useState} from "react";
import Space, {chain, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {moved} from "../../../libs/alignment";
import {GridMap} from "../../../libs/grid";
import {useTr} from "../../../libs/i18n";
import {ScenarioJson} from "../../../libs/trace/load";
import {Palette, PALETTES} from "../../../libs/trace/timeline";
import {ParamValue} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {estimated, lidarMast, robotItem, standing} from "../inertial/scene";
import {FastLioRow, FastLioRun} from "./fastLioProblem";
import {pointsIn} from "./packed";
import {CEILING, dotSize, mapItem, PERIOD, Place, placeItems, useLidar, viewOf} from "./useLidar";

// 같은 sweep들을 두 추정기에 넣고 한 화면에서 재생한다. FAST-LIO와 FAST-LIO2의 데모가 함께 쓴다.

const DEGREES = 180 / Math.PI
const SPEEDS = [1, 2, 4]

export interface Method {
    color: string
    name: string
    run: (grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>) => Promise<FastLioRun>
    params: Record<string, ParamValue>  // IMU의 noise density를 뺀 파라미터
}

interface InertialPlayerProps {
    methods: [Method, Method]           // 앞의 것이 이 페이지의 방법이고 처음에 보인다
    points: {used: string; unused: string}
    scene: string                       // 3D 장면의 설명
    note?: (row: FastLioRow) => string
    items?: (row: FastLioRow, size: number, palette: Palette) => SpaceItems
    legend?: Array<[string, string, string]>
    controls?: ReactNode
    rate?: boolean                      // 실제 각속도의 그래프도 그린다
}

const InertialPlayer = ({methods, points, scene, note, items, legend = [], controls, rate = false}: InertialPlayerProps) => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [place, setPlace] = useState<Place>("hall")
    const [speed, setSpeed] = useState(1)
    const [chosen, setChosen] = useState(0)
    const [showMap, setShowMap] = useState(true)
    const [follow, setFollow] = useState(false)
    const size = dotSize(follow)
    const {loaded, missing} = useLidar(place)
    const [{run: first, params: firstParams}, {run: second, params: secondParams}] = methods
    const request = useMemo(() => loaded && {loaded, speed, first, firstParams, second, secondParams},
        [loaded, speed, first, firstParams, second, secondParams])
    const compute = useCallback(async (q: typeof request): Promise<[FastLioRun, FastLioRun] | null> => {
        if (!q) return null
        const {grid, scenario} = q.loaded
        const {imu, spline} = scenario
        if (!imu || !spline) throw new Error("the scenario has no IMU")
        const noise = {
            sigma_gyro: imu.sigma_gyro, sigma_accel: imu.sigma_accel, sigma_gyro_walk: imu.sigma_gyro_walk, sigma_accel_walk: imu.sigma_accel_walk,
        }
        const faster = {...scenario, spline: {...spline, knot: spline.knot / q.speed}}
        return Promise.all([
            q.first(grid, faster, {...q.firstParams, ...noise}), q.second(grid, faster, {...q.secondParams, ...noise}),
        ])
    }, [])
    const {request: done, result, error} = useWorkerResult(compute, request)
    const runs = done === request ? result : null
    const last = runs ? runs[0].rows.length - 1 : 0
    const {box, shown, playing, toggle, seek} = usePlayback(last, 160)
    const run = runs?.[chosen]
    const row = run?.rows[Math.min(shown, last)]
    const [mainColor, otherColor] = methods.map((m) => m.color)
    const color = methods[chosen].color

    const truth = useMemo<SpaceItems>(() => runs ? {
        truth: {kind: "lines", width: 0.06 * size, color: palette.gt, opacity: 0.6, pairs: chain(runs[0].rows.map((r) => standing(r.truth).t))},
    } : {}, [runs, size, palette])
    const room = useMemo(() => loaded ? placeItems(loaded, palette.wall) : {}, [loaded, palette])
    const mapNumber = row?.map
    const map = useMemo<SpaceItems>(() => showMap && run && mapNumber !== undefined ? {
        map: mapItem(run.maps[mapNumber], palette, 0.05 * size),
    } : {}, [showMap, run, mapNumber, size, palette])
    const moving = useMemo<SpaceItems>(() => {
        if (!runs || !row) return {}
        const placed = (xyz: Float32Array) => moved(row.pose, pointsIn(xyz)).filter((p) => p[2] < CEILING)
        const path = (rows: FastLioRow[]) => chain(rows.slice(0, shown + 1).map((r) => estimated(r.truth, r.pose).t))
        return {
            rest: {kind: "points", points: placed(row.cloud), radius: 0.028 * size, color: palette.mark, opacity: 0.8},
            unused: {kind: "points", points: placed(row.unused), radius: 0.07 * size, color: palette.landmark},
            planes: {kind: "points", points: placed(row.features), radius: 0.07 * size, color: palette.particle},
            other: {kind: "lines", width: 0.07 * size, color: otherColor, pairs: path(runs[1].rows)},
            main: {kind: "lines", width: 0.09 * size, color: mainColor, pairs: path(runs[0].rows)},
            robot: robotItem(standing(row.truth), row.walked, palette.gt, false, lidarMast(row.truth)),
            ghost: robotItem(estimated(row.truth, row.pose), row.walked, color, true, lidarMast(row.truth)),
        }
    }, [runs, row, shown, color, mainColor, otherColor, size, palette])
    const extra = useMemo(() => row && items ? items(row, size, palette) : {}, [row, items, size, palette])

    const problem = missing ?? error
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    // 첫 행은 첫 sweep이 끝난 시각이다.
    const at = (k: number) => PERIOD * (k + 1)
    const now = at(Math.min(shown, last))
    const end = at(last)
    const every = end > 12 ? 5 : end > 6 ? 2 : 1
    const time = {
        range: [0, end] as [number, number], ticks: Array.from({length: Math.floor(end / every + 1e-9) + 1}, (_, k) => every * k),
        label: t("time (s)", "시간 (s)"),
    }
    const stamps = (which: number, value: (r: FastLioRow) => number) => (runs?.[which].rows ?? []).map((r, k): [number, number] => [at(k), value(r)])
    const seconds = `${now.toFixed(1)} s`
    const planes = row ? row.features.length / 3 : 0
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Space items={{...room, ...truth, ...map, ...extra, ...moving}} ground={groundOf(loaded.grid)}
                              {...viewOf(place, runs?.[0].rows[0]?.truth.t, follow)} width={620} label={scene}/>}
            <Legend items={[
                ["●", palette.particle, points.used], ["●", palette.landmark, points.unused],
                ...(showMap ? [["●", palette.map, t("map built so far", "지금까지 만든 지도")] as [string, string, string]] : []),
                ["■", palette.wall, t("walls and obstacles", "벽과 장애물")], ...legend,
                ["━", palette.gt, t("true path", "실제 경로")],
                ...methods.map((m): [string, string, string] => ["━", m.color, m.name]),
            ]}/>
            <div className="text-center tabular-nums min-h-[4.5em]">
                {runs && row ? <>
                    {t(`time ${seconds}, true angular rate ${(row.rate * DEGREES).toFixed(0)}°/s, ${planes} planes, ${row.iterations} iterations`,
                        `시각 ${seconds}, 실제 각속도 ${(row.rate * DEGREES).toFixed(0)}°/s, 평면 ${planes}개, iteration ${row.iterations}번`)}<br/>
                    {t(`position error ${row.error.toFixed(3)} m, rotation error ${(row.turned * DEGREES).toFixed(2)}°`,
                        `위치 오차 ${row.error.toFixed(3)} m, 회전 오차 ${(row.turned * DEGREES).toFixed(2)}°`)}
                    {note && <><br/>{note(row)}</>}
                </> : t("computing both runs", "두 실행을 계산하는 중")}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="sweep" value={Math.min(shown, last)} max={last} step={1} shown={seconds} onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                {methods.map((m, k) => <Choice key={m.name} chosen={chosen === k} onClick={() => setChosen(k)}>{m.name}</Choice>)}
                <Choice chosen={showMap} onClick={() => setShowMap(!showMap)}>{t("map", "지도")}</Choice>
                <Choice chosen={follow} onClick={() => setFollow(!follow)}>{t("follow the robot", "로봇 따라가기")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {(["hall", "corridor"] as const).map((name) => (
                    <Choice key={name} chosen={name === place} onClick={() => setPlace(name)}>
                        {name === "hall" ? t("hall", "홀") : t("corridor", "복도")}
                    </Choice>
                ))}
                <span className="ml-2">{t("speed", "속도")}</span>
                {SPEEDS.map((s) => <Choice key={s} chosen={s === speed} onClick={() => setSpeed(s)}>×{s}</Choice>)}
            </div>
            {controls}
            <LineChart height={200} at={now} label={t("position error of both runs over time", "시간에 따른 두 실행의 위치 오차")}
                       x={time} y={{range: [0.001, 100], ticks: [0.001, 0.01, 0.1, 1, 10, 100], label: t("position error (m)", "위치 오차 (m)"), log: true}}
                       series={[
                           {color: otherColor, dash: "6 4", points: stamps(1, (r) => r.error)},
                           {color: mainColor, points: stamps(0, (r) => r.error)},
                       ]}/>
            {rate && <LineChart height={120} at={now} label={t("true angular rate over time", "시간에 따른 실제 각속도")}
                                x={time} y={{range: [0, 900], ticks: [0, 300, 600, 900], label: t("true angular rate (°/s)", "실제 각속도 (°/s)")}}
                                series={[{color: palette.gt, points: stamps(0, (r) => r.rate * DEGREES)}]}/>}
        </div>
    )
}

export default InertialPlayer
