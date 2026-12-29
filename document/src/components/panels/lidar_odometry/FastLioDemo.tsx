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
import {estimated, robotItem, standing} from "../inertial/scene";
import {FastLioRow, FastLioRun} from "./fastLioProblem";
import {pointsIn} from "./packed";
import {CEILING, PERIOD, Place, placeItems, useLidar, VIEWS} from "./useLidar";

// 같은 sweep을 IMU와 함께 쓰는 필터와 LiDAR만 쓰는 정렬에 넣고 두 결과를 나란히 재생한다.

const DEGREES = 180 / Math.PI
const SPEEDS = [1, 2, 4]
// configs/lidar_odometry/fast_lio.yaml의 기본값. noise density는 시나리오의 값이다.
const PARAMS: Record<string, ParamValue> = {
    gravity: 9.81, sigma_velocity: 0.05, sigma_gyro_bias: 0.02, sigma_accel_bias: 0.15, sigma_gravity: 0.1, window: 2, curvature: 0.05,
    voxel: 0.4, neighbors: 10, neighbor_radius: 2, plane_thickness: 0.03, sigma_plane: 0.03, max_residual: 0.5, iterations: 10, tolerance: 1e-4,
    sigma_turn: 0.2, sigma_step: 0.2,
}

type Motion = "imu" | "constant_velocity"
// worker를 따로 두어 두 계산이 동시에 돈다.
const RUNNERS = {imu: inWorker("fast_lio"), constant_velocity: inWorker("fast_lio")}

interface Knobs {
    place: Place
    speed: number
    compensation: "backward" | "none"
}

const FastLioDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [knobs, setKnobs] = useState<Knobs>({place: "hall", speed: 4, compensation: "backward"})
    const [motion, setMotion] = useState<Motion>("imu")
    const [showMap, setShowMap] = useState(false)
    const change = (part: Partial<Knobs>) => setKnobs((old) => ({...old, ...part}))
    const {loaded, missing} = useLidar(knobs.place)
    const request = useMemo(() => loaded && {loaded, knobs}, [loaded, knobs])
    const track = useCallback(async (q: typeof request): Promise<Record<Motion, FastLioRun> | null> => {
        if (!q) return null
        const {loaded: {grid, scenario}, knobs: {speed, compensation}} = q
        const {imu, spline} = scenario
        if (!imu || !spline) throw new Error("the scenario has no IMU")
        const params = {
            ...PARAMS, compensation, sigma_gyro: imu.sigma_gyro, sigma_accel: imu.sigma_accel,
            sigma_gyro_walk: imu.sigma_gyro_walk, sigma_accel_walk: imu.sigma_accel_walk,
        }
        const faster = {...scenario, spline: {...spline, knot: spline.knot / speed}}
        const run = (m: Motion) => RUNNERS[m](grid, faster, {...params, motion: m})
        const [withImu, alone] = await Promise.all([run("imu"), run("constant_velocity")])
        return {imu: withImu, constant_velocity: alone}
    }, [])
    const {request: done, result, error} = useWorkerResult(track, request)
    const runs = done && done.knobs === knobs ? result : null
    const last = runs ? runs.imu.rows.length - 1 : 0
    const {box, shown, playing, toggle, seek} = usePlayback(last, 160)
    const run = runs?.[motion]
    const row = run?.rows[Math.min(shown, last)]
    const mainColor = motion === "imu" ? palette.est : palette.wrong

    const truth = useMemo<SpaceItems>(() => runs ? {
        truth: {kind: "lines", width: 0.06, color: palette.gt, opacity: 0.6, pairs: chain(runs.imu.rows.map((r) => standing(r.truth).t))},
    } : {}, [runs, palette])
    const place = useMemo(() => loaded ? placeItems(loaded, palette.wall) : {}, [loaded, palette])
    const mapNumber = row?.map
    const map = useMemo<SpaceItems>(() => showMap && run && mapNumber !== undefined ? {
        map: {kind: "points", points: pointsIn(run.maps[mapNumber]).filter((p) => p[2] < CEILING), radius: 0.05, color: palette.particle, opacity: 0.8},
    } : {}, [showMap, run, mapNumber, palette])
    const moving = useMemo<SpaceItems>(() => {
        if (!runs || !row) return {}
        const placed = (xyz: Float32Array) => moved(row.pose, pointsIn(xyz)).filter((p) => p[2] < CEILING)
        const path = (rows: FastLioRow[]) => chain(rows.slice(0, shown + 1).map((r) => estimated(r.truth, r.pose).t))
        return {
            ...(showMap ? {} : {
                rest: {kind: "points", points: placed(row.cloud), radius: 0.028, color: palette.mark, opacity: 0.8},
                unused: {kind: "points", points: placed(row.unused), radius: 0.07, color: palette.landmark},
                planes: {kind: "points", points: placed(row.features), radius: 0.09, color: palette.particle},
            } satisfies SpaceItems),
            alone: {kind: "lines", width: 0.07, color: palette.wrong, pairs: path(runs.constant_velocity.rows)},
            withImu: {kind: "lines", width: 0.09, color: palette.est, pairs: path(runs.imu.rows)},
            robot: robotItem(standing(row.truth), 0, palette.gt),
            ghost: robotItem(estimated(row.truth, row.pose), 0, mainColor, true),
        }
    }, [runs, row, shown, showMap, mainColor, palette])

    const problem = missing ?? error
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    const view = VIEWS[knobs.place]
    const end = Math.max(1, PERIOD * last)
    const every = end > 12 ? 5 : end > 6 ? 2 : 1
    const time = {
        range: [0, end] as [number, number], ticks: Array.from({length: Math.floor(end / every) + 1}, (_, k) => every * k),
        label: t("time (s)", "시간 (s)"),
    }
    const stamps = (m: Motion, value: (r: FastLioRow) => number) => (runs?.[m].rows ?? []).map((r, k): [number, number] => [PERIOD * k, value(r)])
    const seconds = `${(PERIOD * Math.min(shown, last)).toFixed(1)} s`
    const planes = row ? row.features.length / 3 : 0
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Space items={{...place, ...truth, ...map, ...moving}} ground={groundOf(loaded.grid)} from={view.from} target={view.target} width={620}
                              label={t("a LiDAR sweep at the estimated pose, the map, and the trajectories with and without the IMU", "추정한 pose에 놓은 LiDAR sweep과 지도, IMU를 쓴 trajectory와 쓰지 않은 trajectory")}/>}
            <Legend items={[
                ...(showMap ? [["●", palette.particle, t("points of the map", "지도의 점")] as [string, string, string]] : [
                    ["●", palette.particle, t("features paired with a plane", "평면과 짝지은 feature")],
                    ["●", palette.landmark, t("features without a plane", "짝이 없는 feature")],
                ] as [string, string, string][]),
                ["■", palette.wall, t("walls and obstacles", "벽과 장애물")],
                ["━", palette.gt, t("true path", "실제 경로")], ["━", palette.est, t("LiDAR and IMU", "LiDAR와 IMU")],
                ["━", palette.wrong, t("LiDAR alone", "LiDAR만")],
            ]}/>
            <div className="text-center tabular-nums min-h-[3em]">
                {runs && row ? <>
                    {t(`time ${seconds}, true angular rate ${(row.rate * DEGREES).toFixed(0)}°/s, ${planes} planes, ${row.iterations} iterations`,
                        `시각 ${seconds}, 실제 각속도 ${(row.rate * DEGREES).toFixed(0)}°/s, 평면 ${planes}개, iteration ${row.iterations}번`)}<br/>
                    {t(`position error ${row.error.toFixed(3)} m, rotation error ${(row.turned * DEGREES).toFixed(2)}°`,
                        `위치 오차 ${row.error.toFixed(3)} m, 회전 오차 ${(row.turned * DEGREES).toFixed(2)}°`)}
                </> : t("computing both runs", "두 실행을 계산하는 중")}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="sweep" value={Math.min(shown, last)} max={last} step={1} shown={seconds} onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={motion === "imu"} onClick={() => setMotion("imu")}>{t("LiDAR and IMU", "LiDAR와 IMU")}</Choice>
                <Choice chosen={motion === "constant_velocity"} onClick={() => setMotion("constant_velocity")}>{t("LiDAR alone", "LiDAR만")}</Choice>
                <Choice chosen={!showMap} onClick={() => setShowMap(false)}>sweep</Choice>
                <Choice chosen={showMap} onClick={() => setShowMap(true)}>{t("map", "지도")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {(["hall", "corridor"] as const).map((place) => (
                    <Choice key={place} chosen={place === knobs.place} onClick={() => change({place})}>
                        {place === "hall" ? t("hall", "홀") : t("corridor", "복도")}
                    </Choice>
                ))}
                <span className="ml-2">{t("speed", "속도")}</span>
                {SPEEDS.map((speed) => (
                    <Choice key={speed} chosen={speed === knobs.speed} onClick={() => change({speed})}>×{speed}</Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>motion compensation</span>
                <Choice chosen={knobs.compensation === "backward"} onClick={() => change({compensation: "backward"})}>{t("on", "켬")}</Choice>
                <Choice chosen={knobs.compensation === "none"} onClick={() => change({compensation: "none"})}>{t("off", "끔")}</Choice>
            </div>
            <LineChart height={200} at={PERIOD * Math.min(shown, last)} label={t("position error with and without the IMU over time", "시간에 따른 IMU를 쓴 결과와 쓰지 않은 결과의 위치 오차")}
                       x={time} y={{range: [0.001, 100], ticks: [0.001, 0.01, 0.1, 1, 10, 100], label: t("position error (m)", "위치 오차 (m)"), log: true}}
                       series={[
                           {color: palette.wrong, dash: "6 4", points: stamps("constant_velocity", (r) => r.error)},
                           {color: palette.est, points: stamps("imu", (r) => r.error)},
                       ]}/>
            <LineChart height={120} at={PERIOD * Math.min(shown, last)} label={t("true angular rate over time", "시간에 따른 실제 각속도")}
                       x={time} y={{range: [0, 900], ticks: [0, 300, 600, 900], label: t("true angular rate (°/s)", "실제 각속도 (°/s)")}}
                       series={[{color: palette.gt, points: stamps("imu", (r) => r.rate * DEGREES)}]}/>
        </div>
    )
}

export default FastLioDemo
