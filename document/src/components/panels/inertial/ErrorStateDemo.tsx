import {useEffect, useMemo, useState} from "react";
import LineChart from "../LineChart";
import Space, {chain, Segment, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {Track, TrackRow} from "../../../libs/algorithms/error-state-kf";
import {inWorker} from "../../../libs/graphEngines";
import {compose, multiply, transpose} from "../../../libs/se3";
import {NavState} from "../../../libs/strapdown";
import {PALETTES} from "../../../libs/trace/timeline";
import {ParamValue, Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {wallsOf} from "../visual_geometry/scene";
import {estimated, headingArrow, noiseOf, robotItem, standing, useWalk, Walk} from "./scene";

// 시작 heading의 오차와 iteration의 상한을 바꾸어, 첫 카메라 update가 error-state EKF와 iterated filter에서 어디로 가는지 본다.

const SCENARIO = "room03_camera_imu"
const EYE: Vec3 = [-5, -8.5, 8.5]
const TARGET: Vec3 = [4, 2.9, 0.2]
const REACH = 9             // 방에서 이만큼 벗어난 추정은 그리지 않는다(m)
const LIMITS = [1, 2, 3, 20]
const YAWS = [0, 10, 20, 45, 90]
const RAD = 180 / Math.PI
const ARROW = {length: 0.9, height: 0.62}
const ERRORS = [0.001, 0.01, 0.1, 1, 10, 100, 1000]

const runInWorker = inWorker("error_state_kf")

// configs/inertial/error_state_kf.yaml의 기본값. 시작 heading의 σ는 실제 오차에 맞춘다.
function paramsOf({scenario}: Walk, iterations: number, yaw: number): Record<string, ParamValue> {
    const {camera} = scenario
    if (!camera) throw new Error(`${SCENARIO} has no camera`)
    const {gyro, accel, gyroWalk, accelWalk} = noiseOf(scenario)
    const {width, height, fx, fy, cx, cy, sigma_pixel} = camera
    return {
        width, height, fx, fy, cx, cy, sigma_pixel, sigma_gyro: gyro, sigma_accel: accel, sigma_gyro_walk: gyroWalk,
        sigma_accel_walk: accelWalk, gravity: 9.81, iterations, tolerance: 1e-6, gate_probability: 0.999, min_depth: 0.1,
        yaw_error_deg: yaw, sigma_yaw_deg: Math.max(yaw, 5), sigma_tilt_deg: 1, sigma_position: 0.05, sigma_velocity: 0.05,
        sigma_gyro_bias: 0.02, sigma_accel_bias: 0.15, sigma_gravity: 0,
    }
}

const poseOf = ({r, p}: NavState): Pose3 => ({r, t: p})
const yawError = (truth: Pose3, {r}: NavState): number => {
    const turned = multiply(transpose(truth.r), r)
    return Math.abs(Math.atan2(turned[3], turned[0])) * RAD
}

const ErrorStateDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {walk, error: missing} = useWalk(SCENARIO)
    const [iterations, setIterations] = useState(1)
    const [yaw, setYaw] = useState(20)
    const [track, setTrack] = useState<Track | null>(null)
    const [failure, setFailure] = useState<string | null>(null)
    useEffect(() => {
        if (!walk) return
        let cancelled = false
        runInWorker(walk.grid, walk.scenario, paramsOf(walk, iterations, yaw))
            .then((found) => { if (!cancelled) { setTrack(found); setFailure(null) } })
            .catch((e: unknown) => { if (!cancelled) setFailure(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [walk, iterations, yaw])

    const rows = track?.rows ?? []
    const {box, shown, playing, toggle, seek} = usePlayback(Math.max(0, rows.length - 1), 180)
    const row: TrackRow | undefined = rows[shown]

    const still = useMemo<SpaceItems>(() => walk ? {
        walls: wallsOf(walk.grid, palette.wall),
        path: {kind: "lines", pairs: chain(walk.truth.map((p) => standing(p).t)), width: 0.02, color: palette.gt, opacity: 0.35},
    } : {}, [walk, palette])

    const marks = useMemo<SpaceItems>(() => ({
        points: track && {kind: "points", points: track.points, radius: 0.025, color: palette.mark, opacity: 0.7},
    }), [track, palette])

    const moving = useMemo<SpaceItems>(() => {
        if (!walk || !track || !row) return {}
        const color = palette.est
        const feet = track.rows.slice(0, shown + 1).map((r) => estimated(r.truth, poseOf(r.nav)).t)
        const inside = (p: Vec3) => Math.hypot(p[0] - TARGET[0], p[1] - TARGET[1], p[2] - TARGET[2]) < REACH
        const eye = compose(row.truth, walk.episode.body_camera ?? {r: row.truth.r, t: [0, 0, 0]}).t
        const step = Math.round(row.stamp / (walk.episode.tick ?? 0.1))
        const ghost = estimated(row.truth, poseOf(row.nav))
        const first = shown === 0 ? track.first.map((x) => estimated(row.truth, poseOf(x))).filter((p) => inside(p.t)) : []
        return {
            rays: {kind: "lines", pairs: row.used.map((id): Segment => [eye, track.points[id]]), width: 0.008, color: palette.beam, opacity: 0.45},
            seen: {kind: "points", points: row.used.map((id) => track.points[id]), radius: 0.045, color: palette.landmark},
            trail: {kind: "lines", pairs: chain(feet).filter(([a, b]) => inside(a) && inside(b)), width: 0.04, color},
            iterates: first.length > 0 && {
                kind: "lines", width: 0.035, color: palette.pick,
                pairs: first.slice(0, -1).flatMap((p) => headingArrow(p, ARROW.length, ARROW.height)),
            },
            heading: inside(ghost.t) && {
                kind: "lines", width: 0.05, color, pairs: headingArrow(ghost, ARROW.length, ARROW.height),
            },
            robot: robotItem(standing(row.truth), walk.walked[step] ?? 0, palette.gt),
            ghost: inside(ghost.t) && robotItem(ghost, walk.walked[step] ?? 0, color, true),
        }
    }, [walk, track, row, shown, palette])

    const problem = missing ?? failure
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    const truth = rows[0]?.truth
    const firstErrors = truth && track ? track.first.map((x, k): [number, number] => [k, yawError(truth, x)]) : []
    const most = Math.max(8, firstErrors.length - 1)
    const highest = Math.max(10, ...firstErrors.map(([, e]) => e)) * 1.05
    const nameOf = (limit: number) => limit === 1 ? t("1 (error-state EKF)", "1 (error-state EKF)") : String(limit)
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {walk && <Space items={{...still, ...marks, ...moving}} ground={groundOf(walk.grid)} from={EYE} target={TARGET} width={620}
                            label={t("the robot, the points its camera sees and the estimated pose", "로봇과 카메라에 보이는 점, 추정한 pose")}/>}
            <Legend items={[
                ["●", palette.gt, t("robot and its path", "로봇과 실제 경로")], ["━", palette.est, t("estimate", "추정")],
                ["●", palette.landmark, t("points used in this update", "이 update에 쓴 점")],
                ["→", palette.pick, t("headings of the first update before its last iterate", "첫 update에서 마지막 iterate 이전의 heading")],
            ]}/>
            <div className="text-center tabular-nums min-h-[3em]">
                {row && t(
                    `time ${row.stamp.toFixed(1)} s, ${row.used.length} points, ${row.iterations} iteration(s), position error ${row.error.toFixed(3)} m, heading error ${(Math.abs(row.yawError) * RAD).toFixed(2)}°`,
                    `시각 ${row.stamp.toFixed(1)} s, 점 ${row.used.length}개, iteration ${row.iterations}번, 위치 오차 ${row.error.toFixed(3)} m, heading 오차 ${(Math.abs(row.yawError) * RAD).toFixed(2)}°`)}
                {track && !track.finite && <><br/>{t("The filter stopped: its state is no longer finite.", "상태가 유한하지 않게 되어 filter가 멈추었다.")}</>}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("camera frame", "카메라 frame")} value={shown} max={Math.max(0, rows.length - 1)} step={1} shown={`${shown}`} onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <span>{t("iterations, at most", "iteration의 상한")}</span>
                {LIMITS.map((v) => <Choice key={v} chosen={v === iterations} onClick={() => setIterations(v)}>{nameOf(v)}</Choice>)}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("error of the start heading", "시작 heading의 오차")}</span>
                {YAWS.map((v) => <Choice key={v} chosen={v === yaw} onClick={() => setYaw(v)}>{v}°</Choice>)}
            </div>
            <div className="grid grid-cols-1 md:grid-cols-2 gap-3 w-full max-w-[760px] justify-items-center">
                <LineChart height={190} label={t("heading error over the iterates of the first update", "첫 update의 iterate에 따른 heading 오차")}
                           x={{range: [0, most], ticks: Array.from({length: Math.floor(most / 2) + 1}, (_, k) => 2 * k), label: t("iterate of the first update", "첫 update의 iterate")}}
                           y={{range: [0, highest], ticks: [0, highest / 2, highest], label: t("heading error (°)", "heading 오차 (°)"), show: (v) => v.toFixed(0)}}
                           series={[{color: palette.pick, points: firstErrors}, {color: palette.pick, points: firstErrors, dots: true}]}/>
                <LineChart height={190} at={row?.stamp} label={t("position error over time", "시간에 따른 위치 오차")}
                           x={{range: [0, 20], ticks: [0, 5, 10, 15, 20], label: t("time (s)", "시간 (s)")}}
                           y={{range: [0.001, 1000], ticks: ERRORS, label: t("position error (m), dashed: claimed σ", "위치 오차 (m), 점선은 추정한 σ"), log: true}}
                           series={[
                               {color: palette.mark, dash: "5 4", points: rows.map((r) => [r.stamp, r.sigma])},
                               {color: palette.est, points: rows.map((r) => [r.stamp, r.error])},
                           ]}/>
            </div>
        </div>
    )
}

export default ErrorStateDemo
