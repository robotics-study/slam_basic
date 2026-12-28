import {useMemo, useState} from "react";
import LineChart, {Series} from "../LineChart";
import Space, {chain, Segment, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {deadReckon, drift, gyroBiasDrift} from "../../../libs/algorithms/imu-model";
import {Rng} from "../../../libs/rng";
import {ImuBias, ImuNoise, NavState} from "../../../libs/strapdown";
import {PALETTES} from "../../../libs/trace/timeline";
import {ImuSample, Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {wallsOf} from "../visual_geometry/scene";
import {estimated, GRAVITY, noiseOf, robotItem, standing, useWalk, Walk} from "./scene";

// 정답인 시작 상태에서 IMU만 적분한다. 보정하고 남은 bias를 독자가 정하고, 위치 오차를 정지한 body의 closed form과 비교한다.

const SCENARIO = "room03_imu_walk"
const EYE: Vec3 = [-5.5, -8.5, 8]
const TARGET: Vec3 = [4, 2.9, 0]
const REACH = 12            // 방에서 이만큼 벗어난 추정 경로는 그리지 않는다(m)
const DECADES = [0.001, 0.01, 0.1, 1, 10, 100, 1000]
const STANDING_AT = 1       // "제자리에 선다"를 고르면 이 스텝의 자세로 선다

type Motion = "walking" | "standing"

const plus = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

// 수평으로 서 있는 로봇의 IMU. sample의 noise와 bias random walk는 시나리오와 같은 density로 뽑는다.
function atRest({episode, scenario}: Walk, silent: boolean): {samples: ImuSample[]; bias: ImuBias} {
    const noise: ImuNoise = silent ? {gyro: 0, accel: 0, gyroWalk: 0, accelWalk: 0} : noiseOf(scenario)
    const stamps = episode.steps.flatMap((s) => s.imu ?? []).map(([stamp]) => stamp)
    const dt = stamps[1] - stamps[0]
    const rng = new Rng(scenario.seed)
    const spread = (sigma: number): Vec3 => {
        const x = rng.gaussian(0, sigma), y = rng.gaussian(0, sigma)
        return [x, y, rng.gaussian(0, sigma)]
    }
    let gyro: Vec3 = [0, 0, 0], accel: Vec3 = [0, 0, 0]
    const samples = stamps.map((stamp): ImuSample => {
        const rate = plus(gyro, spread(noise.gyro / Math.sqrt(dt)))
        const force = plus(accel, spread(noise.accel / Math.sqrt(dt)))
        gyro = plus(gyro, spread(noise.gyroWalk * Math.sqrt(dt)))
        accel = plus(accel, spread(noise.accelWalk * Math.sqrt(dt)))
        return [stamp, ...rate, force[0], force[1], force[2] - GRAVITY[2]]
    })
    return {samples, bias: {gyro: [0, 0, 0], accel: [0, 0, 0]}}
}

function recorded({episode}: Walk): {samples: ImuSample[]; bias: ImuBias} {
    const [first] = episode.steps
    if (!first.imu_gt) throw new Error("the episode has no true bias")
    return {samples: episode.steps.flatMap((s) => s.imu ?? []), bias: {gyro: first.imu_gt.bg, accel: first.imu_gt.ba}}
}

const DeadReckoningDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [motion, setMotion] = useState<Motion>("walking")
    const [silent, setSilent] = useState(false)
    const [gyroMilli, setGyroMilli] = useState(10)      // 10⁻³ rad/s
    const [accel, setAccel] = useState(0)
    const {walk, error} = useWalk(SCENARIO, silent)
    const last = walk ? walk.truth.length - 1 : 0
    const {box, shown, playing, toggle, seek} = usePlayback(last, 60)
    const gyro = gyroMilli / 1000

    const input = useMemo(() => {
        if (!walk) return null
        const standingPose = standing(walk.truth[STANDING_AT])
        return motion === "walking"
            ? {...recorded(walk), truth: walk.truth, walked: walk.walked,
               start: {r: walk.truth[0].r, p: walk.truth[0].t, v: walk.episode.start?.velocity ?? [0, 0, 0]} as NavState}
            : {...atRest(walk, silent), truth: walk.truth.map(() => standingPose), walked: walk.walked.map(() => 0),
               start: {r: standingPose.r, p: standingPose.t, v: [0, 0, 0]} as NavState}
    }, [walk, motion, silent])

    const run = useMemo(() => {
        if (!input) return null
        const {samples, bias, truth, start} = input
        // 측정 = 참값 + bias이므로, 추정한 bias에서 뺀 만큼이 보정되지 않고 남는다. y축의 gyroscope와 x축의 accelerometer다.
        const used: ImuBias = {
            gyro: [bias.gyro[0], bias.gyro[1] - gyro, bias.gyro[2]], accel: [bias.accel[0] - accel, bias.accel[1], bias.accel[2]],
        }
        const states = deadReckon(samples, start, used, GRAVITY)
        const perStep = (samples.length - 1) / (truth.length - 1)
        const poses = truth.map((_, k): Pose3 => {
            const {r, p} = states[Math.round(k * perStep)]
            return {r, t: p}
        })
        const errors = poses.map(({t: p}, k) => Math.hypot(p[0] - truth[k].t[0], p[1] - truth[k].t[1], p[2] - truth[k].t[2]))
        return {poses, errors}
    }, [input, gyro, accel])

    const still = useMemo<SpaceItems>(() => walk && input ? {
        walls: wallsOf(walk.grid, palette.wall),
        path: motion === "walking" && {
            kind: "lines", pairs: chain(input.truth.map((p) => standing(p).t)), width: 0.02, color: palette.gt, opacity: 0.35,
        },
    } : {}, [walk, input, motion, palette])

    const moving = useMemo<SpaceItems>(() => {
        if (!run || !input) return {}
        const truth = input.truth[shown]
        const feet = run.poses.slice(0, shown + 1).map((p, k) => estimated(input.truth[k], p).t)
        const inside = ([a, b]: Segment) => [a, b].every((p) => Math.hypot(p[0] - TARGET[0], p[1] - TARGET[1], p[2]) < REACH)
        const ghost = estimated(truth, run.poses[shown])
        return {
            drifted: {kind: "lines", pairs: chain(feet).filter(inside), width: 0.04, color: palette.wrong},
            gap: inside([ghost.t, truth.t]) && {kind: "lines", pairs: [[standing(truth).t, ghost.t]], width: 0.015, color: palette.mark},
            robot: robotItem(standing(truth), input.walked[shown], palette.gt),
            ghost: inside([ghost.t, truth.t]) && robotItem(ghost, input.walked[shown], palette.wrong, true),
        }
    }, [run, input, shown, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const tick = walk?.episode.tick ?? 0.1
    const times = Array.from({length: 60}, (_, k) => 0.2 * (last * tick / 0.2) ** (k / 59))
    const noise = walk ? noiseOf(walk.scenario) : null
    const curve = (f: (s: number) => number): Array<[number, number]> => walk ? times.map((s) => [s, f(s)]) : []
    const chart: Series[] = [
        ...(accel > 0 && noise ? [{color: palette.landmark, dash: "6 4", points: curve((s) => drift(s, accel, 0, noise, -GRAVITY[2]).accelBias)}] : []),
        ...(gyro > 0 ? [{color: palette.particle, dash: "6 4", points: curve((s) => gyroBiasDrift(s, gyro, -GRAVITY[2]))}] : []),
        ...(noise && !silent ? [{color: palette.map, dash: "2 3", points: curve((s) => {
            const d = drift(s, 0, 0, noise, -GRAVITY[2])
            // accelerometer의 noise는 세 축에, 중력을 기울이는 gyroscope의 noise는 수평 두 축에 나타난다.
            return Math.sqrt(3 * (d.accelNoise ** 2 + d.accelWalk ** 2) + 2 * (d.gyroNoise ** 2 + d.gyroWalk ** 2))
        })}] : []),
        {color: palette.wrong, points: run ? run.errors.map((e, k): [number, number] => [k * tick, e]).slice(2) : []},
    ]
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {walk && <Space items={{...still, ...moving}} ground={groundOf(walk.grid)} from={EYE} target={TARGET} width={620}
                            label={t("the walking robot and the pose integrated from its IMU", "걷는 로봇과 IMU를 적분한 pose")}/>}
            <Legend items={[
                ["●", palette.gt, t("robot and its path", "로봇과 실제 경로")],
                ["━", palette.wrong, t("pose integrated from the IMU", "IMU를 적분한 pose")],
            ]}/>
            <div className="text-center tabular-nums min-h-[1.5em]">
                {run && t(`after ${(shown * tick).toFixed(1)} s the position error is ${run.errors[shown].toFixed(3)} m`,
                    `${(shown * tick).toFixed(1)} s 뒤의 위치 오차 ${run.errors[shown].toFixed(3)} m`)}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("time", "시간")} value={shown} max={last} step={1} shown={`${(shown * tick).toFixed(1)} s`} onChange={seek}/>
                <Slider label={t("gyro bias", "gyro bias")} value={gyroMilli} max={20} step={0.5} shown={`${gyro.toFixed(4)}`} onChange={setGyroMilli}/>
                <Slider label={t("accel bias", "accel bias")} value={accel} max={0.2} step={0.005} shown={accel.toFixed(3)} onChange={setAccel}/>
            </div>
            <div className="text-center">
                {t("The bias sliders set what remains after calibration: gyroscope about the y axis (rad/s), accelerometer along the x axis (m/s²).",
                    "bias 슬라이더는 보정하고 남은 bias를 정한다. gyroscope는 y축(rad/s), accelerometer는 x축(m/s²)이다.")}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={motion === "walking"} onClick={() => setMotion("walking")}>{t("robot walks", "로봇이 걷는다")}</Choice>
                <Choice chosen={motion === "standing"} onClick={() => setMotion("standing")}>{t("robot stands still", "로봇이 서 있다")}</Choice>
                <Choice chosen={!silent} onClick={() => setSilent(!silent)}>{t("noise", "noise")}</Choice>
            </div>
            <LineChart height={220} at={Math.max(0.2, shown * tick)} label={t("position error over time", "시간에 따른 위치 오차")}
                       x={{range: [0.2, Math.max(1, last * tick)], ticks: [0.2, 0.5, 1, 2, 5, 10, 20, 30], label: t("time (s), log scale", "시간 (s), 로그 눈금"), log: true}}
                       y={{range: [DECADES[0], DECADES[DECADES.length - 1]], ticks: DECADES, label: t("position error (m), log scale", "위치 오차 (m), 로그 눈금"), log: true}}
                       series={chart}/>
            <Legend items={[
                ["━", palette.wrong, t("measured in this run", "이 실행의 오차")],
                ...(accel > 0 ? [["- -", palette.landmark, t("accelerometer bias at rest, t²", "정지 상태의 accelerometer bias, t²")] as [string, string, string]] : []),
                ...(gyro > 0 ? [["- -", palette.particle, t("gyroscope bias at rest, t³", "정지 상태의 gyroscope bias, t³")] as [string, string, string]] : []),
                ...(silent ? [] : [["···", palette.map, t("standard deviation from the noise", "noise가 만드는 표준편차")] as [string, string, string]]),
            ]}/>
        </div>
    )
}

export default DeadReckoningDemo
