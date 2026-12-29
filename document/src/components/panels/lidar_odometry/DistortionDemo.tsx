import {useCallback, useEffect, useMemo, useState} from "react";
import Space, {SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {Correction, METHODS} from "../../../libs/algorithms/motion-distortion";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {LoadedScenario} from "../../../libs/trace/load";
import {mixHex, PALETTES} from "../../../libs/trace/timeline";
import {Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {lidarMast, robotItem, standing} from "../inertial/scene";
import {FIRST, SweepRun} from "./sweepProblem";
import {CEILING, placeItems, useLidar} from "./useLidar";

// sweep 하나를 네 방법으로 보정한다. 점의 색은 측정한 시각이나 남은 오차다.

const EYE: Vec3 = [2.5, -8, 22]
const TARGET: Vec3 = [8, 7.5, 0]
const LAST = 235
const TURN = 118            // 가장 빨리 도는 sweep. 11.8 s에 끝난다
const WALK = 60
const BINS = 18
const SCALES: Record<Correction, number> = {none: 1, previous: 0.05, current: 0.01, gyro: 0.01}

const oneSweep = inWorker("sweep", true)
const allSweeps = inWorker("sweep_errors")

const DistortionDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [method, setMethod] = useState<Correction>("none")
    const [byError, setByError] = useState(false)
    const {loaded, missing} = useLidar("hall")
    const {shown, playing, toggle, seek} = usePlayback(LAST - FIRST, 160)
    const step = shown + FIRST
    // 처음에는 왜곡이 가장 큰 sweep을 보인다.
    // eslint-disable-next-line react-hooks/exhaustive-deps
    useEffect(() => seek(TURN - FIRST), [])

    const request = useMemo(() => loaded && {loaded, step}, [loaded, step])
    const correct = useCallback(async (q: typeof request): Promise<SweepRun | null> =>
        q && oneSweep(q.loaded.grid, q.loaded.scenario, {step: q.step}), [])
    const {result: sweep, error} = useWorkerResult(correct, request)
    const measure = useCallback(async (q: LoadedScenario | null) => q && allSweeps(q.grid, q.scenario, {}), [])
    const {result: errors, error: failure} = useWorkerResult(measure, loaded)

    const items = useMemo<SpaceItems>(() => {
        if (!sweep) return {}
        const {points, errors: off} = sweep.found[method]
        const low = sweep.right.map((p, i) => p[2] < CEILING && points[i][2] < CEILING)
        const kept = <V,>(all: V[]): V[] => all.filter((_, i) => low[i])
        const oldest = Math.min(...sweep.age)
        return {
            right: {kind: "points", points: kept(sweep.right), radius: 0.03, color: palette.mark, opacity: 0.55},
            found: {
                kind: "points", points: kept(points), radius: 0.055, color: palette.pick,
                tints: kept(points.map((_, i) => byError
                    ? mixHex(palette.est, palette.wrong, Math.min(1, off[i] / SCALES[method]))
                    : mixHex(palette.particle, palette.landmark, 1 - sweep.age[i] / oldest))),
            },
            robot: robotItem(standing(sweep.pose), sweep.walked, palette.gt, false, lidarMast(sweep.pose)),
        }
    }, [sweep, method, byError, palette])

    const place = useMemo(() => loaded ? placeItems(loaded, palette.wall) : {}, [loaded, palette])

    // 점의 시각에 따른 RMS 오차. 오래된 점이 왼쪽이다.
    const profiles = useMemo(() => {
        if (!sweep) return []
        const oldest = Math.min(...sweep.age)
        return METHODS.map((m) => {
            const sums = Array.from({length: BINS}, () => [0, 0])
            sweep.age.forEach((age, i) => {
                const bin = sums[Math.min(BINS - 1, Math.floor((1 - age / oldest) * BINS))]
                bin[0] += sweep.found[m].errors[i] ** 2
                bin[1]++
            })
            return {m, points: sums.flatMap(([sum, n], k): [number, number][] => n ? [[100 * (((k + 0.5) / BINS) - 1), Math.sqrt(sum / n)]] : [])}
        })
    }, [sweep])

    const problem = missing ?? error ?? failure
    if (problem) return <p className="text-sm text-muted text-center">{problem}</p>

    const names: Record<Correction, string> = {
        none: t("no correction", "보정하지 않음"), previous: t("velocity of the previous sweep", "직전 sweep의 속도"),
        current: t("velocity of this sweep", "이번 sweep의 속도"), gyro: "gyroscope",
    }
    const colors: Record<Correction, string> = {none: palette.wrong, previous: palette.landmark, current: palette.est, gyro: palette.map}
    const dashes: Record<Correction, string | undefined> = {none: undefined, previous: "7 4", current: "2 3", gyro: "10 3 2 3"}
    const y = {range: [0.0001, 3] as [number, number], ticks: [0.0001, 0.001, 0.01, 0.1, 1], label: t("RMS error (m)", "RMS 오차 (m)"), log: true}
    const found = sweep?.found[method]
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Space items={{...place, ...items}} ground={groundOf(loaded.grid)} from={EYE} target={TARGET} width={620}
                              label={t("one LiDAR sweep after the correction, over the sweep corrected by the true motion", "보정한 LiDAR sweep 하나와 실제 운동으로 보정한 sweep")}/>}
            <Legend items={[
                ["■", palette.wall, t("walls and obstacles", "벽과 장애물")],
                ["●", palette.mark, t("corrected by the true motion", "실제 운동으로 보정한 점")],
                ...(byError ? [
                    ["●", palette.est, t("no error", "오차 없음")],
                    ["●", palette.wrong, t(`error of ${SCALES[method]} m or more`, `오차 ${SCALES[method]} m 이상`)],
                ] : [
                    ["●", palette.particle, t("measured at the start of the sweep", "sweep의 시작에 측정한 점")],
                    ["●", palette.landmark, t("measured at its end", "sweep의 끝에 측정한 점")],
                ]) as [string, string, string][],
            ]}/>
            <div className="text-center tabular-nums min-h-[1.5em]">
                {sweep && found && t(
                    `sweep ending at ${(0.1 * sweep.step).toFixed(1)} s, ${names[method]}: RMS error ${(100 * found.rms).toFixed(2)} cm, largest ${(100 * Math.max(...found.errors)).toFixed(1)} cm`,
                    `${(0.1 * sweep.step).toFixed(1)} s에 끝난 sweep, ${names[method]}: RMS 오차 ${(100 * found.rms).toFixed(2)} cm, 최대 ${(100 * Math.max(...found.errors)).toFixed(1)} cm`)}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {METHODS.map((m) => <Choice key={m} chosen={m === method} onClick={() => setMethod(m)}>{names[m]}</Choice>)}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={step === TURN} onClick={() => seek(TURN - FIRST)}>{t("fast turn", "빠른 회전")}</Choice>
                <Choice chosen={step === WALK} onClick={() => seek(WALK - FIRST)}>{t("walk", "걷기")}</Choice>
                <span>{t("color", "색")}</span>
                <Choice chosen={!byError} onClick={() => setByError(false)}>{t("time", "시각")}</Choice>
                <Choice chosen={byError} onClick={() => setByError(true)}>{t("error", "오차")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="sweep" value={shown} max={LAST - FIRST} step={1} shown={`${(0.1 * step).toFixed(1)} s`} onChange={seek}/>
            </div>
            <div className="grid grid-cols-1 md:grid-cols-2 gap-3 w-full max-w-[760px] justify-items-center">
                <LineChart height={200} label={t("error of the points over their time in the sweep", "sweep 안의 측정 시각에 따른 점의 오차")}
                           x={{range: [-100, 0], ticks: [-100, -75, -50, -25, 0], label: t("time before the end of the sweep (ms)", "sweep의 끝에서 잰 시각 (ms)")}}
                           y={y} series={profiles.map(({m, points}) => ({color: colors[m], dash: dashes[m], points}))}/>
                <LineChart height={200} at={0.1 * step} label={t("error of every sweep", "sweep마다의 오차")}
                           x={{range: [0, 23.5], ticks: [0, 5, 10, 15, 20], label: t("end of the sweep (s)", "sweep이 끝난 시각 (s)")}}
                           y={y} series={METHODS.map((m) => ({
                               color: colors[m], dash: dashes[m], points: (errors?.[m] ?? []).map((e, k): [number, number] => [0.1 * (k + FIRST), e]),
                           }))}/>
            </div>
            <Legend items={METHODS.map((m): [string, string, string] => [dashes[m] ? "╍" : "━", colors[m], names[m]])}/>
        </div>
    )
}

export default DistortionDemo
