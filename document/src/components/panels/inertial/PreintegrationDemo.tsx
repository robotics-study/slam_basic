import {useMemo, useState} from "react";
import LineChart from "../LineChart";
import {Ground} from "../../3d/Field";
import Space, {chain, SpaceItems} from "../../3d/Space";
import {correctionError, difference} from "../../../libs/algorithms/imu-preintegration";
import {deadReckon} from "../../../libs/algorithms/imu-model";
import {cholesky} from "../../../libs/leastSquares";
import {congruence, rows3} from "../../../libs/linalg";
import {corrected, preintegrate} from "../../../libs/preintegration";
import {act, compose, inverse, rotate} from "../../../libs/se3";
import {AT_ORIGIN, ImuBias, NavState, NO_BIAS, ZERO} from "../../../libs/strapdown";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import {GRAVITY, noiseOf, robotItem, standing, useWalk} from "./scene";

// 구간 하나의 increment를 한 번 적분해 두고 bias를 바꾼다. 다시 적분한 끝 위치, first-order로 보정한 끝 위치, 보정하지 않은
// 끝 위치를 같은 시작 상태에서 비교한다.

const SCENARIO = "room03_imu_walk"
const GROUND: Ground = {width: 16, height: 14, resolution: 0.25, origin: [-1, -1.75]}
const EYE: Vec3 = [-1.7, -3.1, 2.6]
const TARGET: Vec3 = [0.7, 0, 0.35]
const FIRST = 50            // 구간이 시작할 수 있는 첫 스텝과 마지막 스텝
const LAST = 250
const CHANGES = Array.from({length: 25}, (_, k) => 1e-3 * 300 ** (k / 24))   // rad/s
const RATIO = 5             // gyro bias를 바꾸지 않았을 때 그래프에서 쓰는, accelerometer bias 변화와의 비 (m/s² per rad/s)
const MAGNIFY = [1, 5, 20]

const along = (gyro: number, accel: number, from: ImuBias): ImuBias => ({
    gyro: [from.gyro[0] + gyro, from.gyro[1] + gyro, from.gyro[2] + gyro],
    accel: [from.accel[0] + accel, from.accel[1] + accel, from.accel[2] + accel],
})

const PreintegrationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {walk, error} = useWalk(SCENARIO)
    const [start, setStart] = useState(FIRST)
    const [ticks, setTicks] = useState(10)
    const [gyro, setGyro] = useState(0.05)
    const [accel, setAccel] = useState(0)
    const [magnify, setMagnify] = useState(1)

    const window = useMemo(() => {
        if (!walk) return null
        const {episode, scenario, truth} = walk
        // 스텝 k의 마지막 sample은 스텝의 시각에 있다. 두 끝의 sample을 모두 넣는다.
        const first = episode.steps[start].imu?.slice(-1) ?? []
        const samples = [...first, ...episode.steps.slice(start + 1, start + ticks + 1).flatMap((s) => s.imu ?? [])]
        const {imu_gt: known} = episode.steps[start]
        if (!known) throw new Error("the episode has no true bias")
        const bias: ImuBias = {gyro: known.bg, accel: known.ba}
        const noise = noiseOf(scenario)
        // 시작 위치를 원점에, 시작 heading을 x축에 놓는다. 높이는 그대로 둔다.
        const frame = inverse(standing(truth[start]))
        const at = compose(frame, truth[start])
        const from: NavState = {r: at.r, p: at.t, v: rotate(frame.r, known.v)}
        return {samples, bias, noise, from, frame, pre: preintegrate(samples, bias, noise)}
    }, [walk, start, ticks])

    const result = useMemo(() => {
        if (!window) return null
        const {samples, pre, bias, noise, from} = window
        const chosen = along(gyro, accel, bias)
        const path = deadReckon(samples, from, chosen, GRAVITY).map((x) => x.p)
        // increment에 시작 상태와 중력을 더해 구간의 끝 위치를 구한다.
        const end = ({p}: NavState): Vec3 => {
            const {dt} = pre, d = rotate(from.r, p)
            const half = 0.5 * dt * dt
            return [0, 1, 2].map((k) => from.p[k] + dt * from.v[k] + half * GRAVITY[k] + d[k]) as Vec3
        }
        const spread = congruence(rows3(from.r), pre.cov.slice(3, 6).map((row) => row.slice(3, 6)))
        return {
            path, first: end(corrected(pre, chosen)), kept: end(pre.increment), factor: cholesky(spread),
            sigma: Math.sqrt(pre.cov[3][3] + pre.cov[4][4] + pre.cov[5][5]), error: correctionError(samples, pre, chosen, noise),
        }
    }, [window, gyro, accel])

    // 그래프는 슬라이더가 정한 방향으로 bias를 바꾼다. 그래야 눈금선에서 읽은 값이 표의 값과 같다.
    const ratio = gyro !== 0 ? accel / gyro : RATIO
    const side = gyro < 0 ? -1 : 1
    const curves = useMemo(() => {
        if (!window) return null
        const {samples, pre, bias} = window
        return CHANGES.map((change) => {
            const other = along(side * change, side * ratio * change, bias)
            const states = deadReckon(samples, AT_ORIGIN, other, ZERO)
            const exact = states[states.length - 1]
            return {change, kept: difference(pre.increment, exact).position, first: difference(corrected(pre, other), exact).position}
        })
    }, [window, ratio, side])

    const timing = useMemo(() => {
        if (!window) return null
        const {samples, pre, noise} = window
        const other = along(0.01, 0, NO_BIAS)
        const clock = (count: number, run: () => void) => {
            const begin = performance.now()
            for (let k = 0; k < count; k++) run()
            return (performance.now() - begin) / count
        }
        return {again: clock(3, () => preintegrate(samples, other, noise)), correct: clock(2000, () => corrected(pre, other))}
    }, [window])

    const items = useMemo<SpaceItems>(() => {
        if (!walk || !window || !result) return {}
        const {frame} = window
        const place = (pose: Pose3) => compose(frame, standing(pose))
        const truth = walk.truth.slice(start, start + ticks + 1)
        const end = result.path[result.path.length - 1]
        const off = ([x, y, z]: Vec3): Vec3 => [
            end[0] + magnify * (x - end[0]), end[1] + magnify * (y - end[1]), end[2] + magnify * (z - end[2])]
        const first = off(result.first), kept = off(result.kept)
        return {
            truth: {kind: "lines", pairs: chain(truth.map((p) => act(frame, p.t))), width: 0.012, color: palette.gt, opacity: 0.6},
            path: {kind: "lines", pairs: chain(result.path.filter((_, k) => k % 5 === 0 || k === result.path.length - 1)), width: 0.014, color: palette.est},
            gaps: {kind: "lines", pairs: [[end, first], [end, kept]], width: 0.006, color: palette.mark},
            sigma: result.factor && {kind: "ellipsoid", center: end, factor: result.factor, sigmas: 2 * magnify, color: palette.map, opacity: 0.3},
            again: {kind: "points", points: [end], radius: 0.022, color: palette.est},
            first: {kind: "points", points: [first], radius: 0.022, color: palette.particle},
            kept: {kind: "points", points: [kept], radius: 0.022, color: palette.wrong},
            from: robotItem(place(truth[0]), walk.walked[start], palette.gt),
            to: robotItem(place(truth[ticks]), walk.walked[start + ticks], palette.gt, true),
        }
    }, [walk, window, result, start, ticks, magnify, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const tick = walk?.episode.tick ?? 0.1
    const powers = [1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1, 1, 10]
    const mm = (v: number) => (1000 * v).toFixed(v < 0.001 ? 4 : 2)
    const milli = (v: number) => (1000 * v).toFixed(3)
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {window && <Space items={items} ground={GROUND} from={EYE} target={TARGET} width={620}
                              label={t("the robot at both ends of the interval and three end positions", "구간의 양 끝에 있는 로봇과 세 가지 끝 위치")}/>}
            <Legend items={[
                ["━", palette.gt, t("true path", "실제 경로")], ["●", palette.est, t("integrated again", "다시 적분")],
                ["●", palette.particle, t("first-order correction", "first-order 보정")], ["●", palette.wrong, t("no correction", "보정하지 않음")],
                ["◆", palette.map, t("covariance of the increment, 2σ", "increment의 covariance, 2σ")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("start", "시작 시각")} value={start} min={FIRST} max={LAST} step={1} shown={`${(start * tick).toFixed(1)} s`} onChange={setStart}/>
                <Slider label={t("length", "구간의 길이")} value={ticks} min={1} max={20} step={1} shown={`${(ticks * tick).toFixed(1)} s`} onChange={setTicks}/>
                <Slider label={t("gyro bias", "gyro bias")} value={gyro} min={-0.2} max={0.2} step={0.005} shown={gyro.toFixed(3)} onChange={setGyro}/>
                <Slider label={t("accel bias", "accel bias")} value={accel} min={-1} max={1} step={0.05} shown={accel.toFixed(2)} onChange={setAccel}/>
            </div>
            <div className="text-center">
                {t("The bias sliders set the change of the estimate on every axis (rad/s and m/s²).", "bias 슬라이더는 추정값의 변화량이며 세 축에 똑같이 더한다 (rad/s, m/s²).")}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("errors drawn", "그림에서 오차의 배율")}</span>
                {MAGNIFY.map((m) => <Choice key={m} chosen={m === magnify} onClick={() => setMagnify(m)}>× {m}</Choice>)}
            </div>
            {result && <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("error of the increment", "increment의 오차")}</th><th>{t("rotation (mrad)", "회전 (mrad)")}</th>
                        <th>{t("position (mm)", "위치 (mm)")}</th><th>{t("velocity (mm/s)", "속도 (mm/s)")}</th>
                    </tr></thead>
                    <tbody>
                        {([[t("no correction", "보정하지 않음"), result.error.uncorrected], [t("first-order correction", "first-order 보정"), result.error.firstOrder]] as const)
                            .map(([name, d]) => (
                                <tr key={name}><td>{name}</td><td>{milli(d.rotation)}</td><td>{mm(d.position)}</td><td>{mm(d.velocity)}</td></tr>
                            ))}
                    </tbody>
                </table>
            </div>}
            <LineChart height={220} at={Math.abs(gyro) >= CHANGES[0] ? Math.abs(gyro) : undefined} label={t("position error against the bias change", "bias의 변화에 따른 위치 오차")}
                       x={{range: [0.001, 0.3], ticks: [0.001, 0.003, 0.01, 0.03, 0.1, 0.3], log: true,
                           label: t(`change of the gyro bias (rad/s), accel changes by ${ratio.toFixed(1)} times as many m/s²`, `gyro bias의 변화 (rad/s). accel은 그 ${ratio.toFixed(1)}배(m/s²)만큼 바꾼다`)}}
                       y={{range: [1e-7, 10], ticks: powers, label: t("position error (m), log scale", "위치 오차 (m), 로그 눈금"), log: true, show: (v) => v >= 0.001 ? String(v) : v.toExponential(0)}}
                       series={[
                           {color: palette.map, dash: "5 4", points: result ? [[0.001, result.sigma], [0.3, result.sigma]] : []},
                           {color: palette.wrong, points: curves?.map((c) => [c.change, c.kept]) ?? []},
                           {color: palette.particle, points: curves?.map((c) => [c.change, c.first]) ?? []},
                       ]}/>
            <Legend items={[
                ["━", palette.wrong, t("no correction, slope 1", "보정하지 않음, 기울기 1")],
                ["━", palette.particle, t("first-order correction, slope 2", "first-order 보정, 기울기 2")],
                ["- -", palette.map, t("σ of the increment from the noise", "noise가 만드는 increment의 σ")],
            ]}/>
            {timing && window && <div className="text-center tabular-nums">
                {t(`${window.samples.length - 1} intervals in this browser: integrating again ${timing.again.toFixed(2)} ms, correcting ${(1000 * timing.correct).toFixed(1)} µs`,
                    `이 브라우저에서 잰 시간. sample 간격 ${window.samples.length - 1}개를 다시 적분 ${timing.again.toFixed(2)} ms, 보정 ${(1000 * timing.correct).toFixed(1)} µs`)}
            </div>}
        </div>
    )
}

export default PreintegrationDemo
