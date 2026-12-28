import {useMemo, useState} from "react";
import LineChart from "../LineChart";
import Space, {chain, Segment, SpaceItems} from "../../3d/Space";
import {angleBetween, eulerInterpolation, geodesic} from "../../../libs/algorithms/lie-groups";
import {act, fromRpy} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Rotation, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "./controls";

// 같은 두 회전을 Euler angle의 보간과 geodesic으로 잇고, 물체의 축이 지나는 자취와 각속도를 비교한다.

const STEPS = 120
const DEGREE = Math.PI / 180
const LEFT: Vec3 = [0, 1.45, 1.2]      // Euler angle의 보간을 보이는 물체
const RIGHT: Vec3 = [0, -1.45, 1.2]    // geodesic을 보이는 물체
const EYE: Vec3 = [7.4, -2.2, 3.4]
const TARGET: Vec3 = [0, 0, 1.15]
const AXES: Vec3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]

type Name = "yaw" | "both" | "lock"
const CASES: Record<Name, {start: Vec3; end: Vec3}> = {
    yaw: {start: [0, 0, 0], end: [0, 0, 90]},
    both: {start: [0, 0, 0], end: [90, 0, 90]},
    lock: {start: [0, -80, 0], end: [120, 80, 120]},
}

const radians = (v: Vec3): Vec3 => [v[0] * DEGREE, v[1] * DEGREE, v[2] * DEGREE]
const tip = (r: Rotation, center: Vec3, axis: Vec3): Vec3 => act({r, t: center}, axis)

const slab = (pose: Pose3): Vec3[][] => {
    const [a, b, c] = [0.6, 0.36, 0.1]
    const at = (x: number, y: number, z: number) => act(pose, [a * x, b * y, c * z])
    return [-1, 1].flatMap((s) => [
        [at(-1, -1, s), at(1, -1, s), at(1, 1, s), at(-1, 1, s)],
        [at(-1, s, -1), at(1, s, -1), at(1, s, 1), at(-1, s, 1)],
        [at(s, -1, -1), at(s, 1, -1), at(s, 1, 1), at(s, -1, 1)],
    ])
}

const triad = (r: Rotation, center: Vec3): Segment[] => AXES.map((axis) => [center, tip(r, center, axis)])

const RotationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [name, setName] = useState<Name | null>("lock")
    const [start, setStart] = useState<Vec3>(CASES.lock.start)
    const [end, setEnd] = useState<Vec3>(CASES.lock.end)
    const {box, shown, playing, toggle, seek} = usePlayback(STEPS, 40)

    const run = useMemo(() => {
        const [a, b] = [radians(start), radians(end)]
        const [from, to] = [fromRpy(...a), fromRpy(...b)]
        const at = Array.from({length: STEPS + 1}, (_, k) => k / STEPS)
        const paths = [at.map((s) => eulerInterpolation(a, b, s)), at.map((s) => geodesic(from, to, s))]
        // 구간마다의 회전각에 구간의 수를 곱하면 s에 대한 각속도(도)다.
        const rates = paths.map((path) => path.slice(1).map((r, k) => angleBetween(path[k], r) * STEPS / DEGREE))
        return {from, to, paths, rates, totals: rates.map((r) => r.reduce((sum, x) => sum + x, 0) / STEPS)}
    }, [start, end])

    const inks = [palette.wrong, palette.particle]
    const items = useMemo<SpaceItems>(() => Object.fromEntries([LEFT, RIGHT].flatMap((center, k) => {
        const path = run.paths[k]
        const now = path[shown]
        const axes = [palette.wrong, palette.est, palette.loop]
        const traced = (axis: Vec3, upTo: number) => chain(path.slice(0, upTo + 1).map((r) => tip(r, center, axis)))
        return [
            [`goal ${k}`, {kind: "lines", pairs: triad(run.to, center), width: 0.025, color: palette.mark, opacity: 0.55}],
            [`path ${k}`, {kind: "lines", pairs: [...traced(AXES[0], STEPS), ...traced(AXES[2], STEPS)], width: 0.012, color: palette.mark, opacity: 0.6}],
            [`body ${k}`, {kind: "faces", polygons: slab({r: now, t: center}), color: palette.landmark, opacity: 0.45}],
            [`axes ${k}`, {kind: "lines", pairs: triad(now, center), width: 0.05, tints: axes, color: palette.gt}],
            [`x ${k}`, {kind: "lines", pairs: traced(AXES[0], shown), width: 0.035, color: axes[0]}],
            [`z ${k}`, {kind: "lines", pairs: traced(AXES[2], shown), width: 0.035, color: axes[2]}],
        ]
    })), [run, shown, palette])

    const pick = (key: Name) => {
        setName(key)
        setStart(CASES[key].start)
        setEnd(CASES[key].end)
        seek(0)
    }
    const change = (which: "start" | "end", axis: number, value: number) => {
        const next: Vec3 = [...which === "start" ? start : end]
        next[axis] = value
        setName(null)
        if (which === "start") setStart(next)
        else setEnd(next)
    }
    const top = Math.max(60, ...run.rates.flat())
    const unit = top > 600 ? 300 : top > 300 ? 150 : 60
    const high = unit * Math.ceil(1.05 * top / unit)
    const names: Array<[Name, string]> = [
        ["yaw", t("yaw only", "yaw만")], ["both", "roll + yaw"], ["lock", t("pitch −80° and 80°", "pitch −80°와 80°")],
    ]

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} from={EYE} target={TARGET} width={620}
                   label={t("a body rotated between two orientations, left by Euler angles and right along the geodesic",
                       "두 orientation 사이를 회전하는 물체. 왼쪽은 Euler angle의 보간, 오른쪽은 geodesic")}/>
            <div className="flex justify-around w-full max-w-[620px] font-semibold">
                <span style={{color: inks[0]}}>{t("Euler angles interpolated", "Euler angle을 보간")}</span>
                <span style={{color: inks[1]}}>geodesic</span>
            </div>
            <Legend items={[
                ["—", palette.wrong, t("body x axis and its trace", "물체의 x축과 그 자취")],
                ["—", palette.est, t("body y axis", "물체의 y축")],
                ["—", palette.loop, t("body z axis and its trace", "물체의 z축과 그 자취")],
                ["—", palette.mark, t("end orientation", "끝 orientation")],
            ]}/>
            <LineChart label={t("rotation rate of both interpolations", "두 보간의 각속도")} at={shown / STEPS}
                       x={{range: [0, 1], ticks: [0, 0.25, 0.5, 0.75, 1], label: "s"}}
                       y={{range: [0, high], ticks: Array.from({length: high / unit + 1}, (_, k) => k * unit), label: t("rotation rate (degrees per unit of s)", "각속도 (s의 단위 길이당 도)")}}
                       series={run.rates.map((rate, k) => ({color: inks[k], points: rate.map((r, i): [number, number] => [(i + 0.5) / STEPS, r])}))}/>
            <div className="w-full max-w-[460px]">
                <Slider label="s" value={shown} max={STEPS} step={1} shown={(shown / STEPS).toFixed(2)} onChange={seek}/>
                {(["roll", "pitch", "yaw"]).map((axis, i) => (
                    <Slider key={`start ${axis}`} label={`${t("start", "시작")} ${axis}`} value={start[i]} min={i === 1 ? -90 : -180}
                            max={i === 1 ? 90 : 180} step={5} shown={`${start[i]}°`} onChange={(v) => change("start", i, v)}/>
                ))}
                {(["roll", "pitch", "yaw"]).map((axis, i) => (
                    <Slider key={`end ${axis}`} label={`${t("end", "끝")} ${axis}`} value={end[i]} min={i === 1 ? -90 : -180}
                            max={i === 1 ? 90 : 180} step={5} shown={`${end[i]}°`} onChange={(v) => change("end", i, v)}/>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                {names.map(([key, label]) => <Choice key={key} chosen={key === name} onClick={() => pick(key)}>{label}</Choice>)}
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th/><th>{t("total rotation", "회전한 각의 합")}</th><th>{t("slowest", "최소 각속도")}</th><th>{t("fastest", "최대 각속도")}</th>
                    </tr></thead>
                    <tbody>{["Euler angles", "geodesic"].map((row, k) => (
                        <tr key={row}>
                            <td style={{color: inks[k]}}>{row}</td>
                            <td>{run.totals[k].toFixed(1)}°</td>
                            <td>{Math.min(...run.rates[k]).toFixed(0)}°</td>
                            <td>{Math.max(...run.rates[k]).toFixed(0)}°</td>
                        </tr>
                    ))}</tbody>
                </table>
            </div>
        </div>
    )
}

export default RotationDemo
