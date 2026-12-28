import {useEffect, useMemo, useState} from "react";
import Field, {Ground, Layers, RowCol, wholeOf, XY} from "../../3d/Field";
import {bearingCost, localizeFromBearings} from "../../../libs/algorithms/nonlinear-least-squares";
import {Damping, Iteration, Result} from "../../../libs/leastSquares";
import {mixHex, PALETTES} from "../../../libs/trace/timeline";
import {useTr} from "../../../libs/i18n";
import {scientific} from "../../../libs/numbers";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Slider, usePlayback} from "./controls";

// Gauss-Newton과 Levenberg-Marquardt를 같은 시작점에서 실행해 나란히 보여 준다. 문제는 landmark 네 개의
// 방향으로 로봇의 위치를 구하는 것이고, 바닥의 색은 그 위치에서의 cost다.

// 왼쪽으로 넓게 잡아, 먼 시작점의 첫 스텝이 닿는 x = -6.6 m까지 보이게 한다.
const GROUND: Ground = {width: 80, height: 36, resolution: 0.25, origin: [-8, 0]}
const [LOW, HIGH]: [XY, XY] = wholeOf(GROUND)
const LANDMARKS: XY[] = [[3, 7], [9, 7], [3, 2], [9, 2]]
const BEARINGS = [1.05, 0.302, -1.015, -0.312]
const SIGMA = 0.03
const TRUTH: [number, number, number] = [1.5, 4.5, 0]
const JACKAL = 0.9          // 넓은 바닥에서도 보이도록 실제(0.51 m)보다 크게 그린다
const FLOOR_Z = 0.01        // 바닥 격자와 겹쳐 깜빡이지 않게 띄운 높이(m)

const STARTS: Array<{at: XY; en: string; ko: string}> = [
    {at: [11, 1], en: "far start", ko: "먼 시작점"},
    {at: [6, 4.5], en: "near start", ko: "가까운 시작점"},
    {at: [10.5, 7.5], en: "start behind a landmark", ko: "landmark 뒤의 시작점"},
]
const LAMBDAS = [1e-4, 1e-2, 1, 100]
const DAMPINGS: Damping[] = ["diagonal", "identity"]

const centerOf = ([row, col]: RowCol): XY =>
    [LOW[0] + (col + 0.5) * GROUND.resolution, LOW[1] + (GROUND.height - row - 0.5) * GROUND.resolution]
const CELLS: RowCol[] = Array.from({length: GROUND.width * GROUND.height}, (_, i) =>
    [Math.floor(i / GROUND.width), i % GROUND.width])

const inside = ([x, y]: XY) => x >= LOW[0] && x <= HIGH[0] && y >= LOW[1] && y <= HIGH[1]

// 선분에서 바닥 안에 있는 부분. 발산한 반복은 아주 먼 점을 내므로 잘라서 그린다.
function clip(a: XY, b: XY): [XY, XY] | null {
    let [from, to] = [0, 1]
    for (const k of [0, 1]) {
        const d = b[k] - a[k]
        if (d === 0) {
            if (a[k] < LOW[k] || a[k] > HIGH[k]) return null
            continue
        }
        const [s, e] = [(LOW[k] - a[k]) / d, (HIGH[k] - a[k]) / d]
        from = Math.max(from, Math.min(s, e))
        to = Math.min(to, Math.max(s, e))
    }
    const at = (u: number): XY => [a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])]
    return from < to ? [at(from), at(to)] : null
}

const positionOf = (it: Iteration): XY => [it.state[0][0], it.state[0][1]]

// 짧은 유효숫자. 발산하면 값이 아주 커지므로 지수로 줄인다.
const short = (v: number): string =>
    !Number.isFinite(v) ? "∞" : Math.abs(v) >= 1e5 || (v !== 0 && Math.abs(v) < 1e-2) ? scientific(v) : v.toFixed(2)

interface Trace {
    name: string
    color: string
    result: Result
}

// 시도마다의 cost. 거부된 시도는 빈 원으로 그린다.
const CostChart = ({traces, shown, label}: {traces: Trace[]; shown: number; label: string}) => {
    const [w, h, left, bottom, top] = [460, 150, 40, 24, 8]
    const [low, high] = [-1, 5]
    const longest = Math.max(1, ...traces.map(({result}) => result.history.length - 1))
    const x = (k: number) => left + 8 + (w - left - 20) * k / longest
    const y = (cost: number) => {
        const v = Math.min(high, Math.max(low, Math.log10(Math.max(cost, 1e-300))))
        return h - bottom - (h - bottom - top) * (v - low) / (high - low)
    }
    return (
        <svg viewBox={`0 0 ${w} ${h}`} role="img" aria-label={label} className="w-full max-w-[460px] text-muted">
            {[0, 2, 4].map((p) => (
                <g key={p}>
                    <line x1={left} x2={w - 8} y1={y(10 ** p)} y2={y(10 ** p)} stroke="var(--border)"/>
                    <text x={left - 5} y={y(10 ** p) + 4} textAnchor="end" fontSize="11" fill="currentColor">
                        {p === 0 ? "1" : p === 2 ? "10²" : "10⁴"}
                    </text>
                </g>
            ))}
            <line x1={x(Math.min(shown, longest))} x2={x(Math.min(shown, longest))} y1={top} y2={h - bottom}
                  stroke="currentColor" strokeDasharray="3 3"/>
            {traces.map(({name, color, result: {history}}) => (
                <g key={name}>
                    <polyline fill="none" stroke={color} strokeWidth="1.8"
                              points={history.map((it, k) => `${x(k)},${y(it.cost)}`).join(" ")}/>
                    {history.map((it, k) => (
                        <circle key={k} cx={x(k)} cy={y(it.trialCost)} r="3" stroke={color} strokeWidth="1.4"
                                fill={it.accepted ? color : "var(--bg)"}/>
                    ))}
                </g>
            ))}
            <text x={(left + w) / 2} y={h - 6} textAnchor="middle" fontSize="11" fill="currentColor">{label}</text>
        </svg>
    )
}

const LeastSquaresDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [start, setStart] = useState<XY>(STARTS[0].at)
    const [lambdaInit, setLambdaInit] = useState(LAMBDAS[0])
    const [damping, setDamping] = useState<Damping>("diagonal")
    const [floor, setFloor] = useState<"cost" | "region">("cost")

    const traces = useMemo<Trace[]>(() => {
        const run = (method: "gn" | "lm") =>
            localizeFromBearings(LANDMARKS, BEARINGS, SIGMA, start, {method, lambdaInit, damping, stepTolerance: 1e-6})
        return [
            {name: "Gauss-Newton", color: palette.wrong, result: run("gn")},
            {name: "Levenberg-Marquardt", color: palette.est, result: run("lm")},
        ]
    }, [start, lambdaInit, damping, palette])
    const last = Math.max(...traces.map(({result}) => result.history.length - 1))
    const {box, shown, playing, toggle, replay, seek} = usePlayback(last, 650)
    const restart = (change: () => void) => {
        change()
        replay()
    }

    const costs = useMemo(() => {
        const logs = CELLS.map((cell) => Math.log10(bearingCost(centerOf(cell), LANDMARKS, BEARINGS, SIGMA)))
        const [low, high] = [Math.min(...logs), Math.max(...logs)]
        return logs.map((v) => (v - low) / (high - low))
    }, [])
    // Gauss-Newton이 수렴하는 시작점. 전체를 한 번에 계산하면 화면이 멈추므로 한 행씩 나누어 계산한다.
    const [reached, setReached] = useState<boolean[]>([])
    useEffect(() => {
        if (floor !== "region" || reached.length >= CELLS.length) return
        const timer = window.setTimeout(() => setReached((done) => [
            ...done,
            ...CELLS.slice(done.length, done.length + 2 * GROUND.width).map((cell) => {
                const {status, history} = localizeFromBearings(LANDMARKS, BEARINGS, SIGMA, centerOf(cell),
                    {method: "gn", stepTolerance: 1e-6})
                return status === "converged" && inside(positionOf(history[history.length - 1]))
            }),
        ]), 0)
        return () => window.clearTimeout(timer)
    }, [floor, reached])

    const ground = useMemo<Layers>(() => floor === "cost" ? {
        cost: {
            kind: "cells", cells: CELLS, color: palette.map, z: FLOOR_Z,
            tints: costs.map((v) => mixHex(palette.map, palette.low, 0.15 + 0.85 * v)), opacity: 0.85,
        },
    } : {
        region: {
            kind: "cells", cells: CELLS.slice(0, reached.length), color: palette.map, z: FLOOR_Z,
            tints: reached.map((ok) => ok ? mixHex(palette.low, palette.est, 0.35) : mixHex(palette.low, palette.wrong, 0.5)),
            opacity: 0.85,
        },
    }, [floor, costs, reached, palette])

    // 측정한 방향을 landmark에서 거꾸로 그은 직선. 오차가 없으면 모두 로봇의 위치에서 만난다.
    const fixed = useMemo<Layers>(() => ({
        lines: {
            kind: "segments", width: 0.04, z: 2 * FLOOR_Z, color: palette.hit, opacity: 0.55,
            pairs: LANDMARKS.flatMap((l, i): Array<[XY, XY]> => {
                const part = clip(l, [l[0] - 20 * Math.cos(BEARINGS[i]), l[1] - 20 * Math.sin(BEARINGS[i])])
                return part ? [part] : []
            }),
        },
        landmarks: {kind: "posts", points: LANDMARKS, radius: 0.1, height: 0.8, color: palette.landmark},
        truth: {kind: "robot", pose: TRUTH, length: JACKAL},
    }), [palette])

    const moving = useMemo<Layers>(() => Object.fromEntries(traces.flatMap(({name, color, result: {history}}, i) => {
        const now = Math.min(shown, history.length - 1)
        const path = history.slice(0, now + 1).filter((it) => it.accepted).map(positionOf)
        const at = path[path.length - 1]
        const pairs = path.slice(1).flatMap((p, k): Array<[XY, XY]> => {
            const part = clip(path[k], p)
            return part ? [part] : []
        })
        return [
            [`${name} path`, {kind: "segments", pairs, width: 0.08, z: 0.05 + 0.02 * i, color}],
            [`${name} dots`, {kind: "dots", points: path.filter(inside), radius: 0.13, z: 0.06 + 0.02 * i, color}],
            [`${name} robot`, inside(at) && {kind: "robot", pose: [at[0], at[1], 0], length: JACKAL, color, ghost: true}],
        ] as Array<[string, Layers[string]]>
    })), [traces, shown])

    const status = ({result: {history, status: end}}: Trace): string => {
        if (shown < history.length - 1) return t("running", "진행 중")
        if (end === "converged") return t("converged", "수렴")
        return end === "max_iterations" ? t("stopped at the iteration limit", "반복 횟수 한도에서 멈춤") : t("diverged", "발산")
    }

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Field ground={GROUND} width={720} layers={{...ground, ...fixed, ...moving}}
                   label={t("four landmarks, the measured directions and the iterates of both methods",
                       "landmark 네 개, 측정한 방향, 두 방법의 반복")}/>
            <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5">
                {[["●", palette.wrong, "Gauss-Newton"], ["●", palette.est, "Levenberg-Marquardt"],
                    ["▮", palette.landmark, "landmark"], ["━", palette.hit, t("measured direction", "측정한 방향")],
                    ...(floor === "cost" ? [["■", palette.map, t("low cost", "cost가 낮은 곳")]] : [
                        ["■", mixHex(palette.low, palette.est, 0.35), t("Gauss-Newton converges", "Gauss-Newton이 수렴")],
                        ["■", mixHex(palette.low, palette.wrong, 0.5), t("Gauss-Newton diverges", "Gauss-Newton이 발산")],
                    ])].map(([sign, color, label]) => (
                    <span key={label}><b aria-hidden="true" style={{color}}>{sign}</b> {label}</span>
                ))}
            </div>
            <div className="flex flex-wrap justify-center gap-1.5">
                {STARTS.map(({at, en, ko}) => (
                    <Choice key={en} chosen={at[0] === start[0] && at[1] === start[1]}
                            onClick={() => restart(() => setStart(at))}>{t(en, ko)}</Choice>
                ))}
            </div>
            <div className="w-full max-w-[460px] flex flex-col gap-1">
                <Slider label={t("start x", "시작 x")} value={start[0]} min={LOW[0]} max={HIGH[0]} step={0.25} shown={`${start[0].toFixed(2)} m`}
                        onChange={(v) => restart(() => setStart([v, start[1]]))}/>
                <Slider label={t("start y", "시작 y")} value={start[1]} min={LOW[1]} max={HIGH[1]} step={0.25} shown={`${start[1].toFixed(2)} m`}
                        onChange={(v) => restart(() => setStart([start[0], v]))}/>
                <Slider label={t("trial", "시도")} value={shown} max={last} step={1} shown={`${shown} / ${last}`}
                        onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <span className="ml-2">λ₀</span>
                {LAMBDAS.map((v) => (
                    <Choice key={v} chosen={v === lambdaInit} onClick={() => restart(() => setLambdaInit(v))}>{v}</Choice>
                ))}
                <span className="ml-2">D</span>
                {DAMPINGS.map((v) => (
                    <Choice key={v} chosen={v === damping} onClick={() => restart(() => setDamping(v))}>
                        {v === "diagonal" ? "diag(H)" : "I"}
                    </Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("floor", "바닥")}</span>
                <Choice chosen={floor === "cost"} onClick={() => setFloor("cost")}>cost</Choice>
                <Choice chosen={floor === "region"} onClick={() => setFloor("region")}>
                    {t("result of Gauss-Newton per start", "시작점별 Gauss-Newton 결과")}
                </Choice>
            </div>
            <CostChart traces={traces} shown={shown}
                       label={t("trial (open circle: rejected), cost on a log scale", "시도 (빈 원: 거부됨), cost는 log scale")}/>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums whitespace-nowrap !my-0">
                    <thead><tr>
                        <th/><th>cost</th><th>x, y (m)</th><th>λ</th><th>{t("state", "상태")}</th>
                    </tr></thead>
                    <tbody>{traces.map((trace, i) => {
                        const it = trace.result.history[Math.min(shown, trace.result.history.length - 1)]
                        return (
                            <tr key={trace.name}>
                                <td style={{color: trace.color, fontWeight: 600}}>{i === 0 ? "GN" : "LM"}</td>
                                <td>{short(it.cost)}</td>
                                <td>{positionOf(it).map(short).join(", ")}</td>
                                <td>{i === 0 ? "–" : scientific(it.lam, 0)}</td>
                                <td>{status(trace)}</td>
                            </tr>
                        )
                    })}</tbody>
                </table>
            </div>
        </div>
    )
}

export default LeastSquaresDemo
