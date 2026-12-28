import {useEffect, useMemo, useState} from "react";
import Field, {Layers, RowCol, XY} from "../../3d/Field";
import {groundOf} from "../../player/SlamField";
import LineChart from "../LineChart";
import {STRATEGIES, Strategy, SWEEP, SweepRow, WindowRun} from "../../../libs/algorithms/sliding-window";
import {wrap} from "../../../libs/geometry";
import {inWorker} from "../../../libs/graphEngines";
import {LoadedScenario, loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";

// 창의 크기와 오래된 pose를 처리하는 방식을 바꾸어 가며 heading의 오차와 추정한 2σ, 위치 오차, 계산 시간을 비교한다.

const SCENARIO = "loop01_ring"
const START_SIGMA = [0.01, 0.2]
const JACKAL = 0.7          // 지도에서 알아보기 쉽도록 실제(0.51 m)보다 크게 그린다
const WALL = 0.35
const [SMALLEST, LARGEST] = [SWEEP[0], SWEEP[SWEEP.length - 1]]

// 앞의 실행을 버릴 수 있도록 worker를 따로 둔다.
const runInWorker = inWorker("sliding_window")
const sweepInWorker = inWorker("window_sweep")

const xy = (p: Pose): XY => [p[0], p[1]]
const newest = (poses: Pose[]) => poses[poses.length - 1]

const SlidingWindowDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [error, setError] = useState<string | null>(null)
    const [window, setWindow] = useState(5)
    const [strategy, setStrategy] = useState<Strategy>("marginalized")
    const [sigmaStart, setSigmaStart] = useState(START_SIGMA[1])
    const [draw, setDraw] = useState(0)
    const [run, setRun] = useState<WindowRun | null>(null)
    const [sweep, setSweep] = useState<SweepRow[]>([])

    useEffect(() => {
        let cancelled = false
        const fail = (e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) }
        loadScenario(SCENARIO).then((l) => { if (!cancelled) setLoaded(l) }).catch(fail)
        return () => { cancelled = true }
    }, [])
    useEffect(() => {
        if (!loaded) return
        let cancelled = false
        const params = {window, strategy, sigma_start: sigmaStart, seed: loaded.scenario.seed + draw}
        runInWorker(loaded.grid, loaded.scenario, params)
            .then((r) => { if (!cancelled) { setRun(r); setError(null) } })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [loaded, window, strategy, sigmaStart, draw])
    useEffect(() => {
        if (!loaded) return
        let cancelled = false
        sweepInWorker(loaded.grid, loaded.scenario, {sigma_start: sigmaStart, seed: loaded.scenario.seed + draw})
            .then((r) => { if (!cancelled) setSweep(r) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [loaded, sigmaStart, draw])

    const last = run ? run.truth.length - 1 : 0
    const {box, shown, playing, toggle, replay, seek} = usePlayback(last, 110)
    const colorOf: Record<Strategy, string> = {fixed: palette.landmark, marginalized: palette.wrong, first_estimates: palette.est}
    const nameOf: Record<Strategy, string> = {
        fixed: t("oldest pose held fixed", "가장 오래된 pose 고정"), marginalized: t("prior, relinearized", "prior, 다시 선형화"),
        first_estimates: t("prior, first estimates", "prior, 첫 추정값에서 선형화"),
    }
    const color = colorOf[strategy]

    const walls = useMemo<Layers>(() => loaded ? {
        walls: {
            kind: "cells", height: WALL, color: palette.wall,
            cells: loaded.grid.occupied.flatMap((full, i): RowCol[] =>
                full ? [[Math.floor(i / loaded.grid.width), i % loaded.grid.width]] : []),
        },
        landmarks: {kind: "posts", points: loaded.scenario.landmarks ?? [], radius: 0.1, height: 0.5, color: palette.gt},
    } : {}, [loaded, palette])

    const moving = useMemo<Layers>(() => {
        if (!run) return {}
        const {poses, landmarks, covariance} = run.frames[shown]
        const [x, y, theta] = newest(poses)
        const spread = 2 * Math.sqrt(covariance[2][2])
        const ray = (angle: number): [XY, XY] => [[x, y], [x + 2.2 * Math.cos(angle), y + 2.2 * Math.sin(angle)]]
        const summarized = strategy !== "fixed" && shown >= poses.length
        return {
            truth: {
                kind: "line", points: run.truth.slice(0, shown + 1).map(xy), width: 0.035, dash: [0.14, 0.11], z: 0.02,
                color: palette.gt, opacity: 0.8,
            },
            past: {
                kind: "line", points: run.frames.slice(0, shown + 1).map((f) => xy(newest(f.poses))), width: 0.03, z: 0.03, color, opacity: 0.45,
            },
            window: {kind: "line", points: poses.map(xy), width: 0.07, z: 0.05, color},
            poses: {kind: "dots", points: poses.map(xy), radius: 0.11, z: 0.07, color},
            prior: summarized && {
                kind: "segments", width: 0.045, z: 0.04, color: palette.map, opacity: 0.8,
                pairs: landmarks.map(([, p]): [XY, XY] => [xy(poses[0]), p]),
            },
            estimated: {kind: "dots", points: landmarks.map(([, p]) => p), radius: 0.16, z: 0.1, color},
            heading: {kind: "segments", width: 0.05, z: 0.08, color, pairs: [ray(theta - spread), ray(theta + spread)]},
            ghost: {kind: "robot", pose: newest(poses), length: JACKAL, color, ghost: true},
            robot: {kind: "robot", pose: run.truth[shown], length: JACKAL},
        }
    }, [run, shown, strategy, color, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const headings = run?.frames.map(({poses, covariance}, k) => ({
        error: wrap(newest(poses)[2] - run.truth[k][2]), bound: 2 * Math.sqrt(covariance[2][2]),
    })) ?? []
    const limit = sigmaStart === START_SIGMA[0] ? 0.3 : 0.8
    const curve = (value: (h: {error: number; bound: number}) => number) => headings.map((h, k): [number, number] => [k, value(h)])
    const swept = (value: (r: SweepRow) => number) => STRATEGIES.map((s) => ({
        color: colorOf[s], points: sweep.filter((r) => r.strategy === s).map((r): [number, number] => [r.window, value(r)]),
    }))
    const sizes = {range: [SMALLEST, LARGEST] as [number, number], ticks: SWEEP, label: t("poses in the window", "창의 pose 수"), log: true}
    const slowest = Math.max(1, ...sweep.map((r) => r.msPerStep))
    const farthest = Math.max(0.5, ...sweep.map((r) => r.rmse))
    const rounded = (v: number) => v < 10 ? v.toFixed(1) : v.toFixed(0)
    const now = headings[shown]
    const restart = (change: () => void) => {
        change()
        replay()
    }
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Field ground={groundOf(loaded.grid)} width={620} layers={{...walls, ...moving}}
                              label={t("the window of poses, the landmarks and the estimated heading with its 2σ range",
                                  "창 안의 pose와 landmark, 추정한 heading과 2σ 범위")}/>}
            <Legend items={[
                ["- -", palette.gt, t("true path", "실제 경로")], ["●", color, t("window and landmark estimates", "창 안의 pose와 landmark 추정")],
                ["∠", color, t("2σ of the heading", "heading의 2σ")],
                ...(strategy === "fixed" ? [] : [["━", palette.map, t("variables joined by the prior", "prior로 이어진 변수")] as [string, string, string]]),
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("step", "스텝")} value={shown} max={last} step={1} shown={`${shown} / ${last}`} onChange={seek}/>
                <Slider label={t("window", "창의 크기")} value={window} min={SMALLEST} max={LARGEST} step={1} shown={String(window)} onChange={setWindow}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                {STRATEGIES.map((s) => <Choice key={s} chosen={s === strategy} onClick={() => setStrategy(s)}>{nameOf[s]}</Choice>)}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("σ of the start heading", "시작 heading의 σ")}</span>
                {START_SIGMA.map((v) => (
                    <Choice key={v} chosen={v === sigmaStart} onClick={() => restart(() => setSigmaStart(v))}>{v} rad</Choice>
                ))}
                <Choice chosen={false} onClick={() => restart(() => setDraw(draw + 1))}>{t("draw new noise", "노이즈 다시 뽑기")}</Choice>
            </div>
            <div className="text-center tabular-nums min-h-[1.5em]">
                {now && t(`heading error ${now.error.toFixed(3)} rad, claimed 2σ ${now.bound.toFixed(3)} rad`,
                    `heading 오차 ${now.error.toFixed(3)} rad, 추정한 2σ ${now.bound.toFixed(3)} rad`)}
            </div>
            <LineChart at={shown} height={180} label={t("heading error and its claimed 2σ range over the steps", "스텝에 따른 heading 오차와 추정한 2σ 범위")}
                       x={{range: [0, Math.max(1, last)], ticks: [0, 10, 20, 30, 40, 50], label: t("step", "스텝")}}
                       y={{range: [-limit, limit], ticks: [-limit, 0, limit], label: t("heading error (rad), dashed: ±2σ", "heading 오차 (rad), 점선은 ±2σ")}}
                       series={[
                           {color, dash: "5 4", points: curve((h) => h.bound)}, {color, dash: "5 4", points: curve((h) => -h.bound)},
                           {color: palette.gt, points: curve((h) => h.error)},
                       ]}/>
            <div className="grid grid-cols-1 md:grid-cols-2 gap-3 w-full max-w-[760px] justify-items-center">
                <LineChart at={window} height={180} label={t("position error against the size of the window", "창의 크기에 따른 위치 오차")} x={sizes}
                           y={{range: [0, farthest], ticks: [0, farthest / 2, farthest], label: t("position RMSE (m)", "위치 RMSE (m)"), show: (v) => v.toFixed(2)}}
                           series={swept((r) => r.rmse)}/>
                <LineChart at={window} height={180} label={t("time per step against the size of the window", "창의 크기에 따른 스텝당 시간")} x={sizes}
                           y={{range: [0, slowest], ticks: [0, slowest / 2, slowest], label: t("time per step in this browser (ms)", "이 브라우저에서 잰 스텝당 시간 (ms)"), show: rounded}}
                           series={swept((r) => r.msPerStep)}/>
            </div>
            <Legend items={STRATEGIES.map((s) => ["━", colorOf[s], nameOf[s]])}/>
        </div>
    )
}

export default SlidingWindowDemo
