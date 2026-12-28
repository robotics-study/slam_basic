import {useEffect, useMemo, useState} from "react";
import {ellipse} from "../../3d/ellipse";
import Field, {Layers, RowCol, XY} from "../../3d/Field";
import {groundOf} from "../../player/SlamField";
import {deadReckoning} from "../../../libs/algorithms/slam-problem";
import {poseInformation, toPose} from "../../../libs/factors";
import {buildSystem, factorize, optimize} from "../../../libs/leastSquares";
import {ateRmse} from "../../../libs/metrics";
import {PoseEstimate} from "../../../libs/poseGaussian";
import {PoseGraph} from "../../../libs/poseGraph";
import {episodeOf} from "../../../libs/sim";
import {LoadedScenario, loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose, Twist} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Slider, usePlayback} from "./controls";

// 한 바퀴 도는 주행에서 odometry만 쓴 추정과 loop closure까지 쓴 추정을 비교한다. 두 추정의 2σ 타원은 각각
// covariance 전파와 normal equation의 역행렬에서 구한다.

const SCENARIO = "loop01_ring"
const HEADING_NOISE = [0.01, 0.035, 0.07]
const ELLIPSE_EVERY = 7
const JACKAL = 0.7          // 지도에서 알아보기 쉽도록 실제(0.51 m)보다 크게 그린다
const WALL = 0.35

interface Run {
    truth: Pose[]
    odometry: PoseEstimate[]
    // t번째 원소는 스텝 t까지의 측정을 모두 써서 구한 trajectory다.
    corrected: PoseEstimate[][]
    closures: Array<{i: number; t: number}>
}

function simulate({grid, scenario}: LoadedScenario, sigmaTheta: number, seed: number): Run {
    const {steps} = episodeOf(grid, {
        ...scenario, seed, odom_noise: {...scenario.odom_noise, sigma_theta: sigmaTheta},
    })
    const noise = scenario.loop_closures
    if (!noise) throw new Error(`${SCENARIO} has no loop_closures`)
    const truth = steps.map((s) => s.gt)
    const sigmaXy = scenario.odom_noise.sigma_xy
    const moves = steps.flatMap((s): Twist[] => s.odom ? [s.odom] : [])
    const odometry = deadReckoning(truth[0], moves, sigmaXy, sigmaTheta)
    const graph = new PoseGraph(truth[0], poseInformation(sigmaXy, sigmaTheta),
        poseInformation(noise.sigma_xy, noise.sigma_theta))
    const corrected = steps.map((step, t) => {
        graph.addStep(step)
        // 루프가 없으면 odometry edge를 모두 만족하는 dead reckoning이 곧 최솟값이다.
        if (graph.loops.length === 0) return odometry.slice(0, t + 1)
        const variables = graph.variables()
        const {state} = optimize(variables, graph.residuals)
        const factor = factorize(buildSystem(variables, graph.residuals, state))
        return state.map((x, k) => ({
            pose: toPose(x), covariance: k === 0 || !factor ? odometry[0].covariance : factor.covariance(k, k),
        }))
    })
    return {truth, odometry, corrected, closures: steps.flatMap((s) => (s.loops ?? []).map(({i}) => ({i, t: s.t})))}
}

const xy = ({pose}: PoseEstimate): XY => [pose[0], pose[1]]

const LoopDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [error, setError] = useState<string | null>(null)
    const [sigmaTheta, setSigmaTheta] = useState(HEADING_NOISE[1])
    const [draw, setDraw] = useState(0)
    const [closing, setClosing] = useState(true)
    const [ellipses, setEllipses] = useState(true)

    useEffect(() => {
        let cancelled = false
        loadScenario(SCENARIO).then((l) => { if (!cancelled) setLoaded(l) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [])

    const run = useMemo(() => loaded && simulate(loaded, sigmaTheta, loaded.scenario.seed + draw), [loaded, sigmaTheta, draw])
    const last = run ? run.truth.length - 1 : 0
    const {box, shown, playing, toggle, replay, seek} = usePlayback(last, 110)

    const walls = useMemo<Layers>(() => loaded ? {
        walls: {
            kind: "cells", height: WALL, color: palette.wall,
            cells: loaded.grid.occupied.flatMap((full, i): RowCol[] =>
                full ? [[Math.floor(i / loaded.grid.width), i % loaded.grid.width]] : []),
        },
    } : {}, [loaded, palette])

    const moving = useMemo<Layers>(() => {
        if (!run) return {}
        const estimates: Array<[string, string, PoseEstimate[]]> = [
            ["odometry", palette.wrong, run.odometry.slice(0, shown + 1)],
            ...(closing ? [["corrected", palette.est, run.corrected[shown]] as [string, string, PoseEstimate[]]] : []),
        ]
        const nodes = closing ? run.corrected[shown] : []
        return {
            truth: {
                kind: "line", points: run.truth.slice(0, shown + 1).map((p): XY => [p[0], p[1]]), width: 0.035,
                dash: [0.14, 0.11], z: 0.02, color: palette.gt, opacity: 0.8,
            },
            ...Object.fromEntries(estimates.flatMap(([name, color, path], n) => [
                [`${name} path`, {kind: "line", points: path.map(xy), width: 0.05, z: 0.03 + 0.01 * n, color}],
                [`${name} ellipses`, ellipses && {
                    kind: "segments", width: 0.025, z: 0.03 + 0.01 * n, color, opacity: 0.8,
                    pairs: path.flatMap((p, k) =>
                        k === shown || k % ELLIPSE_EVERY === 0 ? ellipse(xy(p), p.covariance) : []),
                }],
            ] as Array<[string, Layers[string]]>)),
            closures: {
                kind: "segments", width: 0.06, z: 0.06, color: palette.loop,
                pairs: closing ? run.closures.filter((c) => c.t <= shown).map(({i, t: k}): [XY, XY] => [xy(nodes[i]), xy(nodes[k])]) : [],
            },
            ...Object.fromEntries(estimates.map(([name, color, path]) =>
                [`${name} robot`, {kind: "robot", pose: path[shown].pose, length: JACKAL, color, ghost: true}])),
            robot: {kind: "robot", pose: run.truth[shown], length: JACKAL},
        }
    }, [run, shown, closing, ellipses, palette])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>

    const row = (path: PoseEstimate[]) => {
        const [now, truth] = [path[shown], run!.truth]
        const {covariance: p, pose} = now
        return [
            Math.hypot(pose[0] - truth[shown][0], pose[1] - truth[shown][1]),
            Math.sqrt(p[0][0] + p[1][1]),
            ateRmse(path.slice(0, shown + 1).map((e) => e.pose), truth.slice(0, shown + 1)),
        ]
    }
    const rows: Array<[string, string, number[]]> = run ? [
        [t("odometry only", "odometry만"), palette.wrong, row(run.odometry)],
        ...(closing ? [[t("with loop closure", "loop closure 사용"), palette.est, row(run.corrected[shown])] as [string, string, number[]]] : []),
    ] : []
    const restart = (change: () => void) => {
        change()
        replay()
    }

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 420}}>
            {loaded && <Field ground={groundOf(loaded.grid)} width={620} layers={{...walls, ...moving}}
                              label={t("a loop driven once, with both estimates and their uncertainty",
                                  "한 바퀴 도는 주행과 두 추정, 그리고 각각의 불확실성")}/>}
            <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5">
                {[["- -", palette.gt, t("true path", "실제 경로")], ["●", palette.wrong, t("odometry only", "odometry만")],
                    ...(closing ? [["●", palette.est, t("with loop closure", "loop closure 사용")], ["●", palette.loop, "loop closure"]] : []),
                    ...(ellipses ? [["◯", palette.mark, t("2σ of the position", "위치의 2σ")]] : []),
                ].map(([sign, color, label]) => (
                    <span key={label}><b aria-hidden="true" style={{color}}>{sign}</b> {label}</span>
                ))}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("step", "스텝")} value={shown} max={last} step={1} shown={`${shown} / ${last}`} onChange={seek}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={closing} onClick={() => setClosing(!closing)}>loop closure</Choice>
                <Choice chosen={ellipses} onClick={() => setEllipses(!ellipses)}>{t("uncertainty", "불확실성")}</Choice>
                <Choice chosen={false} onClick={() => restart(() => setDraw(draw + 1))}>{t("draw new noise", "노이즈 다시 뽑기")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("heading noise per step", "스텝당 heading noise")}</span>
                {HEADING_NOISE.map((v) => (
                    <Choice key={v} chosen={v === sigmaTheta} onClick={() => restart(() => setSigmaTheta(v))}>{v} rad</Choice>
                ))}
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th/>
                        <th>{t("error now (m)", "현재 오차 (m)")}</th>
                        <th>{t("predicted σ (m)", "예측한 σ (m)")}</th>
                        <th>{t("path RMSE (m)", "경로 RMSE (m)")}</th>
                    </tr></thead>
                    <tbody>{rows.map(([name, color, values]) => (
                        <tr key={name}>
                            <td style={{color, fontWeight: 600}}>{name}</td>
                            {values.map((v, k) => <td key={k}>{v.toFixed(2)}</td>)}
                        </tr>
                    ))}</tbody>
                </table>
            </div>
        </div>
    )
}

export default LoopDemo
