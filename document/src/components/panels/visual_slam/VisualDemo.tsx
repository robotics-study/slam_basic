import {useEffect, useMemo, useState} from "react";
import Space, {chain, frustum, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {inWorker} from "../../../libs/graphEngines";
import {useTr} from "../../../libs/i18n";
import {lift, multiply} from "../../../libs/se3";
import {actSimilarity} from "../../../libs/similarity";
import {LoadedScenario, loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {mountOf, wallsOf} from "../visual_geometry/scene";
import {Algorithm, errorsOf, fitTo, Knobs, paramsOf, rmsOf, START, VisualRun} from "./visualProblem";

// 로봇이 방을 한 바퀴 넘게 도는 동안 지도가 자라는 모습. 두 페이지가 같은 데모를 쓰고, 알고리즘마다 조절할 것만 다르다.

const SCENARIO = "room03_camera_loop"
const EYE: Vec3 = [-3, -9, 10.8]
const TARGET: Vec3 = [4, 3.2, 0.3]

const runInWorker = inWorker("visual_slam")

const VisualDemo = ({algorithm}: {algorithm: Algorithm}) => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [loaded, setLoaded] = useState<LoadedScenario | null>(null)
    const [knobs, setKnobs] = useState<Knobs>(START)
    const [found, setFound] = useState<{knobs: Knobs; run: VisualRun} | null>(null)
    const [error, setError] = useState<string | null>(null)
    const [aligned, setAligned] = useState(false)
    const orb = algorithm === "orb_slam"
    useEffect(() => {
        let cancelled = false
        loadScenario(SCENARIO).then((l) => { if (!cancelled) setLoaded(l) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [])
    useEffect(() => {
        if (!loaded) return
        let cancelled = false
        runInWorker(loaded.grid, loaded.scenario, paramsOf(algorithm, knobs))
            .then((run) => { if (!cancelled) { setFound({knobs, run}); setError(null) } })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [loaded, algorithm, knobs])
    const run = found?.run
    const last = Math.max((run?.steps.length ?? 1) - 1, 0)
    const {box, shown, playing, toggle, seek} = usePlayback(last, 250)
    const change = (part: Partial<Knobs>) => setKnobs((old) => ({...old, ...part}))

    const view = useMemo(() => {
        const step = run?.steps[shown]
        if (!run || !step || !found) return null
        const fit = aligned ? fitTo(step.path, run.truth, !found.knobs.stereo) : null
        const place = (p: Vec3): Vec3 => fit ? actSimilarity(fit, p) : p
        const pose = ({r, t}: Pose3): Pose3 => fit ? {r: multiply(fit.r, r), t: place(t)} : {r, t}
        return {
            step, path: step.path.map(pose), points: step.points.map(place),
            error: errorsOf(step.path.map((p) => p.t), run.truth, fit), live: errorsOf(run.live.slice(0, shown + 1), run.truth, fit),
            scale: fitTo(step.path, run.truth, true)?.s ?? 1,
        }
    }, [run, found, shown, aligned])

    const items = useMemo<SpaceItems>(() => {
        const camera = loaded?.scenario.camera
        if (!loaded || !run || !view || !camera) return {}
        const {path, points, step} = view
        const at = (k: number): Vec3 => path[step.keyframes[k]].t
        const pairs = (edges: Array<[number, number]>) => edges.map(([i, j]): [Vec3, Vec3] => [at(i), at(j)])
        return {
            ...wallsOf(loaded.grid, palette.wall),
            robot: {kind: "robot", pose: lift(run.bodies[shown]), walked: run.distance[shown], color: palette.gt, mast: mountOf(camera)},
            truth: {kind: "lines", pairs: chain(run.truth.slice(0, shown + 1).map((p) => p.t)), width: 0.03, color: palette.gt},
            path: {kind: "lines", pairs: chain(path.map((p) => p.t)), width: 0.03, color: palette.est},
            keyframes: {kind: "lines", pairs: step.keyframes.flatMap((k) => frustum(path[k], camera, 0.16)), width: 0.012, color: palette.est, opacity: 0.7},
            camera: {kind: "lines", pairs: frustum(path[shown], camera, 0.4), width: 0.025, color: palette.est},
            points: {kind: "points", points, radius: 0.04, color: palette.landmark},
            graph: {kind: "lines", pairs: pairs(step.edges), width: 0.012, color: palette.mark, opacity: 0.6},
            closures: {kind: "lines", pairs: pairs(step.closures), width: 0.05, color: palette.wrong},
        }
    }, [loaded, run, view, shown, palette])

    if (error) return <p className="text-sm text-center text-muted py-8">{t("The demo could not be run", "데모를 실행하지 못했습니다")}: <code>{error}</code></p>
    if (run && !view) return (
        <div className="flex flex-col items-center gap-2 py-8 text-sm text-muted">
            <p className="m-0">{t("The estimate diverged at the start.", "추정이 시작하자마자 발산했습니다.")}</p>
            <Choice chosen={false} onClick={() => setKnobs(START)}>{t("reset", "초기화")}</Choice>
        </div>
    )
    if (!loaded || !run || !view) return <div ref={box} className="w-full aspect-[16/10] max-w-[620px] mx-auto"/>

    const {step} = view, total = run.distance[run.distance.length - 1]
    const curve = (values: number[]) => values.map((e, k): [number, number] => [run.distance[k], Math.min(Math.max(e, 1e-3), 10)])
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={groundOf(loaded.grid)} from={EYE} target={TARGET} width={620}
                   label={t("a robot in a room, the true and the estimated path of its camera, keyframes and map points", "방 안의 로봇, 카메라의 실제 경로와 추정한 경로, keyframe과 지도 점")}/>
            <Legend items={[
                ["■", palette.gt, t("true path of the camera", "카메라의 실제 경로")], ["■", palette.est, t("estimated path and keyframes", "추정한 경로와 keyframe")],
                ["●", palette.landmark, t("map points", "지도 점")],
                ...(orb ? [["■", palette.mark, "essential graph"], ["■", palette.wrong, "loop closure"]] as Array<[string, string, string]> : []),
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label="frame" value={shown} max={Math.max(last, 1)} step={1} shown={`${shown} / ${last}`} onChange={(v) => seek(Math.min(v, last))}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시 정지") : t("play", "재생")}</Choice>
                <Choice chosen={knobs.stereo} onClick={() => change({stereo: true})}>stereo</Choice>
                <Choice chosen={!knobs.stereo} onClick={() => change({stereo: false})}>monocular</Choice>
                {orb && <Choice chosen={knobs.loops} onClick={() => change({loops: !knobs.loops})}>loop closing</Choice>}
                {orb && knobs.loops && <Choice chosen={knobs.full} onClick={() => change({full: !knobs.full})}>full bundle adjustment</Choice>}
                <Choice chosen={aligned} onClick={() => setAligned(!aligned)}>{t("align with the truth", "실제 경로에 맞추기")}</Choice>
                <Choice chosen={false} onClick={() => change({seed: knobs.seed % 1000 + 1})}>{t("new errors", "오차 새로 뽑기")}</Choice>
                <Choice chosen={false} onClick={() => { setKnobs(START); setAligned(false) }}>{t("reset", "초기화")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label="noise σ" value={knobs.noise} min={0} max={3} step={0.25} shown={`${knobs.noise.toFixed(2)} px`} onChange={(v) => change({noise: v})}/>
                <Slider label={t("wrong", "틀린 비율")} value={knobs.wrong} max={0.4} step={0.05} shown={`${Math.round(100 * knobs.wrong)}%`} onChange={(v) => change({wrong: v})}/>
                {!orb && <Slider label="window" value={knobs.window} min={2} max={10} step={1} shown={`${knobs.window}`} onChange={(v) => change({window: v})}/>}
                {!knobs.stereo && <Slider label={t("first move", "첫 이동")} value={knobs.first} max={1} step={0.1}
                                          shown={knobs.first > 0 ? `${knobs.first.toFixed(1)} m` : "odometry"} onChange={(v) => change({first: v})}/>}
            </div>
            <LineChart label={t("position error of the camera over the distance", "달린 거리에 따른 카메라의 위치 오차")} at={run.distance[shown]}
                       x={{range: [0, Math.ceil(total)], ticks: [0, 2, 4, 6, 8, 10, 12].filter((v) => v <= Math.ceil(total)), label: t("distance (m)", "거리 (m)")}}
                       y={{range: [0.001, 10], ticks: [0.001, 0.01, 0.1, 1, 10], label: t("position error (m)", "위치 오차 (m)"), log: true}}
                       series={[{color: palette.landmark, points: curve(view.live)}, {color: palette.est, points: curve(view.error)}]}/>
            <Legend items={[
                ["■", palette.landmark, t("when the frame arrived", "frame이 들어온 때의 추정")],
                ["■", palette.est, t("with the present map", "지금의 지도로 고친 추정")],
            ]}/>
            <p className="m-0 tabular-nums text-center">
                ATE RMSE {(100 * rmsOf(view.error)).toFixed(1)} cm{aligned ? t(" after alignment", " (맞춘 뒤)") : ""}
                {!knobs.stereo && <>{" · "}{t("true scale / estimated scale", "실제 scale / 추정한 scale")} = {view.scale.toFixed(2)}</>}
                {run.drift && <>{" · "}{aligned
                    ? t("whole run without alignment, error per 1 m", "맞추지 않은 전체 경로의 1 m당 오차")
                    : t("whole run, error per 1 m", "전체 경로의 1 m당 오차")} {(100 * run.drift.translation).toFixed(1)} cm, {(run.drift.rotation * 180 / Math.PI).toFixed(2)}°</>}
                <br/>
                {t(`${step.keyframes.length} keyframes, ${step.points.length} points`, `keyframe ${step.keyframes.length}개, 점 ${step.points.length}개`)}
                {orb && t(`, ${step.closures.length} loops`, `, loop ${step.closures.length}개`)}
                {step.lost && t(" · tracking lost in this frame", " · 이 frame에서 tracking을 잃음")}
                {!run.finite && t(" · the estimate diverged after this run of frames", " · 이 뒤로 추정이 발산함")}
            </p>
        </div>
    )
}

export default VisualDemo
