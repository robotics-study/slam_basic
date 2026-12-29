import {useEffect, useMemo, useState} from "react";
import Space, {chain, frustum, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {inWorker} from "../../../libs/graphEngines";
import {actSimilarity, alignPoints} from "../../../libs/similarity";
import {PALETTES} from "../../../libs/trace/timeline";
import {Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import {BundleRun, Cell, Knobs, paramsOf, pose, START} from "./bundleProblem";
import {mountOf, useRoom, wallsOf} from "./scene";

// 방을 도는 로봇의 카메라 pose와 점을 틀어 놓고 bundle adjustment가 iteration마다 되돌리는 모습을 본다. 아래의 행렬은 같은
// 문제의 H와, 점을 소거한 뒤 카메라 사이에 남는 S다.

const EYE: Vec3 = [-3, -9, 10.2]
const TARGET: Vec3 = [4, 3.2, 0.5]
const Pattern = ({size, cells, colors, label}: {size: number; cells: Cell[]; colors: Record<Cell[2], string>; label: string}) => (
    <svg viewBox={`0 0 ${size} ${size}`} role="img" aria-label={label} className="w-full max-w-[220px] border border-border" shapeRendering="crispEdges">
        {cells.map(([r, c, kind]) => <rect key={`${r}-${c}`} x={c} y={r} width={1} height={1} fill={colors[kind]}/>)}
    </svg>
)

const runInWorker = inWorker("bundle_room")

const BundleDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {room, error: missing} = useRoom()
    const [knobs, setKnobs] = useState(START)
    const [found, setFound] = useState<{knobs: Knobs; run: BundleRun} | null>(null)
    const [failure, setFailure] = useState<string | null>(null)
    useEffect(() => {
        if (!room) return
        let cancelled = false
        runInWorker(room.grid, room.scenario, paramsOf(knobs))
            .then((run) => { if (!cancelled) { setFound({knobs, run}); setFailure(null) } })
            .catch((e: unknown) => { if (!cancelled) setFailure(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [room, knobs])
    const run = found?.run
    const stereo = found?.knobs.stereo ?? true
    const error = missing ?? failure
    const change = (part: Partial<Knobs>) => setKnobs((old) => ({...old, ...part}))
    const last = run ? run.steps.length - 1 : 0
    const {box, shown, playing, toggle, seek} = usePlayback(last, 500)

    // 카메라 한 대의 측정은 scale을 정하지 못하므로, monocular는 similarity transform으로 맞춘 뒤에 비교한다.
    const rows = useMemo(() => run?.bundles.map((b) => {
        const fit = alignPoints(b.poses.map((p) => p.t), run.truth.poses.map((p) => p.t), true)
        const placed = stereo ? b : {
            poses: b.poses.map((p) => ({r: p.r, t: actSimilarity(fit, p.t)})), points: b.points.map((x) => actSimilarity(fit, x)),
        }
        const rms = (from: Vec3[], to: Vec3[]) =>
            Math.sqrt(from.reduce((s, p, k) => s + p.reduce((q, x, a) => q + (x - to[k][a]) ** 2, 0), 0) / from.length)
        return {
            poses: rms(placed.poses.map((p) => p.t), run.truth.poses.map((p) => p.t)), scale: fit.s, bundle: b,
        }
    }) ?? [], [run, stereo])

    const row = rows[shown]
    const items = useMemo<SpaceItems>(() => {
        if (!room || !run || !row) return {}
        const {camera} = room
        const {poses, points} = row.bundle
        const moved = points.map((p, j): [Vec3, Vec3] => [p, run.truth.points[j]])
        return {
            ...wallsOf(room.grid, palette.wall),
            robot: {kind: "robot", pose: pose(run.truth.poses.length - 1), walked: 0, color: palette.gt, mast: mountOf(camera)},
            truth: {kind: "lines", pairs: run.truth.poses.flatMap((p) => frustum(p, camera, 0.3)), width: 0.02, color: palette.gt},
            path: {kind: "lines", pairs: chain(poses.map((p) => p.t)), width: 0.03, color: palette.est},
            estimate: {kind: "lines", pairs: poses.flatMap((p) => frustum(p, camera, 0.3)), width: 0.02, color: palette.est},
            real: {kind: "points", points: run.truth.points, radius: 0.035, color: palette.gt},
            points: {kind: "points", points, radius: 0.045, color: palette.landmark},
            errors: {kind: "lines", pairs: moved, width: 0.012, color: palette.landmark, opacity: 0.6},
        }
    }, [room, run, row, palette])

    if (error) return <p className="text-sm text-center text-muted py-8">{t("The demo could not be run", "데모를 실행하지 못했습니다")}: <code>{error}</code></p>
    if (!room || !run || !row) return <div ref={box} className="w-full aspect-[16/10] max-w-[620px] mx-auto"/>

    const colors = {pose: palette.est, point: palette.landmark, shared: palette.mark, filled: palette.wrong}
    const errors = rows.map((r, k): [number, number] => [k, Math.max(r.poses, 1e-3)])
    const width = Math.max(last, 5)
    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={groundOf(room.grid)} from={EYE} target={TARGET} width={620}
                   label={t("true and estimated camera poses and points at one iteration", "iteration 하나에서 실제와 추정한 카메라 pose, 점")}/>
            <Legend items={[
                ["▲", palette.gt, t("true cameras and points", "실제 카메라와 점")], ["▲", palette.est, t("estimated cameras", "추정한 카메라")],
                ["●", palette.landmark, t("estimated points, with a line to the true one", "추정한 점과, 실제 점까지 이은 선")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label="iteration" value={shown} max={Math.max(last, 1)} step={1} shown={`${shown} / ${last}`} onChange={(v) => seek(Math.min(v, last))}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시 정지") : t("play", "재생")}</Choice>
                <Choice chosen={knobs.stereo} onClick={() => change({stereo: true})}>stereo</Choice>
                <Choice chosen={!knobs.stereo} onClick={() => change({stereo: false})}>monocular</Choice>
                <Choice chosen={!knobs.robust} onClick={() => change({robust: false})}>{t("squared error", "제곱 오차")}</Choice>
                <Choice chosen={knobs.robust} onClick={() => change({robust: true})}>Huber</Choice>
                <Choice chosen={false} onClick={() => change({seed: knobs.seed + 1})}>{t("new errors", "오차 새로 뽑기")}</Choice>
                <Choice chosen={false} onClick={() => setKnobs(START)}>{t("reset", "초기화")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("cameras", "카메라")} value={knobs.cameras} min={2} max={12} step={1} shown={`${knobs.cameras}`} onChange={(v) => change({cameras: v})}/>
                <Slider label="noise σ" value={knobs.noise} max={3} step={0.1} shown={`${knobs.noise.toFixed(1)} px`} onChange={(v) => change({noise: v})}/>
                <Slider label={t("wrong", "틀린 비율")} value={knobs.wrong} max={0.2} step={0.01} shown={`${Math.round(100 * knobs.wrong)}%`} onChange={(v) => change({wrong: v})}/>
            </div>
            <LineChart label={t("camera position error over the iterations", "iteration에 따른 카메라 위치 오차")} at={shown}
                       x={{range: [0, width], ticks: Array.from({length: 6}, (_, k) => Math.round(k * width / 5)), label: "iteration"}}
                       y={{range: [0.001, 1], ticks: [0.001, 0.01, 0.1, 1], label: t("RMS position error of the cameras (m)", "카메라 위치의 RMS 오차 (m)"), log: true}}
                       series={[{color: palette.est, points: errors}, {color: palette.est, points: errors, dots: true}]}/>
            <p className="m-0 tabular-nums text-center">
                {t("RMS position error", "위치의 RMS 오차")} {(100 * row.poses).toFixed(1)} cm
                {!stereo && <>{" "}({t("after alignment with the scale", "scale까지 맞춘 뒤")}, <i>s</i> = {row.scale.toFixed(3)})</>}
                {" · "}{t(`${run.truth.points.length} points, ${run.observations.length} observations, ${run.wrong.filter(Boolean).length} wrong`,
                    `점 ${run.truth.points.length}개, 관측 ${run.observations.length}개, 그중 틀린 것 ${run.wrong.filter(Boolean).length}개`)}
            </p>
            <div className="grid grid-cols-2 gap-4 justify-items-center w-full max-w-[480px]">
                <figure className="m-0 w-full flex flex-col items-center gap-1">
                    <Pattern size={run.pattern.size} cells={run.pattern.h} colors={colors} label={t("nonzero blocks of H", "H에서 0이 아닌 블록")}/>
                    <figcaption className="text-center">{t("H, free cameras first, then points", "H. 고정하지 않은 카메라 다음에 점")}</figcaption>
                </figure>
                <figure className="m-0 w-full flex flex-col items-center gap-1">
                    <Pattern size={run.pattern.cameras} cells={run.pattern.reduced} colors={colors} label={t("nonzero blocks of S", "S에서 0이 아닌 블록")}/>
                    <figcaption className="text-center">{t("S, cameras only", "S. 카메라만 남는다")}</figcaption>
                </figure>
            </div>
            <Legend items={[
                ["■", palette.est, t("camera", "카메라")], ["■", palette.landmark, t("point", "점")],
                ["■", palette.mark, t("the camera sees the point", "카메라가 점을 봄")], ["■", palette.wrong, t("the cameras share a point", "두 카메라가 함께 보는 점이 있음")],
            ]}/>
        </div>
    )
}

export default BundleDemo
