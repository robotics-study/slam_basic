import {useDeferredValue, useMemo, useState} from "react";
import Space, {frustum, SpaceItems} from "../../3d/Space";
import {groundOf} from "../../player/SlamField";
import {epnp, estimateCameraPose, p3p, pixelError, poseCovariance} from "../../../libs/algorithms/perspective-n-point";
import {angleBetween} from "../../../libs/algorithms/lie-groups";
import {cameraPose, project} from "../../../libs/camera";
import {congruence, rows3} from "../../../libs/linalg";
import {cholesky} from "../../../libs/leastSquares";
import {Rng} from "../../../libs/rng";
import {actInverse, fromDegrees} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Point, Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import ImagePlane, {ImageCurve, ImageMark} from "./ImagePlane";
import {mountOf, normalizedOf, Room, sightsOf, useRoom, wallsOf} from "./scene";

// 지도에 있는 3D 점과 그 상의 match로 로봇이 든 카메라의 pose를 구한다. 점 세 개로는 해가 여러 개 나오고 넷째 점이 이를
// 가려낸다. 점이 많으면 EPnP와, RANSAC 뒤에 reprojection error를 최소화한 결과를 비교한다.

const EYE: Vec3 = [-6.5, -8.5, 8.5]
const TARGET: Vec3 = [3.7, 3.2, 0.7]
const THRESHOLD = 3         // inlier로 보는 reprojection error의 한계(px)
const MAX_TRIALS = 400
const STEP = 0.2            // Go2 보행 위상에 쓰는 길이의 눈금(m)
// 수 cm인 위치의 불확실성은 방 크기의 장면에서 보이지 않아 늘여 그린다.
const SPREAD = 10

interface Knobs {
    x: number
    heading: number
    count: number
    noise: number
    outliers: number
    seed: number
}

const START: Knobs = {x: 2.6, heading: 80, count: 20, noise: 1, outliers: 0.2, seed: 1}

interface Match {
    id: number
    pixel: Point
    wrong: boolean
}

function observe(room: Room, {x, heading, count, noise, outliers, seed}: Knobs) {
    const body = fromDegrees([x, 1.5, 0, 0, 0, heading])
    const truth = cameraPose(body, room.camera)
    const rng = new Rng(seed)
    const sights = sightsOf(room, room.camera, truth)
    rng.shuffle(sights)
    const wrongCount = Math.round(outliers * Math.min(count, sights.length))
    const matches = sights.slice(0, count).map(({id, pixel: [u, v]}, k): Match => {
        const wrong = k >= Math.min(count, sights.length) - wrongCount
        if (wrong) return {id, pixel: [rng.uniform01() * room.camera.width, rng.uniform01() * room.camera.height], wrong}
        const noisy = u + rng.gaussian(0, noise)
        return {id, pixel: [noisy, v + rng.gaussian(0, noise)], wrong}
    })
    return {body, truth, matches}
}

interface Estimate {
    pose: Pose3
    inliers: Set<number> | null
}

function solve(room: Room, knobs: Knobs, minimal: boolean) {
    const {camera} = room
    const seen = observe(room, minimal ? {...knobs, count: 4, outliers: 0} : knobs)
    const points = seen.matches.map((m) => room.points[m.id]), pixels = seen.matches.map((m) => m.pixel)
    const rays = pixels.map((z) => normalizedOf(camera, z))
    if (minimal) {
        const solutions = points.length < 4 ? [] : p3p(points.slice(0, 3), rays.slice(0, 3))
            .map((pose) => ({pose, check: pixelError(camera, pose, points[3], pixels[3])}))
            .sort((a, b) => a.check - b.check)
        return {...seen, points, solutions, linear: null, robust: null, covariance: null}
    }
    const linear: Estimate | null = points.length < 5 ? null : wrap(epnp(points, rays))
    const found = estimateCameraPose(camera, points, pixels, THRESHOLD, new Rng(knobs.seed + 100), 0.99, MAX_TRIALS)
    const robust = found && {...wrap(found.refined), inliers: new Set(found.inliers), trials: found.trials.length}
    const covariance = found && knobs.noise > 0
        ? poseCovariance(camera, found.inliers.map((i) => points[i]), found.refined, knobs.noise) : null
    return {...seen, points, solutions: [], linear, robust, covariance}
}

function wrap(pose: Pose3): Estimate
function wrap(pose: Pose3 | null): Estimate | null
function wrap(pose: Pose3 | null): Estimate | null {
    return pose && {pose, inliers: null}
}

const PnpDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const {room, error} = useRoom()
    const [knobs, setKnobs] = useState(START)
    const [minimal, setMinimal] = useState(true)
    const [chosen, setChosen] = useState(0)
    const settled = useDeferredValue(knobs)
    const run = useMemo(() => room && solve(room, settled, minimal), [room, settled, minimal])
    const change = (part: Partial<Knobs>) => {
        setKnobs((old) => ({...old, ...part}))
        setChosen(0)
    }

    const picked = run && run.solutions.length > 0 ? Math.min(chosen, run.solutions.length - 1) : 0
    const items = useMemo<SpaceItems>(() => {
        if (!room || !run) return {}
        const {camera} = room
        const {body, truth, points, solutions, linear, robust, covariance} = run
        const shown = minimal ? solutions[picked]?.pose : robust?.pose
        const inlier = (i: number) => minimal || !robust || robust.inliers.has(i)
        // covariance의 앞 3×3은 카메라 축에서 본 위치의 불확실성이다.
        const block = shown && covariance && congruence(rows3(shown.r), covariance.slice(0, 3).map((row) => row.slice(0, 3)))
        const factor = block && cholesky(block)
        return {
            ...wallsOf(room.grid, palette.wall),
            robot: {kind: "robot", pose: body, walked: Math.round(knobs.x / STEP) * STEP, color: palette.gt, mast: mountOf(camera)},
            truth: {kind: "lines", pairs: frustum(truth, camera, 0.5), width: 0.03, color: palette.gt},
            others: minimal && {kind: "lines", pairs: solutions.flatMap((s, k) => k === picked ? [] : frustum(s.pose, camera, 0.4)), width: 0.02, color: palette.mark},
            linear: linear && {kind: "lines", pairs: frustum(linear.pose, camera, 0.45), width: 0.02, color: palette.wrong},
            estimate: shown && {kind: "lines", pairs: frustum(shown, camera, 0.5), width: 0.03, color: palette.particle},
            rays: shown && {kind: "lines", pairs: points.slice(0, minimal ? 3 : 0).map((p): [Vec3, Vec3] => [shown.t, p]), width: 0.02, color: palette.particle},
            uncertainty: shown && factor && {kind: "ellipsoid", center: shown.t, factor: factor.map((row) => row.map((x) => SPREAD * x)), sigmas: 2, color: palette.particle, opacity: 0.3},
            used: {kind: "points", points: points.filter((_, i) => inlier(i) && !(minimal && i === 3)), radius: 0.06, color: palette.particle},
            check: minimal && points.length > 3 && {kind: "points", points: [points[3]], radius: 0.08, color: palette.landmark},
            rejected: {kind: "points", points: points.filter((_, i) => !inlier(i)), radius: 0.06, color: palette.wrong},
        }
    }, [room, run, minimal, picked, palette, knobs.x])

    if (error) return <p className="text-sm text-center text-muted py-8">{t("The room could not be loaded", "방을 불러오지 못했습니다")}: <code>{error}</code></p>
    if (!room || !run) return <div className="w-full aspect-[16/10] max-w-[620px] mx-auto"/>

    const {camera} = room
    const {truth, matches, points, solutions, linear, robust} = run
    const shown = minimal ? solutions[picked]?.pose : robust?.pose
    const colorOf = (i: number) => minimal
        ? i === 3 ? palette.landmark : palette.particle
        : robust?.inliers.has(i) ? palette.particle : palette.wrong
    const marks = matches.map((m, i): ImageMark => ({at: m.pixel, color: colorOf(i)}))
    // 추정한 pose로 투영한 위치까지 이은 선이 reprojection error다.
    const curves = matches.flatMap((m, i): ImageCurve[] => {
        const p = shown && actInverse(shown, points[i])
        return p && p[2] > 0.05 ? [{points: [m.pixel, project(camera, p)], color: colorOf(i), opacity: 0.7}] : []
    })
    const position = (pose: Pose3) => Math.hypot(...pose.t.map((v, k) => v - truth.t[k]))
    const turned = (pose: Pose3) => angleBetween(pose.r, truth.r) * 180 / Math.PI
    const row = (name: string, estimate: Estimate | null, note: string) => (
        <tr key={name}>
            <td>{name}</td><td>{estimate ? `${(100 * position(estimate.pose)).toFixed(1)} cm` : "–"}</td>
            <td>{estimate ? `${turned(estimate.pose).toFixed(2)}°` : "–"}</td><td>{note}</td>
        </tr>
    )

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={minimal} onClick={() => { setMinimal(true); setChosen(0) }}>{t("three points (P3P)", "점 세 개 (P3P)")}</Choice>
                <Choice chosen={!minimal} onClick={() => { setMinimal(false); setChosen(0) }}>{t("many points with wrong matches", "틀린 match가 섞인 여러 점")}</Choice>
            </div>
            <Space items={items} ground={groundOf(room.grid)} from={EYE} target={TARGET} width={620}
                   label={t("the robot with its camera, the known points and the estimated camera poses", "카메라를 든 로봇과 위치를 아는 점, 추정한 카메라 pose")}/>
            <Legend items={minimal ? [
                ["▲", palette.gt, t("true camera", "실제 카메라")],
                ["▲", palette.particle, t("selected solution and its three points", "고른 해와 점 세 개")],
                ["▲", palette.mark, t("other solutions", "나머지 해")],
                ["●", palette.landmark, t("fourth point, used only to choose", "해를 고를 때만 쓰는 넷째 점")],
            ] : [
                ["▲", palette.gt, t("true camera", "실제 카메라")],
                ["▲", palette.wrong, t("EPnP on all matches", "모든 match를 쓴 EPnP")],
                ["▲", palette.particle, t(`RANSAC and refinement, 2σ of the position × ${SPREAD}`, `RANSAC과 refinement, 위치의 2σ × ${SPREAD}`)],
                ["●", palette.particle, "inlier"], ["●", palette.wrong, t("rejected match", "버린 match")],
            ]}/>
            <ImagePlane width={camera.width} height={camera.height} marks={marks} curves={curves}
                        caption={t("image: measured points, lines to the reprojected ones", "영상: 측정한 점과, 다시 투영한 점까지 이은 선")}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("position x", "위치 x")} value={knobs.x} min={0.8} max={4.8} step={0.1} shown={`${knobs.x.toFixed(1)} m`} onChange={(v) => change({x: v})}/>
                <Slider label="heading" value={knobs.heading} min={40} max={140} step={2} shown={`${knobs.heading}°`} onChange={(v) => change({heading: v})}/>
                <Slider label={t("noise σ", "noise σ")} value={knobs.noise} max={3} step={0.1} shown={`${knobs.noise.toFixed(1)} px`} onChange={(v) => change({noise: v})}/>
                {!minimal && <>
                    <Slider label={t("matches", "match 수")} value={knobs.count} min={4} max={60} step={1} shown={`${matches.length}`} onChange={(v) => change({count: v})}/>
                    <Slider label={t("wrong", "틀린 비율")} value={knobs.outliers} max={0.6} step={0.05} shown={`${Math.round(100 * knobs.outliers)}%`} onChange={(v) => change({outliers: v})}/>
                </>}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {minimal && solutions.map((_, k) => (
                    <Choice key={k} chosen={k === picked} onClick={() => setChosen(k)}>{t(`solution ${k + 1}`, `해 ${k + 1}`)}</Choice>
                ))}
                <Choice chosen={false} onClick={() => change({seed: knobs.seed + 1})}>{t("draw other points", "다른 점 뽑기")}</Choice>
                <Choice chosen={false} onClick={() => change(START)}>{t("reset", "초기화")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("estimate", "추정")}</th><th>{t("position error", "위치 오차")}</th><th>{t("rotation error", "회전 오차")}</th>
                        <th>{minimal ? t("error of the fourth point", "넷째 점의 오차") : t("matches used", "사용한 match")}</th>
                    </tr></thead>
                    <tbody>
                        {minimal && solutions.map((s, k) => row(t(`solution ${k + 1}`, `해 ${k + 1}`), wrap(s.pose), Number.isFinite(s.check) ? `${s.check.toFixed(1)} px` : t("behind the camera", "카메라 뒤")))}
                        {minimal && solutions.length === 0 && row(t("no solution", "해 없음"), null, "–")}
                        {!minimal && row("EPnP", linear, String(matches.length))}
                        {!minimal && row("RANSAC + refinement", robust, robust ? t(`${robust.inliers.size}, after ${robust.trials} samples`, `${robust.inliers.size}, 표본 ${robust.trials}개`) : "–")}
                    </tbody>
                </table>
            </div>
        </div>
    )
}

export default PnpDemo
