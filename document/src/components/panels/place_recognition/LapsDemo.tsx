import {useMemo, useState} from "react";
import Space, {chain, frustum, Segment, SpaceItem, SpaceItems} from "../../3d/Space";
import {worldFaces} from "../../3d/solids";
import {CAMERA, precisionRecall} from "../../../libs/algorithms/appearance-based";
import {cameraPose} from "../../../libs/camera";
import {useTr} from "../../../libs/i18n";
import {rasterUrl, Rgb} from "../../../libs/raster";
import {lift} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import {inVisionWorker} from "../../../libs/visionEngines";
import LineChart from "../LineChart";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";
import ImagePlane from "../visual_geometry/ImagePlane";
import {mountOf} from "../visual_geometry/scene";
import {IMAGES, INNER, LapsRequest, OUTER, Proposal, Scorer} from "./lapsProblem";

// 복도를 두 바퀴 도는 로봇이 loop closure를 찾는다. 점수의 threshold와 두 확인 절차를 바꾸며 precision과 recall을 본다.

const EYE: Vec3 = [-7.5, -22, 27]
const TARGET: Vec3 = [0, -1.6, 0]
const LOW = 0.7             // 그림에서 벽의 높이. 실제 높이로 그리면 로봇이 가려진다 (m)
const SIDE = 5              // similarity matrix에서 영상 한 장의 크기

const runInWorker = inVisionWorker("laps")

const START: LapsRequest = {repeated: 0.3, twin: false, seed: 1}
const THRESHOLDS: Record<Scorer, number> = {words: 0.45, fab_map: 0.99}

// 복도의 바깥벽과, 복도가 둘러싼 안쪽 덩어리.
const normal = (axis: number): Vec3 => [axis === 0 ? 1 : 0, axis === 1 ? 1 : 0, 0]
const WALLS = worldFaces({
    planes: [0, 1].flatMap((axis) => [-OUTER, OUTER].map((offset) => ({normal: normal(axis), offset}))),
    boxes: [{min: [-INNER, -INNER, 0], max: [INNER, INNER, LOW]}],
}, LOW)

const share = (part: number, whole: number) => whole > 0 ? `${Math.round(100 * part / whole)}%` : "–"

const LapsDemo = () => {
    const t = useTr()
    const theme = useTheme()
    const palette = PALETTES[theme]
    const [request, setRequest] = useState(START)
    const {request: done, result: laps, error} = useWorkerResult(runInWorker, request)
    const change = (part: Partial<LapsRequest>) => setRequest((old) => ({...old, ...part}))
    const [scorer, setScorer] = useState<Scorer>("words")
    const [threshold, setThreshold] = useState(THRESHOLDS.words)
    const [streak, setStreak] = useState(1)
    const [inliers, setInliers] = useState(0)
    const {box, shown, playing, toggle, seek} = usePlayback(IMAGES - 1, 400)

    const proposals = laps?.proposals[scorer]
    const passes = (p: Proposal) => p.image >= 0 && p.streak >= streak && p.inliers >= inliers
    const accepted = useMemo(() => (proposals ?? []).map((p, k) => ({...p, k}))
        .filter((p) => p.image >= 0 && p.streak >= streak && p.inliers >= inliers && p.score >= threshold),
    [proposals, streak, inliers, threshold])

    const still = useMemo((): SpaceItems => ({
        floor: {kind: "faces", polygons: [[[-OUTER, -OUTER, 0], [OUTER, -OUTER, 0], [OUTER, OUTER, 0], [-OUTER, OUTER, 0]]], color: palette.low},
        walls: {kind: "solid", faces: WALLS, color: palette.wall},
        points: laps && {kind: "points", points: laps.points.map(([x, y, z]): Vec3 => [x, y, z * LOW / 2.4]), radius: 0.045, color: palette.mark},
    }), [laps, palette])

    const items = useMemo((): SpaceItems => {
        if (!laps) return still
        const at = (k: number, z: number): Vec3 => [laps.poses[k][0], laps.poses[k][1], z]
        const path = laps.poses.slice(0, shown + 1).map((_, k) => at(k, 0.04))
        const links = accepted.filter((p) => p.k <= shown)
        const arcs = (right: boolean): SpaceItem | false => {
            // 나중 영상을 위로 띄워 같은 곳에 겹친 두 바퀴 사이의 연결도 보이게 한다.
            const pairs = links.filter((p) => p.correct === right).map((p): Segment => [at(p.k, 1.6), at(p.image, 0.05)])
            return pairs.length > 0 && {kind: "lines", pairs, width: right ? 0.05 : 0.08, color: right ? palette.est : palette.wrong}
        }
        const pose = laps.poses[shown]
        return {
            ...still,
            path: path.length > 1 && {kind: "lines", pairs: chain(path), width: 0.06, color: palette.particle},
            robot: {kind: "robot", pose: lift(pose), walked: shown, color: palette.gt, mast: mountOf(CAMERA)},
            camera: {kind: "lines", pairs: frustum(cameraPose(lift(pose), CAMERA), CAMERA, 0.9), width: 0.03, color: palette.landmark},
            right: arcs(true), wrong: arcs(false),
        }
    }, [still, laps, shown, accepted, palette])

    const matrix = useMemo(() => {
        if (!laps) return undefined
        const [from, to]: [Rgb, Rgb] = theme === "dark" ? [[15, 23, 42], [226, 232, 240]] : [[255, 255, 255], [15, 23, 42]]
        return rasterUrl(laps.similarity, IMAGES, IMAGES, (v) =>
            from.map((c, i) => Math.round(c + Math.min(1, 1.3 * v) * (to[i] - c))) as Rgb)
    }, [laps, theme])

    const curves = useMemo(() => {
        const curveOf = (all: Proposal[], keep: (p: Proposal) => boolean, positives: number) => {
            const kept = all.filter((p) => p.image >= 0 && keep(p))
            return precisionRecall(kept.map((p) => p.score), kept.map((p) => p.correct), positives)
                .map((p): [number, number] => [p.recall, p.precision])
        }
        return laps && proposals && {
            plain: curveOf(proposals, () => true, laps.positives),
            checked: curveOf(proposals, (p) => p.streak >= streak && p.inliers >= inliers, laps.positives),
        }
    }, [laps, proposals, streak, inliers])

    const right = accepted.filter((p) => p.correct).length
    const now = proposals?.[shown]
    const verdict = !now || now.image < 0 ? "–"
        : !(passes(now) && now.score >= threshold) ? t("rejected", "거부")
            : now.correct ? t("accepted, correct", "채택, 맞음") : t("accepted, wrong", "채택, 틀림")
    const choose = (next: Scorer) => {
        setScorer(next)
        setThreshold(THRESHOLDS[next])
    }

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" aria-busy={done !== request}>
            {error && <p role="alert">{error}</p>}
            <Space items={items} from={EYE} target={TARGET} width={620}
                   label={t("a robot driving two laps and the loop closures it accepts", "복도를 두 바퀴 도는 로봇과 채택한 loop closure")}/>
            <Legend items={[
                ["—", palette.particle, t("path", "경로")],
                ["▱", palette.landmark, t("camera", "카메라")],
                ["—", palette.est, t("correct loop closure", "맞은 loop closure")],
                ["—", palette.wrong, t("false loop closure", "틀린 loop closure")],
                ["●", palette.mark, t("points on the walls", "벽의 점")],
            ]}/>
            <div className="flex flex-wrap justify-center gap-3 w-full">
                <ImagePlane width={IMAGES * SIDE} height={IMAGES * SIDE} picture={matrix} marks={[]}
                            caption={t("similarity of every pair of images", "모든 영상 쌍의 similarity")}
                            onPress={([, v]) => seek(Math.min(IMAGES - 1, Math.max(0, Math.floor(v / SIDE))))}
                            overlay={<>
                                <rect x={0} y={shown * SIDE} width={IMAGES * SIDE} height={SIDE} fill={palette.pick} opacity={0.35}/>
                                {accepted.map((p) => <circle key={p.k} cx={(p.image + 0.5) * SIDE} cy={(p.k + 0.5) * SIDE} r={6} fill="none"
                                                             stroke={p.correct ? palette.est : palette.wrong} strokeWidth={3}/>)}
                            </>}/>
                <div className="flex-1 min-w-[260px] max-w-[330px]">
                    <LineChart label={t("precision against recall", "recall에 대한 precision")} height={230}
                               x={{range: [0, 1], ticks: [0, 0.25, 0.5, 0.75, 1], label: "recall"}}
                               y={{range: [0, 1], ticks: [0, 0.5, 1], label: "precision"}}
                               series={[
                                   {color: palette.mark, dash: "5 3", points: curves?.plain ?? []},
                                   {color: palette.particle, points: curves?.checked ?? []},
                                   {color: palette.pick, dots: true, radius: 5, points: accepted.length > 0 && laps ? [[right / Math.max(1, laps.positives), right / accepted.length]] : []},
                               ]}/>
                    <Legend items={[
                        ["- -", palette.mark, t("score only", "점수만")],
                        ["—", palette.particle, t("with the checks", "확인 절차 포함")],
                        ["●", palette.pick, t("chosen threshold", "고른 threshold")],
                    ]}/>
                </div>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums whitespace-nowrap !my-0">
                    <thead><tr>
                        <th>{t("accepted", "채택")}</th><th>{t("false", "틀림")}</th><th>precision</th><th>recall</th>
                        <th>{t("candidate", "후보")}</th><th>{t("score", "점수")}</th><th>{t("streak", "연속")}</th><th>inlier</th><th>{t("decision", "판정")}</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{laps ? accepted.length : "–"}</td><td>{laps ? accepted.length - right : "–"}</td>
                        <td>{share(right, accepted.length)}</td><td>{share(right, laps?.positives ?? 0)}</td>
                        <td>{now && now.image >= 0 ? now.image : "–"}</td><td>{now && now.image >= 0 ? now.score.toFixed(3) : "–"}</td>
                        <td>{now ? now.streak : "–"}</td><td>{now ? now.inliers : "–"}</td><td>{verdict}</td>
                    </tr></tbody>
                </table>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={scorer === "words"} onClick={() => choose("words")}>{t("tf-idf score", "tf-idf 점수")}</Choice>
                <Choice chosen={scorer === "fab_map"} onClick={() => choose("fab_map")}>FAB-MAP</Choice>
                <Choice chosen={request.twin} onClick={() => change({twin: !request.twin})}>{t("two identical sides", "똑같은 두 변")}</Choice>
                <Choice chosen={false} onClick={() => change({seed: request.seed + 1})}>{t("new building", "새 건물")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("image", "영상")} value={shown} max={IMAGES - 1} step={1} shown={`${shown} / ${IMAGES - 1}`} onChange={seek}/>
                <Slider label={t("repeated", "되풀이")} value={request.repeated} max={0.9} step={0.1} shown={`${Math.round(100 * request.repeated)}%`} onChange={(v) => change({repeated: Math.round(10 * v) / 10})}/>
                <Slider label="threshold" value={threshold} max={1} step={0.01} shown={threshold.toFixed(2)} onChange={setThreshold}/>
                <Slider label={t("min. streak", "최소 연속")} value={streak} min={1} max={6} step={1} shown={String(streak)} onChange={setStreak}/>
                <Slider label={t("min. inliers", "최소 inlier")} value={inliers} max={40} step={1} shown={String(inliers)} onChange={setInliers}/>
            </div>
        </div>
    )
}

export default LapsDemo
