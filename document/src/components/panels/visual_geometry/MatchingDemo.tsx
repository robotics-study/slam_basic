import {useMemo, useState} from "react";
import Space, {frustum, Segment, SpaceItems} from "../../3d/Space";
import {useTr} from "../../../libs/i18n";
import {rasterUrl} from "../../../libs/raster";
import {multiply, rotate} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Rotation, Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {useWorkerResult} from "../../../libs/useWorkerResult";
import {inVisionWorker} from "../../../libs/visionEngines";
import LineChart from "../LineChart";
import {Choice, Legend, Slider} from "../foundations/controls";
import {Raster} from "./ImagePlane";
import {FIRST, LENS, NO_RATIO, ViewsRequest} from "./viewsProblem";

// 같은 방을 본 두 영상의 match. 렌더러가 참 대응을 알고 있으므로 맞은 match와 틀린 match를 색으로 가른다.

const EYE: Vec3 = [-4.6, -5.4, 4.4]
const TARGET: Vec3 = [0.1, 1.9, -0.1]
const GAP = 8               // 두 영상 사이의 간격 (px)
// 장면의 축(x 오른쪽, y 아래, z 앞)을 화면의 축(x 오른쪽, y 앞, z 위)으로.
const UPRIGHT: Rotation = [1, 0, 0, 0, 0, 1, 0, -1, 0]

const upright = (p: Vec3): Vec3 => rotate(UPRIGHT, p)
const standing = ({r, t}: Pose3): Pose3 => ({r: multiply(UPRIGHT, r), t: upright(t)})

const runInWorker = inVisionWorker("views")

const START: ViewsRequest = {
    repeated: false, seed: 3, sideways: 0.4, forward: 0.1, turn: 7, roll: 0, gain: 1, noise: 3, oriented: true, levels: 4,
    maxDistance: 64, ratio: 0.8, mutual: true,
}

const percent = (part: number, whole: number) => whole > 0 ? `${Math.round(100 * part / whole)}%` : "–"

const MatchingDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [request, setRequest] = useState(START)
    const {request: done, result, error} = useWorkerResult(runInWorker, request)
    const change = (part: Partial<ViewsRequest>) => setRequest((old) => ({...old, ...part}))

    // 장면은 texture가 바뀔 때만 다시 만든다.
    const scene = useMemo((): SpaceItems => result ? {
        room: {
            kind: "faces", polygons: result.patches.map(({corners}) => corners.map(upright)),
            tints: result.patches.map(({gray}) => `rgb(${gray},${gray},${gray})`), color: palette.mark,
        },
    } : {}, [result, palette])
    const items = useMemo((): SpaceItems => {
        if (!result) return {}
        const lifted = (p: Vec3): Vec3 => upright([p[0] * 0.985, p[1] * 0.985, p[2] * 0.985])
        const right = result.matches.flatMap((m) => m.correct && m.from ? [lifted(m.from)] : [])
        const wrong = result.matches.flatMap((m): Segment[] => !m.correct && m.from && m.to ? [[lifted(m.from), lifted(m.to)]] : [])
        return {
            ...scene,
            first: {kind: "lines", pairs: frustum(standing(FIRST), LENS, 0.45), width: 0.02, color: palette.particle},
            second: {kind: "lines", pairs: frustum(standing(result.second), LENS, 0.45), width: 0.02, color: palette.landmark},
            right: right.length > 0 && {kind: "points", points: right, radius: 0.028, color: palette.est},
            wrong: wrong.length > 0 && {kind: "lines", pairs: wrong, width: 0.016, color: palette.wrong},
        }
    }, [scene, result, palette])

    const pictures = useMemo(() => result?.images.map((image) => rasterUrl(image, LENS.width, LENS.height)), [result])
    const right = result?.matches.filter((m) => m.correct).length ?? 0
    const count = result?.matches.length ?? 0
    const ratio = done?.ratio ?? START.ratio

    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" aria-busy={done !== request}>
            {error && <p role="alert">{error}</p>}
            <Space items={items} from={EYE} target={TARGET} width={620}
                   label={t("the scene, the two cameras, and the matched surface points", "장면과 두 카메라, match된 표면 점")}/>
            <Legend items={[
                ["▱", palette.particle, t("first camera", "첫째 카메라")],
                ["▱", palette.landmark, t("second camera", "둘째 카메라")],
                ["●", palette.est, t("correct match", "맞은 match")],
                ["—", palette.wrong, t("wrong match, joining the two surface points", "틀린 match, 두 표면 점을 이은 선")],
            ]}/>
            <svg viewBox={`0 0 ${2 * LENS.width + GAP} ${LENS.height}`} role="img" className="w-full max-w-[620px] rounded border border-border bg-surface"
                 aria-label={t("the two images with lines between matched features", "match된 feature를 이은 두 영상")}>
                {pictures?.map((href, k) => <Raster key={k} href={href} x={k * (LENS.width + GAP)} width={LENS.width} height={LENS.height}/>)}
                {result?.features.flatMap((points, k) => points.map(([u, v], i) => (
                    <circle key={`${k}-${i}`} cx={u + k * (LENS.width + GAP)} cy={v} r={1.3} fill="none" stroke={palette.landmark} strokeWidth={0.5}/>
                )))}
                {result?.matches.map(({a, b, correct}, i) => (
                    <line key={i} x1={a[0]} y1={a[1]} x2={b[0] + LENS.width + GAP} y2={b[1]} stroke={correct ? palette.est : palette.wrong}
                          strokeWidth={correct ? 0.6 : 0.9} opacity={0.85}/>
                ))}
            </svg>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums whitespace-nowrap !my-0">
                    <thead><tr>
                        <th>{t("matches", "match")}</th><th>{t("correct", "맞은 match")}</th><th>{t("possible", "가능한 match")}</th>
                        <th>precision</th><th>recall</th><th>repeatability</th>
                    </tr></thead>
                    <tbody><tr>
                        <td>{result ? count : "–"}</td><td>{result ? right : "–"}</td><td>{result ? result.possible : "–"}</td>
                        <td>{percent(right, count)}</td><td>{percent(right, result?.possible ?? 0)}</td>
                        <td>{percent(result?.possible ?? 0, result?.visible ?? 0)}</td>
                    </tr></tbody>
                </table>
            </div>
            <LineChart label={t("precision and recall against the ratio threshold", "ratio의 threshold에 따른 precision과 recall")}
                       at={ratio <= 1 ? ratio : undefined}
                       x={{range: [0.5, 1], ticks: [0.5, 0.6, 0.7, 0.8, 0.9, 1], label: t("ratio threshold", "ratio의 threshold")}}
                       y={{range: [0, 1], ticks: [0, 0.5, 1], label: t("precision, recall", "precision, recall")}}
                       series={[
                           {color: palette.particle, points: (result?.curve ?? []).map((c): [number, number] => [c.ratio, c.precision])},
                           {color: palette.landmark, dash: "5 3", points: (result?.curve ?? []).map((c): [number, number] => [c.ratio, c.recall])},
                       ]}/>
            <Legend items={[["—", palette.particle, "precision"], ["- -", palette.landmark, "recall"]]}/>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={!request.repeated} onClick={() => change({repeated: false})}>{t("distinct texture", "서로 다른 texture")}</Choice>
                <Choice chosen={request.repeated} onClick={() => change({repeated: true})}>{t("repeated texture", "되풀이되는 texture")}</Choice>
                <Choice chosen={request.mutual} onClick={() => change({mutual: !request.mutual})}>mutual test</Choice>
                <Choice chosen={request.oriented} onClick={() => change({oriented: !request.oriented})}>{t("rotated pattern", "pattern 회전")}</Choice>
                <Choice chosen={false} onClick={() => change({seed: request.seed + 1})}>{t("new textures", "새 texture")}</Choice>
                <Choice chosen={false} onClick={() => setRequest(START)}>{t("reset", "처음으로")}</Choice>
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("ratio", "ratio")} value={request.ratio} min={0.5} max={NO_RATIO} step={0.05}
                        shown={request.ratio > 1 ? t("off", "끔") : request.ratio.toFixed(2)} onChange={(v) => change({ratio: Math.round(100 * v) / 100})}/>
                <Slider label={t("max. distance", "최대 distance")} value={request.maxDistance} min={16} max={256} step={8} shown={`${request.maxDistance} bit`} onChange={(maxDistance) => change({maxDistance})}/>
                <Slider label={t("sideways", "옆으로")} value={request.sideways} min={-1} max={1.2} step={0.1} shown={`${request.sideways.toFixed(1)} m`} onChange={(sideways) => change({sideways})}/>
                <Slider label={t("forward", "앞으로")} value={request.forward} min={0} max={1.5} step={0.1} shown={`${request.forward.toFixed(1)} m`} onChange={(forward) => change({forward})}/>
                <Slider label={t("turn", "좌우 회전")} value={request.turn} min={-30} max={30} step={1} shown={`${request.turn}°`} onChange={(turn) => change({turn})}/>
                <Slider label={t("roll", "roll")} value={request.roll} min={0} max={180} step={5} shown={`${request.roll}°`} onChange={(roll) => change({roll})}/>
                <Slider label={t("levels", "pyramid 단계")} value={request.levels} min={1} max={8} step={1} shown={String(request.levels)} onChange={(levels) => change({levels})}/>
                <Slider label={t("gain", "gain")} value={request.gain} min={0.2} max={2} step={0.1} shown={request.gain.toFixed(1)} onChange={(gain) => change({gain})}/>
                <Slider label={t("noise", "노이즈")} value={request.noise} max={30} step={1} shown={`σ = ${request.noise}`} onChange={(noise) => change({noise})}/>
            </div>
        </div>
    )
}

export default MatchingDemo
