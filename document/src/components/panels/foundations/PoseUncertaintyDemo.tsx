import {useMemo, useState} from "react";
import Space, {chain, SpaceItems} from "../../3d/Space";
import {Ground} from "../../3d/Field";
import {error, perturb, planar, repeat, squaredDistance, UncertainPose} from "../../../libs/algorithms/lie-groups";
import {cholesky, Matrix, Vector, zeros} from "../../../libs/leastSquares";
import {congruence} from "../../../libs/linalg";
import {Rng} from "../../../libs/rng";
import {compose, fromRpy, multiply, transpose} from "../../../libs/se3";
import {PALETTES} from "../../../libs/trace/timeline";
import {Pose3, Vec3} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "./controls";

// 1 m 스텝을 이어 붙인 pose의 sample과, tangent space의 Gaussian 및 (x, y, heading)의 Gaussian이 각각 말하는 95% 영역을
// 비교한다. 세로축은 평균에 대한 heading이다.

const GROUND: Ground = {width: 60, height: 48, resolution: 0.25, origin: [0, -6]}
const START: Pose3 = {r: fromRpy(0, 0, 0), t: [1.2, 0, 0]}
const SAMPLES = 800
const LONGEST = 10
const REGION = 7.814727903          // 자유도 3인 χ² 분포의 95%
const LIFT = 1.6                    // heading 차이가 0인 높이(m)
const TALL = 1.5                    // heading 1 rad을 나타내는 높이(m)
const EYE: Vec3 = [-3, -14, 9]
const TARGET: Vec3 = [7, 0, 0.6]

const turnOf = (mean: Pose3, pose: Pose3): number => {
    const d = multiply(transpose(mean.r), pose.r)
    return Math.atan2(d[3], d[0])
}

const lifted = (mean: Pose3, pose: Pose3): Vec3 => [pose.t[0], pose.t[1], LIFT + TALL * turnOf(mean, pose)]

const spatial = ([x, y, heading]: Vector): Vector => [x, y, 0, 0, 0, heading]

// 단위 구면을 사각형으로 나누어 옮긴 면.
function sphere(put: (u: Vec3) => Vec3): Vec3[][] {
    const [rows, cols] = [14, 24]
    const grid = Array.from({length: rows + 1}, (_, i) => Array.from({length: cols + 1}, (_, j) => {
        const [a, b] = [Math.PI * i / rows, 2 * Math.PI * j / cols]
        return put([Math.sin(a) * Math.cos(b), Math.sin(a) * Math.sin(b), Math.cos(a)])
    }))
    return Array.from({length: rows * cols}, (_, k) => {
        const [i, j] = [Math.floor(k / cols), k % cols]
        return [grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]]
    })
}

const times = (low: Matrix, u: Vec3): Vector =>
    low.map((row) => row.reduce((sum, x, c) => sum + Math.sqrt(REGION) * x * u[c], 0))

interface Run {
    predicted: UncertainPose[]
    clouds: Pose3[][]
}

function simulate(along: number, across: number, heading: number, turn: number, seed: number): Run {
    const covariance = zeros(6, 6)
    covariance[0][0] = along * along
    covariance[1][1] = across * across
    covariance[5][5] = heading * heading
    const step: UncertainPose = {mean: {r: fromRpy(0, 0, turn), t: [1, 0, 0]}, covariance}
    const rng = new Rng(seed)
    const clouds: Pose3[][] = [Array.from({length: SAMPLES}, () => START)]
    for (let k = 0; k < LONGEST; k++) {
        clouds.push(clouds[k].map((pose) => {
            const [x, y, h] = [along * rng.gaussian(), across * rng.gaussian(), heading * rng.gaussian()]
            return compose(pose, perturb(step.mean, spatial([x, y, h])))
        }))
    }
    return {predicted: repeat(START, step, LONGEST), clouds}
}

const PoseUncertaintyDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [along, setAlong] = useState(0.1)
    const [across, setAcross] = useState(0.05)
    const [heading, setHeading] = useState(0.1)
    const [turn, setTurn] = useState(0)
    const [seed, setSeed] = useState(1)
    const [regions, setRegions] = useState<"group" | "vector" | "both">("both")

    const run = useMemo(() => simulate(along, across, heading, turn * Math.PI / 180, seed), [along, across, heading, turn, seed])
    const {box, shown, playing, toggle, seek} = usePlayback(LONGEST, 450)

    const {mean, covariance} = run.predicted[shown]
    const cloud = run.clouds[shown]

    const view = useMemo(() => {
        const p = planar(covariance)
        const [c, s] = [mean.r[0], mean.r[3]]
        // 같은 1차 근사를 (x, y, heading) 좌표로 옮긴 covariance.
        const w = congruence([[c, -s, 0], [s, c, 0], [0, 0, 1]], p)
        const [low, wide] = [cholesky(p), cholesky(w)]
        const shares = shown === 0 ? null : [
            cloud.filter((pose) => {
                const e = error(mean, pose)
                return squaredDistance([e[0], e[1], e[5]], p) <= REGION
            }),
            cloud.filter((pose) => squaredDistance(
                [pose.t[0] - mean.t[0], pose.t[1] - mean.t[1], turnOf(mean, pose)], w) <= REGION),
        ].map((inside) => inside.length / cloud.length)
        return {
            shares,
            group: low && sphere((u) => lifted(mean, perturb(mean, spatial(times(low, u))))),
            vector: wide && sphere((u) => {
                const [x, y, h] = times(wide, u)
                return [mean.t[0] + x, mean.t[1] + y, LIFT + TALL * h]
            }),
        }
    }, [mean, covariance, cloud, shown])

    const items = useMemo<SpaceItems>(() => ({
        path: {kind: "lines", pairs: chain(run.predicted.slice(0, shown + 1).map(({mean: {t: [x, y]}}): Vec3 => [x, y, 0.03])), width: 0.05, color: palette.gt},
        shadow: {kind: "points", points: cloud.map(({t: [x, y]}): Vec3 => [x, y, 0.02]), radius: 0.03, color: palette.mark, opacity: 0.5},
        cloud: {kind: "points", points: cloud.map((pose) => lifted(mean, pose)), radius: 0.035, color: palette.particle},
        group: view.group && regions !== "vector" && {kind: "faces", polygons: view.group, color: palette.est, opacity: 0.22},
        vector: view.vector && regions !== "group" && {kind: "faces", polygons: view.vector, color: palette.wrong, opacity: 0.16},
        stem: {kind: "lines", pairs: [[[mean.t[0], mean.t[1], 0], [mean.t[0], mean.t[1], LIFT]]], width: 0.02, color: palette.mark},
    }), [run, shown, cloud, mean, view, regions, palette])

    const percent = (k: number) => view.shares ? `${(100 * view.shares[k]).toFixed(1)}%` : "–"
    const kinds: Array<[typeof regions, string]> = [
        ["both", t("both", "둘 다")], ["group", "tangent space"], ["vector", "(x, y, heading)"],
    ]

    return (
        <div ref={box} className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} ground={GROUND} from={EYE} target={TARGET} width={620}
                   label={t("samples of a compounded pose over the floor, with the 95% regions of two Gaussians",
                       "이어 붙인 pose의 sample과 두 Gaussian의 95% 영역")}/>
            <Legend items={[
                ["●", palette.particle, t("samples (height: heading relative to the mean)", "sample (높이: 평균에 대한 heading)")],
                ["●", palette.mark, t("their positions on the floor", "바닥에 나타낸 위치")],
                ["◆", palette.est, t("95% region, Gaussian in the tangent space", "tangent space의 Gaussian, 95% 영역")],
                ["◆", palette.wrong, t("95% region, Gaussian in (x, y, heading)", "(x, y, heading)의 Gaussian, 95% 영역")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("steps", "스텝")} value={shown} max={LONGEST} step={1} shown={`${shown} / ${LONGEST}`} onChange={seek}/>
                <Slider label={t("heading σ", "heading σ")} value={heading} min={0.01} max={0.2} step={0.01} shown={`${heading.toFixed(2)} rad`} onChange={setHeading}/>
                <Slider label={t("forward σ", "전진 σ")} value={along} min={0.01} max={0.2} step={0.01} shown={`${along.toFixed(2)} m`} onChange={setAlong}/>
                <Slider label={t("sideways σ", "옆 방향 σ")} value={across} min={0.01} max={0.2} step={0.01} shown={`${across.toFixed(2)} m`} onChange={setAcross}/>
                <Slider label={t("turn per step", "스텝당 회전")} value={turn} min={-15} max={15} step={1} shown={`${turn}°`} onChange={setTurn}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                <Choice chosen={false} onClick={() => setSeed(seed + 1)}>{t("draw new samples", "sample 다시 뽑기")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("regions", "영역")}</span>
                {kinds.map(([key, label]) => <Choice key={key} chosen={key === regions} onClick={() => setRegions(key)}>{label}</Choice>)}
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t(`share of ${SAMPLES} samples inside`, `sample ${SAMPLES}개 중 영역 안의 비율`)}</th>
                        <th>tangent space</th><th>(x, y, heading)</th><th>{t("expected", "기대값")}</th>
                    </tr></thead>
                    <tbody><tr><td>{t("95% region", "95% 영역")}</td><td>{percent(0)}</td><td>{percent(1)}</td><td>95%</td></tr></tbody>
                </table>
            </div>
        </div>
    )
}

export default PoseUncertaintyDemo
