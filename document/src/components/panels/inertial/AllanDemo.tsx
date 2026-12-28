import {useDeferredValue, useMemo, useState} from "react";
import LineChart from "../LineChart";
import {allanDeviation, allanModel, clusterSizes, fitAllan, recordAtRest} from "../../../libs/algorithms/imu-model";
import {Rng} from "../../../libs/rng";
import {PALETTES} from "../../../libs/trace/timeline";
import {useTr} from "../../../libs/i18n";
import {decade, scientific} from "../../../libs/numbers";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";

// 정지한 gyroscope 한 축의 기록을 만들고, 그 Allan deviation에서 두 density를 되찾는다.

const DT = 0.05
const PER_DECADE = 6
const MINUTES = [5, 15, 30, 60]
const START = {white: -2.7, walk: -4, minutes: 60}

const AllanDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [knobs, setKnobs] = useState(START)       // white, walk는 density의 log10
    const [seed, setSeed] = useState(7)
    // 한 시간의 기록은 수만 sample이라, 슬라이더를 끄는 동안에는 마지막 값만 계산한다.
    const {white, walk, minutes} = useDeferredValue(knobs)
    const [density, bias] = [10 ** white, 10 ** walk]
    const run = useMemo(() => {
        const count = Math.round(minutes * 60 / DT)
        const sizes = clusterSizes(count, PER_DECADE)
        const taus = sizes.map((m) => m * DT)
        const deviations = allanDeviation(recordAtRest(count, DT, density, bias, new Rng(seed)), DT, sizes)
        return {points: taus.map((tau, k): [number, number] => [tau, deviations[k]]), fit: fitAllan(taus, deviations)}
    }, [density, bias, minutes, seed])

    const curve = (n: number, k: number): Array<[number, number]> =>
        Array.from({length: 80}, (_, i) => DT * 20000 ** (i / 79)).map((tau) => [tau, allanModel(tau, n, k)])
    const lowest = Math.sqrt(3) * density / bias
    const set = (key: keyof typeof START) => (value: number) => setKnobs((old) => ({...old, [key]: value}))
    const sci = (v: number) => scientific(v, 2)
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <LineChart height={230} at={lowest} label={t("Allan deviation of the recording", "기록의 Allan deviation")}
                       x={{range: [DT, 1000], ticks: [0.1, 1, 10, 100, 1000], label: t("cluster time τ (s), log scale", "cluster time τ (s), 로그 눈금"), log: true}}
                       y={{range: [1e-5, 1e-1], ticks: [1e-5, 1e-4, 1e-3, 1e-2, 1e-1], label: t("Allan deviation (rad/s), log scale", "Allan deviation (rad/s), 로그 눈금"), log: true,
                           show: (v) => decade(Math.round(Math.log10(v)))}}
                       series={[
                           {color: palette.particle, dash: "6 4", points: curve(density, 0)},
                           {color: palette.landmark, dash: "6 4", points: curve(0, bias)},
                           {color: palette.est, points: curve(...run.fit)},
                           {color: palette.gt, points: run.points, dots: true},
                       ]}/>
            <Legend items={[
                ["●", palette.gt, t("recording", "기록")], ["━", palette.est, t("fitted model", "맞춘 모델")],
                ["- -", palette.particle, t("white noise, slope −1/2", "white noise, 기울기 −1/2")],
                ["- -", palette.landmark, t("bias random walk, slope +1/2", "bias random walk, 기울기 +1/2")],
                ["┆", palette.mark, t("minimum of the model", "모델의 최솟값")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label="N" value={knobs.white} min={-4} max={-2} step={0.1} shown={sci(10 ** knobs.white)} onChange={set("white")}/>
                <Slider label="K" value={knobs.walk} min={-5} max={-3} step={0.1} shown={sci(10 ** knobs.walk)} onChange={set("walk")}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("length of the recording", "기록의 길이")}</span>
                {MINUTES.map((m) => <Choice key={m} chosen={m === knobs.minutes} onClick={() => set("minutes")(m)}>{m} min</Choice>)}
                <Choice chosen={false} onClick={() => setSeed(seed + 1)}>{t("draw new noise", "noise 다시 뽑기")}</Choice>
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr><th/><th>N (rad/s/√Hz)</th><th>K (rad/s²/√Hz)</th></tr></thead>
                    <tbody>
                        <tr><td>{t("true", "참값")}</td><td>{sci(density)}</td><td>{sci(bias)}</td></tr>
                        <tr><td>{t("fitted", "추정")}</td><td>{sci(run.fit[0])}</td><td>{sci(run.fit[1])}</td></tr>
                    </tbody>
                </table>
            </div>
        </div>
    )
}

export default AllanDemo
