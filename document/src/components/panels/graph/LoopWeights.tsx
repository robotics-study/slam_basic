import {useMemo} from "react";
import {betweenError, poseInformation} from "../../../libs/factors";
import {cauchy, dynamicCovarianceScaling, huber, maxMixture} from "../../../libs/algorithms/robust-loss";
import {RobustMethod} from "../../../libs/algorithms/robust-backend";
import {PALETTES, SlamScene} from "../../../libs/trace/timeline";
import {ParamValue} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";

// 최적화가 끝난 뒤 loop closure마다 남은 χ²과 weight. 점의 색은 시뮬레이터가 아는 정답이다.
interface LoopWeightsProps {
    scene: SlamScene
    params: Record<string, ParamValue>
}

const [W, H, LEFT, RIGHT, TOP, BOTTOM] = [460, 170, 34, 10, 10, 34]
const [LOW, HIGH] = [-2, 6]     // χ²의 상용로그 범위. 벗어난 점은 가장자리에 둔다

// 마지막 iterate에서 weight가 χ²만의 함수인 방법의 곡선. gnc와 pcm은 다른 loop closure에도 의존한다.
function curveOf(method: RobustMethod, p: (key: string) => number): ((chi2: number) => number) | null {
    const threshold = p("threshold")
    switch (method) {
        case "quadratic": return () => 1
        case "huber": return (c) => huber(c, threshold)
        case "cauchy": return (c) => cauchy(c, threshold)
        case "dcs": return (c) => dynamicCovarianceScaling(c, threshold)
        case "switchable": return (c) => cauchy(c, threshold) ** 2
        case "max_mixture": return (c) => maxMixture(c, p("null_weight"), p("null_scale"))
        case "gnc":
        case "pcm": return null
    }
}

const LoopWeights = ({scene, params}: LoopWeightsProps) => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const loops = useMemo(() => {
        const final = scene.trajectories.at(-1)
        if (!final) return []
        const information = poseInformation(params.loop_sigma_xy as number, params.loop_sigma_theta as number)
        return scene.constraints.filter((c) => c.loop).map(({i, j, d, correct}, slot) => {
            const e = betweenError(final.poses[i], final.poses[j], d)
            return {correct, chi2: e.reduce((sum, v, k) => sum + information[k][k] * v * v, 0), weight: final.weights?.[slot] ?? 1}
        })
    }, [scene, params])
    if (loops.length === 0) return null

    const x = (chi2: number) => LEFT + (W - LEFT - RIGHT) * (Math.min(HIGH, Math.max(LOW, Math.log10(Math.max(chi2, 1e-12)))) - LOW) / (HIGH - LOW)
    const y = (weight: number) => H - BOTTOM - (H - BOTTOM - TOP) * weight
    const curve = curveOf(params.method as RobustMethod, (key) => params[key] as number)
    const kept = (correct: boolean) => loops.filter((l) => l.correct === correct && l.weight > 0.5).length
    const total = (correct: boolean) => loops.filter((l) => l.correct === correct).length
    const threshold = params.threshold as number
    return (
        <div className="flex flex-col items-center gap-1 text-xs text-muted w-full">
            <svg viewBox={`0 0 ${W} ${H}`} role="img" className="w-full max-w-[460px]"
                 aria-label={t("weight of every loop closure over its squared Mahalanobis error", "loop closure마다의 제곱 Mahalanobis 오차와 weight")}>
                {[0, 0.5, 1].map((w) => (
                    <g key={w}>
                        <line x1={LEFT} x2={W - RIGHT} y1={y(w)} y2={y(w)} stroke="var(--border)"/>
                        <text x={LEFT - 5} y={y(w) + 4} textAnchor="end" fontSize="11" fill="currentColor">{w}</text>
                    </g>
                ))}
                {[-2, 0, 2, 4, 6].map((k) => (
                    <text key={k} x={x(10 ** k)} y={H - BOTTOM + 14} textAnchor="middle" fontSize="11" fill="currentColor">
                        {k === 0 ? "1" : k === 2 ? "10²" : k === 4 ? "10⁴" : k === 6 ? "10⁶" : "10⁻²"}
                    </text>
                ))}
                <line x1={x(threshold)} x2={x(threshold)} y1={TOP} y2={H - BOTTOM} stroke="currentColor" strokeDasharray="3 3"/>
                {curve && <polyline fill="none" stroke="currentColor" strokeWidth="1.2" points={Array.from({length: 161}, (_, k) => {
                    const chi2 = 10 ** (LOW + (HIGH - LOW) * k / 160)
                    return `${x(chi2)},${y(curve(chi2))}`
                }).join(" ")}/>}
                {loops.map(({correct, chi2, weight}, slot) => (
                    <circle key={slot} cx={x(chi2)} cy={y(weight)} r="3.6" fill={correct ? palette.loop : palette.wrong} fillOpacity="0.75"/>
                ))}
                <text x={(LEFT + W) / 2} y={H - 4} textAnchor="middle" fontSize="11" fill="currentColor">
                    {t("remaining χ² of a loop closure (dashed: threshold), vertical: weight", "loop closure에 남은 χ² (점선: threshold), 세로축: weight")}
                </text>
            </svg>
            <div className="text-center tabular-nums">
                {t("weight above 0.5:", "weight가 0.5보다 큰 것:")}{" "}
                <b style={{color: palette.loop}}>{t("correct", "올바른 것")} {kept(true)}/{total(true)}</b>
                {" · "}
                <b style={{color: palette.wrong}}>{t("wrong", "잘못된 것")} {kept(false)}/{total(false)}</b>
            </div>
        </div>
    )
}

export default LoopWeights
