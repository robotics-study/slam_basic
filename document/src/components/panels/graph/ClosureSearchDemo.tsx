import {useEffect, useState} from "react";
import {SearchSlice} from "../../../libs/algorithms/cartographer";
import {inWorker} from "../../../libs/graphEngines";
import {loadScenario} from "../../../libs/trace/load";
import {PALETTES} from "../../../libs/trace/timeline";
import {ParamValue} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";

// loop closure 하나를 찾은 branch-and-bound 탐색. 가장 좋은 회전에서 모든 이동의 점수를 칠하고, 높이마다 bound를 계산한
// 노드와 그대로 버린 노드를 겹쳐 그린다.

const WINDOWS = [1, 3]      // 탐색 범위의 절반(m)
const SIZE = 420            // SVG 좌표의 한 변

const searchInWorker = inWorker("closure_search")

const ClosureSearchDemo = ({scenario, params}: {scenario: string; params: Record<string, ParamValue>}) => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [half, setHalf] = useState(WINDOWS[0])
    const [slices, setSlices] = useState<SearchSlice[]>([])
    const [chosen, setChosen] = useState(0)
    const [height, setHeight] = useState(2)
    const [error, setError] = useState<string | null>(null)

    useEffect(() => {
        let cancelled = false
        loadScenario(scenario)
            .then((l) => searchInWorker(l.grid, l.scenario, {...params, window_xy: half}))
            .then((r) => { if (!cancelled) setSlices(r) })
            .catch((e: unknown) => { if (!cancelled) setError(e instanceof Error ? e.message : String(e)) })
        return () => { cancelled = true }
    }, [scenario, params, half])

    if (error) return <p className="text-sm text-muted text-center">{error}</p>
    const at = Math.min(chosen, slices.length - 1)
    const slice = slices.at(at)
    if (!slice) return <div style={{minHeight: 620}}/>

    const {reach, scores, best, depth, nodes, rotations, perHeight} = slice
    const side = 2 * reach + 1
    const cell = SIZE / side
    const h = Math.min(height, depth)
    const width = 1 << h
    const [low, high] = [Math.min(...scores), Math.max(...scores)]
    const tiles = nodes.filter((n) => n.h === h)
    // 점수를 나타내는 진하기. 가장 낮은 점수도 배경과 구별되게 둔다.
    const shade = (score: number) => 0.06 + 0.94 * (score - low) / Math.max(1e-9, high - low)
    const box = ({i, j}: {i: number; j: number}, inset: number) => ({
        x: (j + reach) * cell + inset, y: (i + reach) * cell + inset,
        width: Math.min(width, reach - j + 1) * cell - 2 * inset, height: Math.min(width, reach - i + 1) * cell - 2 * inset,
    })
    const bestNode = nodes.filter((n) => n.h === 0 && n.expanded).at(-1)!
    const blocks = rotations * Math.ceil(side / width) ** 2
    const share = (100 * best.evaluations / best.candidates).toFixed(1)
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4" style={{minHeight: 620}}>
            <svg viewBox={`-1 -1 ${SIZE + 2} ${SIZE + 2}`} role="img" className="w-full max-w-[420px]"
                 aria-label={t("scores of all shifts and the nodes of the search tree at the chosen height", "모든 이동의 점수와 고른 높이의 탐색 트리 노드")}>
                {scores.map((score, k) => (
                    <rect key={k} x={(k % side) * cell} y={Math.floor(k / side) * cell} width={cell + 0.3} height={cell + 0.3}
                          fill={palette.map} opacity={shade(score)}/>
                ))}
                {tiles.filter((n) => !n.expanded).map((n) => (
                    <rect key={`d${n.i},${n.j}`} {...box(n, 1.5)} fill="none" stroke={palette.mark} strokeWidth={1.5} strokeDasharray="4 3"/>
                ))}
                {tiles.filter((n) => n.expanded).map((n) => (
                    <rect key={`e${n.i},${n.j}`} {...box(n, 1.5)} fill="none" stroke={palette.est} strokeWidth={3}/>
                ))}
                <circle cx={(bestNode.j + reach + 0.5) * cell} cy={(bestNode.i + reach + 0.5) * cell} r={Math.max(4, cell * 0.3)}
                        fill="none" stroke={palette.pick} strokeWidth={3}/>
                <rect x={0} y={0} width={SIZE} height={SIZE} fill="none" stroke="var(--border)"/>
            </svg>
            <Legend items={[
                ["■", palette.map, t("score, darker is higher", "점수. 진할수록 높다")],
                ["▢", palette.est, h === 0 ? t("best score so far", "그때까지의 최고 점수") : t("node that was split", "나눈 노드")],
                ["┄", palette.mark, t("node discarded by its bound", "bound로 버린 노드")],
                ["○", palette.pick, t("best shift", "가장 좋은 이동")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("height h", "높이 h")} value={h} max={depth} step={1} shown={String(h)} onChange={setHeight}/>
                <Slider label={t("closure", "loop closure")} value={at} max={Math.max(1, slices.length - 1)} step={1}
                        shown={`${at + 1} / ${slices.length}`} onChange={setChosen}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>{t("search window", "탐색 범위")}</span>
                {WINDOWS.map((w) => <Choice key={w} chosen={w === half} onClick={() => setHalf(w)}>±{w} m</Choice>)}
            </div>
            <div className="text-center tabular-nums">
                {t(`scan ${slice.t}, best score ${best.score.toFixed(2)}. Height ${h}: ${perHeight[h]} of ${blocks} nodes evaluated over ${rotations} rotations.`,
                    `스캔 ${slice.t}, 가장 좋은 점수 ${best.score.toFixed(2)}. 높이 ${h}에서는 회전 ${rotations}개의 노드 ${blocks}개 가운데 ${perHeight[h]}개를 계산했다.`)}
                <br/>
                {t(`All heights: ${best.evaluations} evaluations for ${best.candidates} candidates (${share} %).`,
                    `모든 높이를 합해 후보 ${best.candidates}개에 대해 ${best.evaluations}번 계산했다(${share} %).`)}
            </div>
        </div>
    )
}

export default ClosureSearchDemo
