import {ReactNode, useEffect, useMemo, useRef, useState} from "react";
import {GridMap} from "../../libs/grid";
import {Palette, PALETTES, SlamScene} from "../../libs/trace/timeline";
import {useTheme} from "../../libs/useTheme";
import {fieldAspect, wholeOf} from "../3d/Field";
import SlamField, {groundOf} from "./SlamField";
import {useTr} from "../../libs/i18n";

// SLAM 재생은 단일 위상이다 — 이벤트 스트림이 곧 애니메이션. tick 은 "보이는 이벤트 수"
// (컷오프)이고, 자동 재생은 화면에 들어왔을 때 시작한다. 스텝이 적은 실행은 천천히, 많은 실행은
// 빠르게 넘겨 전체 길이를 5초와 14초 사이에 둔다. ⏮/⏭ 은 정지 상태에서 이벤트 하나씩 밟는다 — 관측이 들어오고 추정이 갱신되는
// 순서를 직접 관찰하는 것이 이 사이트의 학습 단위다.
const STEP_MS = 260;
const PLAY_MS = [5000, 14000] as const;
const MAX_WIDTH = 720;
const MAX_HEIGHT = 470;

interface TracePlayerProps {
    map: GridMap;
    scene: SlamScene;
    autoPlay?: boolean;
    // 화면 폭(px). 생략하면 본문 폭에 맞춘다.
    panel?: number;
    // 플레이어 아래 추가 컨트롤 (sandbox의 프리셋/파라미터 칩 등).
    footer?: ReactNode;
    // 셀 페인팅 핸들러 — 있을 때만 grid 편집이 활성화된다 (sandbox 의 벽 그리기).
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
}

const Btn = ({onClick, label, children}: {
    onClick: () => void; label: string; children: ReactNode
}) => (
    <button type="button" onClick={onClick} aria-label={label}
            className="px-1.5 py-1 rounded border border-border hover:bg-surface leading-none">
        {children}
    </button>
)

// 이 실행에 실제로 나오는 표시만 설명한다.
const SceneLegend = ({scene}: {scene: SlamScene}) => {
    const t = useTr()
    const palette: Palette = PALETTES[useTheme()]
    const items: Array<[boolean, string, string, string]> = [
        [true, "- -", palette.gt, t("true path", "실제 경로")],
        [scene.posesEst.length > 0, "━", palette.est, t("estimate", "추정")],
        [["icp", "ndt"].includes(scene.algorithm), "●", palette.est,
            t("scans placed at the estimate", "추정 pose에 놓은 스캔")],
        [scene.clouds.length > 0, "●", palette.particle, t("particles", "particle")],
        [scene.beliefs.length > 0, "■", palette.particle, "belief"],
        [scene.mapDiffs.length > 0, "■", palette.map, t("mapped as occupied", "occupied로 추정한 셀")],
        [scene.steps.some((s) => s.points.length > 0), "●", palette.hit, t("current measurement", "현재 관측")],
        [scene.gtLandmarks.length > 0, "▮", palette.mark, t("true landmark", "실제 landmark")],
        [scene.landmarkFrames.length > 0, "▮", palette.landmark, t("estimated landmark", "추정한 landmark")],
        [true, "■", palette.wall, t("wall", "벽")],
    ]
    return (
        <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5 text-xs text-muted">
            {items.filter(([shown]) => shown).map(([, sign, color, label]) => (
                <span key={label} className="inline-flex items-center gap-1">
                    <span aria-hidden="true" className="font-bold" style={{color}}>{sign}</span>{label}
                </span>
            ))}
        </div>
    )
}

const TracePlayer = ({map, scene, autoPlay = true, panel, footer, onPaintCell}: TracePlayerProps) => {
    const t = useTr()
    const total = scene.total
    const [tick, setTick] = useState(autoPlay ? 0 : total)
    const [playing, setPlaying] = useState(autoPlay)
    const finished = tick >= total

    // 벽이나 파라미터가 바뀌면 다른 실행이므로 처음부터 다시 보여 준다.
    useEffect(() => {
        if (!autoPlay) return
        setTick(0)
        setPlaying(true)
    }, [scene, autoPlay])

    const box = useRef<HTMLDivElement>(null)
    const [room, setRoom] = useState(0)
    const [visible, setVisible] = useState(false)
    useEffect(() => {
        const el = box.current
        if (!el) return
        const resize = new ResizeObserver(() => setRoom(el.clientWidth))
        resize.observe(el)
        const seen = new IntersectionObserver(([entry]) => setVisible(entry.isIntersecting), {threshold: 0.4})
        seen.observe(el)
        return () => {
            resize.disconnect()
            seen.disconnect()
        }
    }, [])
    const width = panel ?? Math.min(room, MAX_WIDTH, MAX_HEIGHT * fieldAspect(wholeOf(groundOf(map))))

    useEffect(() => {
        if (!playing || finished || !visible) return
        const span = Math.min(PLAY_MS[1], Math.max(PLAY_MS[0], scene.steps.length * STEP_MS))
        const timer = window.setTimeout(() => setTick((v) => Math.min(total, v + Math.max(1, Math.round(16 * total / span)))),
            Math.max(16, span / total))
        return () => window.clearTimeout(timer)
    }, [playing, finished, visible, tick, total, scene])

    // 스트림이 끝나면 자동 재생을 멈춘다.
    useEffect(() => {
        if (playing && tick >= total) setPlaying(false)
    }, [playing, tick, total])

    const replay = () => {
        setTick(0)
        setPlaying(true)
    }
    const stepBy = (d: number) => {
        setPlaying(false)
        setTick((v) => Math.max(0, Math.min(total, v + d)))
    }

    // 상태 라인: 마지막 가시 스텝의 t 와 (run_finished 가 보이면) 지표.
    const currentT = useMemo(() => {
        let last: number | null = null
        for (const s of scene.steps) if (s.seq <= tick) last = s.t
        return last
    }, [scene, tick])
    const metricsShown = scene.metrics !== undefined && scene.total > 0 && tick >= total

    return (
        <div ref={box} className="flex flex-col gap-2 items-center w-full">
            {width > 0 && <SlamField map={map} width={width} scene={scene} cutoff={tick} onPaintCell={onPaintCell}/>}
            <SceneLegend scene={scene}/>

            <div className="flex items-center gap-1.5 text-xs text-muted w-full" style={{maxWidth: Math.max(300, width)}}>
                <Btn onClick={() => stepBy(-1)} label={t("step back one event", "이벤트 하나 뒤로")}>
                    <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                        <path d="M7 5h2v14H7zM19 5v14l-8-7 8-7z"/>
                    </svg>
                </Btn>
                {playing
                    ? <Btn onClick={() => setPlaying(false)} label={t("pause", "일시정지")}>
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                            <path d="M7 5h4v14H7zM13 5h4v14h-4z"/>
                        </svg>
                    </Btn>
                    : <Btn onClick={finished ? replay : () => setPlaying(true)} label={t("play", "재생")}>
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                            <path d="M8 5v14l11-7z"/>
                        </svg>
                    </Btn>}
                <Btn onClick={() => stepBy(1)} label={t("step forward one event", "이벤트 하나 앞으로")}>
                    <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                        <path d="M5 5l8 7-8 7V5zM15 5h2v14h-2z"/>
                    </svg>
                </Btn>
                <input type="range" min={0} max={total} value={Math.min(tick, total)}
                       onChange={(e) => {
                           setPlaying(false)
                           setTick(parseInt(e.target.value))
                       }}
                       className="flex-1 accent-[var(--accent)]"
                       aria-label={t("timeline — scrub the event stream", "타임라인 — 이벤트 스트림을 스크럽")}/>
            </div>

            <div className="text-xs text-muted text-center tabular-nums">
                {t("step", "스텝")}{" "}
                <span className="font-semibold" style={{color: "var(--accent)"}}>{currentT ?? "–"}</span>
                {" · "}{t("events", "이벤트")}{" "}
                <span className="font-semibold">{Math.min(tick, total)}/{total}</span>
                {metricsShown && (
                    <>
                        {" · "}
                        {Object.entries(scene.metrics!).map(([k, v]) => (
                            <span key={k} className="ml-1 font-mono">
                                {k} <span className="font-semibold">{v.toFixed(4)}</span>
                            </span>
                        ))}
                    </>
                )}
            </div>

            {footer}
        </div>
    )
}

export default TracePlayer
