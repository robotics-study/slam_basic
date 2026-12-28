import {ReactNode, useEffect, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../CanvasFigure";
import TracePlayer from "../player/TracePlayer";
import {fieldAspect, wholeOf} from "../3d/Field";
import {groundOf} from "../player/SlamField";
import {loadScenario, LoadedScenario, ScenarioJson} from "../../libs/trace/load";
import {buildScene, SlamScene} from "../../libs/trace/timeline";
import {cellToWorld, GridMap} from "../../libs/grid";
import {groundTruth} from "../../libs/sim";
import {ParamValue, Point, TraceEvent} from "../../libs/trace/types";
import {useTr} from "../../libs/i18n";

// 라이브 sandbox — 페이지의 알고리즘을 브라우저에서 직접 돌린다. 저장소의 Python/C++
// 구현과 필드 단위로 동일한 미러 엔진(libs/algorithms)이 그대로 실행되고, recorded trace
// 재생은 어디에도 없다. 셀을 드래그해 벽을 그리면 스캔이 바뀌고 재실행이 즉시 돈다.
// 파라미터 칩은 configs/<section>/<algo>.yaml 의 선언과 같은 키를 같은 값 사다리에서 고른다.

export interface ScenarioPreset {
    // maps/scenarios/<slug>.yaml 슬러그 (버튼 라벨과 동일).
    name: string;
    // 이 시나리오에서만 다른 파라미터 초기값.
    params?: Record<string, ParamValue>;
}

export interface ParamChip {
    key: string;
    label?: string;
    values: Array<number | boolean | string>;
    // 값마다 버튼을 하나씩 둔다. 방법처럼 이름을 보고 골라야 하는 파라미터에 쓴다.
    spread?: boolean;
}

// 데모 드라이버와 같은 주입 계약 (demos/demo_common.py): 선언된 센서 파라미터는
// 시나리오의 센서 블록에서, seed 는 시나리오의 seed 로 채워진다 — 기본값은 자리채우기일
// 뿐이고, 없는 필드를 선언한 것은 조용한 기본값이 아니라 오류다. (seed 는 확률적 알고리즘만 선언한다.)
const SENSOR_KEYS = ["beams", "fov_deg", "range_max", "sigma_range", "sigma_bearing", "p_detect", "false_rate"] as const
const CAMERA_KEYS = ["width", "height", "fx", "fy", "cx", "cy", "sigma_pixel", "baseline"] as const

function injectSensor(defaults: Record<string, ParamValue>, scenario: ScenarioJson): Record<string, ParamValue> {
    const out = {...defaults}
    if ("seed" in defaults) out["seed"] = scenario.seed
    for (const key of SENSOR_KEYS) {
        if (key in defaults) {
            const v = scenario.sensor[key]
            if (v === undefined) throw new Error(`scenario sensor lacks "${key}" declared by the algorithm`)
            out[key] = v
        }
    }
    for (const key of CAMERA_KEYS) {
        if (key in defaults) {
            const v = scenario.camera?.[key]
            if (v === undefined) throw new Error(`scenario camera lacks "${key}" declared by the algorithm`)
            out[key] = v
        }
    }
    // start pose는 안다고 가정하므로 시나리오의 첫 GT pose를 넣는다. 출발점이 다른 시나리오도 같은 기본값으로 돈다.
    const [x, y, theta] = groundTruth(scenario.path, scenario.step_meters, scenario.poses3, scenario.spline).poses[0]
    for (const [key, value] of Object.entries({x0: x, y0: y, theta_deg: theta * (180 / Math.PI)})) {
        if (key in defaults) out[key] = value
    }
    return out
}

// 셀의 중심이 경로에 이보다 가까우면 벽을 놓지 못한다 (셀의 반대각선 + Jackal의 반너비 0.22 m).
const onPath = (map: GridMap, path: Point[], row: number, col: number): boolean => {
    const [x, y] = cellToWorld(map, [row, col])
    const keep = map.resolution * Math.SQRT1_2 + 0.22
    return path.slice(1).some(([bx, by], k) => {
        const [ax, ay] = path[k]
        const [dx, dy] = [bx - ax, by - ay]
        const u = Math.min(1, Math.max(0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy || 1)))
        return Math.hypot(ax + u * dx - x, ay + u * dy - y) < keep
    })
}

export interface SandboxProps {
    presets: ScenarioPreset[];
    // 라이브 엔진 — (맵, 시나리오, 파라미터) → trace 이벤트. 알고리즘 페이지가 모듈 상수로 넘긴다.
    // 오래 걸리는 엔진은 worker에서 돌리고 Promise를 돌려준다.
    run: (grid: GridMap, scenario: ScenarioJson, params: Record<string, ParamValue>) => TraceEvent[] | Promise<TraceEvent[]>;
    // 데모 기본 파라미터 (configs yaml 의 기본값과 동일).
    params: Record<string, ParamValue>;
    // 클릭마다 사다리를 순환하는 파라미터 칩 — 없는 알고리즘은 칩 없이 프리셋만.
    chips?: ParamChip[];
    label: string;
    // 벽이 추정에 영향을 주지 않는 알고리즘은 벽 그리기를 끈다.
    walls?: boolean;
    // 끝난 실행을 요약하는 그림. 플레이어 아래에 둔다.
    summary?: (scene: SlamScene, params: Record<string, ParamValue>) => ReactNode;
}

interface Run {
    grid: GridMap;
    scene: SlamScene;
    params: Record<string, ParamValue>;
    from: number;                      // 재생을 시작할 이벤트
}

// 주행이 끝난 뒤에 한꺼번에 최적화하는 추정기의 첫 iterate. 주행하면서 추정하거나 지도를 만드는 알고리즘이면 0이다.
const firstIterate = (scene: SlamScene): number => {
    if (scene.mapDiffs.length > 0) return 0
    const [first, last] = [scene.trajectories.at(0), scene.steps.at(-1)]
    return first && last && first.seq > last.seq ? first.seq : 0
}

export const SandboxScene = ({
    presets, run, params: defaultParams, chips = [], label, walls = true, summary,
}: SandboxProps) => {
    const t = useTr()
    const [presetName, setPresetName] = useState(presets[0].name)
    const [scenario, setScenario] = useState<ScenarioJson | null>(null)
    // 편집된 맵 (벽 페인팅) — 프리셋 전환 시 시나리오와 함께 되돌아온다.
    const [grid, setGrid] = useState<GridMap | null>(null)
    const [params, setParams] = useState<Record<string, ParamValue>>(defaultParams)
    const [error, setError] = useState<string | null>(null)
    // 리셋은 presetName 이 이미 같아도 로드를 다시 촉발해야 하므로 별도 nonce 를 돈다.
    const [nonce, setNonce] = useState(0)

    useEffect(() => {
        let cancelled = false
        const preset = presets.find((p) => p.name === presetName) ?? presets[0]
        loadScenario(preset.name).then((l: LoadedScenario) => {
            if (cancelled) return
            // 편집 대상 사본 (occupied 복사). 파라미터는 주입 계약대로 재구성 —
            // 프리셋마다 센서 기본값이 다르다 (corridor02 의 range_max 2.5 등).
            setGrid({...l.grid, occupied: [...l.grid.occupied]})
            setScenario(l.scenario)
            setParams(injectSensor({...defaultParams, ...preset.params}, l.scenario))
            setError(null)
        }).catch((e: unknown) => {
            if (!cancelled) setError(e instanceof Error ? e.message : String(e))
        })
        return () => {
            cancelled = true
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [presetName, nonce])

    // 라이브: 맵/시나리오/파라미터가 바뀔 때마다 엔진을 다시 돌리고 재생이 0부터 돈다.
    // 엔진이 던지는 거부(센서 타입 불일치 등)는 크래시가 아니라 error 카드다.
    // 새 결과가 나올 때까지 앞의 실행을 그대로 보여 준다. 지도와 scene은 항상 같은 실행의 것이어야 하므로 함께 둔다.
    const [result, setResult] = useState<Run | null>(null)
    const [running, setRunning] = useState(false)
    useEffect(() => {
        if (!scenario || !grid) return
        let stale = false
        setRunning(true)
        const compute = async () => run(grid, scenario, params)
        compute().then((events) => {
            if (stale) return
            const scene = buildScene(events)
            // 파라미터만 바뀌었으면 주행은 앞의 실행과 같으므로, 최적화가 시작되는 곳부터 보여 준다.
            setResult((prev) => ({grid, scene, params, from: prev?.grid === grid ? firstIterate(scene) : 0}))
        }).catch((e: unknown) => {
            if (!stale) setError(e instanceof Error ? e.message : String(e))
        }).finally(() => {
            if (!stale) setRunning(false)
        })
        return () => {
            stale = true
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [scenario, grid, params])

    // 벽 페인팅 — 셀을 드래그하면 grid가 바뀌고 scene 이 다시 돈다.
    const paintCell = (row: number, col: number, occupied: boolean) => {
        setGrid((prev) => {
            // 로봇은 정해진 경로를 그대로 달린다. 그 위에 벽을 놓으면 벽을 뚫고 지나가게 된다.
            if (!prev || !scenario || (occupied && onPath(prev, scenario.path, row, col))) return prev
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }

    // 파라미터 칩 클릭 — 사다리를 한 칸 순환.
    const cycleParam = (chip: ParamChip) => setParams((prev) => {
        const cur = prev[chip.key]
        const i = chip.values.findIndex((v) => v === cur)
        const next = chip.values[(i + 1) % chip.values.length]
        return {...prev, [chip.key]: next}
    })

    const controls: ReactNode = (
        <div className="flex flex-col items-center gap-1.5 text-xs text-muted">
            <div className="flex items-center justify-center gap-1.5 flex-wrap">
                {presets.map((p) => (
                    <button key={p.name} type="button" onClick={() => setPresetName(p.name)}
                            className="px-2 py-0.5 rounded border font-mono"
                            style={p.name === presetName
                                ? {borderColor: "var(--accent)", color: "var(--accent)", fontWeight: 600}
                                : undefined}>
                        {p.name}
                    </button>
                ))}
            </div>
            {chips.filter((chip) => chip.spread).map((chip) => (
                <div key={chip.key} className="flex items-center justify-center gap-1.5 flex-wrap">
                    {chip.values.map((value) => (
                        <button key={String(value)} type="button" aria-pressed={params[chip.key] === value}
                                onClick={() => setParams((prev) => ({...prev, [chip.key]: value}))}
                                className="px-1.5 py-0.5 rounded border border-border font-mono hover:bg-surface"
                                style={params[chip.key] === value
                                    ? {borderColor: "var(--accent)", color: "var(--accent)", fontWeight: 600}
                                    : undefined}>
                            {String(value)}
                        </button>
                    ))}
                </div>
            ))}
            {chips.some((chip) => !chip.spread) && (
                <div className="flex items-center justify-center gap-1.5 flex-wrap">
                    {chips.filter((chip) => !chip.spread).map((chip) => (
                        <button key={chip.key} type="button" onClick={() => cycleParam(chip)}
                                aria-label={t(`cycle ${chip.key}`, `${chip.key} 순환 변경`)}
                                className="px-1.5 py-0.5 rounded border border-border font-mono tabular-nums hover:bg-surface">
                            {`${chip.label ?? chip.key}=${String(params[chip.key])}`}
                        </button>
                    ))}
                </div>
            )}
            <div className="flex items-center justify-center gap-1.5">
                <button type="button" onClick={() => setNonce((n) => n + 1)}
                        aria-label={t("reset the sandbox", "sandbox 초기화")}
                        className="px-2 py-0.5 rounded border border-border hover:bg-surface inline-flex items-center gap-1">
                    <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor"
                         strokeWidth="2.4" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">
                        <path d="M3 12a9 9 0 1 0 3-6.7"/>
                        <path d="M3 4v5h5"/>
                    </svg>
                </button>
            </div>
            {walls && <div className="text-xs text-muted text-center">
                {t("Drag cells to draw or erase walls. The scan changes and the estimator runs again from step 0. The path of the robot stays free.",
                   "셀을 드래그하면 벽을 그리거나 지울 수 있다. 그때마다 스텝 0부터 다시 추정한다. 로봇이 지나가는 길에는 벽을 놓을 수 없다.")}
            </div>}
        </div>
    )

    if (error) {
        return (
            <div className="rounded-xl border border-border bg-surface p-4 text-sm text-muted text-center">
                {t("engine refused this run", "엔진이 이 실행을 거부했습니다")}:{" "}
                <span className="font-mono">{error}</span>
            </div>
        )
    }

    return (
        <CanvasFigure label={label} modal={result ? (
            <TracePlayer map={result.grid} scene={result.scene}
                         panel={modalCanvasSize(fieldAspect(wholeOf(groundOf(result.grid)))).width}/>
        ) : undefined}>
            {result
                ? <div aria-busy={running} className={running ? "opacity-60 transition-opacity delay-150" : undefined}>
                    <TracePlayer map={result.grid} scene={result.scene} from={result.from} onPaintCell={walls ? paintCell : undefined}
                                 footer={<>{summary?.(result.scene, result.params)}{controls}</>}/>
                </div>
                : <div style={{minHeight: 340}} className="grid place-items-center text-sm text-muted">…</div>}
        </CanvasFigure>
    )
}
