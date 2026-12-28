import {useMemo, useState} from "react";
import Field, {Edit, Layers, RowCol, XY} from "../../3d/Field";
import {costOf, eliminate, minimumDegree, nestedDissection, Pair} from "../../../libs/elimination";
import {PALETTES} from "../../../libs/trace/timeline";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider, usePlayback} from "../foundations/controls";

// 로봇이 지나간 pose를 한 번에 하나씩 소거한다. 바닥의 칸 하나가 pose 하나이고, 칸을 누르면 그 pose를 다음에 소거한다.
type Shape = "chain" | "loop" | "lanes"

interface Route {
    cells: Array<[number, number]>  // 스텝마다 (열, 아래에서 센 행)
    links: Pair[]
    size: [number, number]
}

const chainOf = (count: number): Pair[] => Array.from({length: count - 1}, (_, k): Pair => [k, k + 1])

function routeOf(shape: Shape, lanes: number): Route {
    if (shape === "chain") {
        return {cells: Array.from({length: 14}, (_, k): [number, number] => [k, 1]), links: chainOf(14), size: [14, 3]}
    }
    if (shape === "loop") {
        const [w, h] = [9, 6]
        const cells: Route["cells"] = []
        for (let c = 0; c < w; c++) cells.push([c, 0])
        for (let r = 1; r < h; r++) cells.push([w - 1, r])
        for (let c = w - 2; c >= 0; c--) cells.push([c, h - 1])
        for (let r = h - 2; r > 0; r--) cells.push([0, r])
        return {cells, links: [...chainOf(cells.length), [0, cells.length - 1]], size: [w, h]}
    }
    // 바닥을 왕복하며 훑는 경로. 이웃한 줄에서 같은 열에 있는 pose끼리 loop closure로 이어진다.
    const at = (r: number, c: number) => r * lanes + (r % 2 ? lanes - 1 - c : c)
    const cells: Route["cells"] = new Array(lanes * lanes)
    const links = chainOf(lanes * lanes)
    for (let r = 0; r < lanes; r++) {
        for (let c = 0; c < lanes; c++) {
            cells[at(r, c)] = [c, r]
            if (r > 0 && at(r, c) - at(r - 1, c) > 1) links.push([at(r - 1, c), at(r, c)])
        }
    }
    return {cells, links, size: [lanes, lanes]}
}

type Named = "trajectory" | "degree" | "dissection"
const NAMED: Named[] = ["trajectory", "degree", "dissection"]
const POSE = 3              // pose 하나의 자유도

interface Plan {
    name: Named | "own"
    order: number[]
}

const EliminationDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [shape, setShape] = useState<Shape>("lanes")
    const [lanes, setLanes] = useState(6)
    const route = useMemo(() => routeOf(shape, lanes), [shape, lanes])
    const count = route.cells.length

    const plans = useMemo(() => {
        const positions = route.cells.map(([c, r]): XY => [c, r])
        return {
            trajectory: route.cells.map((_, k) => k),
            degree: minimumDegree(route.cells.length, route.links),
            dissection: nestedDissection(route.links, positions),
        }
    }, [route])
    const [chosen, setChosen] = useState<Named>("trajectory")
    // 직접 고른 순서는 만들 때의 경로에만 쓸 수 있다.
    const [own, setOwn] = useState<{route: Route; order: number[]} | null>(null)
    const mine = own?.route === route ? own.order : null
    const plan: Plan = mine ? {name: "own", order: mine} : {name: chosen, order: plans[chosen]}
    const {order} = plan

    const {box, shown, playing, toggle, replay, seek} = usePlayback(count, 5000 / count)

    const pick = (row: number, col: number, removing: boolean) => {
        const v = route.cells.findIndex(([c, r]) => c === col && r === route.size[1] - 1 - row)
        const done = order.slice(0, shown)
        if (v < 0 || done.includes(v) === removing) return
        const rest = order.slice(shown).filter((u) => u !== v)
        // 이미 소거한 pose를 누르면 되돌린다.
        setOwn({route, order: removing ? [...done, v, ...rest] : [...done.filter((u) => u !== v), v, ...rest]})
        seek(removing ? shown + 1 : shown - 1)
    }

    const full = useMemo(() => eliminate(route.links, order), [route, order])
    const rows = useMemo(() => {
        const dims = route.cells.map(() => POSE)
        return [...NAMED.map((name): Plan => ({name, order: plans[name]})), ...(mine ? [{name: "own", order: mine} as Plan] : [])]
            .map((p) => {
                const elimination = eliminate(route.links, p.order)
                return {...p, fill: elimination.fill.length, ...costOf(elimination, p.order, dims)}
            })
    }, [route, plans, mine])

    const ground = useMemo(() => ({width: route.size[0], height: route.size[1], resolution: 1, origin: [0, 0] as XY}), [route])
    const cellOf = (v: number): RowCol => [route.size[1] - 1 - route.cells[v][1], route.cells[v][0]]
    const {layers, edit} = useMemo((): {layers: Layers; edit: Edit} => {
        const gone = new Set(order.slice(0, shown))
        const center = (v: number): XY => [route.cells[v][0] + 0.5, route.cells[v][1] + 0.5]
        // 바로 앞의 줄을 건너뛰는 연결은 pose 위를 지나므로 옆으로 휘어 그린다.
        const curve = ([i, j]: Pair): Array<[XY, XY]> => {
            const [[ax, ay], [bx, by]] = [center(i), center(j)]
            const far = Math.max(Math.abs(ax - bx), Math.abs(ay - by)) > 1.5
            const bend = far ? 0.12 : 0
            const points = Array.from({length: far ? 9 : 2}, (_, k, n = far ? 8 : 1): XY => {
                const s = k / n
                const h = 4 * bend * s * (1 - s)
                return [ax + (bx - ax) * s - (by - ay) * h, ay + (by - ay) * s + (bx - ax) * h]
            })
            return points.slice(1).map((p, k): [XY, XY] => [points[k], p])
        }
        const alive = ([i, j]: Pair) => !gone.has(i) && !gone.has(j)
        const partial = eliminate(route.links, order.slice(0, shown))
        const left = order.slice(shown)
        const last = center(count - 1)
        const before = center(count - 2)
        return {
            layers: {
                gone: {kind: "cells", cells: [...gone].map(cellOf), color: palette.mark, opacity: 0.35},
                parents: {kind: "segments", pairs: partial.columns.flatMap(curve), width: 0.03, z: 0.02, color: palette.mark, opacity: 0.35},
                links: {kind: "segments", pairs: route.links.filter(alive).flatMap(curve), width: 0.08, z: 0.04, color: palette.est},
                fill: {kind: "segments", pairs: partial.fill.filter(alive).flatMap(curve), width: 0.06, z: 0.06, color: palette.wrong},
                removed: {kind: "dots", points: [...gone].map(center), radius: 0.08, z: 0.05, color: palette.mark},
                poses: {kind: "dots", points: left.slice(1).map(center), radius: 0.15, z: 0.08, color: palette.est},
                next: left.length > 0 && {kind: "dots", points: [center(left[0])], radius: 0.19, z: 0.09, color: palette.pick},
                robot: {kind: "robot", pose: [...last, Math.atan2(last[1] - before[1], last[0] - before[0])], length: 0.62},
            },
            edit: {
                occupied: Array.from({length: route.size[0] * route.size[1]}, (_, k) => {
                    const [row, col] = [Math.floor(k / route.size[0]), k % route.size[0]]
                    return route.cells.some(([c, r], v) => gone.has(v) && c === col && r === route.size[1] - 1 - row)
                }),
                onPaintCell: pick,
            },
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [route, order, shown, palette])

    // R의 블록. 행 k는 k번째로 소거한 pose의 conditional이다.
    const pattern = useMemo(() => {
        const place = new Array<number>(count)
        order.forEach((v, k) => { place[v] = k })
        const added = new Set(full.fill.map(([i, j]) => i * count + j))
        const path = (blocks: Array<[number, number]>) => blocks.map(([r, c]) => `M${c + 0.06} ${r + 0.06}h.88v.88h-.88z`).join("")
        const known = full.columns.map(([u, v]): {at: [number, number]; fill: boolean} =>
            ({at: [place[v], place[u]], fill: added.has(Math.min(u, v) * count + Math.max(u, v))}))
        return {
            diagonal: path(order.map((_, k) => [k, k])),
            given: path(known.filter((b) => !b.fill).map((b) => b.at)),
            fill: path(known.filter((b) => b.fill).map((b) => b.at)),
        }
    }, [order, full, count])

    const nameOf: Record<Plan["name"], string> = {
        trajectory: t("order of the trajectory", "trajectory 순서"), degree: "minimum degree",
        dissection: "nested dissection", own: t("your order", "직접 고른 순서"),
    }
    const restart = (change: () => void) => {
        change()
        setOwn(null)
        replay()
    }
    const best = Math.min(...rows.map((r) => r.operations))
    return (
        <div ref={box} className="flex flex-col items-center gap-2.5 text-xs text-muted w-full">
            <div className="grid grid-cols-1 md:grid-cols-[minmax(0,1fr)_240px] gap-4 items-center justify-items-center w-full">
                <Field ground={ground} width={480} layers={layers} edit={edit}
                       label={t("poses that remain, their links, and the links created by the elimination", "남은 pose와 그 연결, 소거하면서 생긴 연결")}/>
                <figure className="m-0 w-full max-w-[240px] flex flex-col items-center gap-1">
                    <svg viewBox={`-0.5 -0.5 ${count + 1} ${count + 1}`} role="img" className="w-full"
                         aria-label={t(`nonzero blocks of R: ${count} on the diagonal and ${full.columns.length} above it, ${full.fill.length} of them fill-in`,
                             `R에서 0이 아닌 블록. diagonal ${count}개, 그 위 ${full.columns.length}개, 그중 fill-in ${full.fill.length}개`)}>
                        <path d={pattern.diagonal} fill={palette.mark}/>
                        <path d={pattern.given} fill={palette.est}/>
                        <path d={pattern.fill} fill={palette.wrong}/>
                        {shown < count && <rect x={-0.4} y={shown} width={count + 0.8} height={count - shown + 0.4} fill="var(--bg)" opacity={0.62}/>}
                        <rect x={-0.4} y={-0.4} width={count + 0.8} height={count + 0.8} fill="none" stroke="var(--border)" strokeWidth={count / 200}/>
                    </svg>
                    <figcaption>{t("R, rows in the order of elimination", "R. 행은 소거한 순서다")}</figcaption>
                </figure>
            </div>
            <Legend items={[
                ["●", palette.est, t("pose left", "남은 pose")], ["●", palette.pick, t("next pose", "다음에 소거할 pose")],
                ["━", palette.est, t("odometry or loop closure", "odometry나 loop closure")], ["━", palette.wrong, "fill-in"],
                ["●", palette.mark, t("eliminated", "소거한 pose")],
            ]}/>
            <div className="w-full max-w-[460px]">
                <Slider label={t("eliminated", "소거한 수")} value={shown} max={count} step={1} shown={`${shown} / ${count}`} onChange={seek}/>
                {shape === "lanes" && (
                    <Slider label={t("lanes", "줄의 수")} value={lanes} min={3} max={12} step={1} shown={`${lanes} × ${lanes}`}
                            onChange={(n) => restart(() => setLanes(n))}/>
                )}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={playing} onClick={toggle}>{playing ? t("pause", "일시정지") : t("play", "재생")}</Choice>
                {([["chain", t("straight path", "직선 경로")], ["loop", t("one loop", "한 바퀴")], ["lanes", t("parallel lanes", "왕복 경로")]] as Array<[Shape, string]>).map(([key, name]) => (
                    <Choice key={key} chosen={shape === key} onClick={() => restart(() => setShape(key))}>{name}</Choice>
                ))}
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                {NAMED.map((name) => (
                    <Choice key={name} chosen={plan.name === name} onClick={() => restart(() => setChosen(name))}>{nameOf[name]}</Choice>
                ))}
            </div>
            <div className="text-center">
                {t("Press a cell to eliminate its pose next. Press an eliminated one to take it back.",
                    "칸을 누르면 그 pose를 다음에 소거한다. 이미 소거한 pose를 누르면 되돌린다.")}
            </div>
            <div className="overflow-x-auto max-w-full">
                <table className="tabular-nums !my-0">
                    <thead><tr>
                        <th>{t("order", "순서")}</th>
                        <th>{t("fill-in blocks", "fill-in 블록")}</th>
                        <th>{t("entries of R", "R의 원소")}</th>
                        <th>{t("operations", "연산")}</th>
                        <th>{t("ratio", "비율")}</th>
                    </tr></thead>
                    <tbody>{rows.map((r) => (
                        <tr key={r.name} style={r.name === plan.name ? {color: "var(--accent)", fontWeight: 600} : undefined}>
                            <td>{nameOf[r.name]}</td><td>{r.fill}</td><td>{r.nnz.toLocaleString("en-US")}</td>
                            <td>{r.operations.toLocaleString("en-US")}</td><td>{(r.operations / best).toFixed(2)}</td>
                        </tr>
                    ))}</tbody>
                </table>
            </div>
        </div>
    )
}

export default EliminationDemo
