import {useMemo, useState} from "react";
import Space, {Segment, SpaceItems} from "../../3d/Space";
import {useTr} from "../../../libs/i18n";
import {IkdTree} from "../../../libs/ikdTree";
import {Rng} from "../../../libs/rng";
import {mixHex, PALETTES} from "../../../libs/trace/timeline";
import {Vec3} from "../../../libs/trace/types";
import {useTheme} from "../../../libs/useTheme";
import {Choice, Legend, Slider} from "../foundations/controls";
import {robotItem} from "../inertial/scene";

// 로봇이 앞으로 가며 지도에 점을 넣고 뒤의 점을 지운다. ikd-Tree의 모양과 node의 bounding box를 함께 그린다.

const STRETCH = 1           // 한 번에 가는 거리(m)
const BATCH = 14            // 그때 넣는 점의 수
const HALF = 1.1            // 통로의 반폭(m)
const WALL = 1.2            // 벽의 높이(m)
const LONGEST = 10          // 통로의 길이를 STRETCH로 나눈 값
const BALANCES = [0.6, 0.75, Infinity]

type Step = "advance" | "delete"
const START: Step[] = ["advance", "advance", "advance"]

// 바닥과 두 벽 위의 점.
function stretch(rng: Rng, from: number): Vec3[] {
    return Array.from({length: BATCH}, (_, k): Vec3 => {
        const x = from + STRETCH * rng.uniform01(), s = rng.uniform01()
        if (k % 3 === 0) return [x, HALF * (2 * s - 1), 0]
        return [x, k % 3 === 1 ? HALF : -HALF, WALL * s]
    })
}

const LENGTH = STRETCH * LONGEST
const SIDES: Vec3[][] = [-HALF, HALF].map((y): Vec3[] => [[0, y, 0], [LENGTH, y, 0], [LENGTH, y, WALL], [0, y, WALL]])

interface State {
    tree: IkdTree
    front: number           // 넣은 구간의 끝
    back: number            // 지운 구간의 끝
    rebuilt: number         // 마지막 조작에서 다시 만든 subtree의 점 수
}

// 조작을 처음부터 다시 한다. tree는 작아서 한 번에 1 ms도 걸리지 않는다.
function replay(steps: Step[], balance: number): State {
    const rng = new Rng(7)
    const tree = new IkdTree([], balance, balance === Infinity ? Infinity : 0.5)
    let front = 0, back = 0, before = 0
    for (const step of steps) {
        before = tree.rebuilt
        if (step === "advance") {
            for (const p of stretch(rng, front)) tree.insert(p)
            front += STRETCH
        } else {
            back += STRETCH
            tree.deleteBox([-1, -10, -10], [back, 10, 10])
        }
    }
    return {tree, front, back, rebuilt: tree.rebuilt - before}
}

interface Drawn {
    id: number
    depth: number
    rank: number            // 왼쪽부터 센 순서
    parent: Drawn | null
    dead: boolean           // 점을 지웠다
    empty: boolean          // subtree에 남은 점이 없다
}

function layout(tree: IkdTree): Drawn[] {
    const out: Drawn[] = []
    let rank = 0
    const visit = (id: number, depth: number, parent: Drawn | null, gone: boolean): void => {
        if (id < 0) return
        const {left, right, deleted, push, gone: all} = tree.nodes[id]
        const node: Drawn = {id, depth, rank: 0, parent, dead: gone || deleted, empty: gone || all}
        visit(left, depth + 1, node, gone || push)
        node.rank = rank++
        out.push(node)
        visit(right, depth + 1, node, gone || push)
    }
    visit(tree.root, 0, null, false)
    return out
}

function edgesOf(low: Vec3, high: Vec3): Segment[] {
    const corner = (i: number): Vec3 => [i & 1 ? high[0] : low[0], i & 2 ? high[1] : low[1], i & 4 ? high[2] : low[2]]
    return [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]]
        .map(([a, b]): Segment => [corner(a), corner(b)])
}

const [WIDTH, HEIGHT, MARGIN] = [460, 190, 12]

const IkdTreeDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const [steps, setSteps] = useState<Step[]>(START)
    const [balance, setBalance] = useState(BALANCES[0])
    const [level, setLevel] = useState(2)
    const {tree, front, back, rebuilt} = useMemo(() => replay(steps, balance), [steps, balance])
    const nodes = useMemo(() => layout(tree), [tree])
    const height = tree.height()
    const shown = Math.min(level, Math.max(0, height - 1))
    const color = (depth: number) => mixHex(palette.est, palette.map, height > 1 ? depth / (height - 1) : 0)

    const items = useMemo<SpaceItems>(() => {
        const alive = nodes.filter((n) => !n.dead)
        const tint = (depth: number) => mixHex(palette.est, palette.map, height > 1 ? depth / (height - 1) : 0)
        return {
            points: {
                kind: "points", radius: 0.05, color: palette.map, points: alive.map((n) => tree.points[n.id]), tints: alive.map((n) => tint(n.depth)),
            },
            walls: {kind: "solid", faces: SIDES, color: palette.wall},
            boxes: {
                kind: "lines", width: 0.025, color: palette.pick,
                pairs: nodes.filter((n) => n.depth === shown && !n.empty).flatMap((n) => edgesOf(tree.nodes[n.id].low, tree.nodes[n.id].high)),
            },
            robot: robotItem({r: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [front, 0, 0]}, front, palette.gt),
        }
    }, [nodes, tree, height, shown, front, palette])

    const px = (rank: number) => MARGIN + (WIDTH - 2 * MARGIN) * (nodes.length > 1 ? rank / (nodes.length - 1) : 0.5)
    const py = (depth: number) => MARGIN + (HEIGHT - 2 * MARGIN) * (height > 1 ? depth / Math.max(height - 1, 6) : 0)
    const add = (step: Step) => setSteps([...steps, step])
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full my-4">
            <Space items={items} from={[-3.5, -8.5, 6.5]} target={[LENGTH / 2, 0, 0]} width={620}
                   label={t("points of the map colored by their depth in the ikd-Tree, and the bounding boxes of one level", "ikd-Tree에서의 깊이로 색을 칠한 지도의 점과, 한 깊이의 bounding box")}/>
            <svg viewBox={`0 0 ${WIDTH} ${HEIGHT}`} className="w-full max-w-[560px]" role="img"
                 aria-label={t("the ikd-Tree, its root at the top", "ikd-Tree. 맨 위가 root다")}>
                {nodes.map((n) => n.parent && (
                    <line key={n.id} x1={px(n.rank)} y1={py(n.depth)} x2={px(n.parent.rank)} y2={py(n.parent.depth)}
                          stroke={palette.beam} strokeWidth={0.7}/>
                ))}
                {nodes.map((n) => (
                    <circle key={n.id} cx={px(n.rank)} cy={py(n.depth)} r={2.6} fill={n.dead ? "var(--surface)" : color(n.depth)}
                            stroke={n.dead ? palette.mark : n.depth === shown ? palette.pick : "none"} strokeWidth={1.2}/>
                ))}
            </svg>
            <Legend items={[
                ["●", palette.est, t("points near the root", "root에 가까운 점")], ["●", palette.map, t("points far from the root", "root에서 먼 점")],
                ["○", palette.mark, t("deleted, still in the tree", "지웠지만 tree에 남은 점")],
                ["━", palette.pick, t("bounding boxes at the chosen depth", "고른 깊이의 bounding box")],
            ]}/>
            <div className="text-center tabular-nums min-h-[3em]">
                {t(`points: ${tree.size}, deleted nodes: ${nodes.length - tree.size}, height: ${height}`,
                    `점 ${tree.size}개, 지운 node ${nodes.length - tree.size}개, 높이 ${height}`)}<br/>
                {t(`last operation: ${rebuilt} points in rebuilt subtrees`, `마지막 조작에서 다시 만든 subtree의 점 ${rebuilt}개`)}
            </div>
            <div className="w-full max-w-[460px]">
                <Slider label={t("depth", "깊이")} value={shown} max={Math.max(0, height - 1)} step={1} shown={String(shown)} onChange={setLevel}/>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <Choice chosen={false} onClick={() => { if (front < LENGTH) add("advance") }}>
                    {t(`move on and insert ${BATCH} points`, `앞으로 가며 점 ${BATCH}개 넣기`)}
                </Choice>
                <Choice chosen={false} onClick={() => { if (back + STRETCH < front) add("delete") }}>
                    {t("delete the last box behind", "맨 뒤의 상자 지우기")}
                </Choice>
                <Choice chosen={false} onClick={() => setSteps(START)}>{t("start again", "처음부터")}</Choice>
            </div>
            <div className="flex flex-wrap justify-center items-center gap-1.5">
                <span>α_bal</span>
                {BALANCES.map((b) => (
                    <Choice key={b} chosen={b === balance} onClick={() => setBalance(b)}>
                        {b === Infinity ? t("no rebuilding", "rebuild 안 함") : String(b)}
                    </Choice>
                ))}
            </div>
        </div>
    )
}

export default IkdTreeDemo
