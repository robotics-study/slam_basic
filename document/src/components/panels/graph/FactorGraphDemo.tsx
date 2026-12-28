import {ReactNode, useMemo, useState} from "react";
import Field, {Ground, Layers, XY} from "../../3d/Field";
import {
    bearingRangeResidual, betweenResidual, diagonal, pointVariable, poseInformation, poseVariable, priorResidual, toPose,
} from "../../../libs/factors";
import {eliminate, Pair} from "../../../libs/elimination";
import {poseCompose, poseMinus, wrap} from "../../../libs/geometry";
import {buildSystem, cholesky, factorize, Matrix, optimize, Residual, Variable} from "../../../libs/leastSquares";
import {Palette, PALETTES} from "../../../libs/trace/timeline";
import {Point, Pose, Twist} from "../../../libs/trace/types";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import BlockPattern, {Block} from "./BlockPattern";

// factor를 하나씩 켜고 끄면서 information matrix와 추정이 어떻게 달라지는지 본다. 로봇은 landmark 세 개 사이를
// 다섯 pose로 돈다.
const GROUND: Ground = {width: 36, height: 26, resolution: 0.25, origin: [0, 0]}
const RAD = Math.PI / 180
const TRUTH: Pose[] = [
    [1.5, 1.2, 0], [4.2, 1.2, 15 * RAD], [6.8, 2.4, 80 * RAD], [6.0, 5.0, 170 * RAD], [2.6, 5.0, -150 * RAD],
]
const LANDMARKS: Point[] = [[4.2, 3.2], [8.2, 4.2], [0.8, 3.4]]
const MEANINGLESS = 10      // 방 하나보다 큰 표준편차(m)
const NAMES = [...TRUTH.map((_, k) => `x${k}`), ...LANDMARKS.map((_, k) => `l${k + 1}`)]
const POSES = TRUTH.length

const PRIOR = poseInformation(0.02, 0.02)
const MOTION = poseInformation(0.25, 0.12)
const LOOP = poseInformation(0.08, 0.04)
const SENSOR = diagonal(1 / 0.1 ** 2, 1 / 0.04 ** 2)
// 측정 오차는 고정해 두어 factor를 껐다 켜도 같은 측정이 나온다.
const MOTION_ERROR: Twist[] = [[0.18, 0.12, 0.13], [-0.14, 0.2, 0.1], [0.22, -0.1, 0.15], [0.16, 0.15, -0.05]]

type Kind = "prior" | "odometry" | "landmark" | "loop"

interface Factor {
    kind: Kind
    keys: number[]
    residual: Residual
}

const betweenOf = (kind: Kind, i: number, j: number, error: Twist, information: Matrix): Factor => {
    const [x, y, th] = poseMinus(TRUTH[i], TRUTH[j])
    const z: Twist = [x + error[0], y + error[1], wrap(th + error[2])]
    return {kind, keys: [i, j], residual: betweenResidual(i, j, z, information)}
}
const observationOf = (i: number, l: number, rangeError: number, bearingError: number): Factor => {
    const [[x, y, th], [lx, ly]] = [TRUTH[i], LANDMARKS[l]]
    return {
        kind: "landmark", keys: [i, POSES + l],
        residual: bearingRangeResidual(i, POSES + l, Math.hypot(lx - x, ly - y) + rangeError,
            wrap(Math.atan2(ly - y, lx - x) - th + bearingError), SENSOR),
    }
}

const ODOMETRY = MOTION_ERROR.map((error, k) => betweenOf("odometry", k, k + 1, error, MOTION))
const FACTORS: Factor[] = [
    ...ODOMETRY,
    {kind: "prior", keys: [0], residual: priorResidual(0, TRUTH[0], PRIOR)},
    observationOf(0, 0, 0.06, -0.02), observationOf(0, 2, -0.05, 0.03), observationOf(1, 0, 0.04, 0.02),
    observationOf(1, 1, 0.08, -0.03), observationOf(2, 1, -0.06, 0.02), observationOf(3, 0, 0.05, 0.03),
    observationOf(3, 1, -0.04, -0.02), observationOf(4, 0, 0.03, -0.03), observationOf(4, 2, 0.05, 0.02),
    betweenOf("loop", 0, 4, [0.05, -0.04, 0.02], LOOP),
]
const KINDS: Kind[] = ["prior", "odometry", "landmark", "loop"]
const nameOf = ({keys}: Factor) => keys.map((k) => NAMES[k]).join("–")
const colorOf = (kind: Kind, palette: Palette) => ({
    prior: palette.gt, odometry: palette.est, landmark: palette.landmark, loop: palette.loop,
})[kind]

// 초기값은 odometry를 이어 붙인 것이다. odometry factor를 꺼도 초기값은 그대로 둔다.
const START: Pose[] = [TRUTH[0]]
MOTION_ERROR.forEach((error, k) => {
    const [x, y, th] = poseMinus(TRUTH[k], TRUTH[k + 1])
    START.push(poseCompose(START[k], [x + error[0], y + error[1], wrap(th + error[2])]))
})

// diagonal이 1이 되게 맞춘 뒤 pivot이 0이 될 때까지 소거해 rank를 센다. 남은 차원이 정해지지 않은 방향의 수다.
function nullity(h: Matrix): number {
    const scale = h.map((row, i) => (row[i] > 0 ? 1 / Math.sqrt(row[i]) : 1))
    const a = h.map((row, i) => row.map((v, j) => v * scale[i] * scale[j]))
    const left = new Set(a.keys())
    while (left.size > 0) {
        const pivot = [...left].reduce((best, i) => (a[i][i] > a[best][best] ? i : best))
        if (a[pivot][pivot] < 1e-9) break
        left.delete(pivot)
        for (const i of left) {
            const f = a[i][pivot] / a[pivot][pivot]
            for (const j of left) a[i][j] -= f * a[pivot][j]
        }
    }
    return left.size
}

// 2σ 타원의 둘레
function ellipse([x, y]: XY, covariance: Matrix): XY[] {
    const low = cholesky([covariance[0].slice(0, 2), covariance[1].slice(0, 2)])
    if (!low) return []
    return Array.from({length: 33}, (_, k): XY => {
        const [c, s] = [2 * Math.cos(k * Math.PI / 16), 2 * Math.sin(k * Math.PI / 16)]
        return [x + low[0][0] * c, y + low[1][0] * c + low[1][1] * s]
    })
}

interface Estimate {
    poses: Pose[]
    landmarks: Array<{index: number; at: XY}>
    ellipses: XY[][]
    cost: number
    sigma: number           // 마지막 pose의 위치 표준편차(m)
}

// 켜진 factor가 닿는 변수만으로 문제를 만든다. 관측이 하나도 없는 landmark는 미지수가 아니다.
function solve(on: Factor[]): {used: number[]; free: number; estimate: Estimate | null} {
    const seen = LANDMARKS.map((_, l) => l).filter((l) => on.some((f) => f.keys.includes(POSES + l)))
    const used = [...TRUTH.keys(), ...seen.map((l) => POSES + l)]
    const slot = new Map(used.map((v, k) => [v, k]))
    const variables: Variable[] = [
        ...START.map((p) => poseVariable(p)),
        ...seen.map((l) => {
            const first = on.find((f) => f.keys.includes(POSES + l))!.keys[0]
            const [x, y] = poseMinus(TRUTH[first], [LANDMARKS[l][0], LANDMARKS[l][1], 0])
            const [px, py] = poseCompose(START[first], [x, y, 0])
            return pointVariable(px, py)
        }),
    ]
    const residuals = on.map(({residual}) => ({...residual, keys: residual.keys.map((k) => slot.get(k)!)}))
    if (residuals.length === 0) return {used, free: 3 * POSES, estimate: null}
    const free = nullity(buildSystem(variables, residuals, variables.map((v) => v.value)).dense()[0])
    if (free > 0) return {used, free, estimate: null}
    const {state, history} = optimize(variables, residuals, {method: "lm", maxIterations: 50, stepTolerance: 1e-6})
    const factor = factorize(buildSystem(variables, residuals, state))
    const last = factor?.covariance(POSES - 1, POSES - 1)
    const sigma = last ? Math.sqrt(last[0][0] + last[1][1]) : Infinity
    // 미지수와 방정식의 수가 같은 조합에서는 해에서 singular에 가까워지기도 한다. 이때 해는 의미가 없다.
    if (!factor || sigma > MEANINGLESS) return {used, free: 1, estimate: null}
    const position = (k: number): XY => [state[k][0], state[k][1]]
    return {
        used, free,
        estimate: {
            poses: state.slice(0, POSES).map(toPose),
            landmarks: seen.map((index, k) => ({index, at: position(POSES + k)})),
            ellipses: used.map((_, k) => ellipse(position(k), factor.covariance(k, k))),
            cost: history[history.length - 1].cost, sigma,
        },
    }
}

type View = "information" | "landmarks" | "poses"

const Button = ({chosen, onClick, color, children}: {
    chosen?: boolean; onClick: () => void; color?: string; children: ReactNode
}) => (
    <button type="button" onClick={onClick} aria-pressed={chosen} className="px-1.5 py-0.5 rounded border border-border"
            style={chosen ? {borderColor: color ?? "var(--accent)", color: color ?? "var(--accent)", fontWeight: 600} : undefined}>
        {children}
    </button>
)

const FactorGraphDemo = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    // 처음에는 odometry만 켜 둔다. 이때 H는 singular이고, prior를 켜면 풀린다.
    const [on, setOn] = useState<boolean[]>(FACTORS.map(({kind}) => kind === "odometry"))
    const [last, setLast] = useState<number | null>(null)
    const [view, setView] = useState<View>("information")

    const active = useMemo(() => FACTORS.filter((_, k) => on[k]), [on])
    const {used, free, estimate} = useMemo(() => solve(active), [active])
    const toggle = (k: number) => {
        setOn((prev) => prev.map((v, i) => (i === k ? !v : v)))
        setLast(on[k] ? null : k)
    }
    const next = on.indexOf(false)

    // 소거한 변수의 행과 열을 지우고, 남은 변수 사이에 새로 생긴 블록을 따로 칠한다.
    const pattern = useMemo(() => {
        const edges = active.filter((f) => f.keys.length === 2).map((f): Pair => [f.keys[0], f.keys[1]])
        const gone = view === "information" ? []
            : view === "landmarks" ? used.filter((v) => v >= POSES) : used.filter((v) => v < POSES - 1)
        const {fill} = eliminate(edges, gone)
        const rest = used.filter((v) => !gone.includes(v))
        const cells = new Map<string, Block>()
        const put = (i: number, j: number, color: string, marked = false) => {
            const [row, col] = [rest.indexOf(i), rest.indexOf(j)]
            if (row < 0 || col < 0) return
            for (const [r, c] of [[row, col], [col, row]]) cells.set(`${r},${c}`, {row: r, col: c, color, marked})
        }
        for (const v of rest) if (active.some((f) => f.keys.includes(v))) put(v, v, palette.mark)
        for (const [i, j] of fill) put(i, j, palette.wrong)
        for (const f of active) if (f.keys.length === 2) put(f.keys[0], f.keys[1], colorOf(f.kind, palette))
        if (last !== null && on[last]) {
            const {kind, keys} = FACTORS[last]
            for (const v of keys) put(v, v, palette.mark, true)
            if (keys.length === 2) put(keys[0], keys[1], colorOf(kind, palette), true)
            else put(keys[0], keys[0], colorOf(kind, palette), true)
        }
        return {labels: rest.map((v) => NAMES[v]), blocks: [...cells.values()], fill: fill.filter(([i, j]) => rest.includes(i) && rest.includes(j)).length}
    }, [active, used, view, last, on, palette])

    const layers = useMemo<Layers>(() => {
        const poses = estimate?.poses ?? START
        const place = (v: number): XY => {
            if (v < POSES) return [poses[v][0], poses[v][1]]
            return estimate?.landmarks.find(({index}) => index === v - POSES)?.at ?? LANDMARKS[v - POSES]
        }
        const linesOf = (kind: Kind): Array<[XY, XY]> =>
            active.filter((f) => f.kind === kind && f.keys.length === 2).map(({keys: [i, j]}) => [place(i), place(j)])
        const lines = (kind: Kind, width: number): Layers[string] => ({
            kind: "segments", pairs: linesOf(kind), width, z: 0.04, color: colorOf(kind, palette), opacity: estimate ? 0.9 : 0.4,
        })
        return {
            truth: {kind: "line", points: TRUTH.map(([x, y]): XY => [x, y]), width: 0.03, dash: [0.12, 0.1], z: 0.02, color: palette.gt},
            odometry: lines("odometry", 0.05), landmark: lines("landmark", 0.03), loop: lines("loop", 0.07),
            nodes: {kind: "dots", points: poses.map(([x, y]): XY => [x, y]), radius: 0.1, z: 0.06, color: palette.est},
            ellipses: estimate && {
                kind: "segments", width: 0.03, z: 0.05, color: palette.est, opacity: 0.8,
                pairs: estimate.ellipses.flatMap((e) => e.slice(1).map((p, k): [XY, XY] => [e[k], p])),
            },
            real: {kind: "posts", points: LANDMARKS, radius: 0.07, height: 0.6, color: palette.mark},
            mapped: estimate && {
                kind: "posts", points: estimate.landmarks.map(({at}) => at), radius: 0.09, height: 0.75, color: palette.landmark, opacity: 0.7,
            },
            robot: {kind: "robot", pose: TRUTH[POSES - 1], length: 0.75},
            estimate: estimate && {kind: "robot", pose: poses[POSES - 1], length: 0.75, color: palette.est, ghost: true},
        }
    }, [active, estimate, palette])

    const kindName: Record<Kind, string> = {
        prior: "prior", odometry: "odometry", landmark: t("landmark observation", "landmark 관측"), loop: "loop closure",
    }
    return (
        <div className="flex flex-col items-center gap-2.5 text-xs text-muted w-full">
            <Field ground={GROUND} width={640} layers={layers}
                   label={t("five poses, three landmarks and the active factors", "pose 다섯 개와 landmark 세 개, 켜진 factor")}/>
            <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5">
                {[["- -", palette.gt, t("true path", "실제 경로")], ["━", palette.est, "odometry"],
                    ["━", palette.landmark, t("landmark observation", "landmark 관측")], ["━", palette.loop, "loop closure"],
                    ["○", palette.est, t("2σ ellipse", "2σ 타원")], ["▮", palette.mark, t("true landmark", "실제 landmark")]].map(([sign, color, name]) => (
                    <span key={name}><b aria-hidden="true" style={{color}}>{sign}</b> {name}</span>
                ))}
            </div>
            <div className="text-center tabular-nums min-h-[2.5rem]" role="status">
                {estimate
                    ? <>{t("H is positive definite.", "H는 positive definite다.")}{" "}
                        cost {estimate.cost.toFixed(2)} · {t("position σ of x4", "x4의 위치 σ")} {estimate.sigma.toFixed(3)} m</>
                    : t(`H is singular: undetermined directions ${free}. The dots show the initial guess.`,
                        `H가 singular다. ${free}개 방향이 정해지지 않는다. 점은 initial guess다.`)}
            </div>
            <div className="w-full flex justify-center">
                <BlockPattern labels={pattern.labels} blocks={pattern.blocks} size={40 + 34 * pattern.labels.length}
                              label={t("nonzero blocks of the information matrix", "information matrix에서 0이 아닌 블록")}/>
            </div>
            <div className="flex flex-wrap justify-center gap-1.5">
                <Button chosen={view === "information"} onClick={() => setView("information")}>H</Button>
                <Button chosen={view === "landmarks"} onClick={() => setView("landmarks")}>
                    {t("landmarks eliminated", "landmark를 소거한 뒤")}
                </Button>
                <Button chosen={view === "poses"} onClick={() => setView("poses")}>
                    {t("x0 to x3 eliminated", "x0, x1, x2, x3을 소거한 뒤")}
                </Button>
            </div>
            <div className="text-center">
                {view === "information"
                    ? t("Each factor fills the blocks of the variables it touches.", "factor마다 자신이 닿는 변수의 블록을 채운다.")
                    : <><b aria-hidden="true" style={{color: palette.wrong}}>■</b>{" "}
                        {t(`new links caused by the elimination: ${pattern.fill}`, `소거 때문에 새로 생긴 연결: ${pattern.fill}개`)}</>}
            </div>
            {KINDS.map((kind) => (
                <div key={kind} className="flex flex-wrap justify-center items-center gap-1.5">
                    <span>{kindName[kind]}</span>
                    {FACTORS.map((f, k) => f.kind === kind && (
                        <Button key={k} chosen={on[k]} color={colorOf(kind, palette)} onClick={() => toggle(k)}>{nameOf(f)}</Button>
                    ))}
                </div>
            ))}
            <div className="flex flex-wrap justify-center gap-1.5">
                <Button onClick={() => next >= 0 && toggle(next)}>{t("add the next factor", "다음 factor 추가")}</Button>
                <Button onClick={() => { setOn(FACTORS.map(() => true)); setLast(null) }}>{t("all", "모두 켜기")}</Button>
                <Button onClick={() => { setOn(FACTORS.map(() => false)); setLast(null) }}>{t("none", "모두 끄기")}</Button>
            </div>
        </div>
    )
}

export default FactorGraphDemo
