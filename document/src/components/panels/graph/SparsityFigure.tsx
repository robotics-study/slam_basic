import {eliminate, Pair} from "../../../libs/elimination";
import {PALETTES} from "../../../libs/trace/timeline";
import {useTr} from "../../../libs/i18n";
import {useTheme} from "../../../libs/useTheme";
import BlockPattern, {Block} from "./BlockPattern";

// pose 열두 개가 한 줄로 이어지고 loop closure가 두 개 있는 pose graph의 H와, 순서대로 소거한 Cholesky factor.
const COUNT = 12
const LOOPS: Pair[] = [[2, 9], [4, 12]]
const NAMES = Array.from({length: COUNT}, (_, k) => `${k + 1}`)
const CHAIN = NAMES.slice(1).map((_, k): Pair => [k + 1, k + 2])
const {columns, fill} = eliminate([...CHAIN, ...LOOPS], NAMES.map(Number))

const SparsityFigure = () => {
    const t = useTr()
    const palette = PALETTES[useTheme()]
    const diagonal = NAMES.map((_, k): Block => ({row: k, col: k, color: palette.mark}))
    const at = (row: number, col: number, color: string): Block => ({row: row - 1, col: col - 1, color})
    const isLoop = (i: number, j: number) => LOOPS.some(([a, b]) => a === Math.min(i, j) && b === Math.max(i, j))
    const isFill = (i: number, j: number) => fill.some(([a, b]) => Math.min(a, b) === Math.min(i, j) && Math.max(a, b) === Math.max(i, j))
    const h = [
        ...diagonal,
        ...[...CHAIN, ...LOOPS].flatMap(([i, j]) => {
            const color = isLoop(i, j) ? palette.loop : palette.est
            return [at(i, j, color), at(j, i, color)]
        }),
    ]
    const l = [...diagonal, ...columns.map(([i, j]) =>
        at(Math.max(i, j), Math.min(i, j), isFill(i, j) ? palette.wrong : isLoop(i, j) ? palette.loop : palette.est))]
    return (
        <div className="flex flex-col items-center gap-2 text-xs text-muted w-full">
            <div className="grid grid-cols-1 sm:grid-cols-2 gap-6 justify-items-center w-full">
                {([["H", h], ["L", l]] as Array<[string, Block[]]>).map(([name, blocks]) => (
                    <figure key={name} className="m-0 w-full flex flex-col items-center gap-1">
                        <BlockPattern labels={NAMES} blocks={blocks} size={270}
                                      label={name === "H" ? t("nonzero blocks of H", "H에서 0이 아닌 블록") : t("nonzero blocks of the Cholesky factor", "Cholesky factor에서 0이 아닌 블록")}/>
                        <figcaption>{name === "H" ? "H" : t(`L (${fill.length} fill-in blocks)`, `L (fill-in 블록 ${fill.length}개)`)}</figcaption>
                    </figure>
                ))}
            </div>
            <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5">
                {[[palette.mark, t("one pose", "pose 하나")], [palette.est, "odometry"], [palette.loop, "loop closure"], [palette.wrong, "fill-in"]].map(([color, name]) => (
                    <span key={name}><b aria-hidden="true" style={{color}}>■</b> {name}</span>
                ))}
            </div>
        </div>
    )
}

export default SparsityFigure
