// 블록 행렬에서 0이 아닌 블록을 그린다. 행과 열은 변수 하나에 해당한다.
export interface Block {
    row: number
    col: number
    color: string
    marked?: boolean        // 방금 추가한 factor가 닿은 블록
}

interface BlockPatternProps {
    labels: string[]        // 변수 이름. 앞에서부터 행과 열의 순서다
    blocks: Block[]
    label: string           // 화면을 읽어 주는 도구를 위한 설명
    size?: number           // 가장 큰 폭(px)
}

const CELL = 20
const EDGE = 22

const BlockPattern = ({labels, blocks, label, size = 280}: BlockPatternProps) => {
    const side = EDGE + labels.length * CELL + 1
    const at = (k: number) => EDGE + k * CELL
    return (
        <svg viewBox={`0 0 ${side} ${side}`} role="img" aria-label={label} className="w-full text-muted" style={{maxWidth: size}}>
            {labels.map((name, k) => (
                <g key={name} fontSize="11" fill="currentColor">
                    <text x={at(k) + CELL / 2} y={EDGE - 7} textAnchor="middle">{name}</text>
                    <text x={EDGE - 5} y={at(k) + CELL / 2 + 4} textAnchor="end">{name}</text>
                </g>
            ))}
            {labels.map((_, r) => labels.map((_, c) => (
                <rect key={`${r},${c}`} x={at(c)} y={at(r)} width={CELL} height={CELL} fill="none" stroke="var(--border)" strokeWidth="0.6"/>
            )))}
            {blocks.map(({row, col, color, marked}) => (
                <rect key={`${row}-${col}`} x={at(col) + 1.5} y={at(row) + 1.5} width={CELL - 3} height={CELL - 3} rx="2"
                      fill={color} stroke={marked ? "currentColor" : "none"} strokeWidth="1.6"/>
            ))}
        </svg>
    )
}

export default BlockPattern
