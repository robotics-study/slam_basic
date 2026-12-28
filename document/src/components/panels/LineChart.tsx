// 데모들이 함께 쓰는 선 그래프. 눈금은 부르는 쪽이 정하고, 축은 선형이거나 로그다. 범위를 벗어난 값은 가장자리에서 자른다.

export interface Axis {
    range: [number, number]
    ticks: number[]
    label: string
    log?: boolean
    show?: (value: number) => string
}

export interface Series {
    color: string
    points: Array<[number, number]>
    dash?: string
    dots?: boolean          // 선 대신 점으로 그린다
    radius?: number         // 점의 반지름
}

interface LineChartProps {
    x: Axis
    y: Axis
    series: Series[]
    label: string
    at?: number             // 세로선으로 표시할 x
    height?: number
}

const WIDTH = 460
const [LEFT, RIGHT, TOP, BOTTOM] = [52, 12, 18, 32]

const share = ({range: [low, high], log}: Axis, value: number): number => {
    const f = log ? Math.log : (v: number) => v
    const s = (f(Math.max(value, log ? low : -Infinity)) - f(low)) / (f(high) - f(low))
    return Math.min(1, Math.max(0, s))
}

const LineChart = ({x, y, series, label, at, height = 170}: LineChartProps) => {
    const px = (v: number) => LEFT + share(x, v) * (WIDTH - LEFT - RIGHT)
    const py = (v: number) => height - BOTTOM - share(y, v) * (height - TOP - BOTTOM)
    const text = ({show}: Axis, v: number) => show ? show(v) : String(v)
    const known = (points: Array<[number, number]>) => points.filter(([a, b]) => Number.isFinite(a) && Number.isFinite(b))
    return (
        <svg viewBox={`0 0 ${WIDTH} ${height}`} role="img" aria-label={label} className="w-full max-w-[460px] text-muted">
            {y.ticks.map((v) => (
                <g key={v}>
                    <line x1={LEFT} x2={WIDTH - RIGHT} y1={py(v)} y2={py(v)} stroke="currentColor" opacity={0.18}/>
                    <text x={LEFT - 6} y={py(v) + 3.5} fontSize={10} textAnchor="end" fill="currentColor">{text(y, v)}</text>
                </g>
            ))}
            {x.ticks.map((v) => (
                <g key={v}>
                    <line x1={px(v)} x2={px(v)} y1={height - BOTTOM} y2={height - BOTTOM + 4} stroke="currentColor" opacity={0.6}/>
                    <text x={px(v)} y={height - BOTTOM + 14} fontSize={10} textAnchor="middle" fill="currentColor">{text(x, v)}</text>
                </g>
            ))}
            <line x1={LEFT} x2={WIDTH - RIGHT} y1={height - BOTTOM} y2={height - BOTTOM} stroke="currentColor" opacity={0.6}/>
            <text x={LEFT} y={11} fontSize={10} fill="currentColor">{y.label}</text>
            <text x={(LEFT + WIDTH - RIGHT) / 2} y={height - 3} fontSize={10} textAnchor="middle" fill="currentColor">{x.label}</text>
            {at !== undefined && Number.isFinite(at) && (
                <line x1={px(at)} x2={px(at)} y1={TOP} y2={height - BOTTOM} stroke="currentColor" strokeDasharray="3 3" opacity={0.8}/>
            )}
            {series.map(({color, points, dash, dots, radius = 2.2}, k) => dots
                ? known(points).map(([a, b], i) => <circle key={`${k}-${i}`} cx={px(a)} cy={py(b)} r={radius} fill={color}/>)
                : <polyline key={k} points={known(points).map(([a, b]) => `${px(a).toFixed(1)},${py(b).toFixed(1)}`).join(" ")}
                            fill="none" stroke={color} strokeWidth={1.8} strokeDasharray={dash}/>)}
        </svg>
    )
}

export default LineChart
