import {ReactNode} from "react";
import {Point, Vec3} from "../../../libs/trace/types";

// 카메라 한 대의 영상. 픽셀 좌표를 그대로 쓰고, 화면 밖은 잘린다.

export interface ImageMark {
    at: Point
    color: string
    id?: number             // 있으면 눌러서 고를 수 있다
    ring?: boolean
}

export interface ImageCurve {
    points: Point[]
    color: string
    width?: number
    dash?: string
    opacity?: number
}

interface ImagePlaneProps {
    width: number
    height: number
    marks: ImageMark[]
    curves?: ImageCurve[]
    caption: string
    picture?: string        // 배경에 까는 raster 영상의 data URL. 화면 전체를 채운다
    overlay?: ReactNode     // 픽셀 좌표로 그린 SVG. marks 위에 놓인다
    onPick?: (id: number) => void
    onPress?: (at: Point) => void
}

// 직선 a u + b v + c = 0에서 화면 안에 있는 부분. 화면과 만나지 않으면 비어 있다.
export function lineAcross([a, b, c]: Vec3, width: number, height: number): Point[] {
    const cuts: Point[] = []
    if (b !== 0) cuts.push([0, -c / b], [width, -(a * width + c) / b])
    if (a !== 0) cuts.push([-c / a, 0], [-(b * height + c) / a, height])
    const slack = 1e-6
    const inside = cuts.filter(([u, v]) => u >= -slack && u <= width + slack && v >= -slack && v <= height + slack)
    if (inside.length < 2) return []
    // 모서리를 지나는 직선은 같은 점이 두 번 나온다. 가장 먼 두 점을 쓴다.
    const [start] = inside
    const gap = (p: Point) => Math.hypot(p[0] - start[0], p[1] - start[1])
    return [start, inside.reduce((far, p) => gap(p) > gap(far) ? p : far, start)]
}

// 픽셀을 부드럽게 섞지 않고 그대로 확대한 raster 영상.
export const Raster = ({href, x = 0, width, height}: {href: string; x?: number; width: number; height: number}) => (
    <image href={href} x={x} width={width} height={height} preserveAspectRatio="none" style={{imageRendering: "pixelated"}}/>
)

const ImagePlane = ({width, height, marks, curves = [], caption, picture, overlay, onPick, onPress}: ImagePlaneProps) => (
    <figure className="m-0 flex-1 min-w-[240px] max-w-[310px]">
        <svg viewBox={`0 0 ${width} ${height}`} role="img" aria-label={caption}
             className="w-full block rounded border border-border bg-surface">
            {picture && <Raster href={picture} width={width} height={height}/>}
            {curves.map(({points, color, width: w = 3, dash, opacity}, k) => (
                <polyline key={k} points={points.map(([u, v]) => `${u.toFixed(1)},${v.toFixed(1)}`).join(" ")} fill="none"
                          stroke={color} strokeWidth={w} strokeDasharray={dash} opacity={opacity}/>
            ))}
            {marks.map(({at: [u, v], color, ring}, k) => (
                <circle key={k} cx={u} cy={v} r={ring ? 11 : 4.5} fill={ring ? "none" : color} stroke={ring ? color : "none"} strokeWidth={4}/>
            ))}
            {overlay}
            {/* 손가락으로도 누를 수 있도록, 가장 가까운 점을 고른다. */}
            {(onPick || onPress) && <rect width={width} height={height} fill="transparent" className="cursor-pointer" onClick={(e) => {
                const box = e.currentTarget.getBoundingClientRect()
                const [u, v] = [(e.clientX - box.left) / box.width * width, (e.clientY - box.top) / box.height * height]
                onPress?.([u, v])
                const near = marks.filter((m) => m.id !== undefined && !m.ring)
                    .map((m) => ({id: m.id, d: Math.hypot(m.at[0] - u, m.at[1] - v)})).sort((a, b) => a.d - b.d)[0]
                if (near?.id !== undefined) onPick?.(near.id)
            }}/>}
        </svg>
        <figcaption className="text-center mt-0.5">{caption}</figcaption>
    </figure>
)

export default ImagePlane
