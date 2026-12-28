import {ReactNode, RefObject, useEffect, useRef, useState} from "react";

// foundations 데모들이 함께 쓰는 버튼, 슬라이더, 재생.

export const Choice = ({chosen, onClick, children}: {chosen: boolean; onClick: () => void; children: ReactNode}) => (
    <button type="button" onClick={onClick} aria-pressed={chosen} className="px-2 py-0.5 rounded border border-border"
            style={chosen ? {borderColor: "var(--accent)", color: "var(--accent)", fontWeight: 600} : undefined}>
        {children}
    </button>
)

export const Slider = ({label, value, min = 0, max, step, onChange, shown}: {
    label: string; value: number; min?: number; max: number; step: number; onChange: (v: number) => void; shown: string
}) => (
    <label className="flex items-center gap-2 w-full">
        <span className="w-20 shrink-0 text-right">{label}</span>
        <input type="range" min={min} max={max} step={step} value={value} aria-label={label}
               onChange={(e) => onChange(parseFloat(e.target.value))} className="flex-1 min-w-0 accent-[var(--accent)]"/>
        <span className="w-14 shrink-0 tabular-nums">{shown}</span>
    </label>
)

interface Playback {
    box: RefObject<HTMLDivElement>  // 데모 전체를 감싼 요소. 화면에 들어오면 재생을 시작한다
    shown: number                   // 지금 보이는 스텝. 0 이상 last 이하
    playing: boolean
    toggle: () => void
    replay: () => void
    seek: (step: number) => void
}

// 0..last의 스텝을 periodMs마다 하나씩 넘긴다. last가 줄면 보이는 스텝도 그 안으로 맞춘다.
export function usePlayback(last: number, periodMs: number): Playback {
    const [step, setStep] = useState(0)
    const [playing, setPlaying] = useState(false)
    const shown = Math.min(step, last)

    const box = useRef<HTMLDivElement>(null)
    useEffect(() => {
        const el = box.current
        if (!el) return
        const seen = new IntersectionObserver(([entry]) => {
            if (!entry.isIntersecting) return
            setPlaying(true)
            seen.disconnect()
        }, {threshold: 0.4})
        seen.observe(el)
        return () => seen.disconnect()
    }, [])
    useEffect(() => {
        if (!playing || last === 0) return
        if (shown >= last) {
            setPlaying(false)
            return
        }
        const timer = window.setTimeout(() => setStep(shown + 1), periodMs)
        return () => window.clearTimeout(timer)
    }, [playing, shown, last, periodMs])

    return {
        box, shown, playing,
        toggle: () => {
            if (!playing && shown >= last) setStep(0)
            setPlaying(!playing)
        },
        replay: () => {
            setStep(0)
            setPlaying(true)
        },
        seek: (next) => {
            setPlaying(false)
            setStep(next)
        },
    }
}

// 그림 아래의 범례. [기호, 색, 설명]
export const Legend = ({items}: {items: Array<[string, string, string]>}) => (
    <div className="flex flex-wrap justify-center gap-x-3.5 gap-y-0.5">
        {items.map(([sign, color, label]) => (
            <span key={label}><b aria-hidden="true" style={{color}}>{sign}</b> {label}</span>
        ))}
    </div>
)
