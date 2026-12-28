const SUPERSCRIPT = "⁰¹²³⁴⁵⁶⁷⁸⁹"

// 10의 거듭제곱.
export const decade = (n: number): string =>
    `10${n < 0 ? "⁻" : ""}${[...String(Math.abs(n))].map((d) => SUPERSCRIPT[Number(d)]).join("")}`

// 데모의 수를 본문의 표와 같은 모양(1.6·10⁻³)으로 적는다.
export const scientific = (v: number, digits = 1): string => {
    if (!Number.isFinite(v)) return v > 0 ? "∞" : String(v)
    const [mantissa, exponent] = v.toExponential(digits).split("e")
    const shown = mantissa.replace("-", "−")
    return Number(exponent) === 0 ? shown : `${shown}·${decade(Number(exponent))}`
}
