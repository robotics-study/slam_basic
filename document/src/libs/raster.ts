// 숫자 배열을 화면에 붙일 수 있는 PNG data URL로 만든다. 브라우저에서만 부를 수 있다.

export type Rgb = [number, number, number]

const gray = (value: number): Rgb => [value, value, value]

export function rasterUrl(data: ArrayLike<number>, cols: number, rows: number, ink: (value: number) => Rgb = gray): string {
    const canvas = document.createElement("canvas")
    canvas.width = cols
    canvas.height = rows
    const context = canvas.getContext("2d")
    if (!context) throw new Error("2D canvas is not available")
    const pixels = context.createImageData(cols, rows)
    for (let i = 0; i < cols * rows; i++) pixels.data.set([...ink(data[i]), 255], 4 * i)
    context.putImageData(pixels, 0, 0)
    return canvas.toDataURL()
}
