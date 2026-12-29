// splitmix64 — 언어 공용 비트 동일 PRNG(python/slam/core/rng.py의 정확한 미러).
// BigInt uint64 산술은 Python int(mod 2**64)와 C++ uint64_t 와 비트 단위로 같고,
// float64 연산(sqrt/log/cos)은 JS 고유의 ulp 을 낼 수 있어도 세 엔진이 같은 식을 계산한다.
// Box-Muller는 cos 분기만 쓰고 예비 값을 캐시하지 않는다 — Gaussian 하나당 드로 수가 고정이다.

// 드로마다 BigInt.asUintN(64, …) 이 마스크 역할을 한다 — 별도 상수 없음.
const GOLDEN = 0x9E3779B97F4A7C15n

// 시나리오 seed의 하위 스트림 번호(spec 표). 관측과 odometry 노이즈는 주 스트림에 있고, 나중에 추가된 입력은
// 각자 하위 스트림을 가진다. 한 입력의 설정을 바꿔도 다른 입력의 노이즈는 그대로다.
export const STREAM = {LOOP_TRUE: 1, LOOP_ALIAS: 2, LOOP_RANDOM: 3, WORLD: 4, DESCRIPTOR: 5, CAMERA: 6, IMU: 7, LIDAR: 8, ESTIMATOR: 9} as const
export type Stream = typeof STREAM[keyof typeof STREAM]

export class Rng {
    private x: bigint

    constructor(seed: number | bigint) {
        this.x = BigInt.asUintN(64, BigInt(seed))
    }

    // splitmix64 드로 하나 — uint64(raw 정수).
    nextU64(): bigint {
        const x = BigInt.asUintN(64, this.x + GOLDEN)
        this.x = x
        let z = x
        z = BigInt.asUintN(64, (z ^ (z >> 30n)) * 0xBF58476D1CE4E5B9n)
        z = BigInt.asUintN(64, (z ^ (z >> 27n)) * 0x94D049BB133111EBn)
        return z ^ (z >> 31n)
    }

    // [0, 1) — 드로 하나의 상위 53비트를 2^-53으로 스케일.
    uniform01(): number {
        return Number(this.nextU64() >> 11n) * 2 ** -53
    }

    // Box-Muller(cos 분기만), 균일 드로 정확히 두 번.
    gaussian(mu: number = 0.0, sigma: number = 1.0): number {
        const u1 = this.uniform01()
        const u2 = this.uniform01()
        return mu + sigma * Math.sqrt(-2.0 * Math.log(1.0 - u1)) * Math.cos(2.0 * Math.PI * u2)
    }

    // 확률 p로 true. 결과가 정해진 경우(0 또는 1)는 드로하지 않는다 — 꺼진 기능이 기존 스트림을 바꾸지 않는 이유다.
    bernoulli(p: number): boolean {
        if (p >= 1.0) return true
        if (p <= 0.0) return false
        return this.uniform01() < p
    }

    // 0 … n−1의 균일 정수 (드로 한 번).
    below(n: number): number {
        return Math.floor(this.uniform01() * n)
    }

    // 제자리 Fisher–Yates — 뒤에서부터, 첫 항목을 뺀 항목마다 드로 한 번. 함께 넘긴 같은 길이의 목록은 같은 순서로 섞인다.
    shuffle(first: unknown[], ...rest: unknown[][]): void {
        for (let k = first.length - 1; k > 0; k--) {
            const j = this.below(k + 1)
            for (const list of [first, ...rest]) [list[k], list[j]] = [list[j], list[k]]
        }
    }

    // 간격이 지수 분포인 도착이 lam 안에 몇 번 있는지로 센 Poisson 개수 (드로 개수 + 1번, lam ≤ 0이면 없음).
    poisson(lam: number): number {
        if (lam <= 0.0) return 0
        let n = 0
        let arrival = -Math.log(1.0 - this.uniform01())
        while (arrival <= lam) {
            n += 1
            arrival += -Math.log(1.0 - this.uniform01())
        }
        return n
    }
}

// 시나리오 seed의 k번째 독립 스트림. k를 섞기 전에 seed를 먼저 뒤섞어, 이웃한 seed가 스트림을 공유하지 않는다.
export function substream(seed: number, k: Stream): Rng {
    return new Rng(new Rng(new Rng(seed).nextU64() ^ BigInt(k)).nextU64())
}
