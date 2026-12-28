// python/slam/core/matching.py의 미러 — Hamming distance로 찾는 binary descriptor의 match. 비교가 모두 정수에서
// 이루어지므로 언어가 달라도 같은 쌍을 낸다.
import {DESCRIPTOR_BITS, DescriptorWords, hamming} from "./points"

// 어떤 거리보다도 크다. 두 번째로 가까운 descriptor가 없다는 뜻이다.
export const NO_NEIGHBOR = DESCRIPTOR_BITS + 1

export interface Match {
    query: number       // query 목록의 번호
    train: number       // 가장 가까운 train descriptor의 번호
    distance: number    // 둘 사이에 서로 다른 비트의 수
    second: number      // 두 번째로 가까운 train descriptor까지의 거리
}

export interface MatchOptions {
    maxDistance: number
    ratio: number       // 1보다 크면 ratio test를 하지 않는다
    mutual: boolean
}

export const MATCH_OPTIONS: MatchOptions = {maxDistance: 64, ratio: 0.8, mutual: true}

// query마다 가장 가까운 train descriptor. 거리가 같으면 먼저 나온 것을 고르고, train이 비어 있으면 빈 목록을 낸다.
export function nearest(query: DescriptorWords[], train: DescriptorWords[]): Match[] {
    if (train.length === 0) return []
    return query.map((q, i) => {
        const m: Match = {query: i, train: 0, distance: NO_NEIGHBOR, second: NO_NEIGHBOR}
        for (let j = 0; j < train.length; j++) {
            const h = hamming(q, train[j])
            if (h < m.distance) {
                m.second = m.distance
                m.distance = h
                m.train = j
            } else if (h < m.second) {
                m.second = h
            }
        }
        return m
    })
}

// distance ≤ maxDistance이고 distance < ratio · second인 가장 가까운 이웃. mutual이면 query도 그 train descriptor의
// 가장 가까운 이웃이어야 한다. 순서는 query의 순서다.
export function match(query: DescriptorWords[], train: DescriptorWords[], options: MatchOptions = MATCH_OPTIONS): Match[] {
    const {maxDistance, ratio, mutual} = options
    const back = mutual ? nearest(train, query) : []
    return nearest(query, train).filter((m) =>
        m.distance <= maxDistance
        && (ratio > 1.0 || m.distance < ratio * m.second)
        && (!mutual || back[m.train].train === m.query))
}
