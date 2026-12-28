import {
    build, CAMERA, candidates, descriptorsOf, drawStyle, drive, geometricInliers, INNER, OUTER, samePlace, streaks,
} from "../../../libs/algorithms/appearance-based";
import {chowLiu, FabMap, strongestNeighborhood} from "../../../libs/algorithms/fab-map";
import {bowVector, idf, similarity, trainVocabulary} from "../../../libs/bagOfWords";
import {Rng} from "../../../libs/rng";
import {Pose, Vec3} from "../../../libs/trace/types";

// 정사각형 복도를 두 바퀴 돌며 영상마다 loop closure 후보를 찾는다. threshold와 확인 절차는 화면에서 바꾸므로, 여기서는 후보마다
// 그 판단에 필요한 값을 모두 구해 둔다.

export const IMAGES = 90
export const EXCLUDE = 15   // 이보다 가까운 과거의 영상은 후보가 아니다
const STEP = 1.0            // 영상 사이의 거리 (m)
const SHIFT = 0.3           // 둘째 바퀴의 경로가 벗어난 거리 (m)
const PROTOTYPES = 150
const COMMON = 6            // 되풀이되는 물체의 종류
const TRAINING = 3          // 다른 건물에서 학습용으로 한 바퀴씩 도는 횟수
const [BRANCHING, DEPTH] = [6, 3]

export interface LapsRequest {
    repeated: number        // 되풀이되는 물체의 비율
    twin: boolean           // 마주 보는 두 변이 똑같은가
    seed: number
}

export interface Proposal {
    image: number           // 가장 그럴듯한 이전 영상. 없으면 −1
    score: number           // similarity 또는 확률
    streak: number
    inliers: number
    correct: boolean
}

export type Scorer = "words" | "fab_map"

export interface Laps {
    poses: Pose[]
    points: Vec3[]
    similarity: Float64Array            // IMAGES × IMAGES
    proposals: Record<Scorer, Proposal[]>
    positives: number                   // 이전에 온 적이 있는 장소의 영상 수
    known: boolean[]                    // 영상마다, 이전에 온 적이 있는 장소인가
    words: number
}

export {INNER, OUTER}

export function driveLaps({repeated, twin, seed}: LapsRequest): Laps {
    const rng = new Rng(seed)
    const style = drawStyle(PROTOTYPES, COMMON, rng)
    const training = Array.from({length: TRAINING}, (_, k) =>
        drive(build(style, repeated, false, rng), CAMERA, 52, STEP, 0, 100 * seed + k)).flat()
    const building = build(style, repeated, twin, rng)
    const views = drive(building, CAMERA, IMAGES, STEP, SHIFT, seed)
    const vocabulary = trainVocabulary(training.flatMap((v) => descriptorsOf(v.features)), BRANCHING, DEPTH, rng)
    const wordsOf = (all: typeof views) => all.map((v) => vocabulary.words(descriptorsOf(v.features)))
    const trained = wordsOf(training), words = wordsOf(views)
    const weights = idf(trained, vocabulary.size)
    const vectors = words.map((w) => bowVector(w, weights))

    const fab = new FabMap(chowLiu(trained, vocabulary.size), trained)
    const likely = words.map((w, t): [number, number] => {
        const best = strongestNeighborhood(fab.posterior(w, Math.max(0, t - EXCLUDE + 1)).places)
        fab.add(w)
        return best
    })
    const similar = candidates(vectors, vocabulary.size, EXCLUDE).map((c): [number, number] => [c.image, c.score])

    const inliers = new Map<string, number>()
    const inliersOf = (t: number, image: number) => {
        const key = `${t}-${image}`
        const known = inliers.get(key)
        if (known !== undefined) return known
        const found = geometricInliers(views[t].features, views[image].features, CAMERA, new Rng(t))
        inliers.set(key, found)
        return found
    }
    const propose = (best: Array<[number, number]>): Proposal[] => {
        const lengths = streaks(best.map(([image]) => image))
        return best.map(([image, score], t) => ({
            image, score, streak: lengths[t], inliers: image < 0 ? 0 : inliersOf(t, image),
            correct: image >= 0 && samePlace(views[t].pose, views[image].pose),
        }))
    }
    const known = views.map((v, t) => views.slice(0, Math.max(0, t - EXCLUDE + 1)).some((old) => samePlace(v.pose, old.pose)))
    return {
        poses: views.map((v) => v.pose), points: building.points,
        similarity: Float64Array.from(vectors.flatMap((a) => vectors.map((b) => similarity(a, b)))),
        proposals: {words: propose(similar), fab_map: propose(likely)},
        positives: known.filter(Boolean).length, known, words: vocabulary.size,
    }
}
