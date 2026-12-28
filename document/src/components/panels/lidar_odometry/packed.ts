import {Vec3} from "../../../libs/trace/types";

// worker가 점을 보내는 꼴. x, y, z를 이어 붙인다.

export const flat = (points: Vec3[]): Float32Array => Float32Array.from(points.flat())

export const pointsIn = (xyz: Float32Array): Vec3[] =>
    Array.from({length: xyz.length / 3}, (_, k): Vec3 => [xyz[3 * k], xyz[3 * k + 1], xyz[3 * k + 2]])
