// python/slam/core/least_squares.py의 미러. 변수 블록 위의 nonlinear least squares를 Gauss-Newton과
// Levenberg-Marquardt로 푼다. F(x) = Σ w_i e_i(x)ᵀ Ω_i e_i(x)를 최소화하고, 스텝마다 H d = -b를 푼다
// (H = Σ w JᵀΩJ, b = Σ w JᵀΩe). Jacobian은 변수의 retraction에 넣는 증분을 0에서 미분한 것이다.
// 소거의 연산 순서까지 Python과 같다. pose나 landmark, 추정기는 알지 못한다.

export type Vector = number[]
export type Matrix = number[][]

export type Status = "converged" | "max_iterations" | "singular" | "diverged"
export type Damping = "diagonal" | "identity"

// 원래 diagonal 원소의 이 비율보다 작은 pivot은 singular 행렬(gauge가 풀린 그래프)의 반올림 오차로 본다.
const PIVOT_TOLERANCE = 1e-12
const LAMBDA_MAX = 1e16

// weights(k, chi2) → residual마다 스칼라 하나. k번째 선형화 직전에 부른다.
export type WeightFn = (k: number, chi2: number[]) => number[]
export type Retraction = (value: Vector, delta: Vector) => Vector

export const add: Retraction = (value, delta) => value.map((x, i) => x + delta[i])

export interface Variable {
    value: Vector;
    // 증분의 차원. 회전행렬처럼 value가 over-parametrized면 value.length와 다르다.
    dim: number;
    retract?: Retraction;
    fixed?: boolean;
}

export interface Evaluation {
    e: Vector;
    jacobians: Matrix[];
}

export interface Residual {
    keys: number[];
    information: Matrix;
    // keys 순서로 변수 값을 받아 e와 key마다 Jacobian(행 × dim) 하나를 낸다.
    evaluate: (values: Vector[]) => Evaluation;
}

export interface Options {
    method: "gn" | "lm";
    linear: "sparse" | "dense";
    maxIterations: number;
    stepTolerance: number;
    lambdaInit: number;
    lambdaUp: number;
    lambdaDown: number;
    damping: Damping;
    order: number[] | null;   // 고정되지 않은 변수의 소거 순서
}

export const DEFAULT_OPTIONS: Options = {
    method: "lm", linear: "sparse", maxIterations: 50, stepTolerance: 1e-8,
    lambdaInit: 1e-4, lambdaUp: 10.0, lambdaDown: 10.0, damping: "diagonal", order: null,
}

// 시도한 스텝 하나. 거부되면 state, cost, chi2가 그대로다.
export interface Iteration {
    state: Vector[];
    cost: number;             // state에서의 Σ w_i chi2_i. 이 스텝의 weight를 쓴다
    trialCost: number;
    chi2: number[];           // state에서의 eᵀΩe. weight를 곱하지 않은 값이다
    weights: number[];
    stepNorm: number;
    lam: number;
    accepted: boolean;
    nnz: number;              // Cholesky factor의 스칼라 원소 수
}

export interface Result {
    state: Vector[];
    history: Iteration[];     // history[0]은 처음 상태다
    status: Status;
}

// --- dense 선형대수 ---

export const zeros = (rows: number, cols: number): Matrix =>
    Array.from({length: rows}, () => new Array<number>(cols).fill(0.0))

// L Lᵀ = a인 lower L. positive definite가 아니면 null. a의 lower 부분만 읽는다.
export function cholesky(a: Matrix, reference?: Vector): Matrix | null {
    const n = a.length
    const low = zeros(n, n)
    for (let i = 0; i < n; i++) {
        for (let j = 0; j <= i; j++) {
            let s = a[i][j]
            for (let k = 0; k < j; k++) s -= low[i][k] * low[j][k]
            if (i === j) {
                const scale = reference ? reference[i] : a[i][i]
                if (!(s > PIVOT_TOLERANCE * scale && s > 0.0)) return null
                low[i][i] = Math.sqrt(s)
            } else {
                low[i][j] = s / low[j][j]
            }
        }
    }
    return low
}

export function solveLower(low: Matrix, rhs: Vector): Vector {
    const y: Vector = []
    for (let i = 0; i < low.length; i++) {
        let s = rhs[i]
        for (let k = 0; k < i; k++) s -= low[i][k] * y[k]
        y.push(s / low[i][i])
    }
    return y
}

export function solveLowerTransposed(low: Matrix, rhs: Vector): Vector {
    const n = low.length
    const x = new Array<number>(n).fill(0.0)
    for (let i = n - 1; i >= 0; i--) {
        let s = rhs[i]
        for (let k = i + 1; k < n; k++) s -= low[k][i] * x[k]
        x[i] = s / low[i][i]
    }
    return x
}

export const solveCholesky = (low: Matrix, rhs: Vector): Vector =>
    solveLowerTransposed(low, solveLower(low, rhs))

// a (m × n, m ≥ n)를 reflection으로 n × n upper R로 줄이고 같은 reflection을 b에 적용한다: [R, Qᵀb].
export function householderQr(a: Matrix, b: Vector): [Matrix, Vector] {
    const m = a.length, n = a[0].length
    const r = a.map((row) => [...row])
    const qtb = [...b]
    for (let k = 0; k < n; k++) {
        let s = 0.0
        for (let i = k; i < m; i++) s += r[i][k] * r[i][k]
        const norm = Math.sqrt(s)
        if (norm === 0.0) continue
        // v[0]에서 비슷한 수끼리 빼지 않도록 부호를 고른다.
        const alpha = r[k][k] >= 0.0 ? -norm : norm
        const v: Vector = []
        for (let i = k; i < m; i++) v.push(r[i][k])
        v[0] -= alpha
        let vv = 0.0
        for (const x of v) vv += x * x
        for (let j = k; j < n; j++) {
            let dot = 0.0
            for (let i = k; i < m; i++) dot += v[i - k] * r[i][j]
            const f = 2.0 * dot / vv
            for (let i = k; i < m; i++) r[i][j] -= f * v[i - k]
        }
        let dot = 0.0
        for (let i = k; i < m; i++) dot += v[i - k] * qtb[i]
        const f = 2.0 * dot / vv
        for (let i = k; i < m; i++) qtb[i] -= f * v[i - k]
    }
    const upper = zeros(n, n)
    for (let i = 0; i < n; i++) for (let j = i; j < n; j++) upper[i][j] = r[i][j]
    return [upper, qtb]
}

export function solveUpper(upper: Matrix, rhs: Vector): Vector {
    const n = upper.length
    const x = new Array<number>(n).fill(0.0)
    for (let i = n - 1; i >= 0; i--) {
        let s = rhs[i]
        for (let k = i + 1; k < n; k++) s -= upper[i][k] * x[k]
        x[i] = s / upper[i][i]
    }
    return x
}

// --- normal equation ---

const transpose = (m: Matrix, rows: number, cols: number): Matrix => {
    const out = zeros(cols, rows)
    for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) out[c][r] = m[r][c]
    return out
}

// 변수 번호로 찾는 블록 형태의 H와 b. 고정된 변수에는 블록이 없다.
export class System {
    readonly b: Vector[]
    // i ≤ j인 블록만 둔다: rows[i].get(j).
    private readonly rows: Array<Map<number, Matrix>>

    constructor(readonly dims: number[], readonly free: number[]) {
        this.b = dims.map((d) => new Array<number>(d).fill(0.0))
        this.rows = dims.map(() => new Map<number, Matrix>())
        for (const v of free) this.rows[v].set(v, zeros(dims[v], dims[v]))
    }

    // i ≤ j인 블록. 없으면 0으로 만든다.
    block(i: number, j: number): Matrix {
        let block = this.rows[i].get(j)
        if (!block) {
            block = zeros(this.dims[i], this.dims[j])
            this.rows[i].set(j, block)
        }
        return block
    }

    h(i: number, j: number): Matrix {
        if (i > j) return transpose(this.h(j, i), this.dims[j], this.dims[i])
        return this.rows[i].get(j) ?? zeros(this.dims[i], this.dims[j])
    }

    // 블록으로 이어진 i < j 쌍. 오름차순.
    pairs(): Array<[number, number]> {
        const out: Array<[number, number]> = []
        this.rows.forEach((row, i) => {
            for (const j of [...row.keys()].sort((p, q) => p - q)) if (i < j) out.push([i, j])
        })
        return out
    }

    checkOrder(order: number[] | null): number[] {
        if (order === null) return this.free
        const sorted = [...order].sort((p, q) => p - q)
        if (sorted.length !== this.free.length || sorted.some((v, k) => v !== this.free[k])) {
            throw new Error("least squares: order must list every free variable once")
        }
        return order
    }

    // order 순서로 늘어놓은 dense H와 b.
    dense(order: number[] | null = null): [Matrix, Vector] {
        const arranged = this.checkOrder(order)
        const offset = new Array<number>(this.dims.length).fill(0)
        let size = 0
        for (const v of arranged) {
            offset[v] = size
            size += this.dims[v]
        }
        const h = zeros(size, size)
        const b = new Array<number>(size).fill(0.0)
        for (const v of arranged) this.b[v].forEach((x, r) => { b[offset[v] + r] = x })
        this.rows.forEach((row, i) => row.forEach((block, j) => {
            for (let r = 0; r < this.dims[i]; r++) {
                for (let c = 0; c < this.dims[j]; c++) {
                    h[offset[i] + r][offset[j] + c] = block[r][c]
                    if (i !== j) h[offset[j] + c][offset[i] + r] = block[r][c]
                }
            }
        }))
        return [h, b]
    }
}

const evaluateAll = (residuals: Residual[], state: Vector[]): Evaluation[] =>
    residuals.map((res) => res.evaluate(res.keys.map((k) => state[k])))

const chi2Of = (residuals: Residual[], evals: Evaluation[]): number[] => residuals.map((res, n) => {
    const {e} = evals[n]
    let s = 0.0
    for (let r = 0; r < e.length; r++) {
        let oe = 0.0
        for (let c = 0; c < e.length; c++) oe += res.information[r][c] * e[c]
        s += e[r] * oe
    }
    return s
})

function assemble(variables: Variable[], residuals: Residual[], evals: Evaluation[],
                  weights: number[]): System {
    const dims = variables.map((v) => v.dim)
    const system = new System(dims, variables.flatMap((v, i) => (v.fixed ? [] : [i])))
    residuals.forEach((res, n) => {
        const {e, jacobians} = evals[n]
        const w = weights[n]
        const rows = e.length
        const active = res.keys.flatMap((k, a) => (variables[k].fixed ? [] : [a]))
        for (const a of active) {
            const i = res.keys[a]
            // O = Ω J_i. Ω가 대칭이므로 J_iᵀ Ω = Oᵀ다.
            const oj = zeros(rows, dims[i])
            for (let r = 0; r < rows; r++) {
                for (let c = 0; c < dims[i]; c++) {
                    let s = 0.0
                    for (let k = 0; k < rows; k++) s += res.information[r][k] * jacobians[a][k][c]
                    oj[r][c] = s
                }
            }
            for (let c = 0; c < dims[i]; c++) {
                let s = 0.0
                for (let r = 0; r < rows; r++) s += oj[r][c] * e[r]
                system.b[i][c] += w * s
            }
            for (const other of active) {
                const j = res.keys[other]
                if (j < i) continue
                const block = system.block(i, j)
                for (let c = 0; c < dims[i]; c++) {
                    for (let d = 0; d < dims[j]; d++) {
                        let s = 0.0
                        for (let r = 0; r < rows; r++) s += oj[r][c] * jacobians[other][r][d]
                        block[c][d] += w * s
                    }
                }
            }
        }
    })
    return system
}

function checkProblem(variables: Variable[], residuals: Residual[]): void {
    for (const res of residuals) {
        if (new Set(res.keys).size !== res.keys.length) {
            throw new Error("least squares: a residual must not repeat a variable")
        }
        if (res.keys.some((k) => k < 0 || k >= variables.length)) {
            throw new Error("least squares: residual refers to an unknown variable")
        }
    }
}

export function buildSystem(variables: Variable[], residuals: Residual[], state: Vector[],
                            weights?: number[]): System {
    checkProblem(variables, residuals)
    return assemble(variables, residuals, evaluateAll(residuals, state),
        weights ?? residuals.map(() => 1.0))
}

// --- sparse 분해 ---

// 순서를 바꾼 H의 L. 열 k는 변수 order[k]의 것이고, columns[k]에는 diagonal 아래의 0이 아닌 블록이
// [행 위치, 블록]으로 오름차순으로 들어 있다.
export class BlockCholesky {
    constructor(
        readonly dims: number[],
        readonly order: number[],
        readonly diagonal: Matrix[],
        readonly columns: Array<Array<[number, Matrix]>>,
        readonly nnz: number,
        // 소거하면서 새로 이어진 변수 쌍 (i < j).
        readonly fill: Array<[number, number]>,
    ) {}

    // H x = rhs. 양변 모두 변수 번호로 찾는다. 고정된 변수는 0이다.
    solve(rhs: Vector[]): Vector[] {
        const y = this.order.map((v) => [...rhs[v]])
        for (let k = 0; k < this.order.length; k++) {
            y[k] = solveLower(this.diagonal[k], y[k])
            for (const [row, block] of this.columns[k]) {
                for (let r = 0; r < block.length; r++) {
                    let s = 0.0
                    for (let c = 0; c < y[k].length; c++) s += block[r][c] * y[k][c]
                    y[row][r] -= s
                }
            }
        }
        for (let k = this.order.length - 1; k >= 0; k--) {
            for (const [row, block] of this.columns[k]) {
                for (let c = 0; c < y[k].length; c++) {
                    let s = 0.0
                    for (let r = 0; r < block.length; r++) s += block[r][c] * y[row][r]
                    y[k][c] -= s
                }
            }
            y[k] = solveLowerTransposed(this.diagonal[k], y[k])
        }
        const out = this.dims.map((d) => new Array<number>(d).fill(0.0))
        this.order.forEach((v, k) => { out[v] = y[k] })
        return out
    }

    // H 역행렬의 (i, j) 블록.
    covariance(i: number, j: number): Matrix {
        const out = zeros(this.dims[i], this.dims[j])
        for (let c = 0; c < this.dims[j]; c++) {
            const rhs = this.dims.map((d) => new Array<number>(d).fill(0.0))
            rhs[j][c] = 1.0
            const x = this.solve(rhs)[i]
            for (let r = 0; r < this.dims[i]; r++) out[r][c] = x[r]
        }
        return out
    }
}

const damped = (value: number, lam: number, damping: Damping): number =>
    damping === "diagonal" ? value + lam * value : value + lam

// order 순서로 변수를 하나씩 소거한다. 변수를 없애면 남은 이웃이 모두 서로 이어지며, 여기서 fill-in이
// 생긴다. H(+ damping)가 positive definite가 아니면 null.
export function factorize(system: System, order: number[] | null = null, lam = 0.0,
                          damping: Damping = "diagonal"): BlockCholesky | null {
    const arranged = system.checkOrder(order)
    const {dims} = system
    const position = new Array<number>(dims.length).fill(-1)
    arranged.forEach((v, k) => { position[v] = k })
    const work = arranged.map(() => new Map<number, Matrix>())
    const diagonal: Matrix[] = []
    const reference: Vector[] = []
    for (const v of arranged) {
        const block = system.h(v, v).map((row) => [...row])
        for (let r = 0; r < dims[v]; r++) block[r][r] = damped(block[r][r], lam, damping)
        diagonal.push(block)
        reference.push(block.map((row, r) => row[r]))
    }
    for (const [i, j] of system.pairs()) {
        const [col, row] = position[i] < position[j] ? [i, j] : [j, i]
        work[position[col]].set(position[row], system.h(row, col).map((r) => [...r]))
    }

    const columns: Array<Array<[number, Matrix]>> = []
    const fill: Array<[number, number]> = []
    let nnz = 0
    for (let k = 0; k < arranged.length; k++) {
        const dim = dims[arranged[k]]
        const low = cholesky(diagonal[k], reference[k])
        if (!low) return null
        diagonal[k] = low
        nnz += dim * (dim + 1) / 2
        // L_ik = A_ik L_kk⁻ᵀ는 A_ik의 행마다 하는 forward substitution이다.
        const column = [...work[k].entries()].sort((p, q) => p[0] - q[0])
            .map(([row, block]): [number, Matrix] => [row, block.map((r) => solveLower(low, r))])
        columns.push(column)
        for (let a = 0; a < column.length; a++) {
            const [rowA, blockA] = column[a]
            nnz += blockA.length * dim
            for (let b = a; b < column.length; b++) {
                const [rowB, blockB] = column[b]
                let target = diagonal[rowA]
                if (rowA !== rowB) {
                    let found = work[rowA].get(rowB)
                    if (!found) {
                        found = zeros(blockB.length, blockA.length)
                        work[rowA].set(rowB, found)
                        const [i, j] = [arranged[rowA], arranged[rowB]]
                        fill.push(i < j ? [i, j] : [j, i])
                    }
                    target = found
                }
                for (let r = 0; r < blockB.length; r++) {
                    for (let c = 0; c < blockA.length; c++) {
                        let s = 0.0
                        for (let m = 0; m < dim; m++) s += blockB[r][m] * blockA[c][m]
                        target[r][c] -= s
                    }
                }
            }
        }
    }
    return new BlockCholesky(dims, [...arranged], diagonal, columns, nnz, fill)
}

// --- 반복 ---

// 모든 변수의 증분과 factor의 크기.
function solveStep(system: System, options: Options, lam: number): {step: Vector[]; nnz: number} | null {
    if (options.linear === "sparse") {
        const factor = factorize(system, options.order, lam, options.damping)
        return factor && {step: factor.solve(system.b.map((block) => block.map((x) => -x))), nnz: factor.nnz}
    }
    const order = system.checkOrder(options.order)
    const [h, b] = system.dense(order)
    for (let r = 0; r < h.length; r++) h[r][r] = damped(h[r][r], lam, options.damping)
    const low = cholesky(h)
    if (!low) return null
    const flat = solveCholesky(low, b.map((x) => -x))
    const step = system.dims.map((d) => new Array<number>(d).fill(0.0))
    let at = 0
    for (const v of order) {
        step[v] = flat.slice(at, at + system.dims[v])
        at += system.dims[v]
    }
    return {step, nnz: h.length * (h.length + 1) / 2}
}

const weighted = (weights: number[], chi2: number[]): number => {
    let s = 0.0
    for (let i = 0; i < chi2.length; i++) s += weights[i] * chi2[i]
    return s
}

// Gauss-Newton은 유한한 스텝을 모두 받아들인다. Levenberg-Marquardt는 스텝을 계산할 때의 weight로 잰 cost가
// 줄어들 때만 받아들이고, 아니면 다시 선형화하지 않고 lambda만 키워 다시 푼다.
export function optimize(variables: Variable[], residuals: Residual[], options: Partial<Options> = {},
                         weights?: WeightFn): Result {
    const opt = {...DEFAULT_OPTIONS, ...options}
    if (opt.maxIterations < 0 || !(opt.stepTolerance > 0.0)) {
        throw new Error("least squares: maxIterations >= 0 and stepTolerance > 0 required")
    }
    if (!(opt.lambdaInit > 0.0 && opt.lambdaUp > 1.0 && opt.lambdaDown >= 1.0)) {
        throw new Error("least squares: lambdaInit > 0, lambdaUp > 1 and lambdaDown >= 1 required")
    }
    checkProblem(variables, residuals)
    const lm = opt.method === "lm"
    const weightsAt = (k: number, chi2: number[]): number[] => {
        if (!weights) return chi2.map(() => 1.0)
        const w = weights(k, chi2)
        if (w.length !== chi2.length) {
            throw new Error("least squares: weights must return one value per residual")
        }
        return w
    }

    let state = variables.map((v) => [...v.value])
    let evals = evaluateAll(residuals, state)
    let chi2 = chi2Of(residuals, evals)
    let linearizations = 0
    let w = weightsAt(linearizations, chi2)
    let cost = weighted(w, chi2)
    let lam = lm ? opt.lambdaInit : 0.0
    const history: Iteration[] = [
        {state, cost, trialCost: cost, chi2, weights: w, stepNorm: 0.0, lam, accepted: true, nnz: 0},
    ]
    let system = assemble(variables, residuals, evals, w)
    const done = (status: Status): Result => ({state, history, status})

    for (let it = 0; it < opt.maxIterations; it++) {
        const solved = solveStep(system, opt, lam)
        if (!solved) {
            lam *= opt.lambdaUp
            if (!lm || lam > LAMBDA_MAX) return done("singular")
            continue
        }
        const {step, nnz} = solved
        let s = 0.0
        for (const block of step) for (const x of block) s += x * x
        const stepNorm = Math.sqrt(s)
        if (!Number.isFinite(stepNorm)) return done("diverged")

        const from = state
        const trial = variables.map((v, i) => (v.fixed ? from[i] : (v.retract ?? add)(from[i], step[i])))
        evals = evaluateAll(residuals, trial)
        const trialChi2 = chi2Of(residuals, evals)
        const trialCost = weighted(w, trialChi2)
        const finite = Number.isFinite(trialCost)
        const accepted = finite && (!lm || trialCost < cost)
        if (accepted) {
            state = trial
            chi2 = trialChi2
            cost = trialCost
        }
        history.push({state, cost, trialCost, chi2, weights: w, stepNorm, lam, accepted, nnz})
        if (!lm && !finite) return done("diverged")
        if (stepNorm < opt.stepTolerance) return done("converged")
        if (!accepted) {
            lam *= opt.lambdaUp
            if (lam > LAMBDA_MAX) return done("diverged")
            continue
        }
        if (lm) lam /= opt.lambdaDown
        linearizations++
        w = weightsAt(linearizations, chi2)
        cost = weighted(w, chi2)
        system = assemble(variables, residuals, evals, w)
    }
    return done("max_iterations")
}
