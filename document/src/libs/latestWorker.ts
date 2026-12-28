// 오래 걸리는 계산을 worker에 맡기고 마지막 요청의 결과만 받는다.

export type Reply<R> = {result: R; error?: undefined} | {error: string; result?: undefined}

// 요청을 worker에 보내는 함수를 만든다. 앞의 실행이 끝나기 전에 다시 부르면 앞의 결과는 필요 없으므로 worker를 버리고 새로
// 시작한다. 버린 실행의 Promise는 끝나지 않는다. start는 `new Worker(new URL(...))`를 직접 써야 한다. 번들러가 그 꼴을 찾는다.
export function latestOnly<Q, R>(start: () => Worker): (request: Q) => Promise<R> {
    let worker: Worker | null = null
    let busy = false
    return (request) => {
        if (busy) worker?.terminate()
        if (busy || !worker) worker = start()
        busy = true
        const current = worker
        return new Promise((resolve, reject) => {
            current.onmessage = ({data}: MessageEvent<Reply<R>>) => {
                busy = false
                if (data.error === undefined) resolve(data.result)
                else reject(new Error(data.error))
            }
            current.onerror = (e) => {
                busy = false
                worker = null
                reject(new Error(e.message))
            }
            current.postMessage(request)
        })
    }
}

// latestOnly와 같지만 실행 중인 worker를 버리지 않는다. 그동안 온 요청 가운데 마지막 것만 이어서 실행하고 그 앞의 요청의 Promise는 끝나지
// 않는다. 계산이 짧고, worker가 보관한 자료를 다시 만드는 데 시간이 더 걸릴 때 쓴다.
export function newestNext<Q, R>(start: () => Worker): (request: Q) => Promise<R> {
    interface Waiting {request: Q; resolve: (result: R) => void; reject: (e: Error) => void}
    let worker: Worker | null = null
    let running: Waiting | null = null
    let next: Waiting | null = null
    const finish = (settle: (job: Waiting) => void) => {
        if (running) settle(running)
        running = null
        if (!next) return
        const job = next
        next = null
        send(job)
    }
    const send = (job: Waiting) => {
        running = job
        if (!worker) {
            worker = start()
            worker.onmessage = ({data}: MessageEvent<Reply<R>>) => finish((job) => {
                if (data.error === undefined) job.resolve(data.result)
                else job.reject(new Error(data.error))
            })
            worker.onerror = (e) => {
                worker = null
                finish((job) => job.reject(new Error(e.message)))
            }
        }
        worker.postMessage(job.request)
    }
    return (request) => new Promise((resolve, reject) => {
        const job = {request, resolve, reject}
        if (running) next = job
        else send(job)
    })
}

// worker 안에서 계산 하나를 실행하고, 예외도 값으로 돌려준다.
export function replyOf<R>(run: () => R): Reply<R> {
    try {
        return {result: run()}
    } catch (e) {
        return {error: e instanceof Error ? e.message : String(e)}
    }
}
