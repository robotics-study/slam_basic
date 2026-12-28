import {useEffect, useState} from "react"

export interface WorkerResult<Q, R> {
    request: Q | null       // result를 낸 요청. 지금 요청과 다르면 아직 계산 중이다
    result: R | null
    error: string | null
}

// 요청이 바뀔 때마다 run을 부르고 마지막 요청의 결과만 보관한다. 새 결과가 올 때까지 앞의 결과가 남는다. request는 값이
// 같은 동안 같은 객체여야 한다.
export function useWorkerResult<Q, R>(run: (request: Q) => Promise<R>, request: Q): WorkerResult<Q, R> {
    const [found, setFound] = useState<WorkerResult<Q, R>>({request: null, result: null, error: null})
    useEffect(() => {
        let cancelled = false
        run(request)
            .then((result) => { if (!cancelled) setFound({request, result, error: null}) })
            .catch((e: unknown) => {
                if (!cancelled) setFound((old) => ({...old, error: e instanceof Error ? e.message : String(e)}))
            })
        return () => { cancelled = true }
    }, [run, request])
    return found
}
