import {useTr} from "../../../libs/i18n";

// 홈에서 "이 사이트가 무엇인가"를 사실만으로 세우는 카드 줄.
const SiteHighlights = () => {
    const t = useTr()

    const cards: Array<{kicker: string; title: string; desc: string}> = [
        {
            kicker: t("Bayes filter", "Bayes filter"),
            title: t("Different ways to represent a belief", "belief를 표현하는 여러 방법"),
            desc: t(
                "Localization and filter-based SLAM share the predict–update recursion and differ in " +
                "how they represent the belief: a histogram over cells, a set of particles, or a " +
                "Gaussian. Graph-based SLAM instead optimizes all poses together.",
                "Localization과 filter-based SLAM은 predict–update 재귀를 공유하고, belief를 grid histogram, " +
                "particle, Gaussian 중 무엇으로 표현하느냐가 다르다. graph-based SLAM은 모든 pose를 한꺼번에 최적화한다.",
            ),
        },
        {
            kicker: t("proofs", "증명"),
            title: t("Properties with proofs", "성질과 증명"),
            desc: t(
                "Convergence, consistency, and complexity claims come with step-by-step proofs.",
                "수렴성, 일관성, 복잡도를 단계별로 증명한다.",
            ),
        },
        {
            kicker: t("live demos", "Live demo"),
            title: t("Run it in the browser", "브라우저에서 바로 실행"),
            desc: t(
                "Draw or erase walls and change the parameters. " +
                "The estimator runs again from the start and replays step by step, with ATE and RPE at the end.",
                "벽을 그리거나 지우고 파라미터를 바꿔 볼 수 있다. " +
                "바꿀 때마다 처음부터 다시 추정해 스텝별로 재생하고, 마지막에 ATE와 RPE를 보여준다.",
            ),
        },
        {
            kicker: t("full source", "전체 소스"),
            title: t("C++ and Python source", "C++·Python 구현"),
            desc: t(
                "Each page ends with the full C++ and Python source. The browser engine is a TypeScript " +
                "port, checked against the Python traces.",
                "각 페이지 끝에 C++과 Python 구현 전체를 싣는다. 브라우저 엔진은 TypeScript로 옮긴 것이고, " +
                "결과가 Python trace와 같은지 스크립트로 검증한다.",
            ),
        },
    ]

    return (
        <div className="grid gap-4 sm:grid-cols-2 mb-12">
            {cards.map((c) => (
                <div key={c.title}
                     className="flex flex-col gap-2 rounded-[var(--radius)] border border-border bg-surface p-5 shadow-card">
                    <span className="text-xs font-bold uppercase tracking-wider"
                          style={{color: "var(--accent)"}}>{c.kicker}</span>
                    <span className="font-semibold" style={{fontSize: "1.02rem"}}>{c.title}</span>
                    <p className="m-0 text-sm text-muted leading-relaxed">{c.desc}</p>
                </div>
            ))}
        </div>
    )
}

export default SiteHighlights
