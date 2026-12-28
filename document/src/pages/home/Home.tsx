import {IAlgoData, Localized} from "../../../types/global";
import algorithms from "../algorithms";
import {ALGO_BLURBS, SECTIONS} from "../algorithms/roadmap";
import BrandLogo from "../../components/BrandLogo";
import HeroSearch from "../../components/panels/HeroSearch";
import SiteHighlights from "../../components/panels/home/SiteHighlights";
import {useAlgoNav} from "../../libs/nav";
import {useLang, useTr, pick} from "../../libs/i18n";
import {REPO, sourceLinks} from "../../libs/source";
import cn from "../../libs/cn";

const ROMAN = ["I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X"]

const AlgoCard = ({algo, blurb, onOpen}: {
    algo: IAlgoData
    blurb?: Localized
    onOpen?: () => void
}) => {
    const {lang} = useLang()
    const t = useTr()
    const links = sourceLinks(algo)
    return (
        <div className={cn("doc-card", onOpen ? "clickable" : "dim")}
             role={onOpen ? "button" : undefined} tabIndex={onOpen ? 0 : undefined}
             onClick={onOpen}
             onKeyDown={(e) => onOpen && (e.key === "Enter" || e.key === " ") && onOpen()}>
            <div className="dc-head">
                <span className="dc-title">{pick(lang, algo.title)}</span>
                {!onOpen && <span className="soon">soon</span>}
            </div>
            {blurb && <p className="dc-blurb">{pick(lang, blurb)}</p>}
            {onOpen && links.length > 0 && (
                <div className="chips">
                    {links.map(({language, href}) => (
                        <a key={language} className="mini-chip" target="_blank" rel="noreferrer"
                           onClick={(e) => e.stopPropagation()} href={href}>
                            {t(`${language} code`, `${language} 코드`)}
                        </a>
                    ))}
                </div>
            )}
        </div>
    )
}

const Home = () => {
    const {go, goSection} = useAlgoNav()
    const {lang} = useLang()
    const t = useTr()
    const ready = algorithms.filter((a) => a.contents)
    const first = ready[0]?.slug
    const blurbOf = (slug: string) => ALGO_BLURBS.find((b) => b.slug === slug)?.blurb

    return (
        <main className="lander">
            <div className="lander-top">
                <BrandLogo size={54} gradId="navLanderLogo"/>
                <h1>slam<span className="wm-dim"> study</span></h1>
                <p className="sub">
                    {t(
                        "Study notes on single-robot SLAM and state estimation: foundations, recursive Bayes filters, " +
                        "scan registration, feature extraction, filter-based SLAM, graph-based SLAM, visual geometry, inertial estimation and LiDAR odometry. " +
                        "Each implemented algorithm comes with its derivation, proofs, and C++ and Python source.",
                        "단일 로봇 SLAM과 state estimation 학습 노트. SLAM 문제와 least squares를 먼저 정리하고, recursive Bayes filter, scan matching, feature extraction, " +
                        "filter-based SLAM, graph-based SLAM, visual geometry, inertial estimation, LiDAR odometry 순서로 다룬다. 구현한 알고리즘마다 유도와 증명, " +
                        "C++·Python 소스를 함께 싣는다.",
                    )}
                </p>
                <div className="lander-chips">
                    <span className="chip">Nonlinear Least Squares</span>
                    <span className="chip">Bayes Filter</span>
                    <span className="chip">Histogram Filter</span>
                    <span className="chip">Log-odds Grid Mapping</span>
                    <span className="chip">Particle Filter</span>
                    <span className="chip">MCL</span>
                    <span className="chip">ICP</span>
                    <span className="chip">NDT</span>
                    <span className="chip">DBSCAN</span>
                    <span className="chip">EKF-SLAM</span>
                    <span className="chip">Epipolar Geometry</span>
                    <span className="chip">C++ / Python</span>
                </div>
                <div className="lander-btns">
                    {first && (
                        <button className="btn btn-primary" onClick={() => go(first)}>
                            {t("Start reading", "학습 시작")}
                        </button>
                    )}
                    <a className="btn btn-ghost" href={REPO} target="_blank" rel="noopener noreferrer">GitHub</a>
                </div>
            </div>

            <HeroSearch/>

            <SiteHighlights/>

            <div className="lander-cats">
                {SECTIONS.map((sec, si) => (
                    <div key={sec.key} className="lander-cat">
                        <div className="part-head">
                            <h3>
                                <span className="part-index">{ROMAN[si]}</span>
                                {pick(lang, sec.title)}
                                <a className="part-intro" onClick={() => goSection(sec.key)}>
                                    Introduction →
                                </a>
                            </h3>
                            <p className="part-desc">{pick(lang, sec.desc)}</p>
                        </div>
                        <div className="card-grid">
                            {algorithms.filter((a) => a.section === sec.key).map((a) => (
                                <AlgoCard key={a.slug} algo={a} blurb={blurbOf(a.slug)}
                                          onOpen={a.contents ? () => go(a.slug) : undefined}/>
                            ))}
                        </div>
                    </div>
                ))}
            </div>
        </main>
    )
}

export default Home
