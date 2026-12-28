import {MouseEvent, ReactNode} from "react";
import algorithms from "../pages/algorithms";
import {SECTIONS} from "../pages/algorithms/roadmap";
import {AlgoSection} from "../../types/global";
import {useAlgoNav} from "../libs/nav";
import {pick, useLang} from "../libs/i18n";
import {resolvePath} from "../libs/url";

type Target = {slug: string; section?: undefined} | {section: AlgoSection; slug?: undefined}

// 사이트 안의 다른 페이지로 가는 본문 링크. 글을 생략하면 그 페이지의 제목을 쓴다. 아직 집필되지 않은
// 페이지면 링크 없이 글만 보여 준다. href를 실제 경로로 두어 새 탭 열기와 크롤링이 되게 하고, 보통
// 클릭만 라우터로 처리한다.
const PageLink = ({children, ...target}: Target & {children?: ReactNode}) => {
    const {go, goSection} = useAlgoNav()
    const {lang} = useLang()
    const algo = algorithms.find((a) => a.slug === target.slug)
    const title = algo?.title ?? SECTIONS.find((s) => s.key === target.section)?.title
    const text = children ?? (title ? pick(lang, title) : target.slug)
    if (target.slug !== undefined && !algo?.contents) return <>{text}</>

    const path = target.slug !== undefined ? `algo/${target.slug}/` : `section/${target.section}/`
    const onClick = (e: MouseEvent) => {
        if (e.metaKey || e.ctrlKey || e.shiftKey) return
        e.preventDefault()
        if (target.slug !== undefined) go(target.slug)
        else goSection(target.section)
    }
    return <a href={`${resolvePath(path)}${lang === "ko" ? "?lang=ko" : ""}`} onClick={onClick}>{text}</a>
}

export default PageLink
