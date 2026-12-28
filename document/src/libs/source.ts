import {IAlgoData, ISupportedExample} from "../../types/global";

export const REPO = "https://github.com/robotics-study/slam_basic"

type CodeLang = keyof ISupportedExample

export interface SourceLink {
    language: CodeLang;
    href: string;
}

const DEFAULT_PATH: Record<CodeLang, (algo: IAlgoData) => string> = {
    python: (a) => `python/slam/${a.section}/${a.slug}.py`,
    "c++": (a) => `cpp/include/slam/${a.section}/${a.slug}.hpp`,
}

const LANGS: CodeLang[] = ["python", "c++"]

// 구현이 있는 언어마다 GitHub 소스 링크를 만든다. 홈 카드와 페이지 머리의 chip 이 함께 쓴다.
export const sourceLinks = (algo: IAlgoData): SourceLink[] => LANGS
    .filter((language) => algo.supportedExample?.[language])
    .map((language) => ({
        language,
        href: `${REPO}/blob/main/${algo.source?.[language] ?? DEFAULT_PATH[language](algo)}`,
    }))
