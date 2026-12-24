import {lazy, Suspense} from "react";
import {useTr} from "../../libs/i18n";

// 3D 코드가 첫 화면을 막지 않도록 lazy import로 초기 번들에서 뺀다.
const HeroMap = lazy(() => import("./intro/HeroMap"));

const HeroSearch = () => {
    const t = useTr()
    return (
        <div className="hero-3d">
            <div className="px-3 py-4">
                <Suspense fallback={
                    <div style={{minHeight: 320}}
                         className="flex items-center justify-center text-sm text-muted">
                        {t("loading live demo…", "라이브 데모 로딩 중…")}
                    </div>
                }>
                    <HeroMap/>
                </Suspense>
            </div>
        </div>
    )
}

export default HeroSearch
