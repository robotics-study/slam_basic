import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import CanvasFigure from "../../components/CanvasFigure";
import {useCanvasColors} from "../../libs/useTheme";

// features 갈래 소개 — 랜드마크는 어디서 오는가. 정적 피겨: 한 스캔의 점들이 eps 반지름으로
// 클러스터되어 id 있는 랜드마크 후보가 되는 순간.

// 가상의 스캔 점들 (픽셀 좌표) — 두 무더기와 잡점 하나.
const POINTS: Array<[number, number]> = [
    [26, 18], [30, 22], [24, 25], [29, 14],   // cluster 0
    [70, 40], [76, 36], [72, 46], [78, 44], [74, 30], // cluster 1
    [52, 12],                                  // 잡점 (혼자)
];

const ClusterFigure = () => {
    const colors = useCanvasColors();
    const lang = useLang().lang;
    const t = (en: string, ko: string) => (lang === "ko" ? ko : en);
    return (
        <div className="flex flex-wrap items-start justify-center gap-6 my-5">
            <figure className="m-0">
                <Stage width={100} height={60} listening={false}>
                    <Layer>
                        <Shape listening={false} sceneFunc={(ctx, shape) => {
                            // eps 원 두 개 (클러스터 반지름) — core point 판정의 무대.
                            for (const [cx, cy] of [[27, 20], [74, 39]] as Array<[number, number]>) {
                                ctx.beginPath();
                                ctx.arc(cx, cy, 13, 0, Math.PI * 2);
                                ctx.fillStrokeShape(shape);
                            }
                        }} stroke={colors.muted} opacity={0.5} dash={[4, 3]}/>
                        <Shape listening={false} fill={colors.text} sceneFunc={(ctx, shape) => {
                            for (const [x, y] of POINTS) {
                                ctx.beginPath();
                                ctx.arc(x, y, 2.6, 0, Math.PI * 2);
                                ctx.fillStrokeShape(shape);
                            }
                        }} opacity={0.9}/>
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("one scan's points + the eps ball", "한 스캔의 점들 + eps 반지름")}
                </figcaption>
            </figure>
        </div>
    );
};

// features 갈래 소개 페이지.
const Features = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Landmark-based SLAM usually takes <InlineMath math="(id, \beta, r)"/> observations as input and
                    assumes that the association, which observation belongs to which landmark, is <em>given</em>. Those
                    ids have to be produced from sensor data first. A raw scan is a set of hundreds of unlabeled points
                    that change at every step. This branch groups those points into clusters, treats each cluster as a
                    landmark candidate, and gives it an id.
                </p>}
                ko={<p>
                    랜드마크 기반 SLAM은 보통 <InlineMath math="(id, \beta, r)"/> 관측을 입력으로 받고, 어느 관측이
                    어느 랜드마크의 것인지(association)는 <em>주어졌다</em>고 가정한다. 이 id는 먼저 센서 데이터에서
                    만들어야 한다. 원본 스캔은 스텝마다 바뀌는, 이름 없는 점 수백 개다. 이 갈래에서는 점들을
                    클러스터로 묶고, 각 클러스터를 랜드마크 후보로 삼아 id를 붙인다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The input is one scan: a dense list of unlabeled hit points in the robot frame. The output is a
                    list of landmark candidates with stable ids. If the same physical corner is observed at{" "}
                    <InlineMath math="t"/> and again at <InlineMath math="t+50"/>, it should carry the same id both
                    times.
                </p>}
                ko={<p>
                    입력은 스캔 하나, 즉 로봇 프레임에서 표현된 이름 없는 점들의 목록이다. 출력은 id가 안정적으로
                    유지되는 랜드마크 후보 목록이다. 같은 모서리를 <InlineMath math="t"/>와{" "}
                    <InlineMath math="t+50"/>에 관측했다면 두 번 모두 같은 id가 붙어야 한다.
                </p>}
            />

            <CanvasFigure label={t("Density over one scan: two clusters survive, the lone point does not", "스캔 하나의 밀도: 클러스터 둘은 남고 외딴 점은 버려진다")} tight>
                <ClusterFigure/>
            </CanvasFigure>

            <h2>{t("Why Landmarks at All", "왜 랜드마크인가")}</h2>
            <T
                en={<p>
                    A grid map stores every hit. A landmark map stores only the structures that can be recognized
                    again, so the state of a landmark-based filter grows with the number of landmarks and not with the
                    number of cells. The price is that the extraction step has to decide which points form a landmark.
                    If the criterion is too strict, one object splits into several clusters or disappears in some steps,
                    and the ids become unreliable. If it is too loose, neighboring corners merge into one landmark. The
                    implementation here visits points in index order, so the same scan always yields the same clusters
                    and the same ids.
                </p>}
                ko={<p>
                    격자 지도는 빔이 맞은 점을 모두 저장한다. 랜드마크 지도는 다시 알아볼 수 있는 구조만 저장하므로,
                    필터의 상태 크기가 셀 수가 아니라 랜드마크 수에 비례한다. 대신 어떤 점들이 랜드마크 하나를
                    이루는지 추출 단계에서 정해야 한다. 기준이 너무 엄격하면 물체 하나가 여러 클러스터로 쪼개지거나
                    스텝에 따라 사라져서 id를 믿기 어렵다. 기준이 너무 느슨하면 이웃한 모서리들이 랜드마크 하나로
                    합쳐진다. 여기서는 점을 인덱스 순서로 방문하므로 같은 스캔에서는 항상 같은 클러스터와 같은 id가
                    나온다.
                </p>}
            />

            <h2>{t("Density Clustering", "밀도 클러스터링")}</h2>
            <T
                en={<p>
                    The extractor is DBSCAN (Ester et al., KDD 1996; Kriegel, Kröger, Sander &amp; Zimek, 2011, is a
                    readable overview). A point is a <em>core</em> point when its{" "}
                    <InlineMath math="\varepsilon"/>-neighborhood contains at least <InlineMath math="minPts"/> points.
                    Clusters grow from core points through density reachability, and points that belong to no cluster
                    are noise. The number of clusters does not have to be chosen in advance, which suits landmark
                    extraction, where it is unknown.
                </p>}
                ko={<p>
                    추출에는 DBSCAN을 쓴다(Ester et al., KDD 1996. 개관으로는 Kriegel, Kröger, Sander &amp; Zimek,
                    2011이 읽기 좋다). 어떤 점의 <InlineMath math="\varepsilon"/>-근방에{" "}
                    <InlineMath math="minPts"/>개 이상의 점이 있으면 그 점은 <em>core</em> 점이다. 클러스터는 core
                    점에서 밀도 도달성(density reachability)을 따라 자라고, 어느 클러스터에도 속하지 않는 점은 노이즈가
                    된다. 클러스터 개수를 미리 정할 필요가 없으므로, 개수를 알 수 없는 랜드마크 추출에 알맞다.
                </p>}
            />
        </>
    )
}

export default Features
