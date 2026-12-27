import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import CanvasFigure from "../../components/CanvasFigure";
import {useCanvasColors} from "../../libs/useTheme";

// features 섹션 소개 — landmark는 어디서 오는가. 정적 피겨: 한 스캔의 점들이 eps 반지름으로
// cluster되어 id 있는 landmark 후보가 되는 순간.

// 가상의 스캔 점들 (픽셀 좌표) — 두 무더기와 noise 점 하나.
const POINTS: Array<[number, number]> = [
    [26, 18], [30, 22], [24, 25], [29, 14],   // cluster 0
    [70, 40], [76, 36], [72, 46], [78, 44], [74, 30], // cluster 1
    [52, 12],                                  // noise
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
                            // eps 원 두 개 (cluster 반지름) — core point 판정의 무대.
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
                    {t("the points of one scan and their ε-neighborhoods", "한 스캔의 점과 ε-neighborhood")}
                </figcaption>
            </figure>
        </div>
    );
};

// features 섹션 소개 페이지.
const Features = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Landmark-based SLAM usually takes <InlineMath math="(id, \beta, r)"/> observations as input and
                    assumes that the association, which observation belongs to which landmark, is <em>given</em>. Those
                    ids have to be produced from sensor data first. A raw scan is a set of hundreds of unlabeled points
                    that change at every step. This section groups those points into clusters, treats each cluster as a
                    landmark candidate, and gives it an id.
                </p>}
                ko={<p>
                    landmark 기반 SLAM은 보통 <InlineMath math="(id, \beta, r)"/> 관측을 입력으로 받고, 어느 관측이
                    어느 landmark의 것인지(association)는 <em>주어졌다</em>고 가정한다. 이 id는 먼저 센서 데이터에서
                    만들어야 한다. 원본 스캔은 스텝마다 바뀌는, 이름 없는 점 수백 개다. 이 섹션에서는 점들을
                    cluster로 묶고, 각 cluster를 landmark 후보로 삼아 id를 붙인다.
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
                    입력은 스캔 하나, 즉 robot frame에서 표현된 이름 없는 점들의 목록이다. 출력은 id가 안정적으로
                    유지되는 landmark 후보 목록이다. 같은 모서리를 <InlineMath math="t"/>와{" "}
                    <InlineMath math="t+50"/>에 관측했다면 두 번 모두 같은 id가 붙어야 한다.
                </p>}
            />

            <CanvasFigure label={t("Density over one scan: two clusters are found, and the isolated point is noise", "스캔 하나의 밀도: cluster 두 개를 찾고 떨어진 점은 noise로 분류한다")} tight>
                <ClusterFigure/>
            </CanvasFigure>

            <h2>{t("Landmark Maps and Grid Maps", "Landmark map과 grid map")}</h2>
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
                    grid map은 빔이 맞은 점을 모두 저장한다. landmark map은 다시 알아볼 수 있는 구조만 저장하므로,
                    필터의 상태 크기가 셀 수가 아니라 landmark 수에 비례한다. 대신 어떤 점들이 landmark 하나를
                    이루는지 추출 단계에서 정해야 한다. 기준이 너무 엄격하면 물체 하나가 여러 cluster로 쪼개지거나
                    스텝에 따라 사라져서 id를 믿기 어렵다. 기준이 너무 느슨하면 이웃한 모서리들이 landmark 하나로
                    합쳐진다. 여기서는 점을 인덱스 순서로 방문하므로 같은 스캔에서는 항상 같은 cluster와 같은 id가
                    나온다.
                </p>}
            />

            <h2>{t("Density-Based Clustering", "Density-Based Clustering")}</h2>
            <T
                en={<p>
                    The extractor is DBSCAN (Ester et al., KDD 1996; Kriegel, Kröger, Sander &amp; Zimek, 2011, is a
                    readable overview). A point is a <em>core</em> point when its{" "}
                    <InlineMath math="\varepsilon"/>-neighborhood contains at least <InlineMath math="minPts"/> points.
                    Clusters grow from core points through density-reachability, and points that belong to no cluster
                    are noise. The number of clusters does not have to be chosen in advance, which suits landmark
                    extraction, where it is unknown.
                </p>}
                ko={<p>
                    추출에는 DBSCAN을 쓴다(Ester et al., KDD 1996. 개관으로는 Kriegel, Kröger, Sander &amp; Zimek,
                    2011이 읽기 좋다). 어떤 점의 <InlineMath math="\varepsilon"/>-neighborhood에{" "}
                    <InlineMath math="minPts"/>개 이상의 점이 있으면 그 점은 <em>core</em> point이다. cluster는 core
                    point에서 density-reachability를 따라 자라고, 어느 cluster에도 속하지 않는 점은 noise가 된다. cluster 개수를 미리 정할 필요가 없으므로, 개수를 알 수 없는 landmark 추출에 알맞다.
                </p>}
            />
        </>
    )
}

export default Features
