import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import Proof from "../../components/math/Proof";
import CanvasFigure from "../../components/CanvasFigure";
import PageLink from "../../components/PageLink";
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

            <T
                en={<>
                    <p>
                        Extraction is usually organized as a chain, and an error in one stage cannot be repaired by a
                        later one:
                    </p>
                </>}
                ko={<>
                    <p>
                        추출은 보통 몇 단계로 나뉘며, 앞 단계의 오류는 뒤에서 고칠 수 없다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <ol>
                        <li>
                            <strong>Segmentation</strong> groups the points that belong to one object. DBSCAN does
                            this here.
                        </li>
                        <li>
                            <strong>Parameter estimation</strong> reduces each group to a few numbers: a centroid, the
                            center and radius of a circle, or a line.
                        </li>
                        <li>
                            <strong>Association</strong> compares the result with the landmarks known so far, and
                            decides whether it is one of them or a new one.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            <strong>Segmentation</strong> 단계에서는 한 물체에 속하는 점들을 묶는다. 여기서는 DBSCAN이 맡는다.
                        </li>
                        <li>
                            <strong>Parameter estimation</strong> 단계에서는 각 묶음을 숫자 몇 개로 줄인다. centroid, 원의 중심과 반지름, 직선
                            따위다.
                        </li>
                        <li>
                            <strong>Association</strong> 단계에서는 그 결과를 지금까지 아는 landmark와 비교해, 그중 하나인지 새것인지 정한다.
                        </li>
                    </ol>
                </>}
            />
            <T
                en={<>
                    <p>
                        DBSCAN and the averaging of its clusters cover the first two stages. The ids stay stable only
                        because the points of all steps are accumulated in the world frame and clustered together,
                        which requires known poses. Without known poses the third stage has to use the uncertainty of
                        the pose. The page <PageLink slug="data_association"/> derives the tests and compares them.
                    </p>
                </>}
                ko={<>
                    <p>
                        DBSCAN과 cluster의 평균은 앞의 두 단계에 해당한다. id가 안정적으로 유지되는 것은 모든 스텝의 점을 world frame에 쌓아 함께 clustering하기 때문이며, 그러려면
                        pose를 알아야 한다. pose를 모르면 셋째 단계에서 pose의 불확실성까지 써야 한다. 그 검정의 유도와 비교는{" "}
                        <PageLink slug="data_association"/> 페이지에 있다.
                    </p>
                </>}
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

            <h2>{t("Position of a Landmark and Its Error", "Landmark의 위치와 오차")}</h2>
            <T
                en={<>
                    <p>
                        A landmark observation is a measurement, so a filter that uses it needs its covariance.
                        Suppose a cluster contains <InlineMath math="n"/> points whose errors are independent with
                        covariance <InlineMath math="\Sigma_j"/>. The centroid is a linear function of the points, and
                        its covariance follows directly:
                    </p>
                </>}
                ko={<>
                    <p>
                        landmark 관측도 측정이므로, 이를 쓰는 필터에는 covariance가 필요하다. cluster에 점이 <InlineMath math="n"/>개 있고 각 점의
                        오차가 서로 독립이며 covariance가 <InlineMath math="\Sigma_j"/>라고 하자. centroid는 점들의 선형 함수이므로 covariance가
                        바로 나온다.
                    </p>
                </>}
            />
            <BlockMath math="\operatorname{Cov}\!\left[\frac1n\sum_{j=1}^n x_j\right] = \frac1{n^2}\sum_{j=1}^n \Sigma_j, \qquad \Sigma_j = R(\beta_j)\begin{bmatrix} \sigma_r^2 & 0 \\ 0 & r_j^2\sigma_\beta^2 \end{bmatrix} R(\beta_j)^\top"/>
            <Terms items={[
                ["x_j", t("new term: a point of the cluster in the robot frame", "새로 추가된 항. robot frame에서 나타낸 cluster의 점")],
                ["n", t("new term: number of points in the cluster", "새로 추가된 항. cluster에 속한 점의 개수")],
                ["\\Sigma_j", t("new term: covariance of one point: range noise along the beam, bearing noise times distance across it", "새로 추가된 항. 점 하나의 covariance. 빔 방향으로는 range 노이즈, 그 수직 방향으로는 거리를 곱한 bearing 노이즈다")],
                ["R(\\beta_j)", t("new term: rotation by the bearing of the beam", "새로 추가된 항. 빔의 bearing만큼의 회전")],
                ["r_j,\\ \\sigma_r,\\ \\sigma_\\beta", t("new term: range of the point, and standard deviations of range (m) and bearing (rad)", "새로 추가된 항. 점까지의 거리, range(m)와 bearing(rad)의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        The random part shrinks as <InlineMath math="1/n"/>, but the centroid has a second error that
                        does not shrink. Only the side facing the sensor is seen. For a pole of radius{" "}
                        <InlineMath math="\varrho"/> far away compared with its size, the beams are nearly parallel
                        and spaced evenly across the width. A beam at lateral offset <InlineMath math="y"/> hits the
                        surface at depth <InlineMath math="\sqrt{\varrho^2 - y^2}"/> in front of the center, and the
                        mean depth is
                    </p>
                </>}
                ko={<>
                    <p>
                        무작위 오차는 <InlineMath math="1/n"/>로 줄지만, centroid에는 줄어들지 않는 오차가 하나 더 있다. 센서를 향한 면만 보이기 때문에 생기는
                        오차다. 크기에 비해 멀리 있는 반지름 <InlineMath math="\varrho"/>의 기둥이라면 빔들이 거의 평행하고 폭 방향으로 고르게 놓인다. 옆으로{" "}
                        <InlineMath math="y"/>만큼 떨어진 빔은 중심보다 <InlineMath math="\sqrt{\varrho^2 - y^2}"/>만큼 앞에서 표면에
                        맞으므로, 평균은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="b = \frac1{2\varrho}\int_{-\varrho}^{\varrho}\sqrt{\varrho^2 - y^2}\;dy = \frac{1}{2\varrho}\cdot\frac{\pi\varrho^2}{2} = \frac{\pi\varrho}{4}"/>
            <Terms items={[
                ["b", t("new term: distance by which the centroid lies in front of the center, toward the sensor", "새로 추가된 항. centroid가 중심보다 센서 쪽으로 나와 있는 거리")],
                ["\\varrho", t("new term: radius of the pole (m)", "새로 추가된 항. 기둥의 반지름(m)")],
                ["y", t("new term: lateral offset of a beam from the axis through the center", "새로 추가된 항. 중심을 지나는 축에서 빔까지의 옆 방향 거리")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> For a pole of 10 cm radius hit by 9 beams with{" "}
                        <InlineMath math="\sigma_r = 2"/> cm, the random error of the centroid along the beam is{" "}
                        <InlineMath math="2/\sqrt9 \approx 0.7"/> cm, and the bias is{" "}
                        <InlineMath math="\pi\cdot 10/4 \approx 7.9"/> cm. The bias points toward the sensor, so it
                        changes direction as the robot drives past, and repeated observations do not average it out.
                        If the radius is known, adding <InlineMath math="b"/> along the viewing direction removes it.
                        Otherwise a circle can be fitted to the points.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 반지름 10 cm인 기둥에 빔 9개가 맞고 <InlineMath math="\sigma_r = 2"/> cm라면, 빔 방향으로
                        centroid의 무작위 오차는 <InlineMath math="2/\sqrt9 \approx 0.7"/> cm이고 bias는{" "}
                        <InlineMath math="\pi\cdot 10/4 \approx 7.9"/> cm다. bias는 센서 쪽을 향하므로 로봇이 지나가면 방향이 바뀌고, 관측을 거듭해
                        평균을 내도 없어지지 않는다. 반지름을 알면 시선 방향으로 <InlineMath math="b"/>를 더해 없앨 수 있다. 모르면 점들에 원을 맞춘다.
                    </p>
                </>}
            />

            <h2>{t("Lines and Corners", "직선과 모서리")}</h2>
            <T
                en={<>
                    <p>
                        Indoors most points lie on walls, and the centroid of a wall segment is a poor landmark,
                        because it moves with the visible part of the wall. A wall is better described by the line
                        that contains it. Write the line as the set of points <InlineMath math="x"/> with{" "}
                        <InlineMath math="n^\top x = c"/>, where <InlineMath math="n"/> is a unit vector. The line
                        that minimizes the sum of squared perpendicular distances is found in closed form:
                    </p>
                </>}
                ko={<>
                    <p>
                        실내에서는 대부분의 점이 벽 위에 있다. 벽 조각의 centroid는 좋은 landmark가 아니다. 벽에서 보이는 부분이 달라지면 함께 움직이기 때문이다. 벽은 그
                        벽이 놓인 직선으로 나타내는 편이 낫다. 단위벡터 <InlineMath math="n"/>에 대해 <InlineMath math="n^\top x = c"/>를 만족하는
                        점 <InlineMath math="x"/>의 집합으로 직선을 쓰자. 수직 거리의 제곱합을 최소로 하는 직선은 closed form으로 구할 수 있다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} \min_{\lVert n\rVert = 1,\ c}\ \sum_j (n^\top x_j - c)^2 \quad\Longrightarrow\quad c = n^\top\bar x, \\[6pt] n = \text{eigenvector of } M = \sum_j (x_j - \bar x)(x_j - \bar x)^\top \\ \text{with the smallest eigenvalue} \end{gathered}"/>
            <Terms items={[
                ["n,\\ c", t("new term: unit normal of the line and its signed distance from the origin", "새로 추가된 항. 직선의 단위 법선과 원점까지의 부호 있는 거리")],
                ["x_j,\\ \\bar x", t("the points of the segment and their mean", "segment의 점들과 그 평균")],
                ["M", t("new term: 2×2 scatter matrix of the points", "새로 추가된 항. 점들의 2×2 scatter matrix")],
            ]}/>
            <Proof title={t("Proof", "증명")}>
                <T
                    en={<>
                        <p>
                            For fixed <InlineMath math="n"/> the sum is quadratic in <InlineMath math="c"/>, and
                            setting its derivative <InlineMath math="-2\sum_j(n^\top x_j - c)"/> to zero gives{" "}
                            <InlineMath math="c = n^\top\bar x"/>, so the best line passes through the mean.
                            Substituting leaves <InlineMath math="\sum_j (n^\top(x_j - \bar x))^2 = n^\top M n"/>. For
                            a symmetric matrix and a unit vector <InlineMath math="n"/>, this quadratic form is
                            smallest when <InlineMath math="n"/> is an eigenvector of the smallest eigenvalue{" "}
                            <InlineMath math="\lambda_{\min}"/>: expanding <InlineMath math="n"/> in the orthonormal
                            eigenvectors gives a weighted average of the eigenvalues, with weights that sum to 1. The
                            minimum equals <InlineMath math="\lambda_{\min}"/>, the residual of the fit.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="n"/>을 고정하면 합은 <InlineMath math="c"/>의 이차식이다. 미분{" "}
                            <InlineMath math="-2\sum_j(n^\top x_j - c)"/>를 0으로 두면{" "}
                            <InlineMath math="c = n^\top\bar x"/>이므로, 가장 좋은 직선은 평균을 지난다. 이를 대입하면{" "}
                            <InlineMath math="\sum_j (n^\top(x_j - \bar x))^2 = n^\top M n"/>이 남는다.{" "}
                            <InlineMath math="M"/>이 대칭이고 <InlineMath math="n"/>이 단위벡터일 때 이 값은 <InlineMath math="n"/>이
                            가장 작은 고유값 <InlineMath math="\lambda_{\min}"/>의 고유벡터일 때 가장 작다. <InlineMath math="n"/>을 정규직교
                            고유벡터로 전개하면 고유값들의 가중 평균이 되고 가중치의 합이 1이기 때문이다. 최솟값은 <InlineMath math="\lambda_{\min}"/>이며,
                            이것이 맞춤의 residual이다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        A cluster from a room corner contains two walls and must be split before fitting.{" "}
                        <em>Split-and-merge</em> fits a line to an ordered set of points, splits the set at the point
                        farthest from the line if that distance exceeds a threshold, repeats on both parts, and
                        finally merges neighboring parts that lie on one line. <em>RANSAC</em> draws two points at
                        random, counts how many others lie near their line, and keeps the line with the most support.
                        It needs no ordering and tolerates points from other objects. Nguyen et al. (2007) compare six
                        such methods on indoor scans. The intersection of two fitted lines is a corner, a point
                        landmark that does not depend on which part of the walls was visible. A line by itself fixes
                        the robot only in the direction of its normal.
                    </p>
                </>}
                ko={<>
                    <p>
                        방 모서리에서 얻은 cluster에는 벽 두 개가 들어 있으므로 직선을 맞추기 전에 나누어야 한다. <em>split-and-merge</em>는 순서가 있는 점들에
                        직선을 맞춘 다음, 직선에서 가장 먼 점까지의 거리가 threshold를 넘으면 그 점에서 둘로 나눈다. 양쪽에서 이를 되풀이하고, 마지막에 한 직선 위에 있는 이웃
                        조각을 합친다. <em>RANSAC</em>은 점 두 개를 무작위로 뽑아 그 직선 근처에 있는 점을 세고, 가장 많은 점이 지지하는 직선을 남긴다. 순서가 필요 없고
                        다른 물체의 점이 섞여 있어도 견딘다. Nguyen et al.(2007)은 이런 방법 여섯 가지를 실내 스캔에서 비교했다. 맞춘 직선 두 개의 교점은 모서리이며, 벽의
                        어느 부분이 보였는지에 의존하지 않는 점 landmark가 된다. 직선 하나만으로는 법선 방향의 로봇 위치만 정해진다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. Ester, H.-P. Kriegel, J. Sander, X. Xu,{" "}
                    <a href="https://cdn.aaai.org/KDD/1996/KDD96-037.pdf" target="_blank" rel="noopener noreferrer">
                        <em>A Density-Based Algorithm for Discovering Clusters in Large Spatial Databases with Noise</em>
                    </a>,
                    Proc. 2nd Int. Conf. on Knowledge Discovery and Data Mining (KDD), 226–231, 1996 — DBSCAN.
                </li>
                <li>
                    H.-P. Kriegel, P. Kröger, J. Sander, A. Zimek,{" "}
                    <a href="https://doi.org/10.1002/widm.30" target="_blank" rel="noopener noreferrer">
                        <em>Density-based clustering</em>
                    </a>,
                    WIREs Data Mining and Knowledge Discovery 1(3):231–240, 2011 — an overview.
                </li>
                <li>
                    V. Nguyen, S. Gächter, A. Martinelli, N. Tomatis, R. Siegwart,{" "}
                    <a href="https://doi.org/10.1007/s10514-007-9034-y" target="_blank" rel="noopener noreferrer">
                        <em>A comparison of line extraction algorithms using 2D range data for indoor mobile robotics</em>
                    </a>,
                    Autonomous Robots 23(2):97–111, 2007 — split-and-merge, RANSAC and other methods on indoor scans.
                </li>
                <li>
                    J. J. Leonard, H. F. Durrant-Whyte,{" "}
                    <a href="https://doi.org/10.1109/70.88147" target="_blank" rel="noopener noreferrer">
                        <em>Mobile robot localization by tracking geometric beacons</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation 7(3):376–382, 1991 — geometric features matched to a
                    map inside an EKF.
                </li>
            </ol>

        </>
    )
}

export default Features
