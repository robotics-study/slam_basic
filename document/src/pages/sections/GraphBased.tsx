import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";
import CanvasFigure from "../../components/CanvasFigure";
import {PALETTES} from "../../libs/trace/timeline";
import {useCanvasColors, useTheme} from "../../libs/useTheme";

// graph_based 섹션 소개 — 측정을 제약으로 모은다. 정적 피겨: 키프레임 노드들, odometry 체인
// (옅은 실선), loop closure(파란 파선).

const NODES: Array<[number, number]> = [[24, 86], [58, 50], [96, 34], [140, 40], [172, 66], [150, 96]];
// odometry 체인: 연속 노드 간. 루프: 마지막 → 첫 (노드를 다시 관측).
const ODOM_EDGES: Array<[number, number]> = [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5]];

const GraphFigure = () => {
    const colors = useCanvasColors();
    const loop = PALETTES[useTheme()].loop;
    const lang = useLang().lang;
    const t = (en: string, ko: string) => (lang === "ko" ? ko : en);
    return (
        <div className="flex flex-wrap items-start justify-center gap-6 my-5">
            <figure className="m-0">
                <Stage width={200} height={130} listening={false}>
                    <Layer>
                        {/* odometry 체인 — 인접 노드 간 제약 */}
                        <Shape listening={false} stroke={colors.muted} opacity={0.55} strokeWidth={1.4}
                               sceneFunc={(ctx, shape) => {
                                   for (const [a, b] of ODOM_EDGES) {
                                       ctx.beginPath();
                                       ctx.moveTo(NODES[a][0], NODES[a][1]);
                                       ctx.lineTo(NODES[b][0], NODES[b][1]);
                                       ctx.fillStrokeShape(shape);
                                   }
                               }}/>
                        {/* loop closure */}
                        <Shape listening={false} stroke={loop} opacity={0.9} strokeWidth={1.8}
                               sceneFunc={(ctx, shape) => {
                                   const [a, b] = [NODES[5], NODES[0]];
                                   ctx.beginPath();
                                   ctx.moveTo(a[0], a[1]);
                                   ctx.lineTo(b[0], b[1]);
                                   ctx.fillStrokeShape(shape);
                               }} dash={[6, 4]}/>
                        {/* 노드 */}
                        <Shape listening={false} fill={colors.accent} sceneFunc={(ctx, shape) => {
                            for (const [x, y] of NODES) {
                                ctx.beginPath();
                                ctx.arc(x, y, 5.5, 0, Math.PI * 2);
                                ctx.fillStrokeShape(shape);
                            }
                        }}/>
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("pose nodes, odometry edges (faint), one loop closure (blue dashed)",
                       "pose 노드들, odometry edge(옅은 것), loop closure 하나(파란 파선)")}
                </figcaption>
            </figure>
        </div>
    );
};

// graph_based 섹션 소개 페이지.
const GraphBased = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A filter folds each measurement into the current state and then discards it. Graph-based SLAM keeps
                    the past. Every pose stays a variable, every measurement becomes an edge, and all of them are
                    optimized together. This is smoothing rather than filtering. A loop closure is then handled like
                    any other measurement: it is an edge between two poses that are far apart in time.
                </p>}
                ko={<p>
                    필터는 관측을 현재 상태에 반영한 뒤 버린다. graph-based SLAM은 과거를 남겨 둔다. 지나온 pose가
                    모두 변수로 남고, 관측은 edge가 되며, 전체를 함께 최적화한다. filtering 대신 smoothing을 하는
                    것이다. loop closure도 다른 관측과 똑같이 다룬다. 시간상 멀리 떨어진 두 pose를 잇는 edge일 뿐이다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    Given odometry edges and re-observation constraints, find the trajectory that best satisfies all of
                    them at once. This is a nonlinear least-squares problem weighted by information matrices:
                </p>}
                ko={<p>
                    odometry edge와 재관측 제약이 주어졌을 때, 이들을 동시에 가장 잘 만족하는 trajectory를 찾는다. information
                    matrix로 가중한 비선형 least-squares 문제다.
                </p>}
            />
            <BlockMath math="x^{*}=\arg\min_x \sum_{(i,j)\in E}\bigl\|z_{ij}-h(x_i,x_j)\bigr\|_{{\Omega}_{ij}}^{2}"/>
            <Terms items={[
                ["x_i, x_j", t("nodes: the pose variables.", "노드. 각 시점의 pose 변수다.")],
                ["z_{ij}", t("the measurement on an edge: the pose of node j measured in the frame of node i.",
                    "edge의 관측값. 노드 i의 frame에서 잰 노드 j의 relative pose다.")],
                ["\\Omega_{ij}", t("the information matrix of the constraint. The larger it is, the more the constraint is trusted.",
                    "제약의 information matrix. 클수록 그 제약을 더 신뢰한다.")],
                ["h(x_i, x_j)", <T en={<>the relative pose predicted from the current variables: <InlineMath math="(R_i^\top(t_j - t_i),\ \theta_j - \theta_i)"/>, with <InlineMath math="t"/> the position and <InlineMath math="R_i"/> the rotation of pose <InlineMath math="i"/></>} ko={<>현재 변수로 예측한 relative pose <InlineMath math="(R_i^\top(t_j - t_i),\ \theta_j - \theta_i)"/>. <InlineMath math="t"/>는 위치, <InlineMath math="R_i"/>는 pose <InlineMath math="i"/>의 회전이다</>}/>],
                ["\\lVert e\\rVert_{\\Omega}^2", <T en={<><InlineMath math="e^\top\Omega\,e"/>, the squared Mahalanobis norm</>} ko={<><InlineMath math="e^\top\Omega\,e"/>. Mahalanobis norm의 제곱이다</>}/>],
            ]}/>

            <T
                en={<p>
                    If the measurement errors are independent and Gaussian, the minimizer is the maximum a posteriori
                    estimate. The page <PageLink slug="nonlinear_least_squares"/> shows this and derives the
                    Gauss-Newton iteration by which the sum is minimized.
                </p>}
                ko={<p>
                    측정 오차가 서로 독립이고 Gaussian이면 이 최솟값이 maximum a posteriori 추정이다. <PageLink slug="nonlinear_least_squares"/>{" "}
                    페이지에서 이를 보이고, 최솟값을 구하는 Gauss-Newton 반복을 유도한다.
                </p>}
            />

            <CanvasFigure label={t("The graph: nodes are poses, edges are constraints", "그래프: 노드는 pose, edge는 제약")} tight>
                <GraphFigure/>
            </CanvasFigure>

            <h2>{t("Keeping Past Poses as Variables", "과거 pose를 변수로 남기기")}</h2>
            <T
                en={<>
                    <p>
                        <PageLink slug="ekf_slam"/> marginalizes the previous pose at every step. This correlates all
                        landmarks and makes the covariance dense. If the past poses remain variables, each
                        measurement involves only the few variables it was taken from. The information matrix then has
                        nonzero blocks only where an edge joins two variables, and their number grows linearly with the
                        length of the trajectory. A sparse Cholesky factorization solves such a system efficiently.
                    </p>
                    <p>
                        There is a second advantage. All errors are linearized again at the current estimate in every
                        iteration. The mixture of linearization points that makes EKF-SLAM inconsistent does not arise
                        as long as no variable is marginalized. The price is that the problem grows with the
                        length of the path. Practical systems therefore create nodes only after a minimum motion
                        (<em>keyframes</em>), marginalize old ones, or solve incrementally.
                    </p>
                </>}
                ko={<>
                    <p>
                        <PageLink slug="ekf_slam"/>은 스텝마다 직전 pose를 marginalize한다. 그 결과 모든 landmark가 서로 상관되고 covariance가 dense해진다.
                        과거 pose를 변수로 남겨 두면 측정마다 관련된 변수가 몇 개뿐이다. information matrix에서는 edge가 잇는 두 변수의 블록만 0이 아니고, 그 수는
                        trajectory의 길이에 비례해 늘어난다. 이런 연립방정식은 sparse Cholesky 분해로 효율적으로 풀 수 있다.
                    </p>
                    <p>
                        이점이 하나 더 있다. 반복할 때마다 모든 error를 현재 추정에서 다시 선형화하므로, 변수를 marginalize하지 않는 한 EKF-SLAM을 inconsistent하게 만드는
                        linearization point의 불일치가 생기지 않는다. 대신 경로가 길어질수록 문제가 커진다. 그래서 실제 시스템에서는 일정 거리 이상 움직였을 때만 노드를
                        만들거나(<em>keyframe</em>), 오래된 노드를 marginalize하거나, incremental하게 푼다.
                    </p>
                </>}
            />

            <h2>{t("Contents of This Section", "이 섹션의 구성")}</h2>
            <T
                en={<ul>
                    <li><PageLink slug="spa"/> contains only poses, linked by odometry and loop closures. Its page
                        derives the error of an edge and its Jacobians, the null space of dimension 3 that remains
                        until one pose is fixed, and the way a loop closure distributes the accumulated error.</li>
                    <li><PageLink slug="graphslam"/> adds the landmarks. Its page derives the posterior as a product of
                        factors and the elimination of the landmarks by the Schur complement.</li>
                    <li><PageLink slug="variable_ordering"/> examines the sparse factorization that all these methods
                        share. Its page derives the elimination to a Bayes net and compares elimination orders.</li>
                    <li><PageLink slug="robust_backend"/> deals with wrong loop closures. Its page compares loss
                        functions and consistency checks that reject them.</li>
                    <li><PageLink slug="cartographer"/> combines pose graph optimization with a front end that
                        detects loop closures by scan matching. The next heading describes the search it uses.</li>
                </ul>}
                ko={<ul>
                    <li><PageLink slug="spa"/>에서는 pose만 변수로 두고 odometry와 loop closure로 잇는다. edge의 error와 Jacobian, pose 하나를 고정하기
                        전까지 남는 3차원의 null space, loop closure가 누적된 오차를 나누는 방식을 유도한다.</li>
                    <li><PageLink slug="graphslam"/>에서는 landmark도 변수에 넣는다. posterior를 factor의 곱으로 나타내고, Schur complement로 landmark를
                        소거하는 과정을 유도한다.</li>
                    <li><PageLink slug="variable_ordering"/>에서는 이 방법들이 모두 쓰는 sparse 분해를 살펴본다. 변수를 소거해 Bayes net을 얻는 과정을 유도하고
                        소거 순서를 비교한다.</li>
                    <li><PageLink slug="robust_backend"/>에서는 잘못된 loop closure를 다룬다. 이를 배제하는 loss function과 consistency check를
                        비교한다.</li>
                    <li><PageLink slug="cartographer"/>는 pose graph optimization에, scan matching으로 loop closure를 찾는 front end를 결합한
                        시스템이다. 여기서 쓰는 탐색 방법은 다음 절에서 설명한다.</li>
                </ul>}
            />

            <h2>{t("Loop Closure in Practice", "실제 시스템의 loop closure")}</h2>
            <T
                en={<p>
                    The result is only as good as the edges, and drift is corrected mainly by the edges that recognize a
                    previously visited place. Cartographer (Hess et al., 2016) shows how a complete system produces
                    them. Consecutive scans are accumulated into submaps. To find loop closures, it matches scans
                    against past submaps, using branch-and-bound to search a window of poses without evaluating every
                    candidate. Each accepted match becomes a constraint of the form above. The scan matching of the
                    registration section supplies the edges, and pose graph optimization solves for the poses.
                </p>}
                ko={<p>
                    결과의 품질은 edge의 품질에 달려 있다. drift는 주로 전에 지나간 장소를 알아본 edge가 바로잡는다.
                    Cartographer(Hess et al., 2016)는 실제 시스템에서 이런 edge를 만드는 방법을 보여 준다. 연속된
                    스캔을 submap에 쌓고, loop closure를 찾을 때는 스캔을 과거 submap과 맞춰 본다. 이때
                    branch-and-bound를 써서 모든 후보를 평가하지 않고도 search window 안의 pose를 전부 검토한 것과 같은
                    결과를 얻는다. 받아들인 매칭은 위와 같은 형태의 제약으로 그래프에 추가된다. registration 섹션의
                    scan matching이 edge를 만들고, pose graph optimization이 pose를 구한다.
                </p>}
            />
            <BlockMath math="\max_{\xi \in \mathcal W_c}\ \sum_{k=1}^{K} M_{\text{near}}(T_\xi h_k) \;\le\; \sum_{k=1}^{K}\ \max_{\xi \in \mathcal W_c} M_{\text{near}}(T_\xi h_k)"/>
            <Terms items={[
                ["\\xi", t("new term: a candidate pose of the scan in the search window", "새로 추가된 항. search window 안에 있는 스캔의 후보 pose")],
                ["\\mathcal W_c", t("new term: a subset of candidates, one node of the search tree", "새로 추가된 항. 후보의 부분집합. 탐색 트리의 노드 하나에 해당한다")],
                ["h_k,\\ K", t("new term: the points of the scan and their number", "새로 추가된 항. 스캔의 점들과 그 개수")],
                ["T_\\xi", t("new term: transformation of a scan point by the candidate pose", "새로 추가된 항. 후보 pose로 스캔의 점을 옮기는 변환")],
                ["M_{\\text{near}}", t("new term: probability stored in the submap cell nearest to the point", "새로 추가된 항. 점에서 가장 가까운 submap 셀에 저장된 확률")],
            ]}/>
            <T
                en={<>
                    <p>
                        The inequality holds because each term on the right is at least as large as the corresponding
                        term on the left for every single <InlineMath math="\xi"/>. The right side is an upper bound
                        for all candidates in <InlineMath math="\mathcal W_c"/>. If it is lower than the best score
                        found so far, the whole subset is discarded without evaluation, and the best candidate is
                        never lost. The maxima over square windows of cells are computed once per submap, so
                        evaluating a bound costs as much as evaluating one candidate. The size of the search shows the
                        need for this: with 5 cm steps over ±7 m in both directions and angular steps of 0.095° over
                        ±30°, there are about <InlineMath math="281^2 \cdot 631 \approx 5\cdot10^7"/> candidates.
                    </p>
                    <p>
                        A wrong loop closure is the most damaging error in this method, because the squared error lets a
                        single edge deform the entire trajectory. Practical systems accept a match only above a score
                        threshold and use a robust loss function, such as the Huber loss in Cartographer. The page{" "}
                        <PageLink slug="robust_backend"/> derives the common methods.
                    </p>
                </>}
                ko={<>
                    <p>
                        오른쪽의 각 항은 어떤 <InlineMath math="\xi"/>에 대해서도 왼쪽의 해당 항보다 작지 않으므로 이 부등식이 성립한다. 오른쪽은{" "}
                        <InlineMath math="\mathcal W_c"/>에 속한 모든 후보의 upper bound다. 이 값이 지금까지 찾은 가장 좋은 점수보다 낮으면 부분집합
                        전체를 계산하지 않고 버리며, 이때 최적 후보를 잃는 일은 없다. 정사각형 셀 영역의 최댓값은 submap마다 한 번만 계산해 두므로, bound를 구하는 비용은 후보
                        하나를 평가하는 비용과 같다. 이런 방법이 필요한 이유는 탐색의 크기에서 알 수 있다. 두 방향으로 ±7 m를 5 cm 간격으로, ±30°를 0.095° 간격으로 나누면
                        후보가 약 <InlineMath math="281^2 \cdot 631 \approx 5\cdot10^7"/>개다.
                    </p>
                    <p>
                        이 방법에서 가장 해로운 오류는 잘못된 loop closure다. 제곱 오차를 쓰면 edge 하나가 trajectory 전체를 변형할 수 있다. 실제 시스템에서는 점수가
                        threshold를 넘는 매칭만 받아들이고 robust loss function을 쓴다. Cartographer는 Huber loss를 쓴다. 널리 쓰이는 방법은{" "}
                        <PageLink slug="robust_backend"/> 페이지에서 유도한다.
                    </p>
                </>}
            />

            <h2>{t("References", "References")}</h2>
            <ol>
                <li>
                    G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1109/MITS.2010.939925" target="_blank" rel="noopener noreferrer">
                        <em>A Tutorial on Graph-Based SLAM</em>
                    </a>,
                    IEEE Intelligent Transportation Systems Magazine 2(4):31–43, 2010 — the least-squares formulation
                    and the structure of the linear system.
                </li>
                <li>
                    F. Lu, E. Milios,{" "}
                    <a href="https://doi.org/10.1023/A:1008854305733" target="_blank" rel="noopener noreferrer">
                        <em>Globally Consistent Range Scan Alignment for Environment Mapping</em>
                    </a>,
                    Autonomous Robots 4(4):333–349, 1997 — an early formulation with relative poses between scans.
                </li>
                <li>
                    S. Thrun, M. Montemerlo,{" "}
                    <a href="https://doi.org/10.1177/0278364906065387" target="_blank" rel="noopener noreferrer">
                        <em>The Graph SLAM Algorithm with Applications to Large-Scale Mapping of Urban Structures</em>
                    </a>,
                    International Journal of Robotics Research 25(5–6):403–429, 2006 — elimination of the landmarks.
                </li>
                <li>
                    F. Dellaert, M. Kaess,{" "}
                    <a href="https://doi.org/10.1177/0278364906072768" target="_blank" rel="noopener noreferrer">
                        <em>Square Root SAM: Simultaneous Localization and Mapping via Square Root Information Smoothing</em>
                    </a>,
                    International Journal of Robotics Research 25(12):1181–1203, 2006 — sparse factorization and
                    variable ordering.
                </li>
                <li>
                    R. M. Eustice, H. Singh, J. J. Leonard,{" "}
                    <a href="https://doi.org/10.1109/TRO.2006.886264" target="_blank" rel="noopener noreferrer">
                        <em>Exactly Sparse Delayed-State Filters for View-Based SLAM</em>
                    </a>,
                    IEEE Transactions on Robotics 22(6):1100–1114, 2006 — sparsity of the information matrix when past
                    poses are kept.
                </li>
                <li>
                    K. Konolige, G. Grisetti, R. Kümmerle, W. Burgard, B. Limketkai, R. Vincent,{" "}
                    <a href="https://doi.org/10.1109/IROS.2010.5649043" target="_blank" rel="noopener noreferrer">
                        <em>Efficient Sparse Pose Adjustment for 2D Mapping</em>
                    </a>,
                    Proc. IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS), 22–29, 2010.
                </li>
                <li>
                    W. Hess, D. Kohler, H. Rapp, D. Andor,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2016.7487258" target="_blank" rel="noopener noreferrer">
                        <em>Real-Time Loop Closure in 2D LIDAR SLAM</em>
                    </a>,
                    Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 1271–1278, 2016 — Cartographer.
                </li>
            </ol>

        </>
    )
}

export default GraphBased
