import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import CanvasFigure from "../../components/CanvasFigure";
import {useCanvasColors} from "../../libs/useTheme";

// graph_based 섹션 소개 — 측정을 제약으로 모은다. 정적 피겨: 키프레임 노드들, odometry 체인
// (옅은 실선), loop closure(빨간 파선).

const NODES: Array<[number, number]> = [[24, 86], [58, 50], [96, 34], [140, 40], [172, 66], [150, 96]];
// odometry 체인: 연속 노드 간. 루프: 마지막 → 첫 (노드를 다시 관측).
const ODOM_EDGES: Array<[number, number]> = [[0, 1], [1, 2], [2, 3], [3, 4], [4, 5]];

const GraphFigure = () => {
    const colors = useCanvasColors();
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
                        {/* loop closure — 빨간 파선 */}
                        <Shape listening={false} stroke="#dc2626" opacity={0.9} strokeWidth={1.8}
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
                    {t("pose nodes, odometry edges (faint), one loop closure (red dashed)",
                       "pose 노드들, odometry edge(옅은 것), loop closure 하나(빨간 파선)")}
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
            ]}/>

            <CanvasFigure label={t("The graph: nodes are poses, edges are constraints", "그래프: 노드는 pose, edge는 제약")} tight>
                <GraphFigure/>
            </CanvasFigure>

            <h2>{t("Keeping Past Poses as Variables", "과거 pose를 변수로 남기기")}</h2>
            <T
                en={<p>
                    EKF-SLAM marginalizes out the previous pose at every step. That correlates all the landmarks and
                    makes the covariance dense. If the past poses are kept as variables instead, each constraint touches
                    only two nodes, the information matrix stays sparse, and sparse Cholesky factorization solves the
                    problem efficiently. There are two common forms. A pose graph contains only poses, linked by
                    relative-pose constraints from odometry and scan matching; Sparse Pose Adjustment (Konolige et al.,
                    2010) is an efficient solver for it. Full GraphSLAM (Thrun &amp; Montemerlo, 2006) also includes the
                    landmarks. It eliminates them to solve for the trajectory and then recovers the map.
                </p>}
                ko={<p>
                    EKF-SLAM은 스텝마다 직전 pose를 marginalize한다. 그 결과 모든 landmark가 서로 상관되고 covariance가 dense해진다. 과거 pose를 변수로 남겨 두면 각 제약이 노드 두 개에만 걸리므로 information matrix가 sparse하게 유지되고, sparse Cholesky 분해로 효율적으로 풀 수 있다. 흔히 쓰는 형태는 둘이다. pose graph는
                    pose만 변수로 두고 odometry와 scan matching에서 얻은 relative pose 제약으로 잇는다. Sparse Pose
                    Adjustment(Konolige et al., 2010)는 이 문제를 빠르게 푸는 방법이다. full GraphSLAM(Thrun &amp;
                    Montemerlo, 2006)은 landmark도 변수에 넣는다. landmark를 소거해 trajectory를 먼저 구한 다음 지도를
                    복원한다.
                </p>}
            />

            <h2>{t("Loop Closure in Practice", "실제 시스템의 loop closure")}</h2>
            <T
                en={<p>
                    The result is only as good as the edges, and drift is corrected mainly by the edges that recognize a
                    previously visited place. Cartographer (Hess et al., 2016) shows how a complete system produces
                    them. Consecutive scans are accumulated into submaps. To find loop closures, it matches scans
                    against past submaps, using branch-and-bound to search a window of poses without evaluating every
                    candidate. Each accepted match becomes a constraint of the form above. The scan matching of the
                    registration section supplies the edges, and the optimization on this page solves for the poses.
                </p>}
                ko={<p>
                    결과의 품질은 edge의 품질에 달려 있다. drift는 주로 전에 지나간 장소를 알아본 edge가 바로잡는다.
                    Cartographer(Hess et al., 2016)는 실제 시스템에서 이런 edge를 만드는 방법을 보여 준다. 연속된
                    스캔을 submap에 쌓고, loop closure를 찾을 때는 스캔을 과거 submap과 맞춰 본다. 이때
                    branch-and-bound를 써서 모든 후보를 평가하지 않고도 search window 안의 pose를 전부 검토한 것과 같은
                    결과를 얻는다. 받아들인 매칭은 위와 같은 형태의 제약으로 그래프에 추가된다. registration 섹션의
                    scan matching이 edge를 만들고, 이 페이지의 최적화가 pose를 푼다.
                </p>}
            />
        </>
    )
}

export default GraphBased
