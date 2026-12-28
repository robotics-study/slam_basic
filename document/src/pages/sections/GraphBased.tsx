import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import Proof from "../../components/math/Proof";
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
                ["h(x_i, x_j)", <T en={<>the relative pose predicted from the current variables: <InlineMath math="(R_i^\top(t_j - t_i),\ \theta_j - \theta_i)"/>, with <InlineMath math="t"/> the position and <InlineMath math="R_i"/> the rotation of pose <InlineMath math="i"/></>} ko={<>현재 변수로 예측한 relative pose <InlineMath math="(R_i^\top(t_j - t_i),\ \theta_j - \theta_i)"/>. <InlineMath math="t"/>는 위치, <InlineMath math="R_i"/>는 pose <InlineMath math="i"/>의 회전이다</>}/>],
                ["\\lVert e\\rVert_{\\Omega}^2", <T en={<><InlineMath math="e^\top\Omega\,e"/>, the squared Mahalanobis norm</>} ko={<><InlineMath math="e^\top\Omega\,e"/>. Mahalanobis norm의 제곱이다</>}/>],
            ]}/>

            <Proof title={t("Proposition (this is the maximum a posteriori estimate)", "명제 (이 해는 maximum a posteriori 추정이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If the measurement errors are independent and{" "}
                            <InlineMath math="z_{ij} \sim \mathcal N(h(x_i, x_j), \Omega_{ij}^{-1})"/>, the trajectory
                            with the largest posterior probability under a uniform prior is the minimizer of the sum
                            of squares.
                        </p>
                        <p>
                            <strong>Proof.</strong> By Bayes' theorem and independence, the posterior is proportional
                            to the product of the edge likelihoods. The negative logarithm turns the product into a
                            sum and does not move the maximizer:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 측정 오차가 서로 독립이고{" "}
                            <InlineMath math="z_{ij} \sim \mathcal N(h(x_i, x_j), \Omega_{ij}^{-1})"/>이면, uniform
                            prior에서 posterior가 가장 큰 trajectory는 위 제곱합을 최소로 하는 trajectory다.
                        </p>
                        <p>
                            <strong>증명.</strong> Bayes 정리와 독립성에 따라 posterior는 edge likelihood의 곱에 비례한다. 음의 로그를 취하면 곱이
                            합이 되고, 최댓값을 주는 위치는 그대로다.
                        </p>
                    </>}
                />
                <BlockMath math="-\ln p(x \mid z) = \sum_{(i,j)\in E} \tfrac12\,\bigl(z_{ij} - h(x_i,x_j)\bigr)^{\!\top}\Omega_{ij}\bigl(z_{ij} - h(x_i,x_j)\bigr) + \text{const}"/>
                <Terms items={[
                    ["x,\\ z", t("all pose variables and all edge measurements", "모든 pose 변수와 모든 edge의 관측값")],
                    ["E,\\ \\Omega_{ij}", t("the set of edges and the information matrix (inverse covariance) of an edge", "edge의 집합과 edge의 information matrix(covariance의 역행렬)")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The constant contains the normalizers of the Gaussians, which do not depend on{" "}
                            <InlineMath math="x"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            상수에는 <InlineMath math="x"/>에 의존하지 않는 Gaussian의 정규화 상수가 들어 있다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <CanvasFigure label={t("The graph: nodes are poses, edges are constraints", "그래프: 노드는 pose, edge는 제약")} tight>
                <GraphFigure/>
            </CanvasFigure>

            <h2>{t("Gauss-Newton on a Graph", "그래프에서의 Gauss-Newton")}</h2>
            <T
                en={<>
                    <p>
                        The sum is not quadratic, because <InlineMath math="h"/> contains the rotation of the first
                        pose. Gauss-Newton replaces each error by its linearization at the current estimate, solves
                        the resulting linear least-squares problem, and repeats. Let{" "}
                        <InlineMath math="e_{ij} = z_{ij} - h(x_i, x_j)"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="h"/>에 첫 pose의 회전이 들어 있으므로 이 합은 이차식이 아니다. Gauss-Newton은 각 오차를 현재 추정값에서 선형화하고,
                        그 결과로 나온 선형 least-squares 문제를 풀고, 이를 되풀이한다.{" "}
                        <InlineMath math="e_{ij} = z_{ij} - h(x_i, x_j)"/>라고 쓴다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} e_{ij}(x + \Delta) \approx e_{ij} - A_{ij}\Delta_i - B_{ij}\Delta_j, \\[6pt] H\Delta = -b, \qquad H = \sum_{(i,j)} J_{ij}^\top\Omega_{ij}J_{ij}, \quad b = \sum_{(i,j)} J_{ij}^\top\Omega_{ij}e_{ij} \end{gathered}"/>
            <Terms items={[
                ["e_{ij}", <T en={<>new term: error of an edge, with the angle wrapped to <InlineMath math="[-\pi, \pi)"/></>} ko={<>새로 추가된 항. edge의 오차. 각도는 <InlineMath math="[-\pi, \pi)"/>로 wrap한다</>}/>],
                ["A_{ij},\\ B_{ij}", <T en={<>new term: Jacobians of <InlineMath math="h"/> with respect to <InlineMath math="x_i"/> and <InlineMath math="x_j"/></>} ko={<>새로 추가된 항. <InlineMath math="h"/>를 <InlineMath math="x_i"/>, <InlineMath math="x_j"/>로 미분한 Jacobian</>}/>],
                ["J_{ij}", <T en={<>new term: Jacobian of <InlineMath math="e_{ij}"/> with respect to all variables. It is <InlineMath math="-A_{ij}"/> in the columns of node <InlineMath math="i"/>, <InlineMath math="-B_{ij}"/> in those of node <InlineMath math="j"/>, and zero elsewhere</>} ko={<>새로 추가된 항. <InlineMath math="e_{ij}"/>를 모든 변수로 미분한 Jacobian. 노드 <InlineMath math="i"/>의 열은 <InlineMath math="-A_{ij}"/>, 노드 <InlineMath math="j"/>의 열은 <InlineMath math="-B_{ij}"/>이고 나머지는 0이다</>}/>],
                ["\\Delta,\\ \\Delta_i", <T en={<>new term: the correction of all variables and its part for node <InlineMath math="i"/></>} ko={<>새로 추가된 항. 모든 변수의 보정량과 그중 노드 <InlineMath math="i"/>에 해당하는 부분</>}/>],
                ["H,\\ b", t("new term: the information matrix of the linearized problem and half of the gradient of the cost", "새로 추가된 항. 선형화한 문제의 information matrix, 그리고 cost gradient의 절반")],
            ]}/>
            <T
                en={<>
                    <p>
                        The normal equation comes from setting the gradient of{" "}
                        <InlineMath math="\sum(e + J\Delta)^\top\Omega(e + J\Delta)"/> with respect to{" "}
                        <InlineMath math="\Delta"/> to zero. For planar poses the Jacobians follow by differentiating{" "}
                        <InlineMath math="h"/>. With <InlineMath math="(dx, dy) = t_j - t_i"/>,{" "}
                        <InlineMath math="c = \cos\theta_i"/> and <InlineMath math="s = \sin\theta_i"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        이 normal equation은 <InlineMath math="\sum(e + J\Delta)^\top\Omega(e + J\Delta)"/>를{" "}
                        <InlineMath math="\Delta"/>로 미분해 0으로 둔 것이다. 평면의 pose에서 Jacobian은 <InlineMath math="h"/>를 미분해
                        얻는다. <InlineMath math="(dx, dy) = t_j - t_i"/>, <InlineMath math="c = \cos\theta_i"/>,{" "}
                        <InlineMath math="s = \sin\theta_i"/>라고 하면 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="A_{ij} = \begin{bmatrix} -c & -s & -s\,dx + c\,dy \\ s & -c & -c\,dx - s\,dy \\ 0 & 0 & -1 \end{bmatrix}, \qquad B_{ij} = \begin{bmatrix} c & s & 0 \\ -s & c & 0 \\ 0 & 0 & 1 \end{bmatrix}"/>
            <Terms items={[
                ["A_{ij},\\ B_{ij}", t("Jacobians of the predicted relative pose with respect to the first and the second node", "예측한 relative pose를 첫째, 둘째 노드로 미분한 Jacobian")],
                ["dx,\\ dy", t("difference of the two positions in the world frame", "world frame에서 두 위치의 차")],
                ["c,\\ s", t("cosine and sine of the heading of the first node", "첫째 노드 heading의 cos과 sin")],
            ]}/>
            <T
                en={<>
                    <p>
                        The edges say nothing about where the whole graph lies: moving and rotating all poses together
                        leaves every <InlineMath math="h(x_i, x_j)"/> unchanged. This is called the{" "}
                        <strong>gauge freedom</strong>. It makes <InlineMath math="H"/> singular, with a null space of
                        dimension 3 in the plane. The usual remedy is to fix one pose, normally the first, by deleting
                        its rows and columns, after which <InlineMath math="H"/> is invertible if the graph is
                        connected.
                    </p>
                </>}
                ko={<>
                    <p>
                        edge들은 그래프 전체가 어디에 놓이는지에 대해 아무것도 말해 주지 않는다. 모든 pose를 함께 옮기고 돌려도{" "}
                        <InlineMath math="h(x_i, x_j)"/>는 모두 그대로다. 이를 <strong>gauge freedom</strong>이라고 한다. 이 때문에{" "}
                        <InlineMath math="H"/>는 singular이고, 평면에서 null space는 3차원이다. 보통 pose 하나, 대개 첫 pose를 고정하고 그 행과
                        열을 지운다. 그래프가 연결되어 있으면 남은 <InlineMath math="H"/>는 invertible이다.
                    </p>
                </>}
            />

            <h2>{t("Pose Graphs Solved by Hand", "손으로 푸는 pose graph")}</h2>
            <T
                en={<>
                    <p>
                        <strong>On a line.</strong> Three poses <InlineMath math="x_0 = 0"/> (fixed),{" "}
                        <InlineMath math="x_1"/>, <InlineMath math="x_2"/>. Odometry says{" "}
                        <InlineMath math="z_{01} = 1"/> and <InlineMath math="z_{12} = 1"/>, and a third measurement
                        says <InlineMath math="z_{02} = 2.3"/>. All have <InlineMath math="\Omega = 1"/>. The initial
                        guess from odometry is <InlineMath math="x_1 = 1"/>, <InlineMath math="x_2 = 2"/>, so the
                        errors are <InlineMath math="e = (0, 0, 0.3)"/> and the cost is 0.09. The rows of{" "}
                        <InlineMath math="J"/> are <InlineMath math="(-1, 0)"/>, <InlineMath math="(1, -1)"/> and{" "}
                        <InlineMath math="(0, -1)"/>, which gives
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>직선 위에서.</strong> pose는 <InlineMath math="x_0 = 0"/>(고정), <InlineMath math="x_1"/>,{" "}
                        <InlineMath math="x_2"/> 세 개다. odometry에서 <InlineMath math="z_{01} = 1"/>,{" "}
                        <InlineMath math="z_{12} = 1"/>을, 또 다른 측정에서 <InlineMath math="z_{02} = 2.3"/>을 얻었다.{" "}
                        <InlineMath math="\Omega"/>는 모두 1이다. odometry로 만든 처음 추정은 <InlineMath math="x_1 = 1"/>,{" "}
                        <InlineMath math="x_2 = 2"/>이므로 오차는 <InlineMath math="e = (0, 0, 0.3)"/>, cost는 0.09다.{" "}
                        <InlineMath math="J"/>의 행은 <InlineMath math="(-1, 0)"/>, <InlineMath math="(1, -1)"/>,{" "}
                        <InlineMath math="(0, -1)"/>이고, 여기서 다음을 얻는다.
                    </p>
                </>}
            />
            <BlockMath math="H = \begin{bmatrix} 2 & -1 \\ -1 & 2 \end{bmatrix}, \quad b = \begin{bmatrix} 0 \\ -0.3 \end{bmatrix}, \quad \Delta = -H^{-1}b = \frac13\begin{bmatrix} 2 & 1 \\ 1 & 2 \end{bmatrix}\begin{bmatrix} 0 \\ 0.3 \end{bmatrix} = \begin{bmatrix} 0.1 \\ 0.2 \end{bmatrix}"/>
            <Terms items={[
                ["H,\\ b", <T en={<><InlineMath math="J^\top J"/> and <InlineMath math="J^\top e"/>, summed over the three edges</>} ko={<>세 edge에 대해 더한 <InlineMath math="J^\top J"/>와 <InlineMath math="J^\top e"/></>}/>],
                ["\\Delta", <T en={<>correction of <InlineMath math="x_1"/> and <InlineMath math="x_2"/></>} ko={<><InlineMath math="x_1"/>과 <InlineMath math="x_2"/>의 보정량</>}/>],
                ["H^{-1}", <T en={<>also the covariance of the estimate: <InlineMath math="2/3"/> for each pose</>} ko={<>추정값의 covariance이기도 하다. 두 pose의 분산은 각각 <InlineMath math="2/3"/>이다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The solution is <InlineMath math="x_1 = 1.1"/>, <InlineMath math="x_2 = 2.2"/>. The
                        contradiction of 0.3 is shared equally among the three edges, whose errors are now{" "}
                        <InlineMath math="-0.1"/>, <InlineMath math="-0.1"/> and <InlineMath math="0.1"/>, and the
                        cost is 0.03. The errors are linear in <InlineMath math="x"/>, so one iteration is exact. If
                        the third edge is trusted four times as much (<InlineMath math="\Omega_{02} = 4"/>), the
                        solution becomes <InlineMath math="x_1 = 1.133"/>, <InlineMath math="x_2 = 2.267"/>: its error
                        drops to 0.033, and the two odometry edges absorb 0.133 each.
                    </p>
                    <p>
                        <strong>In the plane.</strong> Four poses are the corners of a unit square, driven
                        counterclockwise. The three odometry edges measure <InlineMath math="(1, 0, 100°)"/> although
                        the true turn is 90°, and a loop closure from the last pose to the first measures{" "}
                        <InlineMath math="(1, 0, 90°)"/> correctly. All edges have{" "}
                        <InlineMath math="\Omega = \mathrm{diag}(100, 100, 400)"/>. The first pose is fixed, and the
                        initial guess comes from composing the odometry.
                    </p>
                </>}
                ko={<>
                    <p>
                        해는 <InlineMath math="x_1 = 1.1"/>, <InlineMath math="x_2 = 2.2"/>다. 0.3만큼의 모순을 세 edge가 똑같이 나누어
                        갖는다. 오차는 <InlineMath math="-0.1"/>, <InlineMath math="-0.1"/>, <InlineMath math="0.1"/>이 되고
                        cost는 0.03이다. 오차가 <InlineMath math="x"/>에 대해 선형이므로 한 번의 반복으로 정확한 해에 이른다. 셋째 edge를 네 배 더
                        신뢰하면(<InlineMath math="\Omega_{02} = 4"/>) 해는 <InlineMath math="x_1 = 1.133"/>,{" "}
                        <InlineMath math="x_2 = 2.267"/>이 된다. 이 edge의 오차는 0.033으로 줄고, odometry edge 두 개가 0.133씩 떠안는다.
                    </p>
                    <p>
                        <strong>평면에서.</strong> 네 pose는 단위 정사각형의 꼭짓점이고 반시계 방향으로 돈다. 실제 회전은 90°인데 odometry edge 세 개는{" "}
                        <InlineMath math="(1, 0, 100°)"/>로 측정했다. 마지막 pose에서 첫 pose로 가는 loop closure는{" "}
                        <InlineMath math="(1, 0, 90°)"/>로 정확하다. 모든 edge에서{" "}
                        <InlineMath math="\Omega = \mathrm{diag}(100, 100, 400)"/>이다. 첫 pose를 고정하고, odometry를 합성한 값에서
                        시작한다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("iteration", "반복")}</th>
                    <th>cost</th>
                    <th>{t("largest correction", "가장 큰 보정량")}</th>
                    <th>{t("largest position error (m)", "가장 큰 위치 오차(m)")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>0</td>
                    <td>129.596</td>
                    <td>0.397</td>
                    <td>0.375</td>
                </tr>
                <tr>
                    <td>1</td>
                    <td>29.620</td>
                    <td>0.0987</td>
                    <td>0.222</td>
                </tr>
                <tr>
                    <td>2</td>
                    <td>27.759</td>
                    <td>0.00034</td>
                    <td>0.108</td>
                </tr>
                <tr>
                    <td>3</td>
                    <td>27.759</td>
                    <td>0.000007</td>
                    <td>0.108</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Each row gives the state before the correction of that row is applied. The measured turns add
                        up to <InlineMath math="3\cdot100° + 90° = 390°"/> instead of 360°, and the solution
                        distributes the excess of 30° almost evenly over the four edges: the headings converge to
                        92.5°, 184.7° and 277.2°. The cost does not reach zero, because the edges contradict each
                        other. The remaining position error of 0.108 m shows a limit of the method. The optimizer
                        cannot know that the loop closure was right and the odometry wrong, except through the
                        weights.
                    </p>
                </>}
                ko={<>
                    <p>
                        각 행은 그 행의 보정량을 적용하기 전의 상태다. 측정한 회전의 합은 360°가 아니라{" "}
                        <InlineMath math="3\cdot100° + 90° = 390°"/>이고, 해는 남는 30°를 네 edge에 거의 고르게 나눈다. heading은 92.5°,
                        184.7°, 277.2°로 수렴한다. edge끼리 모순되므로 cost는 0이 되지 않는다. 남은 위치 오차 0.108 m에서 이 방법의 한계를 볼 수 있다. loop
                        closure가 맞고 odometry가 틀렸다는 사실을 최적화는 가중치를 통해서만 알 수 있다.
                    </p>
                </>}
            />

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

            <T
                en={<>
                    <p>
                        The sparsity can be read off the sum that defines <InlineMath math="H"/>. The term of edge{" "}
                        <InlineMath math="(i, j)"/> has nonzero blocks only at <InlineMath math="(i,i)"/>,{" "}
                        <InlineMath math="(i,j)"/>, <InlineMath math="(j,i)"/> and <InlineMath math="(j,j)"/>. A block{" "}
                        <InlineMath math="H_{ij}"/> with <InlineMath math="i \ne j"/> is therefore nonzero only if an
                        edge joins the two nodes. In the square above, the blocks <InlineMath math="(0,2)"/> and{" "}
                        <InlineMath math="(1,3)"/> are zero. A trajectory of <InlineMath math="n"/> poses with{" "}
                        <InlineMath math="l"/> loop closures has <InlineMath math="n"/> diagonal blocks and{" "}
                        <InlineMath math="n - 1 + l"/> block pairs off the diagonal, which is linear in the length and
                        not quadratic. For a chain without loops the Cholesky factorization costs{" "}
                        <InlineMath math="O(n)"/>. Loop closures cause additional nonzeros in the factor, the{" "}
                        <em>fill-in</em>, whose amount depends on the order in which the variables are eliminated.
                    </p>
                    <p>
                        Eliminating a variable is the same operation as marginalizing it in a filter. Split the
                        variables into a part <InlineMath math="a"/> to be removed and a part <InlineMath math="b"/>{" "}
                        to be kept:
                    </p>
                </>}
                ko={<>
                    <p>
                        sparsity는 <InlineMath math="H"/>를 정의하는 합에서 바로 읽을 수 있다. edge <InlineMath math="(i, j)"/>의 항은{" "}
                        <InlineMath math="(i,i)"/>, <InlineMath math="(i,j)"/>, <InlineMath math="(j,i)"/>,{" "}
                        <InlineMath math="(j,j)"/> 블록에서만 0이 아니다. 따라서 <InlineMath math="i \ne j"/>인 블록{" "}
                        <InlineMath math="H_{ij}"/>는 두 노드를 잇는 edge가 있을 때만 0이 아니다. 위의 정사각형에서는{" "}
                        <InlineMath math="(0,2)"/>와 <InlineMath math="(1,3)"/> 블록이 0이다. pose가{" "}
                        <InlineMath math="n"/>개이고 loop closure가 <InlineMath math="l"/>개인 trajectory에는 diagonal 블록{" "}
                        <InlineMath math="n"/>개와 off-diagonal 블록 쌍 <InlineMath math="n - 1 + l"/>개가 있다. 길이의 제곱이 아니라
                        길이에 비례하는 수다. loop가 없는 chain에서 Cholesky 분해의 비용은 <InlineMath math="O(n)"/>이다. loop closure가 있으면
                        분해한 행렬에 0이 아닌 원소가 추가로 생기는데, 이를 <em>fill-in</em>이라고 한다. 그 양은 변수를 소거하는 순서에 따라 달라진다.
                    </p>
                    <p>
                        변수를 소거하는 것은 필터에서 변수를 marginalize하는 것과 같은 연산이다. 변수를 없앨 부분 <InlineMath math="a"/>와 남길 부분{" "}
                        <InlineMath math="b"/>로 나눈다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{bmatrix} H_{aa} & H_{ab} \\ H_{ba} & H_{bb} \end{bmatrix}\begin{bmatrix} \Delta_a \\ \Delta_b \end{bmatrix} = -\begin{bmatrix} b_a \\ b_b \end{bmatrix} \;\Longrightarrow\; \bigl(H_{bb} - H_{ba}H_{aa}^{-1}H_{ab}\bigr)\Delta_b = -\bigl(b_b - H_{ba}H_{aa}^{-1}b_a\bigr)"/>
            <Terms items={[
                ["\\Delta_a,\\ \\Delta_b", t("new term: corrections of the removed and of the kept variables", "새로 추가된 항. 없앤 변수와 남긴 변수의 보정량")],
                ["H_{aa},\\ H_{ab},\\ H_{ba},\\ H_{bb}", <T en={<>new term: blocks of <InlineMath math="H"/> belonging to the two groups</>} ko={<>새로 추가된 항. 두 묶음에 해당하는 <InlineMath math="H"/>의 블록</>}/>],
                ["b_a,\\ b_b", t("new term: the matching parts of the right-hand side", "새로 추가된 항. 우변에서 각 묶음에 해당하는 부분")],
                ["H_{bb} - H_{ba}H_{aa}^{-1}H_{ab}", <T en={<>new term: the Schur complement: the information matrix of <InlineMath math="b"/> after <InlineMath math="a"/> has been marginalized out</>} ko={<>새로 추가된 항. Schur complement. <InlineMath math="a"/>를 marginalize한 뒤 <InlineMath math="b"/>의 information matrix다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The first row gives <InlineMath math="\Delta_a = -H_{aa}^{-1}(b_a + H_{ab}\Delta_b)"/>, and
                        inserting it in the second gives the reduced system. The subtracted term is nonzero for every
                        pair of variables in <InlineMath math="b"/> that were both connected to{" "}
                        <InlineMath math="a"/>. Removing a pose therefore connects everything that was seen from it.
                        In the one-dimensional example of the EKF-SLAM page, the information matrix over{" "}
                        <InlineMath math="(x, l_1, l_2)"/> is on the left below. The two landmarks have no direct
                        link, and marginalizing the pose creates one:
                    </p>
                </>}
                ko={<>
                    <p>
                        첫 행에서 <InlineMath math="\Delta_a = -H_{aa}^{-1}(b_a + H_{ab}\Delta_b)"/>를 얻어 둘째 행에 대입하면 축소된 식이
                        나온다. 빼는 항은 <InlineMath math="a"/>에 함께 연결되어 있던 <InlineMath math="b"/>의 모든 변수 쌍에서 0이 아니다. 그래서
                        pose 하나를 없애면 그 pose에서 본 것들이 모두 서로 연결된다. EKF-SLAM 페이지의 1차원 예제에서{" "}
                        <InlineMath math="(x, l_1, l_2)"/>의 information matrix는 아래 왼쪽과 같다. 두 landmark 사이에는 직접 연결이 없는데,
                        pose를 marginalize하면 연결이 생긴다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{bmatrix} 3 & -1 & -1 \\ -1 & 2 & 0 \\ -1 & 0 & 2 \end{bmatrix} \;\xrightarrow{\ \text{marginalize } x\ }\; \begin{bmatrix} 2 & 0 \\ 0 & 2 \end{bmatrix} - \frac13\begin{bmatrix} 1 & 1 \\ 1 & 1 \end{bmatrix} = \begin{bmatrix} 5/3 & -1/3 \\ -1/3 & 5/3 \end{bmatrix}"/>
            <Terms items={[
                ["x", t("the robot position, first row and column on the left", "로봇의 위치. 왼쪽 행렬의 첫 행과 열이다")],
                ["l_1,\\ l_2", t("the two landmarks, the remaining rows and columns", "두 landmark. 나머지 행과 열이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        In full GraphSLAM the elimination goes the other way. Landmarks are never connected to each
                        other directly, so their block <InlineMath math="H_{aa}"/> is block-diagonal and is inverted
                        landmark by landmark. The reduced system contains only poses.
                    </p>
                    <p>
                        Keeping the past has a second advantage. All errors are linearized again at the current
                        estimate in every iteration, so the mixture of linearization points that makes EKF-SLAM
                        inconsistent does not arise as long as nothing is marginalized. The cost is that the problem
                        grows with the length of the path. Practical systems create nodes only after a minimum motion
                        (<em>keyframes</em>), marginalize or drop old ones, or solve incrementally.
                    </p>
                </>}
                ko={<>
                    <p>
                        full GraphSLAM에서는 반대로 landmark를 소거한다. landmark끼리는 직접 연결되지 않으므로 해당 블록{" "}
                        <InlineMath math="H_{aa}"/>가 block-diagonal이고, landmark마다 따로 역행렬을 구하면 된다. 축소된 식에는 pose만 남는다.
                    </p>
                    <p>
                        과거를 남겨 두면 이점이 하나 더 있다. 반복할 때마다 모든 오차를 현재 추정값에서 다시 선형화하므로, 아무것도 marginalize하지 않는 한 EKF-SLAM을
                        inconsistent하게 만드는 linearization point의 불일치가 생기지 않는다. 대신 경로가 길어질수록 문제가 커진다. 실제 시스템에서는 일정 거리 이상
                        움직였을 때만 노드를 만들거나(<em>keyframe</em>), 오래된 노드를 marginalize하거나 버리거나, 점진적으로 푼다.
                    </p>
                </>}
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
                        A false loop closure is the most damaging error in this method, because the quadratic cost
                        lets one wrong edge bend the entire trajectory. In the example on the line, an erroneous{" "}
                        <InlineMath math="z_{02} = 5"/> would move <InlineMath math="x_2"/> from 2 to 4. Three
                        precautions are common. A match is accepted only above a score threshold. A robust loss such
                        as the Huber loss, which Cartographer uses for this reason, grows linearly for large errors
                        and limits their pull. And after optimization, edges with a large remaining error are examined
                        and removed.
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
                        이 방법에서 가장 해로운 오류는 잘못된 loop closure다. cost가 이차식이므로 틀린 edge 하나가 trajectory 전체를 휘게 만든다. 직선 위의
                        예제에서 <InlineMath math="z_{02}"/>가 5로 잘못 들어오면 <InlineMath math="x_2"/>가 2에서 4로 옮겨 간다. 흔히 세 가지로
                        대비한다. 점수가 threshold를 넘는 매칭만 받아들인다. Huber loss 같은 robust loss를 쓴다. 큰 오차에서 선형으로 커지므로 영향이 제한되며,
                        Cartographer도 이 목적으로 쓴다. 최적화가 끝난 뒤 오차가 크게 남은 edge를 살펴보고 제거한다.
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
