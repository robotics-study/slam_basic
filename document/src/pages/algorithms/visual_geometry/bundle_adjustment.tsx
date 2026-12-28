import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import BundleDemo from "../../../components/panels/visual_geometry/BundleDemo";
import pyBundle from "../../../../../python/slam/visual_geometry/bundle_adjustment.py?raw";
import pyReprojection from "../../../../../python/slam/core/reprojection.py?raw";
import pySolver from "../../../../../python/slam/core/least_squares.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_geometry/bundle_adjustment.hpp?raw";
import cppBundle from "../../../../../cpp/src/visual_geometry/bundle_adjustment.cpp?raw";
import cppReprojection from "../../../../../cpp/src/core/reprojection.cpp?raw";
import cppSolver from "../../../../../cpp/src/core/least_squares.cpp?raw";

const PSEUDOCODE = `function BundleAdjust(poses T_1..T_K, points X_1..X_N, observations z_ij):
    fix T_1 (and one distance if there is a single camera)      # 1
    lambda = lambda_0
    repeat until the step is small:
        U, V, W, b_c, b_p = 0
        for every observation (i, j):                           # 2
            e = z_ij - project(T_i^-1 X_j),  w = rho'(|e|^2 / sigma^2)
            add w J_c'J_c to U_i, w J_p'J_p to V_j, w J_c'J_p to W_ij, and the gradients
        damp the diagonals of U and V by the factor 1 + lambda  # 3
        S = U - sum_j W_j V_j^-1 W_j'                           # 4
        solve S d_c = -(b_c - sum_j W_j V_j^-1 b_j)             # 5
        for every point j: d_j = -V_j^-1 (b_j + W_j' d_c)       # 6
        if the cost decreases: apply the step, decrease lambda  # 7
        else:                  keep the state, increase lambda
    return poses, points`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const BundleAdjustmentPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    <PageLink slug="triangulation"/> computes points from known poses, and{" "}
                    <PageLink slug="perspective_n_point"/> computes a pose from known points. Each treats the output of the
                    other as exact, and the errors accumulate when the two alternate. <strong>Bundle adjustment</strong>{" "}
                    estimates all poses and all points together by minimizing the reprojection error of every observation
                    (Triggs et al. 2000). The name refers to the bundles of rays between each point and the cameras. This page
                    derives the structure of the problem, which makes thousands of points affordable, the freedoms that the
                    images leave open, and the variants used in real time.
                </p>}
                ko={<p>
                    <PageLink slug="triangulation"/>은 아는 pose에서 점을 구하고 <PageLink slug="perspective_n_point"/>은 아는 점에서 pose를 구한다. 둘은 서로의 결과를 정확하다고 보므로, 번갈아
                    쓰면 오차가 쌓인다. <strong>bundle adjustment</strong>는 모든 관측의 reprojection error를 최소화하여 모든 pose와 점을 함께 추정한다(Triggs et al. 2000). 이름의 bundle은 점마다
                    카메라들로 이어지는 광선의 다발을 뜻한다. 이 페이지에서는 점이 수천 개여도 풀 수 있게 하는 문제의 구조와, 영상으로 정해지지 않는 자유도, 실시간에 쓰는 변형을 유도한다.
                </p>}
            />

            <h2>{t("The Reprojection Cost", "Reprojection cost")}</h2>
            <T
                en={<p>
                    <strong>Given</strong> are pixels <InlineMath math="z_{ij}"/> of points <InlineMath math="j"/> in images{" "}
                    <InlineMath math="i"/>, with known correspondences and a calibrated camera. <strong>Sought</strong> are the
                    camera poses <InlineMath math="T_i"/> and the points <InlineMath math="X_j"/>. For independent Gaussian
                    pixel errors, the negative log-likelihood is, up to a constant and a factor of 2,
                </p>}
                ko={<p>
                    <strong>주어진 것</strong>은 영상 <InlineMath math="i"/>에서 본 점 <InlineMath math="j"/>의 픽셀 <InlineMath math="z_{ij}"/>다. correspondence와 카메라의 calibration은 안다고
                    둔다. <strong>구하는 것</strong>은 카메라의 pose <InlineMath math="T_i"/>와 점 <InlineMath math="X_j"/>다. 픽셀 오차가 서로 독립인 Gaussian이면 negative log-likelihood는
                    상수와 계수 2를 제외하고 다음과 같다.
                </p>}
            />
            <BlockMath math="F(T, X) = \sum_{(i,j) \in \mathcal O} \frac{\lVert e_{ij} \rVert^2}{\sigma^2}, \qquad e_{ij} = z_{ij} - \pi\bigl(T_i^{-1} X_j\bigr)"/>
            <Terms items={[
                ["T_i", t("new term: pose of camera i in the world frame", "새로 추가된 항. world frame에서 카메라 i의 pose")],
                ["X_j", t("new term: point j in the world frame", "새로 추가된 항. 점 j의 world 좌표")],
                ["\\mathcal O", t("new term: set of observations, the pairs (i, j) for which camera i sees point j", "새로 추가된 항. 관측의 집합. 카메라 i가 점 j를 본 쌍 (i, j)로 이루어진다")],
                ["z_{ij},\\ e_{ij}", t("new term: measured pixel and its reprojection error", "새로 추가된 항. 측정한 픽셀과 그 reprojection error")],
                ["\\pi", t("new term: projection of a point in the camera frame to a pixel", "새로 추가된 항. 카메라 좌표의 점을 픽셀로 옮기는 projection")],
                ["\\sigma", t("new term: standard deviation of a pixel coordinate", "새로 추가된 항. 픽셀 좌표의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        For a stereo pair the measurement has a third component, the column in the right image. The variables are the
                        same. With one camera moving among <InlineMath math="K"/> positions and <InlineMath math="N"/> points
                        visible in all of them, there are <InlineMath math="2KN"/> equations for{" "}
                        <InlineMath math="6K + 3N - 7"/> determined unknowns, where the 7 is explained below. For two images and
                        five points, both numbers are 20, which is the minimal case of <PageLink slug="epipolar_geometry"/>.
                    </p>
                    <p>
                        The problem is a <PageLink slug="nonlinear_least_squares">nonlinear least-squares problem</PageLink>. Each
                        Levenberg-Marquardt step linearizes the errors and solves for the increments of all poses and points.
                    </p>
                </>}
                ko={<>
                    <p>
                        stereo 카메라에서는 측정에 오른쪽 영상의 열이 셋째 성분으로 더해지고 변수는 그대로다. 카메라 한 대가 <InlineMath math="K"/>곳에서 <InlineMath math="N"/>개의 점을 모두 보았다면
                        식은 <InlineMath math="2KN"/>개이고, 정할 수 있는 미지수는 <InlineMath math="6K + 3N - 7"/>개다. 7의 뜻은 아래에서 설명한다. 영상이 두 장이고 점이 다섯 개면 두 수가 모두
                        20이며, 이것이 <PageLink slug="epipolar_geometry"/>의 최소 표본이다.
                    </p>
                    <p>
                        이 문제는 <PageLink slug="nonlinear_least_squares">nonlinear least-squares 문제</PageLink>다. Levenberg-Marquardt의 한 step에서는 오차를 linearize하고 모든 pose와 점의
                        증분을 구한다.
                    </p>
                </>}
            />

            <h2>{t("Structure of the Normal Equations", "Normal equations의 구조")}</h2>
            <T
                en={<p>
                    Order the variables with the cameras first. An error depends on one camera and one point only, so it
                    contributes to one diagonal block of each kind and to the block that joins them:
                </p>}
                ko={<p>
                    변수를 카메라부터 늘어놓는다. 오차 하나는 카메라 하나와 점 하나에만 의존하므로, 각각의 대각 블록 하나와 둘을 잇는 블록에만 더해진다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \begin{bmatrix} U & W \\ W^\top & V \end{bmatrix} \begin{bmatrix} \delta_c \\ \delta_p \end{bmatrix} = - \begin{bmatrix} b_c \\ b_p \end{bmatrix}, \\[4pt] U_{i} = \sum_{j} A_{ij}^\top A_{ij}, \quad V_{j} = \sum_{i} B_{ij}^\top B_{ij}, \quad W_{ij} = A_{ij}^\top B_{ij} \end{gathered}"/>
            <Terms items={[
                ["\\delta_c,\\ \\delta_p", t("new term: increments of the cameras (6 each) and of the points (3 each)", "새로 추가된 항. 카메라의 증분(각 6개)과 점의 증분(각 3개)")],
                ["A_{ij},\\ B_{ij}", <T en={<>new term: derivatives of <InlineMath math="e_{ij}/\sigma"/> with respect to camera <InlineMath math="i"/> and point <InlineMath math="j"/></>} ko={<>새로 추가된 항. <InlineMath math="e_{ij}/\sigma"/>를 카메라 <InlineMath math="i"/>와 점 <InlineMath math="j"/>로 미분한 것</>}/>],
                ["U,\\ V", <T en={<>new term: block diagonal matrices with <InlineMath math="6 \times 6"/> and <InlineMath math="3 \times 3"/> blocks. The sums run over the observations of that camera or point</>} ko={<>새로 추가된 항. <InlineMath math="6 \times 6"/>, <InlineMath math="3 \times 3"/> 블록으로 된 block diagonal 행렬. 합은 그 카메라나 그 점의 관측에 대한 것이다</>}/>],
                ["W,\\ W_{ij}", t("new term: matrix that joins cameras and points, and its 6 × 3 block, zero if camera i does not see point j", "새로 추가된 항. 카메라와 점을 잇는 행렬과 그 6 × 3 블록. 카메라 i가 점 j를 보지 않으면 블록이 0이다")],
                ["b_c,\\ b_p", t("new term: gradients with respect to the cameras and the points", "새로 추가된 항. 카메라와 점에 대한 gradient")],
            ]}/>
            <T
                en={<p>
                    No error joins two cameras or two points, which is why <InlineMath math="U"/> and <InlineMath math="V"/> are
                    block diagonal. The derivative <InlineMath math="A_{ij}"/> is the one of{" "}
                    <PageLink slug="perspective_n_point"/>, and <InlineMath math="B_{ij}"/> the one of{" "}
                    <PageLink slug="triangulation"/>.
                </p>}
                ko={<p>
                    두 카메라나 두 점을 직접 잇는 오차는 없다. 그래서 <InlineMath math="U"/>와 <InlineMath math="V"/>는 block diagonal이다. 미분 <InlineMath math="A_{ij}"/>는{" "}
                    <PageLink slug="perspective_n_point"/>에서, <InlineMath math="B_{ij}"/>는 <PageLink slug="triangulation"/>에서 구한 것과 같다.
                </p>}
            />

            <h2>{t("The Reduced Camera System", "Reduced camera system")}</h2>
            <T
                en={<p>
                    Usually there are many more points than cameras. Since <InlineMath math="V"/> consists of small separate blocks,
                    the points are eliminated first. What remains is a system for the cameras alone, whose matrix is the Schur
                    complement of <InlineMath math="V"/>. The page on <PageLink slug="graphslam"/> derives the same elimination
                    for landmarks and shows that it marginalizes them. The statement below adds what is specific to
                    bundle adjustment.
                </p>}
                ko={<p>
                    보통 점이 카메라보다 훨씬 많다. <InlineMath math="V"/>는 서로 떨어진 작은 블록으로 이루어지므로 점을 먼저 소거한다. 그러면 카메라만의 system이 남고, 그 행렬은{" "}
                    <InlineMath math="V"/>의 Schur complement다. 같은 방법으로 landmark를 소거하는 과정과 이것이 marginalization이라는 증명은 <PageLink slug="graphslam"/> 페이지에 있다. 아래의
                    정리에는 bundle adjustment에 특유한 내용을 더한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Theorem 1.</strong> Let the matrix of the normal equations be positive definite. Then every{" "}
                    <InlineMath math="V_j"/> is invertible, the matrix <InlineMath math="S"/> below is positive definite, and the
                    solution is
                </p>}
                ko={<p>
                    <strong>정리 1.</strong> normal equations의 행렬이 positive definite라고 하자. 그러면 모든 <InlineMath math="V_j"/>의 역행렬이 있고, 아래의 행렬{" "}
                    <InlineMath math="S"/>는 positive definite이며, 해는 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} S\,\delta_c = -\Bigl( b_c - \sum_j W_{j} V_j^{-1} b_j \Bigr), \qquad \delta_j = -V_j^{-1}\bigl( b_j + W_{j}^\top \delta_c \bigr), \\[4pt] S_{ab} = \mathbf 1_{a=b}\,U_a - \sum_{j\,:\,a \text{ and } b \text{ see } j} W_{aj} V_j^{-1} W_{bj}^\top \end{gathered}"/>
            <Terms items={[
                ["S,\\ S_{ab}", t("new term: matrix of the reduced camera system, and its 6 × 6 block for cameras a and b", "새로 추가된 항. reduced camera system의 행렬과, 카메라 a와 b에 해당하는 6 × 6 블록")],
                ["W_j", <T en={<>new term: column of <InlineMath math="W"/> for point <InlineMath math="j"/>, with the blocks <InlineMath math="W_{ij}"/></>} ko={<>새로 추가된 항. <InlineMath math="W"/>에서 점 <InlineMath math="j"/>에 해당하는 열. 블록 <InlineMath math="W_{ij}"/>로 이루어진다</>}/>],
                ["V_j,\\ b_j", t("new term: 3 × 3 block and gradient of point j", "새로 추가된 항. 점 j의 3 × 3 블록과 gradient")],
                ["U_a", t("new term: 6 × 6 block of camera a", "새로 추가된 항. 카메라 a의 6 × 6 블록")],
                ["b_c", t("gradient of all cameras", "모든 카메라의 gradient")],
                ["\\delta_c", t("increments of the cameras", "카메라의 증분")],
                ["\\delta_j", t("new term: increment of point j", "새로 추가된 항. 점 j의 증분")],
                ["\\mathbf 1_{a=b}", t("new term: 1 if a = b, otherwise 0", "새로 추가된 항. a = b이면 1, 아니면 0")],
            ]}/>
            <T
                en={<p>
                    In particular, <InlineMath math="S_{ab} = 0"/> for two different cameras without a common point. The point
                    increments are computed independently of each other.
                </p>}
                ko={<p>
                    특히 함께 보는 점이 없는 서로 다른 두 카메라에서는 <InlineMath math="S_{ab} = 0"/>이다. 점의 증분은 서로 독립적으로 계산된다.
                </p>}
            />
            <Proof title={t("Proof of Theorem 1", "정리 1의 증명")}>
                <T
                    en={<ol>
                        <li>For a vector <InlineMath math="(0, y)"/> with <InlineMath math="y \neq 0"/>, positive definiteness gives{" "}
                            <InlineMath math="y^\top V y > 0"/>. Hence <InlineMath math="V"/> and each of its blocks{" "}
                            <InlineMath math="V_j"/> is positive definite and invertible.</li>
                        <li>The second block row reads <InlineMath math="W^\top\delta_c + V\delta_p = -b_p"/>. It splits into one
                            equation per point, since <InlineMath math="V"/> is block diagonal, and yields{" "}
                            <InlineMath math="\delta_j"/>.</li>
                        <li>Insert this in the first row <InlineMath math="U\delta_c + W\delta_p = -b_c"/>:</li>
                    </ol>}
                    ko={<ol>
                        <li><InlineMath math="y \neq 0"/>인 벡터 <InlineMath math="(0, y)"/>에 positive definite의 정의를 쓰면 <InlineMath math="y^\top V y > 0"/>이다. 따라서{" "}
                            <InlineMath math="V"/>와 그 블록 <InlineMath math="V_j"/>는 모두 positive definite이고 역행렬이 있다.</li>
                        <li>둘째 블록 행은 <InlineMath math="W^\top\delta_c + V\delta_p = -b_p"/>다. <InlineMath math="V"/>가 block diagonal이므로 점마다 식 하나로 나뉘고, 여기에서{" "}
                            <InlineMath math="\delta_j"/>를 얻는다.</li>
                        <li>이를 첫째 행 <InlineMath math="U\delta_c + W\delta_p = -b_c"/>에 대입한다.</li>
                    </ol>}
                />
                <BlockMath math="\bigl(U - W V^{-1} W^\top\bigr)\,\delta_c = -b_c + W V^{-1} b_p"/>
                <Terms items={[
                    ["U,\\ V,\\ W", t("blocks of the normal equations", "normal equations의 블록")],
                    ["\\delta_c", t("increments of the cameras", "카메라의 증분")],
                    ["b_c,\\ b_p", t("gradients of the cameras and the points", "카메라와 점의 gradient")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The matrix on the left is <InlineMath math="S"/>. Because <InlineMath math="V^{-1}"/> is block diagonal, the
                            block <InlineMath math="(a, b)"/> of <InlineMath math="W V^{-1} W^\top"/> is{" "}
                            <InlineMath math="\sum_j W_{aj}V_j^{-1}W_{bj}^\top"/>, and a summand vanishes unless both cameras see point{" "}
                            <InlineMath math="j"/>.
                        </p>
                        <p>
                            For <InlineMath math="x \neq 0"/> choose <InlineMath math="y = -V^{-1}W^\top x"/>. Then
                        </p>
                    </>}
                    ko={<>
                        <p>
                            좌변의 행렬이 <InlineMath math="S"/>다. <InlineMath math="V^{-1}"/>가 block diagonal이므로 <InlineMath math="W V^{-1} W^\top"/>의 블록{" "}
                            <InlineMath math="(a, b)"/>는 <InlineMath math="\sum_j W_{aj}V_j^{-1}W_{bj}^\top"/>이고, 두 카메라가 모두 점 <InlineMath math="j"/>를 볼 때가 아니면 그 항은 0이다.
                        </p>
                        <p>
                            <InlineMath math="x \neq 0"/>에 대해 <InlineMath math="y = -V^{-1}W^\top x"/>로 고르면 다음과 같다.
                        </p>
                    </>}
                />
                <BlockMath math="0 < \begin{bmatrix} x \\ y \end{bmatrix}^{\!\top} \begin{bmatrix} U & W \\ W^\top & V \end{bmatrix} \begin{bmatrix} x \\ y \end{bmatrix} = x^\top U x + 2x^\top W y + y^\top V y = x^\top S x"/>
                <Terms items={[
                    ["x,\\ y", t("new term: arbitrary camera vector, and the point vector chosen for it", "새로 추가된 항. 임의의 카메라 벡터와, 이에 맞추어 고른 점 벡터")],
                    ["S", <InlineMath math="U - W V^{-1} W^\top"/>],
                    ["U,\\ V,\\ W", t("blocks of the normal equations", "normal equations의 블록")],
                ]}/>
                <T
                    en={<p>
                        Therefore <InlineMath math="S"/> is positive definite, and a Cholesky decomposition of it exists.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        따라서 <InlineMath math="S"/>는 positive definite이고 Cholesky decomposition이 존재한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    <strong>Example.</strong> Let cameras and points lie on a line, and let an observation be the distance{" "}
                    <InlineMath math="z = x - c"/>. Camera 0 is fixed at 0. Point <InlineMath math="x"/> is seen by cameras 0, 1 and
                    2 at 3.0, 2.1 and 0.9, and point <InlineMath math="y"/> by cameras 0 and 1 at 2.0 and 1.0. Then{" "}
                    <InlineMath math="U = \operatorname{diag}(2, 1)"/>, <InlineMath math="V = \operatorname{diag}(3, 2)"/>, and
                    eliminating the points gives
                </p>}
                ko={<p>
                    <strong>예제.</strong> 카메라와 점이 한 직선 위에 있고 관측이 거리 <InlineMath math="z = x - c"/>라고 하자. 카메라 0은 0에 고정한다. 점 <InlineMath math="x"/>는 카메라 0, 1, 2에서
                    3.0, 2.1, 0.9로, 점 <InlineMath math="y"/>는 카메라 0, 1에서 2.0, 1.0으로 관측했다. <InlineMath math="U = \operatorname{diag}(2, 1)"/>,{" "}
                    <InlineMath math="V = \operatorname{diag}(3, 2)"/>이고, 점을 소거하면 다음을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} 2 - \tfrac13 - \tfrac12 & -\tfrac13 \\ -\tfrac13 & 1 - \tfrac13 \end{bmatrix} \begin{bmatrix} c_1 \\ c_2 \end{bmatrix} = \begin{bmatrix} 0.4 \\ 1.1 \end{bmatrix} \;\Rightarrow\; c_1 = 0.95,\; c_2 = 2.125"/>
            <Terms items={[
                ["c_1,\\ c_2", t("new term: positions of cameras 1 and 2", "새로 추가된 항. 카메라 1과 2의 위치")],
                ["-\\tfrac13", t("new term: block between the two cameras, caused by their common point x", "새로 추가된 항. 두 카메라 사이의 블록. 함께 보는 점 x 때문에 생긴다")],
            ]}/>
            <T
                en={<p>
                    Back substitution gives <InlineMath math="x = (6 + c_1 + c_2)/3 = 3.025"/> and{" "}
                    <InlineMath math="y = (3 + c_1)/2 = 1.975"/>. Before the elimination, no equation contained both{" "}
                    <InlineMath math="c_1"/> and <InlineMath math="c_2"/>.
                </p>}
                ko={<p>
                    다시 대입하면 <InlineMath math="x = (6 + c_1 + c_2)/3 = 3.025"/>, <InlineMath math="y = (3 + c_1)/2 = 1.975"/>다. 소거하기 전에는 <InlineMath math="c_1"/>과{" "}
                    <InlineMath math="c_2"/>가 함께 들어 있는 식이 없었다.
                </p>}
            />

            <h2>{t("Gauge Freedom", "Gauge freedom")}</h2>
            <T
                en={<p>
                    <strong>Theorem 2.</strong> For a single moving camera, the cost does not change if all poses and points are
                    transformed by the same similarity transform. If no pose is fixed, the matrix of the normal equations is
                    therefore singular at every state, with a null space of at least seven dimensions.
                </p>}
                ko={<p>
                    <strong>정리 2.</strong> 움직이는 카메라 한 대에서, 모든 pose와 점을 같은 similarity transform으로 옮겨도 cost는 변하지 않는다. 따라서 고정한 pose가 없으면 normal equations의 행렬은
                    어느 상태에서나 singular이고, null space는 적어도 7차원이다.
                </p>}
            />
            <Proof title={t("Proof of Theorem 2", "정리 2의 증명")}>
                <T
                    en={<p>
                        Let <InlineMath math="X_j' = sQX_j + d"/>, <InlineMath math="R_i' = QR_i"/> and{" "}
                        <InlineMath math="c_i' = sQc_i + d"/>. In the camera frame,
                    </p>}
                    ko={<p>
                        <InlineMath math="X_j' = sQX_j + d"/>, <InlineMath math="R_i' = QR_i"/>, <InlineMath math="c_i' = sQc_i + d"/>로 두면 카메라 좌표에서 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="R_i'^{\top}(X_j' - c_i') = R_i^\top Q^\top\, sQ\,(X_j - c_i) = s\,R_i^\top (X_j - c_i), \qquad \pi(s\,Y) = \pi(Y)"/>
                <Terms items={[
                    ["s,\\ Q,\\ d", t("new term: scale, rotation and translation of the similarity transform, 7 parameters", "새로 추가된 항. similarity transform의 scale, 회전, translation. parameter는 7개다")],
                    ["R_i,\\ c_i", t("new term: rotation and center of camera i", "새로 추가된 항. 카메라 i의 회전과 중심")],
                    ["X_j", t("point j", "점 j")],
                    ["Y", t("new term: a point in the camera frame", "새로 추가된 항. 카메라 좌표의 점")],
                    ["\\pi", t("projection, which divides by the depth", "projection. 깊이로 나눈다")],
                ]}/>
                <T
                    en={<p>
                        Every error <InlineMath math="e_{ij}"/> is unchanged. Differentiate along a curve of such transforms that
                        starts at the identity. The derivative of every error is zero, so <InlineMath math="Jg = 0"/> for the
                        corresponding increment <InlineMath math="g"/>, and <InlineMath math="Hg = J^\top J g = 0"/>. The seven
                        parameters give seven linearly independent increments as long as the camera centers and points do not all
                        lie on one line. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        모든 오차 <InlineMath math="e_{ij}"/>가 그대로다. 항등변환에서 출발하는 이런 변환의 곡선을 따라 미분하면 모든 오차의 미분이 0이다. 따라서 해당하는 증분{" "}
                        <InlineMath math="g"/>에 대해 <InlineMath math="Jg = 0"/>이고 <InlineMath math="Hg = J^\top J g = 0"/>이다. 카메라 중심과 점이 모두 한 직선 위에 있지 않으면 parameter 일곱
                        개에서 linearly independent한 증분 일곱 개가 나온다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    With a stereo pair, the known baseline <InlineMath math="b"/> enters the disparity{" "}
                    <InlineMath math="f_x b/z"/>, which changes with the scale, and six freedoms remain. Three remedies are
                    common. One fixes the first pose, and for a single camera also one distance. Another adds a prior. The third
                    leaves the gauge free and relies on the damping of Levenberg-Marquardt, which makes the matrix positive definite.
                    The choice does not change the images that the solution predicts, but it changes the covariance of the
                    variables, which is always relative to the gauge. A trajectory of a monocular system therefore has to be
                    aligned with a scale before it is compared (<PageLink slug="trajectory_evaluation"/>).
                </p>}
                ko={<p>
                    stereo 카메라에서는 알고 있는 baseline <InlineMath math="b"/>가 disparity <InlineMath math="f_x b/z"/>에 들어간다. 이 값은 scale에 따라 달라지므로 자유도는 여섯 개만 남는다. 처리하는
                    방법은 세 가지가 흔히 쓰인다. 첫 pose를 고정하고, 카메라가 한 대면 거리 하나도 고정하는 방법이 있다. prior를 더하기도 한다. 고정하지 않고 Levenberg-Marquardt의 damping에 맡기는 방법도
                    있는데, damping이 행렬을 positive definite로 만든다. 어느 쪽을 골라도 해가 예측하는 영상은 같다. 그러나 변수의 covariance는 언제나 gauge에 대한 상대적인 값이므로 달라진다. 그래서
                    monocular 시스템의 trajectory는 scale까지 맞춘 뒤에 비교한다(<PageLink slug="trajectory_evaluation"/>).
                </p>}
            />

            <h2>{t("Robust Costs", "Robust cost")}</h2>
            <T
                en={<p>
                    The squared error gives a wrong match an influence that grows with its size. A robust loss{" "}
                    <InlineMath math="\rho"/> limits it. With the loss of Huber (1964), the cost and the weight of an observation are
                </p>}
                ko={<p>
                    제곱 오차에서는 틀린 match의 영향이 오차의 크기에 따라 계속 커진다. robust loss <InlineMath math="\rho"/>는 이를 제한한다. Huber(1964)의 loss를 쓰면 cost와 관측의 weight는 다음과 같다.
                </p>}
            />
            <BlockMath math="F_\rho = \sum_{(i,j)} \rho\bigl(\chi_{ij}^2\bigr), \qquad \rho(\chi^2) = \begin{cases} \chi^2 & \chi \le k \\ 2k\chi - k^2 & \chi > k \end{cases}, \qquad w_{ij} = \rho'(\chi_{ij}^2) = \min\!\Bigl(1, \frac{k}{\chi_{ij}}\Bigr)"/>
            <Terms items={[
                ["\\chi_{ij}", <T en={<>new term: length of the error in standard deviations, <InlineMath math="\lVert e_{ij}\rVert/\sigma"/></>} ko={<>새로 추가된 항. 표준편차로 나타낸 오차의 길이 <InlineMath math="\lVert e_{ij}\rVert/\sigma"/></>}/>],
                ["k", t("new term: width beyond which the cost grows linearly", "새로 추가된 항. 이 폭을 넘으면 cost가 선형으로 커진다")],
                ["w_{ij}", t("new term: weight of the observation in the normal equations", "새로 추가된 항. normal equations에서 관측의 weight")],
                ["F_\\rho", t("new term: robust cost", "새로 추가된 항. robust cost")],
            ]}/>
            <T
                en={<p>
                    The gradient of <InlineMath math="F_\rho"/> is that of a weighted least-squares problem with the weights{" "}
                    <InlineMath math="w_{ij}"/>, so each step recomputes the weights and solves the weighted system. The derivation
                    and other losses are on the page of <PageLink slug="robust_backend"/>. The Huber loss is convex in the error,
                    but its influence stays at <InlineMath math="k"/>. Gross errors are therefore removed after the optimization, or
                    before it by <PageLink slug="ransac"/>.
                </p>}
                ko={<p>
                    <InlineMath math="F_\rho"/>의 gradient는 weight가 <InlineMath math="w_{ij}"/>인 weighted least-squares 문제의 gradient와 같다. 그래서 step마다 weight를 다시 계산하고 weighted
                    system을 푼다. 유도와 다른 loss는 <PageLink slug="robust_backend"/> 페이지에 있다. Huber loss는 오차에 대해 convex하지만 그 영향은 <InlineMath math="k"/>에서 더 줄지 않는다. 크게 틀린
                    match는 최적화한 뒤에 버리거나, 그 전에 <PageLink slug="ransac"/>으로 거른다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("camera", "카메라")}</th><th>{t("observations", "관측")}</th>
                    <th>{t("squared error", "제곱 오차")}</th><th>Huber, <InlineMath math="k = 2"/></th>
                </tr></thead>
                <tbody>
                    <tr><td>stereo</td><td>{t("2183 correct", "옳은 것 2183개")}</td><td>1.3 cm</td><td>1.2 cm</td></tr>
                    <tr><td>stereo</td><td>{t("2183 correct, 101 wrong", "옳은 것 2183개, 틀린 것 101개")}</td><td>107 cm</td><td>1.4 cm</td></tr>
                    <tr><td>monocular</td><td>{t("2183 correct", "옳은 것 2183개")}</td><td>1.6 cm</td><td>1.6 cm</td></tr>
                    <tr><td>monocular</td><td>{t("2183 correct, 101 wrong", "옳은 것 2183개, 틀린 것 101개")}</td><td>73 cm</td><td>1.8 cm</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The table gives the RMS position error of 54 cameras in the scenario <code>room03_camera_loop</code>, where a
                    robot drives a little more than one lap around a pillar. The poses start from the odometry, whose error is 13 cm,
                    and the 247 points from stereo depth. The monocular rows are aligned with a similarity transform. With the squared
                    error and wrong matches, the iteration had not converged after 56 and 60 steps, and the result was useless.
                </p>}
                ko={<p>
                    표는 로봇이 기둥 주위를 한 바퀴 조금 넘게 도는 시나리오 <code>room03_camera_loop</code>에서 카메라 54개의 RMS 위치 오차다. pose는 오차가 13 cm인 odometry에서, 점 247개는 stereo
                    깊이에서 시작한다. monocular 행은 similarity transform으로 맞춘 뒤의 값이다. 틀린 match를 제곱 오차로 다루었을 때는 56번과 60번 반복한 뒤에도 수렴하지 않았고, 그 결과는 쓸 수 없었다.
                </p>}
            />

            <h2>{t("Local and Sliding-Window Bundle Adjustment", "Local BA와 sliding-window BA")}</h2>
            <T
                en={<>
                    <p>
                        The number of cameras grows with time, so the full problem cannot be solved for each new frame. Two
                        restrictions keep the size constant.
                    </p>
                    <ul>
                        <li><strong>Local bundle adjustment</strong> optimizes a group of recent or neighboring cameras and the points
                            they see. Other cameras that see these points contribute their observations, but their poses are held
                            fixed (Mur-Artal, Montiel and Tardós 2015). This keeps the local map attached to the rest, and it
                            ignores that the fixed poses have errors. <PageLink slug="visual_odometry"/> chooses the latest keyframes and{" "}
                            <PageLink slug="orb_slam"/> those that share points.</li>
                        <li><strong>Sliding-window bundle adjustment</strong> marginalizes the cameras that leave the window and keeps the
                            resulting Gaussian as a prior. It retains their uncertainty at the price of fill-in and of linearization
                            points that can no longer change (<PageLink slug="sliding_window"/>).</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        카메라의 수는 시간에 따라 늘어나므로 새 frame마다 전체 문제를 풀 수는 없다. 문제의 크기를 일정하게 유지하는 방법은 두 가지다.
                    </p>
                    <ul>
                        <li><strong>local bundle adjustment</strong>는 최근이거나 이웃한 카메라 몇 대와 그 카메라에 보이는 점을 최적화한다. 이 점들을 보는 다른 카메라의 관측도 쓰지만 그 pose는
                            고정한다(Mur-Artal, Montiel과 Tardós 2015). 이렇게 하면 local map이 나머지 지도에 이어져 있다. 대신 고정한 pose의 오차는 무시한다. <PageLink slug="visual_odometry"/>에서는 최근 keyframe을,{" "}
                            <PageLink slug="orb_slam"/>에서는 점을 함께 보는 keyframe을 고른다.</li>
                        <li><strong>sliding-window bundle adjustment</strong>는 window를 벗어나는 카메라를 marginalize하고, 그 결과인 Gaussian을 prior로 남긴다. 불확실성은 보존되지만 fill-in이 생기고,
                            linearization point를 더는 바꿀 수 없다(<PageLink slug="sliding_window"/>).</li>
                    </ul>
                </>}
            />
            <table>
                <thead><tr>
                    <th>{t("free cameras", "움직이는 카메라")}</th><th>{t("RMS position error", "위치의 RMS 오차")}</th>
                    <th>{t("observations per solve", "풀이 한 번의 관측")}</th><th>{t("time per solve", "풀이 한 번의 시간")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>1</td><td>6.3 cm</td><td>217</td><td>43 ms</td></tr>
                    <tr><td>3</td><td>4.0 cm</td><td>316</td><td>92 ms</td></tr>
                    <tr><td>5</td><td>2.7 cm</td><td>389</td><td>140 ms</td></tr>
                    <tr><td>10</td><td>2.4 cm</td><td>543</td><td>281 ms</td></tr>
                    <tr><td>20</td><td>1.3 cm</td><td>795</td><td>531 ms</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Here the cameras of the same scenario arrive one after another, and after each arrival a local bundle adjustment
                    runs over the latest cameras, with correct stereo matches only. The times are means of the Python code and
                    serve for comparison between the rows. The full problem solved once at the end has an error of 1.3 cm as well.
                </p>}
                ko={<p>
                    같은 시나리오의 카메라가 하나씩 들어올 때마다 최근 카메라에 대해 local bundle adjustment를 수행한 결과다. 옳은 stereo match만 썼다. 시간은 Python 구현의 평균이며 행끼리 비교하기 위한
                    값이다. 마지막에 전체 문제를 한 번 풀었을 때의 오차도 1.3 cm다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    Let point <InlineMath math="j"/> be seen by <InlineMath math="n_j"/> cameras. One step costs{" "}
                    <InlineMath math="O(\sum_j n_j)"/> for the assembly, <InlineMath math="O(\sum_j n_j^2)"/> for{" "}
                    <InlineMath math="S"/> and at most <InlineMath math="O(K^3)"/> for its decomposition. A dense decomposition of the
                    whole matrix costs <InlineMath math="O((6K + 3N)^3)"/>. The following measurements solve the normal equations of a
                    stereo camera that moves sideways past the points in steps of 0.4 m.
                </p>}
                ko={<p>
                    점 <InlineMath math="j"/>를 보는 카메라가 <InlineMath math="n_j"/>대라고 하자. 한 step의 계산량은 조립에 <InlineMath math="O(\sum_j n_j)"/>, <InlineMath math="S"/>에{" "}
                    <InlineMath math="O(\sum_j n_j^2)"/>, 그 분해에 많아야 <InlineMath math="O(K^3)"/>이다. 전체 행렬을 dense하게 분해하면 <InlineMath math="O((6K + 3N)^3)"/>이다. 아래는 stereo
                    카메라가 0.4 m씩 옆으로 움직이며 점들을 지나갈 때의 normal equations를 푼 측정이다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("cameras", "카메라")}</th><th>{t("points", "점")}</th><th>{t("unknowns", "미지수")}</th>
                    <th>{t("dense", "dense")}</th><th>{t("points first", "점을 먼저 소거")}</th><th>{t("entries of L", "L의 원소")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>5</td><td>100</td><td>324</td><td>4.7 ms</td><td>0.41 ms</td><td>{t("8,082 of 52,650", "52,650개 중 8,082개")}</td></tr>
                    <tr><td>10</td><td>200</td><td>654</td><td>44 ms</td><td>1.6 ms</td><td>{t("30,657 of 214,185", "214,185개 중 30,657개")}</td></tr>
                    <tr><td>20</td><td>400</td><td>1314</td><td>408 ms</td><td>4.8 ms</td><td>{t("83,511 of 863,955", "863,955개 중 83,511개")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The times are medians of the C++ code of this repository on one core of an Apple M1 Max, for one
                        factorization and solution. The last dense entry is a single run. Eliminating the cameras first gives
                        the correct result as well, but fills nearly the whole factor: 208,461 entries instead of 30,657 for 10
                        cameras.
                    </p>
                    <ul>
                        <li>The result is a local minimum. Poses and points have to start close enough, usually from tracking and
                            triangulation.</li>
                        <li>At the minimum, the inverse of <InlineMath math="S"/> is the covariance of the cameras to first order, and
                            it contains the uncertainty of the points.</li>
                        <li>Points far away or seen with little parallax make the problem ill-conditioned. An inverse depth
                            parametrization behaves better for them (<PageLink slug="triangulation"/>).</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        시간은 이 저장소의 C++ 구현이 Apple M1 Max의 코어 하나에서 분해와 풀이를 한 번 하는 데 걸린 시간의 중앙값이다. dense의 마지막 값은 한 번만 잰 것이다. 카메라를 먼저 소거해도 결과는
                        옳지만 factor가 거의 다 채워진다. 카메라가 10대일 때 원소가 30,657개가 아니라 208,461개가 된다.
                    </p>
                    <ul>
                        <li>결과는 local minimum이다. pose와 점이 충분히 가까운 곳에서 시작해야 하며, 보통 tracking과 triangulation의 결과에서 시작한다.</li>
                        <li>최솟값에서 <InlineMath math="S"/>의 역행렬은 카메라의 1차 covariance이고, 점의 불확실성까지 반영되어 있다.</li>
                        <li>멀리 있거나 parallax가 작은 점은 문제를 ill-conditioned로 만든다. 이런 점에는 inverse depth parametrization이 더 낫다(<PageLink slug="triangulation"/>).</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Without this, the matrix is singular by Theorem 2, up to the damping.</li>
                    <li>The assembly visits each observation once. The matrix is stored in blocks, and only those that occur are
                        allocated.</li>
                    <li>Damping also protects points whose rays are nearly parallel and whose depth is almost undetermined.</li>
                    <li>Every point contributes a block for each pair of cameras that see it. In the implementation this
                        happens inside a block Cholesky decomposition that eliminates the points first.</li>
                    <li><InlineMath math="S"/> has the size of the cameras only. If it is sparse, the order of the cameras matters too
                        (<PageLink slug="variable_ordering"/>).</li>
                    <li>Each point needs one product with a <InlineMath math="3 \times 3"/> matrix.</li>
                    <li>The step is accepted by the robust cost, not by the linearized one.</li>
                </ol>}
                ko={<ol>
                    <li>이 단계가 없으면 정리 2에 따라 행렬이 singular이고, damping에만 의지하게 된다.</li>
                    <li>관측마다 한 번씩만 더한다. 행렬은 블록으로 저장하고, 0이 아닌 블록에만 메모리를 쓴다.</li>
                    <li>광선이 평행에 가까워 깊이가 거의 정해지지 않는 점도 damping이 지나치게 움직이지 않게 막는다.</li>
                    <li>점마다, 그 점을 보는 카메라의 쌍마다 블록 하나를 더한다. 이 저장소의 구현에서는 점을 먼저 소거하는 block Cholesky decomposition 안에서 이 계산이 이루어진다.</li>
                    <li><InlineMath math="S"/>의 크기는 카메라의 수로만 정해진다. sparse하면 카메라의 순서도 중요하다(<PageLink slug="variable_ordering"/>).</li>
                    <li>점마다 <InlineMath math="3 \times 3"/> 행렬을 한 번 곱하면 된다.</li>
                    <li>step을 받아들일지는 linearize한 cost가 아니라 robust cost로 정한다.</li>
                </ol>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The first camera is fixed, and all other poses and the points start with errors of about 12 cm, 3° and 25 cm. The
                    slider moves through the iterations. With a single camera, the shape is recovered but its size is
                    arbitrary, and the number <InlineMath math="s"/> shows the scale that the alignment has to apply. Adding wrong
                    matches spoils the result with the squared error, and the Huber loss limits the damage. The two matrices show
                    the nonzero blocks. With more cameras, <InlineMath math="S"/> becomes sparse, because the first and the last
                    camera no longer share points.
                </p>}
                ko={<p>
                    첫 카메라는 고정하고, 나머지 pose와 점은 각각 약 12 cm와 3°, 25 cm의 오차에서 시작한다. 슬라이더로 iteration을 넘겨 본다. 카메라가 한 대면 모양은 복원되지만 크기는 정해지지 않으며,{" "}
                    <InlineMath math="s"/>가 정렬할 때 곱해야 하는 scale이다. 틀린 match를 섞으면 제곱 오차의 결과가 망가지고, Huber loss에서는 피해가 줄어든다. 두 행렬에는 0이 아닌 블록을 그렸다. 카메라가
                    많아지면 첫 카메라와 마지막 카메라가 함께 보는 점이 없어져 <InlineMath math="S"/>도 sparse해진다.
                </p>}
            />
            <BundleDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>bundle_adjust</code> gives the elimination order with the points first to the shared solver of{" "}
                    <code>core/least_squares</code>, which performs the block Cholesky decomposition.{" "}
                    <code>reduced_system</code> computes <InlineMath math="S"/> explicitly. The tests compare its solution with that of
                    the full system, check the seven gauge directions against the normal equations, and recover a scene
                    without noise.
                </p>}
                ko={<p>
                    <code>bundle_adjust</code>는 점을 앞에 둔 소거 순서를 공용 solver인 <code>core/least_squares</code>에 넘기고, 이 solver가 block Cholesky decomposition을 수행한다.{" "}
                    <code>reduced_system</code>은 <InlineMath math="S"/>를 직접 계산한다. 테스트에서는 그 해를 전체 system의 해와 비교하고, gauge 방향 일곱 개를 normal equations로 확인하며, noise가 없는 장면을
                    복원한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/bundle_adjustment.py", pyBundle),
                    file("python/slam/core/reprojection.py", pyReprojection),
                    file("python/slam/core/least_squares.py", pySolver),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_geometry/bundle_adjustment.hpp", cppHeader),
                    file("cpp/src/visual_geometry/bundle_adjustment.cpp", cppBundle),
                    file("cpp/src/core/reprojection.cpp", cppReprojection),
                    file("cpp/src/core/least_squares.cpp", cppSolver),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    B. Triggs, P. F. McLauchlan, R. I. Hartley, A. W. Fitzgibbon,{" "}
                    <a href="https://doi.org/10.1007/3-540-44480-7_21" target="_blank" rel="noopener noreferrer"><em>Bundle Adjustment —
                    A Modern Synthesis</em></a>, Vision Algorithms: Theory and Practice, LNCS 1883, pp. 298–372, 2000 — structure,
                    gauge freedom and robust costs.
                </li>
                <li>
                    M. I. A. Lourakis, A. A. Argyros,{" "}
                    <a href="https://doi.org/10.1145/1486525.1486527" target="_blank" rel="noopener noreferrer"><em>SBA: A Software
                    Package for Generic Sparse Bundle Adjustment</em></a>, ACM Transactions on Mathematical Software 36(1), 2009 —
                    implementation of the reduced camera system.
                </li>
                <li>
                    P. J. Huber,{" "}
                    <a href="https://doi.org/10.1214/aoms/1177703732" target="_blank" rel="noopener noreferrer"><em>Robust Estimation of a
                    Location Parameter</em></a>, Annals of Mathematical Statistics 35(1):73–101, 1964 — the loss used here.
                </li>
                <li>
                    R. Mur-Artal, J. M. M. Montiel, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2015.2463671" target="_blank" rel="noopener noreferrer"><em>ORB-SLAM: A Versatile
                    and Accurate Monocular SLAM System</em></a>, IEEE Transactions on Robotics 31(5):1147–1163, 2015 — local bundle
                    adjustment with fixed outer cameras.
                </li>
            </ol>
        </>
    )
}

export default BundleAdjustmentPage
