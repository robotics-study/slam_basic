import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import EpipolarDemo from "../../../components/panels/visual_geometry/EpipolarDemo";
import pyEpipolar from "../../../../../python/slam/visual_geometry/epipolar_geometry.py?raw";
import pyDlt from "../../../../../python/slam/visual_geometry/dlt.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_geometry/epipolar_geometry.hpp?raw";
import cppEpipolar from "../../../../../cpp/src/visual_geometry/epipolar_geometry.cpp?raw";

const PSEUDOCODE = `function RelativePose(p, q, tau):
    C = RANSAC over samples of 8 pairs:           # 1
        E = EightPoint(p_S, q_S)
        inlier if |Sampson(E, p_i, q_i)| <= tau
    E = EightPoint(p_C, q_C)                      # 2
    (R, t) = the pose of Decompose(E) with the
        most points of C in front of both cameras # 3
    repeat until C is stable:
        minimize over R, |t| = 1                  # 4
            sum_C Sampson([t]x R, p_i, q_i)^2
        C = {i : |Sampson([t]x R, p_i, q_i)| <= tau}
    return R, t, C

function EightPoint(p, q):
    p = T p,  q = T' q                            # normalize
    A = rows (u x, u y, u, v x, v y, v, x, y, 1)
    F = null vector of A
    F = F with its smallest singular value 0
    F = T'^T F T                                  # undo
    return F with singular values (1, 1, 0)`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const EpipolarGeometryPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Two images of the same scene determine how the camera moved between them, except for the length of the
                    motion. This page derives the constraint that a matched pair of points satisfies, estimates the
                    essential matrix from eight or more pairs, and extracts the relative pose from it. The last sections
                    treat the motions and scenes for which the method fails. The pairs come from the methods on the page{" "}
                    <PageLink slug="feature_matching"/>, and the page <PageLink slug="appearance_based"/> uses the
                    constraint to verify loop closures.
                </p>}
                ko={<p>
                    같은 장면을 찍은 영상 두 장이 있으면 그 사이에 카메라가 어떻게 움직였는지 알 수 있다. 다만 이동한 거리는 알 수 없다. 이 페이지에서는 matching한 점의 쌍이 만족하는
                    constraint를 유도하고, 여덟 쌍 이상에서 essential matrix를 추정해 relative pose를 구한다. 뒷부분에서는 이 방법을 쓸 수 없는 움직임과 장면을 다룬다.
                    점의 쌍은 <PageLink slug="feature_matching"/> 페이지의 방법으로 구한다. <PageLink slug="appearance_based"/> 페이지에서는 이 constraint로 loop
                    closure를 확인한다.
                </p>}
            />

            <h2>{t("The Epipolar Constraint", "Epipolar constraint")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="(R, t)"/> take coordinates of the first camera to the second,{" "}
                    <InlineMath math="X_2 = R X_1 + t"/>. The point has the normalized images <InlineMath math="p"/> and{" "}
                    <InlineMath math="q"/>, written as <InlineMath math="(x, y, 1)"/>, and the depths{" "}
                    <InlineMath math="\lambda_1"/> and <InlineMath math="\lambda_2"/>. The depths are unknown, and the
                    following steps eliminate them:
                </p>}
                ko={<p>
                    <InlineMath math="(R, t)"/>는 첫 카메라의 좌표를 둘째 카메라의 좌표로 옮긴다. 곧 <InlineMath math="X_2 = R X_1 + t"/>다. 점의 normalized image
                    point를 <InlineMath math="(x, y, 1)"/> 꼴의 <InlineMath math="p"/>와 <InlineMath math="q"/>, 깊이를{" "}
                    <InlineMath math="\lambda_1"/>과 <InlineMath math="\lambda_2"/>라고 하자. 깊이는 알 수 없으므로 다음과 같이 소거한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \lambda_2\, q &= \lambda_1 R p + t \\ \lambda_2\, [t]_\times q &= \lambda_1 [t]_\times R p && \text{(cross product with } t\text{)} \\ 0 &= \lambda_1\, q^\top [t]_\times R p && \text{(inner product with } q\text{)} \\ q^\top E\, p &= 0, \qquad E = [t]_\times R \end{aligned}"/>
            <Terms items={[
                ["p,\\ q", t("normalized images of the point in the first and second camera", "첫 카메라와 둘째 카메라에서 그 점의 normalized image point")],
                ["\\lambda_1,\\ \\lambda_2", t("depths of the point in the two cameras", "두 카메라에서 그 점의 깊이")],
                ["R,\\ t", t("rotation and translation from the first to the second camera frame", "첫 카메라 좌표계에서 둘째 카메라 좌표계로 가는 회전과 translation")],
                ["[t]_\\times", t("skew-symmetric matrix with [t]× v = t × v", "[t]× v = t × v인 skew-symmetric matrix")],
                ["E", t("essential matrix", "essential matrix")],
            ]}/>
            <T
                en={<>
                    <p>
                        The second line uses <InlineMath math="t \times t = 0"/>, and the third uses that{" "}
                        <InlineMath math="t \times q"/> is orthogonal to <InlineMath math="q"/>. The last line is the{" "}
                        <strong>epipolar constraint</strong> (Longuet-Higgins 1981). Geometrically, the two camera centers
                        and the point lie in one plane, the epipolar plane. For a given <InlineMath math="p"/>, the vector{" "}
                        <InlineMath math="l = Ep"/> holds the coefficients of a line in the second image. The match of{" "}
                        <InlineMath math="p"/> lies on this <strong>epipolar line</strong>, and its position on the line
                        depends on the depth. All epipolar lines pass through the <strong>epipole</strong>, the image of the
                        other camera center.
                    </p>
                    <p>
                        <strong>Example.</strong> The second camera is 1 m to the right of the first, without rotation, so{" "}
                        <InlineMath math="t = (-1, 0, 0)"/>. For <InlineMath math="p = (0.2, 0.1, 1)"/>,
                    </p>
                </>}
                ko={<>
                    <p>
                        둘째 줄에서는 <InlineMath math="t \times t = 0"/>을, 셋째 줄에서는 <InlineMath math="t \times q"/>가{" "}
                        <InlineMath math="q"/>와 직교한다는 것을 썼다. 마지막 줄이 <strong>epipolar constraint</strong>다(Longuet-Higgins 1981). 기하학적으로는 두
                        카메라의 중심과 그 점이 한 평면, 곧 epipolar plane 위에 있다는 뜻이다. <InlineMath math="p"/>가 주어지면 벡터{" "}
                        <InlineMath math="l = Ep"/>는 둘째 영상에 있는 직선의 계수다. <InlineMath math="p"/>의 matching은 이 직선, 곧{" "}
                        <strong>epipolar line</strong> 위에 있으며 직선 위의 위치는 깊이에 따라 달라진다. 모든 epipolar line은 상대 카메라 중심의 상인{" "}
                        <strong>epipole</strong>을 지난다.
                    </p>
                    <p>
                        <strong>예제.</strong> 둘째 카메라가 회전 없이 첫 카메라의 오른쪽 1 m에 있으면 <InlineMath math="t = (-1, 0, 0)"/>이다.{" "}
                        <InlineMath math="p = (0.2, 0.1, 1)"/>에 대해 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="E = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & 1 \\ 0 & -1 & 0 \end{bmatrix}, \qquad l = E p = \begin{bmatrix} 0 \\ 1 \\ -0.1 \end{bmatrix} \quad\Rightarrow\quad y = 0.1"/>
            <Terms items={[
                ["E", t("essential matrix of the sideways motion", "옆으로 움직였을 때의 essential matrix")],
                ["p", t("point in the first image", "첫 영상의 점")],
                ["l", t("epipolar line in the second image, here horizontal", "둘째 영상의 epipolar line. 여기서는 수평선이다")],
            ]}/>
            <T
                en={<p>
                    At the depth 2 m the point appears at <InlineMath math="(-0.3, 0.1)"/> in the second image, and at 4 m
                    at <InlineMath math="(-0.05, 0.1)"/>. Both are on the line. With pixels{" "}
                    <InlineMath math="m = Kp"/> instead of normalized points the constraint is{" "}
                    <InlineMath math="m_2^\top F m_1 = 0"/> with the <strong>fundamental matrix</strong>{" "}
                    <InlineMath math="F = K^{-\top} E K^{-1}"/>. It has the same form and needs no calibration.
                </p>}
                ko={<p>
                    이 점은 깊이가 2 m이면 둘째 영상의 <InlineMath math="(-0.3, 0.1)"/>에, 4 m이면 <InlineMath math="(-0.05, 0.1)"/>에 맺힌다. 두 위치 모두 이 직선
                    위에 있다. normalized image point 대신 픽셀 <InlineMath math="m = Kp"/>를 쓰면 constraint는{" "}
                    <InlineMath math="m_2^\top F m_1 = 0"/>이 되고, <InlineMath math="F = K^{-\top} E K^{-1}"/>을{" "}
                    <strong>fundamental matrix</strong>라고 한다. 식의 꼴이 같고 calibration이 필요 없다.
                </p>}
            />

            <h2>{t("The Eight-Point Algorithm", "Eight-point algorithm")}</h2>
            <T
                en={<p>
                    The constraint is linear in the entries of <InlineMath math="E"/>. With{" "}
                    <InlineMath math="p = (x, y, 1)"/> and <InlineMath math="q = (u, v, 1)"/>, each pair gives one row:
                </p>}
                ko={<p>
                    이 constraint는 <InlineMath math="E"/>의 원소에 대해 linear다. <InlineMath math="p = (x, y, 1)"/>,{" "}
                    <InlineMath math="q = (u, v, 1)"/>이면 한 쌍이 행 하나를 준다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} ux & uy & u & vx & vy & v & x & y & 1 \end{bmatrix} e = 0, \qquad \min_{\lVert e \rVert = 1} \lVert A e \rVert"/>
            <Terms items={[
                ["x,\\ y;\\ u,\\ v", t("coordinates of the point in the first and in the second image", "첫 영상과 둘째 영상에서 점의 좌표")],
                ["e", t("new term: the nine entries of the matrix, row by row", "새로 추가된 항. 행렬의 원소 아홉 개를 행 순서로 늘어놓은 벡터")],
                ["A", t("new term: the rows of all pairs", "새로 추가된 항. 모든 쌍의 행을 쌓은 행렬")],
            ]}/>
            <T
                en={<>
                    <p>
                        Nine entries up to a factor leave eight unknowns, so eight pairs in general position determine the
                        matrix. The minimizer is the last right singular vector of <InlineMath math="A"/> (see{" "}
                        <PageLink slug="camera_model"/>). With noise, the result is not exactly an essential matrix. Its
                        singular values must satisfy a condition:
                    </p>
                </>}
                ko={<>
                    <p>
                        원소 아홉 개에서 공통 배수를 빼면 미지수가 여덟 개이므로, 일반적인 위치에 있는 여덟 쌍으로 행렬이 정해진다. 최소가 되는 벡터는{" "}
                        <InlineMath math="A"/>의 마지막 right singular vector다(<PageLink slug="camera_model"/> 참고). noise가 있으면 이 결과는 정확한 essential
                        matrix가 아니다. essential matrix의 singular value는 다음 조건을 만족해야 한다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (singular values of an essential matrix)", "명제 (essential matrix의 singular value)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> For <InlineMath math="\lVert t \rVert = 1"/> the matrix{" "}
                        <InlineMath math="E = [t]_\times R"/> has the singular values (1, 1, 0). <strong>Proof.</strong>{" "}
                        <InlineMath math="E E^\top = [t]_\times R R^\top [t]_\times^\top = -[t]_\times^2 = I - t t^\top"/>. This
                        is the projection onto the plane orthogonal to <InlineMath math="t"/>. Its eigenvalues are 1, 1 and
                        0, and the singular values of <InlineMath math="E"/> are their square roots. The left singular
                        vector for 0 is <InlineMath math="t"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> <InlineMath math="\lVert t \rVert = 1"/>이면 <InlineMath math="E = [t]_\times R"/>의 singular
                        value는 (1, 1, 0)이다. <strong>증명.</strong>{" "}
                        <InlineMath math="E E^\top = [t]_\times R R^\top [t]_\times^\top = -[t]_\times^2 = I - t t^\top"/>이다. 이는{" "}
                        <InlineMath math="t"/>와 직교하는 평면으로의 projection이므로 eigenvalue가 1, 1, 0이고, <InlineMath math="E"/>의 singular
                        value는 그 제곱근이다. 0에 해당하는 left singular vector는 <InlineMath math="t"/>다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The estimate is therefore replaced by the matrix with the same singular vectors and the singular values
                    (1, 1, 0). For a fundamental matrix the only condition is that the smallest singular value is zero.
                    Without it, the epipolar lines do not meet in one point.
                </p>}
                ko={<p>
                    그래서 추정한 행렬의 singular vector는 그대로 두고 singular value만 (1, 1, 0)으로 바꾼다. fundamental matrix에서는 가장 작은 singular value가 0이라는
                    조건만 있다. 이 조건이 맞지 않으면 epipolar line들이 한 점에서 만나지 않는다.
                </p>}
            />

            <h2>{t("Normalization", "Normalization")}</h2>
            <T
                en={<p>
                    In pixels, <InlineMath math="ux"/> is of the order <InlineMath math="10^5"/> and the last entry of a row
                    is 1. The small singular value that carries the solution is then lost among errors that the large
                    columns amplify. Hartley (1997) shifts and scales the points of each image separately, so that their
                    centroid is the origin and their mean distance from it is <InlineMath math="\sqrt 2"/>:
                </p>}
                ko={<p>
                    픽셀을 쓰면 <InlineMath math="ux"/>는 <InlineMath math="10^5"/> 정도이고 행의 마지막 원소는 1이다. 크기가 큰 열이 오차를 증폭하므로, 해를 담은 작은 singular
                    value가 그 오차에 묻힌다. Hartley(1997)는 영상마다 따로 점들을 옮기고 크기를 맞추어, centroid를 원점에 놓고 원점까지의 평균 거리를{" "}
                    <InlineMath math="\sqrt 2"/>로 만든다.
                </p>}
            />
            <BlockMath math="\hat p = T p, \quad \hat q = T' q, \quad T = \begin{bmatrix} s & 0 & -s\bar x \\ 0 & s & -s\bar y \\ 0 & 0 & 1 \end{bmatrix}, \quad \hat q^\top \hat F\, \hat p = 0 \ \Rightarrow\ F = T'^\top \hat F\, T"/>
            <Terms items={[
                ["T,\\ T'", t("new term: normalizing similarity of the first and of the second image", "새로 추가된 항. 첫 영상과 둘째 영상을 normalization하는 similarity transform")],
                ["s", <T en={<><InlineMath math="\sqrt 2"/> divided by the mean distance from the centroid</>} ko={<><InlineMath math="\sqrt 2"/>를 centroid까지의 평균 거리로 나눈 값</>}/>],
                ["\\bar x,\\ \\bar y", t("centroid of the points", "점들의 centroid")],
                ["\\hat p,\\ \\hat q,\\ \\hat F", t("normalized points, and the matrix estimated from them", "normalization한 점과 거기서 추정한 행렬")],
                ["F", t("matrix for the original points", "원래 점에 대한 행렬")],
            ]}/>
            <T
                en={<>
                    <p>
                        The table shows the median over 60 simulated pairs of images with 20 matches and 0.5 pixels of noise.
                        The error is the mean distance, defined below, of the exact pairs from the estimated matrix. The
                        condition number is the ratio of the first to the eighth singular value of{" "}
                        <InlineMath math="A"/>.
                    </p>
                    <table>
                        <thead><tr><th>points</th><th>error, normalized</th><th>error, pixels</th><th>condition, normalized</th><th>condition, pixels</th></tr></thead>
                        <tbody>
                        <tr><td>across the whole image</td><td>0.30 px</td><td>0.37 px</td><td>43</td><td>1.4 × 10⁵</td></tr>
                        <tr><td>in a cluster away from the center</td><td>0.29 px</td><td>9.2 px</td><td>19</td><td>7.9 × 10⁵</td></tr>
                        </tbody>
                    </table>
                    <p>
                        When the points cover the image, the difference is small in this example. When all of them are in one
                        region away from the origin, the products <InlineMath math="ux"/>, <InlineMath math="u"/> and{" "}
                        <InlineMath math="x"/> are nearly proportional, and the estimate without normalization is useless.
                    </p>
                </>}
                ko={<>
                    <p>
                        표는 matching이 20개이고 noise가 0.5픽셀인 가상의 영상 쌍 60개의 median이다. 오차는 noise가 없는 쌍과 추정한 행렬 사이의 평균 거리이며, 이 거리는 아래에서
                        정의한다. condition number는 <InlineMath math="A"/>의 첫째 singular value와 여덟째 singular value의 비다.
                    </p>
                    <table>
                        <thead><tr><th>점의 위치</th><th>오차, normalization</th><th>오차, 픽셀 그대로</th><th>condition number, normalization</th><th>condition number, 픽셀 그대로</th></tr></thead>
                        <tbody>
                        <tr><td>영상 전체</td><td>0.30 px</td><td>0.37 px</td><td>43</td><td>1.4 × 10⁵</td></tr>
                        <tr><td>중심에서 벗어난 한 영역</td><td>0.29 px</td><td>9.2 px</td><td>19</td><td>7.9 × 10⁵</td></tr>
                        </tbody>
                    </table>
                    <p>
                        이 예에서 점들이 영상 전체에 퍼져 있으면 차이가 작다. 점들이 원점에서 떨어진 한 영역에 모여 있으면 <InlineMath math="ux"/>,{" "}
                        <InlineMath math="u"/>, <InlineMath math="x"/>가 거의 비례하고, normalization하지 않은 추정은 쓸 수 없다.
                    </p>
                </>}
            />

            <h2>{t("The Four Solutions", "네 개의 해")}</h2>
            <T
                en={<p>
                    The pose is recovered from the singular value decomposition of <InlineMath math="E"/>. The sign of{" "}
                    <InlineMath math="E"/> is unknown, because the constraint is homogeneous. Both signs together allow two
                    rotations and two directions:
                </p>}
                ko={<p>
                    pose는 <InlineMath math="E"/>의 singular value decomposition에서 구한다. constraint가 homogeneous이므로 <InlineMath math="E"/>의 부호는 알 수
                    없다. 두 부호를 모두 고려하면 회전이 둘, 방향이 둘 나온다.
                </p>}
            />
            <BlockMath math="\begin{gathered} E = U \operatorname{diag}(1, 1, 0)\, V^\top, \qquad W = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}, \\[6pt] R \in \{\, U W V^\top,\ U W^\top V^\top \,\}, \qquad t = \pm u_3 \end{gathered}"/>
            <Terms items={[
                ["U,\\ V", t("singular vectors of E, with signs chosen so that the products are rotations", "E의 singular vector. 곱이 회전이 되도록 부호를 정한다")],
                ["W", t("new term: rotation by 90° about the third axis", "새로 추가된 항. 셋째 축을 중심으로 90° 도는 회전")],
                ["u_3", <T en={<>third column of <InlineMath math="U"/>, the unit vector with <InlineMath math="u_3^\top E = 0"/></>} ko={<><InlineMath math="U"/>의 셋째 열. <InlineMath math="u_3^\top E = 0"/>인 단위벡터다</>}/>],
                ["R,\\ t", t("candidates for the rotation and the direction of the translation", "회전과 translation 방향의 후보")],
            ]}/>
            <Proof title={t("Proposition (these are all solutions)", "명제 (해는 이 넷뿐이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>They are solutions.</strong> For a rotation <InlineMath math="U"/>,{" "}
                            <InlineMath math="[u_3]_\times = U [e_3]_\times U^\top"/> with{" "}
                            <InlineMath math="e_3 = (0, 0, 1)"/>. Multiplying the matrices gives{" "}
                            <InlineMath math="[e_3]_\times W = -\operatorname{diag}(1, 1, 0)"/> and{" "}
                            <InlineMath math="[e_3]_\times W^\top = \operatorname{diag}(1, 1, 0)"/>. Hence{" "}
                            <InlineMath math="[u_3]_\times U W V^\top = U [e_3]_\times W V^\top = -E"/> and{" "}
                            <InlineMath math="[u_3]_\times U W^\top V^\top = E"/>.
                        </p>
                        <p>
                            <strong>There are no others.</strong> <InlineMath math="t^\top E = 0"/> fixes{" "}
                            <InlineMath math="t = \pm u_3"/>. Suppose{" "}
                            <InlineMath math="[t]_\times R_1 = \pm [t]_\times R_2"/> and let{" "}
                            <InlineMath math="Q = R_1 R_2^\top"/>. With the plus sign,{" "}
                            <InlineMath math="[t]_\times (Q - I) = 0"/>, so <InlineMath math="Q v - v"/> is a multiple of{" "}
                            <InlineMath math="t"/> for every <InlineMath math="v"/>. For <InlineMath math="v"/> orthogonal to{" "}
                            <InlineMath math="t"/>, the lengths of <InlineMath math="Qv = v + \alpha t"/> and{" "}
                            <InlineMath math="v"/> agree only if <InlineMath math="\alpha = 0"/>. A rotation that fixes a
                            plane is the identity. With the minus sign, <InlineMath math="Qv = -v"/> on the same plane, and{" "}
                            <InlineMath math="Q"/> is the rotation by 180° about <InlineMath math="t"/>. So there are exactly
                            two rotations. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>넷은 해다.</strong> <InlineMath math="U"/>가 회전이면 <InlineMath math="e_3 = (0, 0, 1)"/>에 대해{" "}
                            <InlineMath math="[u_3]_\times = U [e_3]_\times U^\top"/>이다. 행렬을 곱해 보면{" "}
                            <InlineMath math="[e_3]_\times W = -\operatorname{diag}(1, 1, 0)"/>,{" "}
                            <InlineMath math="[e_3]_\times W^\top = \operatorname{diag}(1, 1, 0)"/>이다. 따라서{" "}
                            <InlineMath math="[u_3]_\times U W V^\top = U [e_3]_\times W V^\top = -E"/>,{" "}
                            <InlineMath math="[u_3]_\times U W^\top V^\top = E"/>다.
                        </p>
                        <p>
                            <strong>다른 해는 없다.</strong> <InlineMath math="t^\top E = 0"/>에서 <InlineMath math="t = \pm u_3"/>이 정해진다.{" "}
                            <InlineMath math="[t]_\times R_1 = \pm [t]_\times R_2"/>라 하고 <InlineMath math="Q = R_1 R_2^\top"/>이라고 하자. 부호가
                            양이면 <InlineMath math="[t]_\times (Q - I) = 0"/>이므로 모든 <InlineMath math="v"/>에 대해{" "}
                            <InlineMath math="Q v - v"/>는 <InlineMath math="t"/>의 배수다. <InlineMath math="t"/>와 직교하는{" "}
                            <InlineMath math="v"/>에서 <InlineMath math="Qv = v + \alpha t"/>와 <InlineMath math="v"/>의 길이가 같으려면{" "}
                            <InlineMath math="\alpha = 0"/>이어야 한다. 한 평면을 고정하는 회전은 항등원이다. 부호가 음이면 같은 평면에서{" "}
                            <InlineMath math="Qv = -v"/>이므로 <InlineMath math="Q"/>는 <InlineMath math="t"/>를 축으로 한 180° 회전이다. 따라서 회전은 정확히
                            둘이다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The two rotations differ by a half turn about the baseline. All four candidates satisfy the epipolar
                        constraint, but the rays of a pair meet in front of both cameras for only one of them. In the
                        example above the candidates are <InlineMath math="R = I"/> or{" "}
                        <InlineMath math="\operatorname{diag}(1, -1, -1)"/> with <InlineMath math="t = \pm(1, 0, 0)"/>. For{" "}
                        <InlineMath math="p = (0.2, 0.1)"/> and <InlineMath math="q = (-0.3, 0.1)"/> only{" "}
                        <InlineMath math="R = I"/>, <InlineMath math="t = (-1, 0, 0)"/> gives two positive depths.
                    </p>
                    <p>
                        With noise a single pair can be on the wrong side, in particular a distant one, so the candidate with
                        the most points in front of both cameras is chosen. The depth of a pair is computed as on the page{" "}
                        <PageLink slug="triangulation"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 회전은 baseline을 축으로 반 바퀴 차이가 난다. 네 후보가 모두 epipolar constraint를 만족하지만, 쌍의 두 광선이 두 카메라의 앞에서 만나는 것은 하나뿐이다. 앞의
                        예제에서 후보는 <InlineMath math="R = I"/> 또는 <InlineMath math="\operatorname{diag}(1, -1, -1)"/>과{" "}
                        <InlineMath math="t = \pm(1, 0, 0)"/>의 조합이다. <InlineMath math="p = (0.2, 0.1)"/>,{" "}
                        <InlineMath math="q = (-0.3, 0.1)"/>에서 두 깊이가 모두 양수인 것은 <InlineMath math="R = I"/>,{" "}
                        <InlineMath math="t = (-1, 0, 0)"/>뿐이다.
                    </p>
                    <p>
                        noise가 있으면 쌍 하나는 반대쪽으로 나올 수 있으며 먼 점일수록 그렇다. 그래서 두 카메라 앞에 놓이는 점이 가장 많은 후보를 고른다. 쌍의 깊이를 구하는 방법은{" "}
                        <PageLink slug="triangulation"/> 페이지에 있다.
                    </p>
                </>}
            />

            <h2>{t("Refinement and Outliers", "Refinement와 outlier")}</h2>
            <T
                en={<p>
                    The eight-point algorithm minimizes <InlineMath math="q^\top E p"/>, which has no geometric meaning. The{" "}
                    <strong>Sampson distance</strong> is the first-order distance of the pair{" "}
                    <InlineMath math="(p, q)"/> from the nearest pair that satisfies the constraint. The constraint is a
                    function of the four measured coordinates, and its value is divided by the norm of its gradient:
                </p>}
                ko={<p>
                    eight-point algorithm이 최소화하는 <InlineMath math="q^\top E p"/>에는 기하학적 의미가 없다. <strong>Sampson distance</strong>는 쌍{" "}
                    <InlineMath math="(p, q)"/>에서 constraint를 만족하는 가장 가까운 쌍까지의 거리를 1차로 근사한 값이다. constraint를 측정한 좌표 네 개의 함수로 보고, 그 값을
                    gradient의 norm으로 나눈다.
                </p>}
            />
            <BlockMath math="d(E, p, q) = \frac{q^\top E p}{\sqrt{(Ep)_1^2 + (Ep)_2^2 + (E^\top q)_1^2 + (E^\top q)_2^2}}, \qquad \min_{R,\ \lVert t \rVert = 1}\ \sum_i d([t]_\times R,\, p_i, q_i)^2"/>
            <Terms items={[
                ["d", t("new term: Sampson distance, in the units of the points. Multiplied by the focal length it is in pixels", "새로 추가된 항. Sampson distance. 점과 단위가 같고, focal length를 곱하면 픽셀이 된다")],
                ["(\\cdot)_1,\\ (\\cdot)_2", t("first and second component of a vector", "벡터의 첫째 성분과 둘째 성분")],
                ["p_i,\\ q_i", t("matched pairs", "matching한 쌍")],
                ["R,\\ t", t("relative rotation and unit translation: five degrees of freedom", "relative rotation과 단위 translation. 자유도는 다섯이다")],
            ]}/>
            <T
                en={<p>
                    The minimization uses <PageLink slug="nonlinear_least_squares"/> with the retraction{" "}
                    <InlineMath math="R\operatorname{Exp}(\phi)"/> for the rotation and a step along the unit sphere for the
                    direction. Wrong matches are removed before, by <PageLink slug="ransac"/> with samples of eight pairs and
                    the Sampson distance as the error.
                </p>}
                ko={<p>
                    최소화에는 <PageLink slug="nonlinear_least_squares"/>를 쓴다. 회전의 retraction은{" "}
                    <InlineMath math="R\operatorname{Exp}(\phi)"/>이고 방향은 단위 구면을 따라 움직인다. 틀린 matching은 그 전에 <PageLink slug="ransac"/>으로 제거한다. 표본은
                    여덟 쌍이고 오차는 Sampson distance다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The threshold is 1.5 pixels, three times the noise.</li>
                    <li>The linear solution uses all pairs of the consensus set.</li>
                    <li>The candidate with positive depths, as described above.</li>
                    <li>A model from eight noisy pairs misses many correct ones. After the refinement the inliers are
                        determined again, and both steps are repeated until the set no longer changes, at most five times.</li>
                </ol>}
                ko={<ol>
                    <li>threshold는 noise의 세 배인 1.5픽셀이다.</li>
                    <li>consensus set의 모든 쌍으로 linear solution을 구한다.</li>
                    <li>앞에서 설명한 대로 깊이가 양수인 후보를 고른다.</li>
                    <li>noise가 있는 여덟 쌍으로 구한 모델은 옳은 쌍을 많이 놓친다. 그래서 refinement 뒤에 inlier를 다시 정하고, 집합이 더 바뀌지 않을 때까지 두 단계를 최대 다섯 번
                        되풀이한다.</li>
                </ol>}
            />
            <T
                en={<>
                    <p>
                        <strong>Measured.</strong> The scenario <code>room03_two_views</code> has 105 matches in two images from
                        cameras 0.21 m apart, 0.5 pixels of noise, and 33 wrong pairs. The table gives the errors against the true pose. For
                        RANSAC it is the median over 20 random seeds.
                    </p>
                    <table>
                        <thead><tr><th>method</th><th>rotation error</th><th>direction error of t</th></tr></thead>
                        <tbody>
                        <tr><td>eight-point algorithm, all 105 pairs</td><td>43.5°</td><td>9.7°</td></tr>
                        <tr><td>RANSAC, linear solution</td><td>0.41°</td><td>3.1°</td></tr>
                        <tr><td>RANSAC, refined</td><td>0.08°</td><td>0.69°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        With 69% of correct pairs, the formula of the page on RANSAC asks for 92 samples. The runs drew about
                        600, because most samples without outliers still give a matrix that is too inaccurate to collect all
                        inliers. Of 500 samples drawn only from the 73 pairs that agree with the true pose, 2.8% found at
                        least 70% of these pairs.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>측정.</strong> 시나리오 <code>room03_two_views</code>에서는 0.21 m 떨어진 두 카메라의 영상에 matching이 105개 있다. noise는 0.5픽셀이고 33쌍이
                        틀렸다. 표는 실제 pose에 대한 오차이며, RANSAC의 값은 난수 seed 20개의 median이다.
                    </p>
                    <table>
                        <thead><tr><th>방법</th><th>회전 오차</th><th>t의 방향 오차</th></tr></thead>
                        <tbody>
                        <tr><td>eight-point algorithm, 105쌍 전체</td><td>43.5°</td><td>9.7°</td></tr>
                        <tr><td>RANSAC, linear solution</td><td>0.41°</td><td>3.1°</td></tr>
                        <tr><td>RANSAC, refinement 후</td><td>0.08°</td><td>0.69°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        옳은 쌍이 69%이므로 RANSAC 페이지의 식으로는 표본이 92개 필요하다. 실제로는 600개 정도를 뽑았다. outlier가 없는 표본도 대부분은 부정확한 행렬을 내므로 inlier를
                        모두 모으지 못하기 때문이다. 실제 pose와 맞는 73쌍에서만 표본을 500번 뽑았을 때, 이 쌍들의 70% 이상을 찾은 표본은 2.8%였다.
                    </p>
                </>}
            />

            <h2>{t("The Unobservable Scale", "관측할 수 없는 scale")}</h2>
            <T
                en={<p>
                    The translation was set to unit length. This is not a weakness of the algorithm. If the translation and
                    all points are multiplied by <InlineMath math="s > 0"/>, the second camera sees
                </p>}
                ko={<p>
                    지금까지 translation의 길이를 1로 두었다. 이는 알고리즘의 약점이 아니다. translation과 모든 점에 <InlineMath math="s > 0"/>를 곱하면 둘째 카메라에서는 다음과
                    같이 보인다.
                </p>}
            />
            <BlockMath math="R\,(s X_1) + s\,t = s\,(R X_1 + t) \ \sim\ R X_1 + t"/>
            <Terms items={[
                ["s", t("new term: scale of the scene and of the motion", "새로 추가된 항. 장면과 움직임의 scale")],
                ["X_1", t("point in the first camera frame", "첫 카메라 좌표의 점")],
                ["R,\\ t", t("relative pose of the cameras", "두 카메라의 relative pose")],
                ["\\sim", t("same image point", "같은 상에 맺힌다")],
            ]}/>
            <T
                en={<p>
                    The images are identical, whatever the number of points or cameras. A small room seen by a slow camera
                    and a large room seen by a fast one cannot be told apart. The scale needs a measurement in meters: a
                    known distance between two cameras (stereo), an object of known size, wheel odometry, or an
                    accelerometer (<PageLink slug="error_state_kf"/>). A chain of image pairs from one camera also accumulates an error in the scale itself.
                </p>}
                ko={<p>
                    점이나 카메라가 아무리 많아도 영상은 똑같다. 느린 카메라로 찍은 작은 방과 빠른 카메라로 찍은 큰 방은 구별할 수 없다. scale을 알려면 미터 단위의 측정이 필요하다. 거리를 아는
                    카메라 두 대(stereo), 크기를 아는 물체, wheel odometry, accelerometer(<PageLink slug="error_state_kf"/>)가 그런 측정이다. 카메라 한 대의 영상 쌍을 계속 이어 붙이면 scale 자체에도 오차가 쌓인다.
                </p>}
            />

            <h2>{t("Homographies and Degenerate Cases", "Homography와 degenerate한 경우")}</h2>
            <T
                en={<p>
                    Two situations leave the essential matrix undetermined even with perfect data. If all points lie in the
                    plane <InlineMath math="n^\top X_1 = \delta"/>, then <InlineMath math="n^\top X_1 / \delta = 1"/> can be
                    inserted as a factor of <InlineMath math="t"/>:
                </p>}
                ko={<p>
                    데이터가 완벽해도 essential matrix가 정해지지 않는 경우가 두 가지 있다. 모든 점이 평면 <InlineMath math="n^\top X_1 = \delta"/> 위에 있으면{" "}
                    <InlineMath math="n^\top X_1 / \delta = 1"/>을 <InlineMath math="t"/>에 곱해 넣을 수 있다.
                </p>}
            />
            <BlockMath math="X_2 = R X_1 + t\,\frac{n^\top X_1}{\delta} = \Bigl(R + \frac{t\, n^\top}{\delta}\Bigr) X_1 \quad\Rightarrow\quad q \sim H p, \qquad H = R + \frac{t\, n^\top}{\delta}"/>
            <Terms items={[
                ["n,\\ \\delta", t("new term: unit normal of the plane and its distance from the first camera", "새로 추가된 항. 평면의 단위 법선과 첫 카메라에서 평면까지의 거리")],
                ["H", t("new term: homography between the images of the plane", "새로 추가된 항. 평면의 두 영상 사이의 homography")],
                ["X_1,\\ X_2", t("the point in the first and second camera frame", "첫 카메라 좌표와 둘째 카메라 좌표의 점")],
                ["R,\\ t", t("relative pose of the cameras", "두 카메라의 relative pose")],
            ]}/>
            <T
                en={<>
                    <p>
                        If the camera only rotates, <InlineMath math="t = 0"/> and <InlineMath math="H = R"/> holds for points at
                        any depth. In both cases every matrix <InlineMath math="[v]_\times H"/> satisfies the constraint,
                        since <InlineMath math="q^\top [v]_\times H p \sim q^\top (v \times q) = 0"/> for an arbitrary vector{" "}
                        <InlineMath math="v"/>. The solutions form a space of three dimensions, and{" "}
                        <InlineMath math="A"/> has three zero singular values instead of one. The table lists the last three
                        of the nine, for 60 pairs with 0.5 pixels of noise after normalization:
                    </p>
                    <table>
                        <thead><tr><th>scene and motion</th><th>seventh</th><th>eighth</th><th>ninth</th></tr></thead>
                        <tbody>
                        <tr><td>points at different depths, translation</td><td>0.88</td><td>0.75</td><td>0.042</td></tr>
                        <tr><td>points in one plane, translation</td><td>0.088</td><td>0.061</td><td>0.052</td></tr>
                        <tr><td>rotation without translation</td><td>0.063</td><td>0.050</td><td>0.040</td></tr>
                        </tbody>
                    </table>
                    <p>
                        A small seventh and eighth value indicate that the linear solution is arbitrary. With wrong matches
                        this test is weaker. A space of three dimensions still contains a matrix that one or two wrong pairs
                        satisfy as well, so RANSAC can accept these pairs as inliers, and each of them raises one of the
                        small values. In the demo, points on one wall without wrong pairs give 0.051, 0.034 and 0.032, and
                        with 20% of wrong pairs 1.85, 0.056 and 0.027. The remedy is to
                        estimate <InlineMath math="H"/> from four or more pairs with the direct linear transformation of the
                        page <PageLink slug="camera_model"/>. For a plane, the pose can be obtained from{" "}
                        <InlineMath math="H"/>, up to a small number of solutions. This decomposition is not
                        implemented here. For a pure rotation, no point can be
                        triangulated, and the pair of images has to be replaced by one with a longer baseline.
                    </p>
                    <p>
                        For five degrees of freedom, five pairs are sufficient in principle. The solver of Nistér (2004) needs
                        only five and also works for points in a plane, at the cost of a polynomial of degree ten. It is not
                        implemented here.
                    </p>
                </>}
                ko={<>
                    <p>
                        카메라가 회전만 하면 <InlineMath math="t = 0"/>이고, 점의 깊이와 관계없이 <InlineMath math="H = R"/>이다. 두 경우 모두 임의의 벡터{" "}
                        <InlineMath math="v"/>에 대해 <InlineMath math="q^\top [v]_\times H p \sim q^\top (v \times q) = 0"/>이므로 모든 행렬{" "}
                        <InlineMath math="[v]_\times H"/>가 constraint를 만족한다. 해가 3차원 공간을 이루고, <InlineMath math="A"/>에는 0인 singular value가 하나가
                        아니라 셋 있다. 표는 noise가 0.5픽셀인 60쌍을 normalization했을 때 singular value 아홉 개 가운데 마지막 셋이다.
                    </p>
                    <table>
                        <thead><tr><th>장면과 움직임</th><th>일곱째</th><th>여덟째</th><th>아홉째</th></tr></thead>
                        <tbody>
                        <tr><td>깊이가 다양한 점, translation 있음</td><td>0.88</td><td>0.75</td><td>0.042</td></tr>
                        <tr><td>한 평면 위의 점, translation 있음</td><td>0.088</td><td>0.061</td><td>0.052</td></tr>
                        <tr><td>translation 없이 회전만</td><td>0.063</td><td>0.050</td><td>0.040</td></tr>
                        </tbody>
                    </table>
                    <p>
                        일곱째와 여덟째 값이 작으면 linear solution은 믿을 수 없다. 틀린 matching이 섞여 있으면 이 검사만으로는 부족하다. 3차원 공간 안에는 틀린 쌍 한두
                        개까지 만족하는 행렬이 있으므로 RANSAC이 그 쌍을 inlier로 받아들일 수 있고, 그런 쌍 하나마다 작은 값 하나가 커진다. 데모에서 벽 하나의 점만 쓰면
                        틀린 쌍이 없을 때 세 값은 0.051, 0.034, 0.032이고, 틀린 쌍이 20%일 때는 1.85, 0.056, 0.027이다. degenerate한 경우에는 <PageLink slug="camera_model"/> 페이지의 direct linear transformation으로 네
                        쌍 이상에서 <InlineMath math="H"/>를 추정한다. 평면이면 <InlineMath math="H"/>에서 pose를 구할 수 있으며 해가 몇 개 나온다. 이 분해는 여기서 구현하지 않았다. 회전만 있으면 어느 점도
                        triangulate할 수 없으므로 baseline이 더 긴 다른 영상 쌍을 써야 한다.
                    </p>
                    <p>
                        자유도가 다섯이므로 원리적으로는 다섯 쌍이면 충분하다. Nistér(2004)의 solver는 다섯 쌍만 쓰고 한 평면 위의 점에서도 동작하지만 10차 다항식을 풀어야 한다. 여기서는
                        구현하지 않았다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    One eight-point estimate from <InlineMath math="n"/> pairs costs <InlineMath math="O(n)"/> to build and
                    reduce the matrix, and a singular value decomposition with nine columns. RANSAC repeats this for eight
                    pairs and computes <InlineMath math="n"/> distances per sample. Each iteration of the refinement costs{" "}
                    <InlineMath math="O(n)"/> with five unknowns. The error of the direction of the translation is larger than that
                    of the rotation. For a short baseline the images of a small sideways motion and a small rotation are
                    nearly the same.
                </p>}
                ko={<p>
                    <InlineMath math="n"/>쌍으로 eight-point algorithm을 한 번 실행하면 행렬을 만들고 줄이는 데 <InlineMath math="O(n)"/>이 들고, 열이 아홉 개인 행렬의 singular
                    value decomposition이 더해진다. RANSAC은 표본마다 여덟 쌍으로 이 계산을 하고 거리를 <InlineMath math="n"/>번 구한다. refinement는 미지수가 다섯 개이며 반복마다{" "}
                    <InlineMath math="O(n)"/>이다. translation의 방향 오차는 회전 오차보다 크다. baseline이 짧으면 옆으로 조금 움직인 영상과 조금 회전한 영상이 거의 같기 때문이다.
                </p>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    Two cameras see the room. Clicking a point in an image shows its epipolar plane in the room and its
                    epipolar line in the other image. The blue camera and points are the reconstruction. The four buttons
                    show the four solutions with the number of pairs in front of both cameras. The scale slider multiplies
                    the baseline and the points together, and the images do not change. The buttons for one wall and for a
                    pure rotation produce the degenerate cases. The demo limits the search to 250 samples.
                </p>}
                ko={<p>
                    카메라 두 대가 방을 본다. 영상의 점을 누르면 방에는 epipolar plane이, 다른 영상에는 epipolar line이 나타난다. 파란 카메라와 점은 복원한 결과다. 버튼 네 개로 네 해를 볼
                    수 있고, 두 카메라 앞에 있는 쌍의 수가 함께 나온다. scale 슬라이더는 baseline과 점에 같은 값을 곱하며, 이때 영상은 바뀌지 않는다. 벽 하나의 점만 쓰는 버튼과 회전만 하는
                    버튼은 degenerate한 경우를 만든다. 데모에서는 표본을 250개까지만 뽑는다.
                </p>}
            />
            <EpipolarDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>visual_geometry/epipolar_geometry</code> contains the eight-point algorithm, the decomposition, the
                    refinement and the complete estimate. Normalization and homographies are in{" "}
                    <code>visual_geometry/dlt</code>.
                </p>}
                ko={<p>
                    <code>visual_geometry/epipolar_geometry</code>에 eight-point algorithm, decomposition, refinement와 전체 추정이 있다.
                    normalization과 homography는 <code>visual_geometry/dlt</code>에 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/epipolar_geometry.py", pyEpipolar),
                    file("python/slam/visual_geometry/dlt.py", pyDlt),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_geometry/epipolar_geometry.hpp", cppHeader),
                    file("cpp/src/visual_geometry/epipolar_geometry.cpp", cppEpipolar),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    H. C. Longuet-Higgins,{" "}
                    <a href="https://doi.org/10.1038/293133a0" target="_blank" rel="noopener noreferrer"><em>A Computer Algorithm
                    for Reconstructing a Scene from Two Projections</em></a>, Nature 293:133–135, 1981 — the essential matrix
                    and its estimation from eight points.
                </li>
                <li>
                    R. I. Hartley,{" "}
                    <a href="https://doi.org/10.1109/34.601246" target="_blank" rel="noopener noreferrer"><em>In Defense of the
                    Eight-Point Algorithm</em></a>, IEEE Transactions on Pattern Analysis and Machine Intelligence
                    19(6):580–593, 1997 — normalization.
                </li>
                <li>
                    R. Hartley, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1017/CBO9780511811685" target="_blank" rel="noopener noreferrer"><em>Multiple
                    View Geometry in Computer Vision</em></a>, 2nd ed., Cambridge University Press, 2004 — Ch. 9 to 11 and
                    13: two-view geometry, the four solutions, and planes.
                </li>
                <li>
                    D. Nistér,{" "}
                    <a href="https://doi.org/10.1109/TPAMI.2004.17" target="_blank" rel="noopener noreferrer"><em>An Efficient
                    Solution to the Five-Point Relative Pose Problem</em></a>, IEEE Transactions on Pattern Analysis and
                    Machine Intelligence 26(6):756–770, 2004 — the minimal solver.
                </li>
            </ol>
        </>
    )
}

export default EpipolarGeometryPage
