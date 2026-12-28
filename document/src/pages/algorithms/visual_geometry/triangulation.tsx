import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import TriangulationDemo from "../../../components/panels/visual_geometry/TriangulationDemo";
import pyTriangulation from "../../../../../python/slam/visual_geometry/triangulation.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_geometry/triangulation.hpp?raw";
import cppTriangulation from "../../../../../cpp/src/visual_geometry/triangulation.cpp?raw";

const PSEUDOCODE = `function Triangulate(T_1..T_k, m_1..m_k):
    for each camera i:
        (x, y) = K^-1 m_i
        [R t] = T_i^-1                            # 1
        add rows  x [r3 t3] - [r1 t1]
                  y [r3 t3] - [r2 t2]
    (X, w) = null vector of the rows              # 2
    if w = 0: return point at infinity
    X = X / w
    if a depth of X is not positive: reject       # 3
    minimize sum_i |m_i - project(T_i^-1 X)|^2    # 4
    return X, (sum_i J_i' J_i / sigma^2)^-1       # 5`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const TriangulationPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    When the poses of two or more cameras are known, a point seen by all of them can be located in space.
                    With exact data the rays intersect. With noise they miss each other, and the question becomes which
                    point to choose and how uncertain it is. This page derives a linear and a maximum likelihood solution,
                    the variance of the depth as a function of the angle between the rays, and the inverse depth, whose
                    error stays Gaussian where that of the depth does not.
                </p>}
                ko={<p>
                    카메라 두 대 이상의 pose를 알면 모든 카메라에 보이는 점의 위치를 구할 수 있다. 데이터가 정확하면 광선들이 한 점에서 만난다. noise가 있으면 광선이 서로 어긋나므로 어느 점을 고를지,
                    그 점이 얼마나 불확실한지가 문제가 된다. 이 페이지에서는 linear solution과 maximum likelihood 추정, 광선 사이의 각에 따른 깊이의 분산, 그리고 inverse depth를
                    유도한다. inverse depth의 오차는 깊이의 오차가 Gaussian이 아닌 곳에서도 Gaussian에 가깝다.
                </p>}
            />

            <h2>{t("Linear Triangulation", "Linear triangulation")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="(R, t)"/> take world coordinates to the frame of one camera, and let{" "}
                    <InlineMath math="(x, y)"/> be the normalized image of the point there. The projection{" "}
                    <InlineMath math="x = (r_1 X + t_1)/(r_3 X + t_3)"/>, and the same for <InlineMath math="y"/>, become
                    linear after multiplication by the depth:
                </p>}
                ko={<p>
                    <InlineMath math="(R, t)"/>가 world 좌표를 어느 카메라의 좌표로 옮기고, 그 카메라에서 점의 normalized image point가{" "}
                    <InlineMath math="(x, y)"/>라고 하자. projection은 <InlineMath math="x = (r_1 X + t_1)/(r_3 X + t_3)"/>이고 <InlineMath math="y"/>도
                    마찬가지다. 양변에 깊이를 곱하면 linear가 된다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} x\, r_3 - r_1 & x\, t_3 - t_1 \\ y\, r_3 - r_2 & y\, t_3 - t_2 \end{bmatrix} \begin{bmatrix} X \\ w \end{bmatrix} = 0, \qquad X \leftarrow X / w"/>
            <Terms items={[
                ["x,\\ y", t("normalized image of the point in this camera", "이 카메라에서 점의 normalized image point")],
                ["r_1,\\ r_2,\\ r_3", <T en={<>rows of the rotation <InlineMath math="R"/> from the world to the camera</>} ko={<>world에서 카메라로 가는 회전 <InlineMath math="R"/>의 행</>}/>],
                ["t_1,\\ t_2,\\ t_3", t("components of the translation from the world to the camera", "world에서 카메라로 가는 translation의 성분")],
                ["X", t("point in the world frame", "world frame의 점")],
                ["w", t("homogeneous component. It is 0 for a point at infinity", "homogeneous 성분. 무한히 먼 점에서는 0이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        Two cameras give four equations for three unknowns. As on the page <PageLink slug="camera_model"/>,
                        the solution is the singular vector for the smallest singular value.
                    </p>
                    <p>
                        <strong>Example.</strong> The cameras are at the origin and 1 m to the right, both without rotation,
                        and see the point at <InlineMath math="x = 0.25"/> and <InlineMath math="x = -0.25"/>, with{" "}
                        <InlineMath math="y = 0"/>. The equations with <InlineMath math="w = 1"/> are{" "}
                        <InlineMath math="0.25 Z - X = 0"/> and <InlineMath math="-0.25 Z - X + 1 = 0"/>, together with{" "}
                        <InlineMath math="Y = 0"/> twice. Their solution is <InlineMath math="(X, Y, Z) = (0.5, 0, 2)"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        카메라 두 대에서 미지수 세 개에 대한 식 네 개가 나온다. <PageLink slug="camera_model"/> 페이지에서처럼 해는 가장 작은 singular value의 singular vector다.
                    </p>
                    <p>
                        <strong>예제.</strong> 카메라 하나는 원점에, 다른 하나는 오른쪽 1 m에 회전 없이 놓여 있고, 점이 각각 <InlineMath math="x = 0.25"/>와{" "}
                        <InlineMath math="x = -0.25"/>, <InlineMath math="y = 0"/>에 보인다. <InlineMath math="w = 1"/>로 두면 식은{" "}
                        <InlineMath math="0.25 Z - X = 0"/>, <InlineMath math="-0.25 Z - X + 1 = 0"/>, 그리고 두 번 나오는{" "}
                        <InlineMath math="Y = 0"/>이다. 해는 <InlineMath math="(X, Y, Z) = (0.5, 0, 2)"/>다.
                    </p>
                </>}
            />

            <h2>{t("Nonlinear Triangulation", "Nonlinear triangulation")}</h2>
            <T
                en={<p>
                    The linear method minimizes a residual that is multiplied by the depth of the point in each camera. If
                    the pixel errors are independent and Gaussian, the maximum likelihood estimate minimizes the{" "}
                    <strong>reprojection error</strong> instead:
                </p>}
                ko={<p>
                    linear 방법이 최소화하는 residual에는 각 카메라에서 본 점의 깊이가 곱해져 있다. 픽셀 오차가 서로 독립인 Gaussian이면 maximum likelihood 추정은{" "}
                    <strong>reprojection error</strong>를 최소화한다.
                </p>}
            />
            <BlockMath math="\hat X = \arg\min_X \sum_{i} \bigl\lVert m_i - \pi(R_i X + t_i) \bigr\rVert^2"/>
            <Terms items={[
                ["m_i", t("measured pixel in camera i", "카메라 i에서 측정한 픽셀")],
                ["\\pi", t("projection of a point in the camera frame to a pixel", "카메라 좌표의 점을 픽셀로 옮기는 projection")],
                ["R_i,\\ t_i", t("known pose of camera i, from the world to the camera", "알고 있는 카메라 i의 pose. world에서 카메라로 간다")],
                ["\\hat X", t("estimated point", "추정한 점")],
            ]}/>
            <T
                en={<>
                    <p>
                        A few iterations of <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink> from the
                        linear solution are enough. For two cameras the global minimum can also be found as a root of a
                        polynomial of degree six (Hartley and Sturm 1997).
                    </p>
                    <p>
                        <strong>Measured.</strong> For two parallel cameras the depths are equal, and both methods give the same
                        root mean square error of 0.053 m at a depth of 4 m, a baseline of 0.5 m and 0.5 pixels of noise. For
                        a camera that moves 2.5 m toward a point at 3.5 m, with 2 pixels of noise, the mean reprojection error
                        falls from 1.49 to 0.79 pixels. The position error hardly changes, from 0.052 to 0.051 m. The linear
                        solution is thus a good initial value here, but its residuals do not follow the assumed distribution,
                        which matters when they are compared with a threshold.
                    </p>
                </>}
                ko={<>
                    <p>
                        linear solution에서 시작해 <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink>를 몇 번 반복하면 충분하다. 카메라가 두
                        대이면 6차 다항식의 근으로 global minimum을 구할 수도 있다(Hartley와 Sturm 1997).
                    </p>
                    <p>
                        <strong>측정.</strong> 나란한 두 카메라에서는 두 깊이가 같으므로 두 방법의 결과가 같다. 깊이 4 m, baseline 0.5 m, noise 0.5픽셀에서 root mean square
                        오차는 둘 다 0.053 m다. 3.5 m 앞의 점을 향해 카메라가 2.5 m 움직이고 noise가 2픽셀이면, 평균 reprojection error는 1.49픽셀에서 0.79픽셀로 줄어든다. 위치
                        오차는 0.052 m에서 0.051 m로 거의 그대로다. 이 경우 linear solution은 initial guess로 충분하다. 그러나 그 residual은 가정한 분포를 따르지 않으므로
                        threshold와 비교할 때 문제가 된다.
                    </p>
                </>}
            />

            <h2>{t("Depth Variance and Parallax", "깊이의 분산과 parallax")}</h2>
            <T
                en={<p>
                    Linearizing the projections at the solution gives the covariance of the point. To see its shape, place two
                    parallel cameras at <InlineMath math="\pm b/2"/> and the point on the axis between them at the depth{" "}
                    <InlineMath math="z"/>. In the projection Jacobian, the horizontal position of the point is{" "}
                    <InlineMath math="\mp b/2"/>, and the mixed terms of the two cameras cancel:
                </p>}
                ko={<p>
                    해에서 projection을 선형화하면 점의 covariance를 얻는다. 그 모양을 보기 위해 나란한 두 카메라를 <InlineMath math="\pm b/2"/>에 두고, 점을 그 가운데 축 위의 깊이{" "}
                    <InlineMath math="z"/>에 놓는다. projection Jacobian에 들어가는 점의 가로 위치는 <InlineMath math="\mp b/2"/>이고, 두 카메라의 교차항은 서로 상쇄된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \Sigma^{-1} = \frac{1}{\sigma^2} \sum_i J_i^\top J_i = \frac{2 f^2}{\sigma^2 z^2} \operatorname{diag}\Bigl(1,\ 1,\ \frac{b^2}{4 z^2}\Bigr), \\[6pt] \sigma_x = \sigma_y = \frac{z\,\sigma}{\sqrt 2\, f}, \qquad \sigma_z = \frac{\sqrt 2\, z^2 \sigma}{f\, b}, \qquad \frac{\sigma_z}{\sigma_x} = \frac{2z}{b} \end{gathered}"/>
            <Terms items={[
                ["\\Sigma", t("covariance of the triangulated point", "triangulate한 점의 covariance")],
                ["J_i", t("2 × 3 Jacobian of the pixel in camera i with respect to the point", "점에 대한 카메라 i의 픽셀의 2 × 3 Jacobian")],
                ["\\sigma", t("standard deviation of the pixel error", "픽셀 오차의 표준편차")],
                ["f", t("focal length in pixels", "픽셀로 나타낸 focal length")],
                ["b", t("baseline, the distance between the camera centers", "baseline. 두 카메라 중심 사이의 거리")],
                ["z", t("depth of the point", "점의 깊이")],
                ["\\sigma_x,\\ \\sigma_y,\\ \\sigma_z", t("standard deviations across and along the viewing direction", "보는 방향에 수직인 방향과 나란한 방향의 표준편차")],
            ]}/>
            <Proof title={t("Derivation of the covariance", "Covariance의 유도")}>
                <T
                    en={<p>
                        In the frame of the camera at <InlineMath math="c = \pm b/2"/> the point is{" "}
                        <InlineMath math="(-c, 0, z)"/>. The projection <InlineMath math="(f x/z, f y/z)"/> has the Jacobian{" "}
                        <InlineMath math="J = \frac{f}{z}\begin{bmatrix} 1 & 0 & c/z \\ 0 & 1 & 0 \end{bmatrix}"/> there, so{" "}
                        <InlineMath math="J^\top J = \frac{f^2}{z^2}\begin{bmatrix} 1 & 0 & c/z \\ 0 & 1 & 0 \\ c/z & 0 & c^2/z^2 \end{bmatrix}"/>.
                        In the sum over <InlineMath math="c = b/2"/> and <InlineMath math="c = -b/2"/> the entries{" "}
                        <InlineMath math="c/z"/> cancel, the first two diagonal entries become 2, and the last one becomes{" "}
                        <InlineMath math="2 \cdot b^2/(4 z^2)"/>. Division by <InlineMath math="\sigma^2"/> gives{" "}
                        <InlineMath math="\Sigma^{-1}"/>. It is diagonal, so each variance is the reciprocal of one entry, for
                        example{" "}
                        <InlineMath math="\sigma_z^2 = \frac{\sigma^2 z^2}{2 f^2} \cdot \frac{4 z^2}{b^2} = \frac{2 z^4 \sigma^2}{f^2 b^2}"/>.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="c = \pm b/2"/>에 있는 카메라의 좌표로 점은 <InlineMath math="(-c, 0, z)"/>다. 이 점에서 projection{" "}
                        <InlineMath math="(f x/z, f y/z)"/>의 Jacobian은{" "}
                        <InlineMath math="J = \frac{f}{z}\begin{bmatrix} 1 & 0 & c/z \\ 0 & 1 & 0 \end{bmatrix}"/>이므로{" "}
                        <InlineMath math="J^\top J = \frac{f^2}{z^2}\begin{bmatrix} 1 & 0 & c/z \\ 0 & 1 & 0 \\ c/z & 0 & c^2/z^2 \end{bmatrix}"/>이다.{" "}
                        <InlineMath math="c = b/2"/>와 <InlineMath math="c = -b/2"/>에 대해 더하면 <InlineMath math="c/z"/>인 원소는 상쇄되고, 앞의 두 대각
                        원소는 2, 마지막 대각 원소는 <InlineMath math="2 \cdot b^2/(4 z^2)"/>이 된다. <InlineMath math="\sigma^2"/>으로 나누면{" "}
                        <InlineMath math="\Sigma^{-1}"/>이다. 이 행렬은 대각 행렬이므로 각 분산은 대각 원소의 역수다. 예를 들어{" "}
                        <InlineMath math="\sigma_z^2 = \frac{\sigma^2 z^2}{2 f^2} \cdot \frac{4 z^2}{b^2} = \frac{2 z^4 \sigma^2}{f^2 b^2}"/>이다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The angle between the two rays is the <strong>parallax</strong>, about{" "}
                        <InlineMath math="\alpha \approx b/z"/> for small angles. The ellipsoid is longer along the viewing
                        direction than across it by the factor <InlineMath math="2/\alpha"/>, and the depth error grows with
                        the square of the depth. For <InlineMath math="z = 4"/> m, <InlineMath math="f = 420"/> and{" "}
                        <InlineMath math="\sigma = 0.5"/>, the lateral standard deviation is 0.003 m for every baseline, and:
                    </p>
                    <table>
                        <thead><tr><th>baseline</th><th>parallax</th><th>standard deviation of the depth</th></tr></thead>
                        <tbody>
                        <tr><td>0.1 m</td><td>1.4°</td><td>0.269 m</td></tr>
                        <tr><td>0.2 m</td><td>2.9°</td><td>0.135 m</td></tr>
                        <tr><td>0.5 m</td><td>7.2°</td><td>0.054 m</td></tr>
                        <tr><td>1.0 m</td><td>14.3°</td><td>0.027 m</td></tr>
                        <tr><td>2.0 m</td><td>28.1°</td><td>0.013 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        A visual SLAM system therefore waits until the parallax exceeds a threshold before it creates a point
                        (<PageLink slug="visual_odometry"/>). A
                        wide baseline also has a price: the two views of the point look different, which makes the matching
                        harder. Motion straight toward a point gives no parallax at all, because the point is then at the
                        epipole.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 광선 사이의 각을 <strong>parallax</strong>라고 하며, 각이 작으면 <InlineMath math="\alpha \approx b/z"/>다. 타원체는 보는 방향으로 옆 방향보다{" "}
                        <InlineMath math="2/\alpha"/>배 길고, 깊이의 오차는 깊이의 제곱에 비례해 커진다. <InlineMath math="z = 4"/> m, <InlineMath math="f = 420"/>,{" "}
                        <InlineMath math="\sigma = 0.5"/>일 때 옆 방향의 표준편차는 baseline과 관계없이 0.003 m이고, 깊이는 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>baseline</th><th>parallax</th><th>깊이의 표준편차</th></tr></thead>
                        <tbody>
                        <tr><td>0.1 m</td><td>1.4°</td><td>0.269 m</td></tr>
                        <tr><td>0.2 m</td><td>2.9°</td><td>0.135 m</td></tr>
                        <tr><td>0.5 m</td><td>7.2°</td><td>0.054 m</td></tr>
                        <tr><td>1.0 m</td><td>14.3°</td><td>0.027 m</td></tr>
                        <tr><td>2.0 m</td><td>28.1°</td><td>0.013 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        그래서 visual SLAM 시스템은 parallax가 threshold를 넘을 때까지 기다렸다가 점을 만든다(<PageLink slug="visual_odometry"/>). baseline이 길면 다른 문제가 생긴다. 두 영상에서 점의 모습이 달라져
                        matching이 어려워진다. 점을 향해 똑바로 움직이면 점이 epipole에 놓이므로 parallax가 생기지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Inverse Depth", "Inverse depth")}</h2>
            <T
                en={<p>
                    The variance above assumes that the depth is linear in the pixels. For two parallel cameras the exact
                    relation uses the <strong>disparity</strong>, the difference of the two horizontal pixel coordinates:
                </p>}
                ko={<p>
                    위의 분산은 깊이가 픽셀에 대해 linear라고 가정한 값이다. 나란한 두 카메라에서 정확한 관계는 두 픽셀의 가로 좌표의 차인 <strong>disparity</strong>로 나타난다.
                </p>}
            />
            <BlockMath math="d = u_1 - u_2 = \frac{f b}{z}, \qquad z = \frac{f b}{d}, \qquad \rho = \frac{1}{z} = \frac{d}{f b}, \qquad \sigma_\rho = \frac{\sqrt 2\,\sigma}{f b}"/>
            <Terms items={[
                ["d", t("new term: disparity, with the standard deviation √2 σ", "새로 추가된 항. disparity. 표준편차는 √2 σ다")],
                ["u_1,\\ u_2", t("horizontal pixel coordinates in the left and the right camera", "왼쪽 카메라와 오른쪽 카메라에서 픽셀의 가로 좌표")],
                ["\\rho,\\ \\sigma_\\rho", t("new term: inverse depth and its standard deviation", "새로 추가된 항. inverse depth와 그 표준편차")],
                ["f,\\ b,\\ z", t("focal length, baseline and depth", "focal length, baseline, 깊이")],
                ["\\sigma", t("standard deviation of the pixel error", "픽셀 오차의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        The inverse depth is linear in the disparity. Its error is exactly Gaussian, with a standard deviation
                        that does not depend on the depth. The depth itself is the reciprocal of a Gaussian variable, and its
                        distribution is skewed toward large values.
                    </p>
                    <p>
                        The skewness also shifts the mean. With <InlineMath math="d = d_0 + e"/> and the expansion{" "}
                        <InlineMath math="1/(1 + e/d_0) \approx 1 - e/d_0 + e^2/d_0^2"/>, the expected depth is{" "}
                        <InlineMath math="z\,(1 + \sigma_z^2/z^2)"/>, because{" "}
                        <InlineMath math="\sigma_z/z = \sqrt 2\,\sigma/d_0"/>. For <InlineMath math="z = 4"/> m and{" "}
                        <InlineMath math="b = 0.1"/> m the formula gives 4.018 m, and the mean of 200000 simulated pairs is
                        4.019 m. The mean of their inverse depths is 0.2500, the correct value.
                    </p>
                    <p>
                        <strong>Example.</strong> Take <InlineMath math="z = 10"/> m, <InlineMath math="b = 0.05"/> m,{" "}
                        <InlineMath math="f = 420"/> and <InlineMath math="\sigma = 0.5"/>. The parallax is 0.3°, and{" "}
                        <InlineMath math="\sigma_\rho = 0.707/21 = 0.0337"/>. The first-order standard deviation of the depth is{" "}
                        <InlineMath math="z^2 \sigma_\rho = 3.37"/> m.
                    </p>
                    <table>
                        <thead><tr><th>interval of ±2σ</th><th>from</th><th>to</th></tr></thead>
                        <tbody>
                        <tr><td>Gaussian in the depth</td><td>3.27 m</td><td>16.7 m</td></tr>
                        <tr><td>Gaussian in the inverse depth</td><td>5.98 m</td><td>30.6 m</td></tr>
                        <tr><td>central 95.4% of 20000 simulated pairs</td><td>5.98 m</td><td>31.0 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The interval of ±3σ in the inverse depth, 0.1 ± 0.101, contains 0, so the point may be at infinity.
                        In the depth no finite interval expresses this. Civera, Davison and Montiel (2008) use the inverse
                        depth as a state of the filter for this reason. A new point enters the filter after one observation,
                        and distant points still contribute to the rotation of the camera.
                    </p>
                    <p>
                        For cameras in general position, let the point in the first camera be <InlineMath math="p/\rho"/>. In
                        the second camera it is <InlineMath math="(Rp + \rho\, t)/\rho"/>, and its image is{" "}
                        <InlineMath math="q"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        inverse depth는 disparity에 대해 linear다. 따라서 오차는 정확히 Gaussian이고 표준편차는 깊이에 의존하지 않는다. 깊이는 Gaussian인 변수의 역수이므로 분포가 큰
                        값 쪽으로 치우친다.
                    </p>
                    <p>
                        분포가 치우치면 평균도 옮겨진다. <InlineMath math="d = d_0 + e"/>라 하고{" "}
                        <InlineMath math="1/(1 + e/d_0) \approx 1 - e/d_0 + e^2/d_0^2"/>으로 전개하면,{" "}
                        <InlineMath math="\sigma_z/z = \sqrt 2\,\sigma/d_0"/>이므로 깊이의 기댓값은{" "}
                        <InlineMath math="z\,(1 + \sigma_z^2/z^2)"/>이다. <InlineMath math="z = 4"/> m, <InlineMath math="b = 0.1"/> m이면 이 식의 값은
                        4.018 m이고, 시뮬레이션한 200000쌍의 평균은 4.019 m다. inverse depth의 평균은 0.2500으로 참값과 같다.
                    </p>
                    <p>
                        <strong>예제.</strong> <InlineMath math="z = 10"/> m, <InlineMath math="b = 0.05"/> m, <InlineMath math="f = 420"/>,{" "}
                        <InlineMath math="\sigma = 0.5"/>라고 하자. parallax는 0.3°이고 <InlineMath math="\sigma_\rho = 0.707/21 = 0.0337"/>이다. 깊이의
                        1차 표준편차는 <InlineMath math="z^2 \sigma_\rho = 3.37"/> m다.
                    </p>
                    <table>
                        <thead><tr><th>±2σ 구간</th><th>가까운 끝</th><th>먼 끝</th></tr></thead>
                        <tbody>
                        <tr><td>깊이의 Gaussian</td><td>3.27 m</td><td>16.7 m</td></tr>
                        <tr><td>inverse depth의 Gaussian</td><td>5.98 m</td><td>30.6 m</td></tr>
                        <tr><td>시뮬레이션한 20000쌍의 가운데 95.4%</td><td>5.98 m</td><td>31.0 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        inverse depth의 ±3σ 구간 0.1 ± 0.101에는 0이 들어 있으므로 점이 무한히 멀 수도 있다. 깊이로는 유한한 구간으로 이를 나타낼 수 없다. Civera, Davison,
                        Montiel(2008)은 이런 이유로 inverse depth를 필터의 상태로 쓴다. 새 점을 관측 한 번 만에 필터에 넣을 수 있고, 먼 점도 카메라의 회전을 추정하는 데 쓰인다.
                    </p>
                    <p>
                        일반적인 위치의 두 카메라에서는 첫 카메라 좌표의 점을 <InlineMath math="p/\rho"/>라고 한다. 둘째 카메라의 좌표로는{" "}
                        <InlineMath math="(Rp + \rho\, t)/\rho"/>이고 그 상이 <InlineMath math="q"/>다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} q \sim v + \rho\, t, \quad v = R p \quad\Rightarrow\quad \rho\, a = c, \qquad \rho = \frac{a^\top c}{a^\top a}, \\[4pt] a = \begin{bmatrix} q_x t_z - t_x \\ q_y t_z - t_y \end{bmatrix}, \qquad c = \begin{bmatrix} v_x - q_x v_z \\ v_y - q_y v_z \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["p,\\ q", t("normalized images in the first and the second camera", "첫 카메라와 둘째 카메라의 normalized image point")],
                ["R,\\ t", t("pose that takes the first camera frame to the second", "첫 카메라 좌표를 둘째 카메라 좌표로 옮기는 pose")],
                ["v", t("new term: direction of the first ray in the second camera frame", "새로 추가된 항. 둘째 카메라 좌표로 나타낸 첫 광선의 방향")],
                ["a,\\ c", t("new term: coefficients of two linear equations for the inverse depth", "새로 추가된 항. inverse depth에 대한 linear 방정식 두 개의 계수")],
                ["\\rho", t("inverse depth in the first camera", "첫 카메라에서의 inverse depth")],
            ]}/>
            <Proof title={t("Derivation of the two equations", "두 방정식의 유도")}>
                <T
                    en={<p>
                        The third component of <InlineMath math="v + \rho t"/> is the common factor, so{" "}
                        <InlineMath math="q_x (v_z + \rho t_z) = v_x + \rho t_x"/>. Collecting <InlineMath math="\rho"/> gives{" "}
                        <InlineMath math="\rho\,(q_x t_z - t_x) = v_x - q_x v_z"/>, and the second component gives the same
                        with <InlineMath math="y"/>. The formula is the least-squares solution of both. It fails only for{" "}
                        <InlineMath math="a = 0"/>, when <InlineMath math="q"/> is the epipole{" "}
                        <InlineMath math="(t_x/t_z,\, t_y/t_z)"/>. In the example of the first section,{" "}
                        <InlineMath math="t = (-1, 0, 0)"/>, <InlineMath math="p = (0.25, 0, 1)"/> and{" "}
                        <InlineMath math="q = (-0.25, 0, 1)"/> give <InlineMath math="a = (1, 0)"/>,{" "}
                        <InlineMath math="c = (0.5, 0)"/> and <InlineMath math="\rho = 0.5"/>, the depth 2 m.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="v + \rho t"/>의 셋째 성분이 공통 배수이므로 <InlineMath math="q_x (v_z + \rho t_z) = v_x + \rho t_x"/>다.{" "}
                        <InlineMath math="\rho"/>로 묶으면 <InlineMath math="\rho\,(q_x t_z - t_x) = v_x - q_x v_z"/>이고, 둘째 성분에서{" "}
                        <InlineMath math="y"/>에 대한 같은 식이 나온다. 위의 식은 두 방정식의 least-squares 해다. <InlineMath math="a = 0"/>, 곧{" "}
                        <InlineMath math="q"/>가 epipole <InlineMath math="(t_x/t_z,\, t_y/t_z)"/>일 때만 쓸 수 없다. 첫 섹션의 예제에서는{" "}
                        <InlineMath math="t = (-1, 0, 0)"/>, <InlineMath math="p = (0.25, 0, 1)"/>, <InlineMath math="q = (-0.25, 0, 1)"/>이므로{" "}
                        <InlineMath math="a = (1, 0)"/>, <InlineMath math="c = (0.5, 0)"/>이고 <InlineMath math="\rho = 0.5"/>, 곧 깊이 2 m가 나온다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    The depths in the two cameras are <InlineMath math="1/\rho"/> and{" "}
                    <InlineMath math="(v_z + \rho t_z)/\rho"/>. Testing both for a positive sign needs no singular value
                    decomposition, and the page <PageLink slug="epipolar_geometry"/> uses this test to choose among the four
                    poses.
                </p>}
                ko={<p>
                    두 카메라에서의 깊이는 <InlineMath math="1/\rho"/>과 <InlineMath math="(v_z + \rho t_z)/\rho"/>다. 두 값의 부호는 singular value
                    decomposition 없이 확인할 수 있으며, <PageLink slug="epipolar_geometry"/> 페이지에서 네 pose 가운데 하나를 고를 때 이 방법을 쓴다.
                </p>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li><InlineMath math="r_k"/> is the <InlineMath math="k"/>-th row of the rotation. Normalized coordinates
                        keep the entries of the rows at a similar size.</li>
                    <li>A singular vector of a matrix with four columns.</li>
                    <li>A point behind a camera comes from a wrong match or from rays that are nearly parallel.</li>
                    <li>Levenberg-Marquardt with three unknowns.</li>
                    <li>The inverse exists if the rays are not parallel.</li>
                </ol>}
                ko={<ol>
                    <li><InlineMath math="r_k"/>는 회전의 <InlineMath math="k"/>번째 행이다. normalized 좌표를 쓰면 행의 원소들이 비슷한 크기가 된다.</li>
                    <li>열이 네 개인 행렬의 singular vector다.</li>
                    <li>카메라 뒤에 놓인 점은 틀린 matching이나 평행에 가까운 광선에서 나온다.</li>
                    <li>미지수가 세 개인 Levenberg-Marquardt다.</li>
                    <li>광선이 평행하지 않으면 역행렬이 존재한다.</li>
                </ol>}
            />
            <T
                en={<p>
                    The cost is linear in the number of cameras, and points are independent of each other as long as the poses
                    are fixed. The covariance assumes that the poses are exact. When poses and points are estimated together,
                    their errors are correlated, and all of them are variables of one least-squares problem
                    (<PageLink slug="bundle_adjustment"/>).
                </p>}
                ko={<p>
                    계산량은 카메라의 수에 비례하고, pose를 고정하면 점마다 따로 계산할 수 있다. 이 covariance는 pose가 정확하다고 가정한 값이다. pose와 점을 함께 추정하면 둘의 오차가 서로
                    상관되므로, 모두 하나의 least-squares 문제의 변수로 둔다(<PageLink slug="bundle_adjustment"/>).
                </p>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    Two parallel cameras see one point. The triangulation is repeated with new pixel noise, and each result is a
                    blue point. The red ellipsoid is the first-order covariance. Errors across the viewing direction are
                    drawn 20 times larger, since they are only a few millimeters. The chart of the density compares the results
                    with a Gaussian in the depth and a Gaussian in the inverse depth. With a small parallax only the second one
                    follows the samples.
                </p>}
                ko={<p>
                    나란한 두 카메라가 점 하나를 본다. 픽셀 noise를 새로 뽑아 triangulation을 되풀이하며, 결과 하나가 파란 점 하나다. 빨간 타원체는 1차 covariance다. 옆 방향의
                    오차는 몇 mm에 지나지 않으므로 20배로 늘여 그린다. density 그래프에서는
                    이 결과를 깊이의 Gaussian, inverse depth의 Gaussian과 비교한다. parallax가 작으면 inverse depth의 Gaussian만 sample과 맞는다.
                </p>}
            />
            <TriangulationDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>visual_geometry/triangulation</code> takes camera poses in the world frame and any number of cameras of
                    at least two. The refinement uses the shared solver of <code>core/least_squares</code>.
                </p>}
                ko={<p>
                    <code>visual_geometry/triangulation</code>은 world frame에서 본 카메라의 pose를 받으며, 카메라는 두 대 이상이면 몇 대든 쓸 수 있다. refinement에는
                    공용 solver인 <code>core/least_squares</code>를 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/triangulation.py", pyTriangulation),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_geometry/triangulation.hpp", cppHeader),
                    file("cpp/src/visual_geometry/triangulation.cpp", cppTriangulation),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    R. I. Hartley, P. Sturm,{" "}
                    <a href="https://doi.org/10.1006/cviu.1997.0547" target="_blank" rel="noopener noreferrer"><em>Triangulation</em></a>,
                    Computer Vision and Image Understanding 68(2):146–157, 1997 — comparison of methods and the global minimum
                    for two views.
                </li>
                <li>
                    J. Civera, A. J. Davison, J. M. M. Montiel,{" "}
                    <a href="https://doi.org/10.1109/TRO.2008.2003276" target="_blank" rel="noopener noreferrer"><em>Inverse Depth
                    Parametrization for Monocular SLAM</em></a>, IEEE Transactions on Robotics 24(5):932–945, 2008 — inverse
                    depth in a filter.
                </li>
                <li>
                    R. Hartley, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1017/CBO9780511811685" target="_blank" rel="noopener noreferrer"><em>Multiple
                    View Geometry in Computer Vision</em></a>, 2nd ed., Cambridge University Press, 2004 — Ch. 12: linear and
                    nonlinear triangulation.
                </li>
            </ol>
        </>
    )
}

export default TriangulationPage
