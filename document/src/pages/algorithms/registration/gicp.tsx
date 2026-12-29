import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import ScanPairDemo from "../../../components/panels/lidar_odometry/ScanPairDemo";
import pyImpl from "../../../../../python/slam/registration/gicp.py?raw";
import pyAlignment from "../../../../../python/slam/core/alignment.py?raw";
import pyTree from "../../../../../python/slam/core/kdtree.py?raw";
import cppHeader from "../../../../../cpp/include/slam/registration/gicp.hpp?raw";
import cppImpl from "../../../../../cpp/src/registration/gicp.cpp?raw";
import cppAlignment from "../../../../../cpp/src/core/alignment.cpp?raw";
import cppTree from "../../../../../cpp/src/core/kdtree.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `# 1 surfaces
tree = k-d tree of the target points
for each point of both scans: n = direction of least spread of its k nearest points

T = initial guess
repeat until the largest component of x is below eps:
    # 2 pairs
    for each source point a_i:
        y_i = T a_i;  b_i = nearest target point within d_max;  e_i = y_i - b_i
        # 3 weights
        M_i = inverse(C_B,i + R C_A,i R^T)
        w_i = robust weight of e_i^T M_i e_i
        # 4 normal equations
        J_i = [ I   -[y_i]x ]
        H += w_i J_i^T M_i J_i;   b -= w_i J_i^T M_i e_i
    # 5 step in the determined directions
    H = sum of lambda_j v_j v_j^T
    x = sum of v_j (v_j^T b) / lambda_j  over  lambda_j > threshold * sum(w) / sigma^2
    T = Exp(x) T`

const GicpPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    <PageLink slug="icp"/> measures how far a source point is from its nearest target point. Two scans of a
                    wall almost never hit the same points of the wall, so a part of this distance lies along the wall and
                    says nothing about the motion. This page derives two residuals that use the orientation of the surface:
                    the distance to the tangent plane (Chen &amp; Medioni, 1992) and the maximum likelihood residual of
                    Generalized ICP (Segal, Haehnel &amp; Thrun, 2009), which contains the other two as special cases. It
                    also derives how to find the directions of motion that the data do not determine.
                </p>}
                ko={<p>
                    <PageLink slug="icp"/>는 source 점에서 가장 가까운 target 점까지의 거리를 줄인다. 그런데 같은 벽을 두 번 스캔해도 벽의 같은 점을 맞히는 일은 거의 없다. 그래서 이 거리에는
                    벽을 따라 벌어진 성분이 섞여 있고, 이 성분은 움직임과 관계가 없다. 이 페이지에서는 표면의 방향을 이용하는 residual 두 가지를 유도한다. 하나는 접평면까지의 거리(Chen &amp;
                    Medioni, 1992)이고, 다른 하나는 앞의 두 residual을 특수한 경우로 포함하는 Generalized ICP의 maximum likelihood residual(Segal, Haehnel &amp; Thrun,
                    2009)이다. 데이터로 정해지지 않는 움직임의 방향을 찾는 방법도 함께 유도한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Given</strong> are two 3D point clouds, the source <InlineMath math="\{a_i\}"/> and the target{" "}
                    <InlineMath math="\{b_j\}"/>, each in the body frame of its own scan, and an initial guess of the motion.{" "}
                    <strong>Sought</strong> is the pose <InlineMath math="T = (R, t) \in SE(3)"/> of the source in the frame
                    of the target. The assumptions are that the scene does not move, that its surfaces are smooth at the
                    distance between neighboring points, and that the guess is close enough for the nearest point to lie on
                    the correct surface. The iteration over pairs, its convergence to a local minimum and the rejection
                    distance <InlineMath math="d_{\max}"/> are those of the previous page.
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 3D point cloud 두 개, source <InlineMath math="\{a_i\}"/>와 target <InlineMath math="\{b_j\}"/>, 그리고 움직임의
                    initial guess다. 두 점 집합은 각자 자기 스캔의 body frame에서 나타낸다. <strong>구하는 것</strong>은 target의 frame에서 본 source의 pose{" "}
                    <InlineMath math="T = (R, t) \in SE(3)"/>다. 가정은 세 가지다. 장면은 움직이지 않는다. 이웃한 점 사이의 거리에서 표면은 매끄럽다. initial guess가 충분히 가까워서
                    closest point가 올바른 표면 위에 있다. 짝을 다시 찾으며 반복하는 구조와 local minimum으로의 수렴, 짝을 버리는 거리 <InlineMath math="d_{\max}"/>는 앞 페이지와 같다.
                </p>}
            />

            <h2>{t("The Point-to-Plane Residual", "Point-to-plane residual")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="y_i = R a_i + t"/> be a source point under the current pose,{" "}
                    <InlineMath math="b_i"/> its nearest target point and <InlineMath math="n_i"/> the unit normal of the
                    target surface at <InlineMath math="b_i"/>. The point-to-plane residual is the component of the
                    difference along the normal:
                </p>}
                ko={<p>
                    현재 pose로 옮긴 source 점을 <InlineMath math="y_i = R a_i + t"/>, 가장 가까운 target 점을 <InlineMath math="b_i"/>,{" "}
                    <InlineMath math="b_i"/>에서 target 표면의 unit normal을 <InlineMath math="n_i"/>라고 하자. point-to-plane residual은 두 점의 차이에서 normal 방향의 성분만
                    남긴 것이다.
                </p>}
            />
            <BlockMath math="r_i(T) = n_i^\top e_i, \qquad e_i = R a_i + t - b_i, \qquad E(T) = \frac{1}{\sigma^2}\sum_i r_i(T)^2"/>
            <Terms items={[
                ["r_i", t("new term: signed distance of the moved source point from the tangent plane at its pair", "새로 추가된 항. 옮긴 source 점에서, 짝지은 점의 접평면까지의 부호 있는 거리")],
                ["n_i", t("new term: unit normal of the target surface at the paired point", "새로 추가된 항. 짝지은 점에서 target 표면의 unit normal")],
                ["e_i", t("new term: difference between the moved source point and its pair", "새로 추가된 항. 옮긴 source 점과 짝지은 점의 차이")],
                ["a_i,\\ b_i", t("source point, and its nearest target point under the current pose", "source 점과, 현재 pose에서 가장 가까운 target 점")],
                ["R,\\ t", t("rotation and translation of the sought pose T", "구하는 pose T의 회전과 병진")],
                ["\\sigma", t("standard deviation of the distance along the normal (m)", "normal 방향 거리의 표준편차 (m)")],
                ["E", t("cost to be minimized", "최소로 만들 비용")],
            ]}/>
            <T
                en={<p>
                    A plane has the same normal and the same offset at each of its points, so{" "}
                    <InlineMath math="r_i"/> does not depend on which point of the plane was paired. A source point may slide
                    along the wall without any cost. In two dimensions this is the point-to-line residual of the previous
                    page.
                </p>}
                ko={<p>
                    한 평면 위에서는 어느 점에서나 normal과 offset이 같으므로, <InlineMath math="r_i"/>는 평면의 어느 점과 짝지었는지에 따라 달라지지 않는다. source 점이 벽을 따라 미끄러져도 비용은 그대로다.
                    2차원에서는 앞 페이지의 point-to-line residual이 된다.
                </p>}
            />

            <h2>{t("The Normal Equations", "Normal equation")}</h2>
            <T
                en={<p>
                    The rotation makes the residual nonlinear in 3D, and no closed-form solution is known for general
                    normals. Gauss-Newton is used instead (<PageLink slug="nonlinear_least_squares"/>). The pose is changed by
                    a twist <InlineMath math="x = (\rho, \phi)"/> on the left, <InlineMath math="T \leftarrow \operatorname{Exp}(x)\,T"/>{" "}
                    (<PageLink slug="lie_groups"/>). To first order a point moves by{" "}
                    <InlineMath math="\rho + \phi \times y_i"/>:
                </p>}
                ko={<p>
                    3D에서는 회전 때문에 residual이 nonlinear이고, normal이 임의의 방향일 때 알려진 closed-form solution이 없다. 그래서 Gauss-Newton을 쓴다(
                    <PageLink slug="nonlinear_least_squares"/>). pose는 왼쪽에 twist <InlineMath math="x = (\rho, \phi)"/>를 곱해{" "}
                    <InlineMath math="T \leftarrow \operatorname{Exp}(x)\,T"/>로 바꾼다(<PageLink slug="lie_groups"/>). 1차 근사로 점은{" "}
                    <InlineMath math="\rho + \phi \times y_i"/>만큼 움직인다.
                </p>}
            />
            <BlockMath math="\begin{aligned} e_i(x) &\approx e_i + \rho + \phi \times y_i = e_i + J_i\,x, \qquad J_i = \begin{bmatrix} I & -[y_i]_\times \end{bmatrix} \\ r_i(x) &\approx r_i + n_i^\top J_i\,x = r_i + \begin{bmatrix} n_i^\top & (y_i \times n_i)^\top \end{bmatrix} x \end{aligned}"/>
            <Terms items={[
                ["x = (\\rho, \\phi)", t("new term: change of the pose: translation (m) and rotation vector (rad), in the target frame", "새로 추가된 항. pose의 변화. 병진(m)과 rotation vector(rad)이며 target frame에서 나타낸다")],
                ["J_i", t("new term: 3 × 6 Jacobian of the moved point with respect to x", "새로 추가된 항. 옮긴 점을 x로 미분한 3 × 6 Jacobian")],
                ["y_i", t("source point under the current pose", "현재 pose로 옮긴 source 점")],
                ["[y]_\\times", t("skew-symmetric matrix with [y]× φ = y × φ", "[y]× φ = y × φ인 skew-symmetric 행렬")],
                ["e_i,\\ r_i", t("difference of the pair and its component along the normal", "짝지은 두 점의 차이와 그 normal 방향 성분")],
                ["n_i", t("unit normal at the paired target point", "짝지은 target 점의 unit normal")],
            ]}/>
            <T
                en={<p>
                    The second row uses <InlineMath math="n^\top(\phi \times y) = \phi^\top (y \times n)"/>. Setting the
                    gradient of the linearized cost to zero gives the 6 × 6 normal equations. They have the same form for
                    every residual on this page, with a symmetric 3 × 3 matrix <InlineMath math="M_i"/> that says how much
                    each direction of <InlineMath math="e_i"/> counts:
                </p>}
                ko={<p>
                    둘째 줄에는 <InlineMath math="n^\top(\phi \times y) = \phi^\top (y \times n)"/>을 썼다. 선형화한 비용의 gradient를 0으로 두면 6 × 6 normal equation이 된다. 이
                    페이지의 residual은 모두 같은 꼴로 쓸 수 있다. 차이는 <InlineMath math="e_i"/>의 어느 방향을 얼마나 세는지 정하는 3 × 3 대칭행렬 <InlineMath math="M_i"/>뿐이다.
                </p>}
            />
            <BlockMath math="H x = b, \qquad H = \sum_i w_i\, J_i^\top M_i J_i, \qquad b = -\sum_i w_i\, J_i^\top M_i e_i"/>
            <Terms items={[
                ["H", t("new term: 6 × 6 information matrix of the pose, positive semidefinite", "새로 추가된 항. pose의 6 × 6 information matrix이며 positive semidefinite다")],
                ["b", t("new term: negative gradient of half the cost", "새로 추가된 항. 비용의 절반을 미분한 gradient에 −1을 곱한 것")],
                ["M_i", <T en={<>new term: information matrix of the difference. <InlineMath math="M_i = I/\sigma^2"/> for point-to-point and <InlineMath math="M_i = n_i n_i^\top/\sigma^2"/> for point-to-plane</>} ko={<>새로 추가된 항. 두 점의 차이의 information matrix. point-to-point에서는 <InlineMath math="M_i = I/\sigma^2"/>, point-to-plane에서는 <InlineMath math="M_i = n_i n_i^\top/\sigma^2"/>다</>}/>],
                ["w_i", t("robust weight of the pair, 1 without a robust loss", "짝의 robust weight. robust loss를 쓰지 않으면 1이다")],
                ["J_i,\\ e_i,\\ x", t("Jacobian and difference of the pair, and the sought change of the pose", "짝의 Jacobian과 두 점의 차이, 구하는 pose의 변화")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> A robot stands in the middle of a corridor along x. The side walls are at{" "}
                    <InlineMath math="y = \pm 1.25"/> m, the floor and the ceiling at <InlineMath math="z = \pm 1.35"/> m.
                    Take eight points on the walls at <InlineMath math="x = \pm 4, z = \pm 1"/>, with{" "}
                    <InlineMath math="n = (0, 1, 0)"/>, and eight on the floor and the ceiling at{" "}
                    <InlineMath math="x = \pm 4, y = \pm 0.5"/>, with <InlineMath math="n = (0, 0, 1)"/>. The rows are{" "}
                    <InlineMath math="(0, 1, 0, -z, 0, x)"/> and <InlineMath math="(0, 0, 1, y, -x, 0)"/>. All mixed products
                    cancel by symmetry, and <InlineMath math="H_{\phi_x\phi_x} = 8 \cdot 1^2 + 8 \cdot 0.5^2 = 10"/>:
                </p>}
                ko={<p>
                    <strong>예제.</strong> 로봇이 x 방향으로 뻗은 복도의 가운데에 있다. 옆벽은 <InlineMath math="y = \pm 1.25"/> m, 바닥과 천장은 <InlineMath math="z = \pm 1.35"/>{" "}
                    m에 있다. 옆벽에서 <InlineMath math="x = \pm 4, z = \pm 1"/>인 점 여덟 개를 잡으면 <InlineMath math="n = (0, 1, 0)"/>이고, 바닥과 천장에서{" "}
                    <InlineMath math="x = \pm 4, y = \pm 0.5"/>인 점 여덟 개를 잡으면 <InlineMath math="n = (0, 0, 1)"/>이다. Jacobian의 행은{" "}
                    <InlineMath math="(0, 1, 0, -z, 0, x)"/>와 <InlineMath math="(0, 0, 1, y, -x, 0)"/>이다. 서로 다른 성분의 곱은 대칭이라 모두 상쇄되고,{" "}
                    <InlineMath math="H_{\phi_x\phi_x} = 8 \cdot 1^2 + 8 \cdot 0.5^2 = 10"/>이다.
                </p>}
            />
            <BlockMath math="\sigma^2 H_{\text{corridor}} = \operatorname{diag}(0,\ 8,\ 8,\ 10,\ 128,\ 128), \qquad \sigma^2 H_{\text{end wall}} = \operatorname{diag}(4,\ 8,\ 8,\ 10,\ 129,\ 129)"/>
            <Terms items={[
                ["H_{\\text{corridor}}", <T en={<>information matrix of the sixteen points, in the order <InlineMath math="(\rho_x, \rho_y, \rho_z, \phi_x, \phi_y, \phi_z)"/></>} ko={<>점 16개의 information matrix. 순서는 <InlineMath math="(\rho_x, \rho_y, \rho_z, \phi_x, \phi_y, \phi_z)"/>다</>}/>],
                ["H_{\\text{end wall}}", <T en={<>the same with four more points at <InlineMath math="x = 12, y = \pm 0.5, z = \pm 0.5"/> on an end wall with <InlineMath math="n = (1, 0, 0)"/></>} ko={<>끝 벽의 점 네 개 <InlineMath math="x = 12, y = \pm 0.5, z = \pm 0.5"/>, <InlineMath math="n = (1, 0, 0)"/>를 더한 것</>}/>],
                ["\\sigma", t("standard deviation of the distance along the normal", "normal 방향 거리의 표준편차")],
            ]}/>
            <T
                en={<p>
                    The first entry is zero because no normal has an x component. The motion along the corridor does not
                    change any residual, and <InlineMath math="H"/> cannot be inverted. Four points on an end wall are
                    enough to remove the singularity.
                </p>}
                ko={<p>
                    첫 성분이 0인 것은 x 성분이 있는 normal이 하나도 없기 때문이다. 복도 방향으로 움직여도 residual이 하나도 바뀌지 않으며, <InlineMath math="H"/>의 역행렬이 없다. 끝 벽의 점 네 개만 더해도
                    singular가 아니게 된다.
                </p>}
            />

            <h2>{t("Normals from Neighboring Points", "이웃한 점으로 구하는 normal")}</h2>
            <T
                en={<p>
                    A LiDAR returns points and no normals. The normal at a point is estimated from its{" "}
                    <InlineMath math="k"/> nearest neighbors in the same scan. The plane that minimizes the sum of squared
                    distances to them passes through their mean, and its normal minimizes{" "}
                    <InlineMath math="n^\top S\, n"/> over unit vectors:
                </p>}
                ko={<p>
                    LiDAR는 점만 돌려주고 normal은 주지 않는다. 그래서 같은 스캔에서 가장 가까운 점 <InlineMath math="k"/>개로 normal을 추정한다. 이 점들까지의 거리 제곱합이 가장 작은 평면은 점들의 평균을
                    지나고, 그 normal은 unit vector 중에서 <InlineMath math="n^\top S\, n"/>을 최소로 만드는 것이다.
                </p>}
            />
            <BlockMath math="S = \frac{1}{k}\sum_{j=1}^{k} (p_j - \bar p)(p_j - \bar p)^\top = \sum_{m=1}^{3} \lambda_m v_m v_m^\top, \qquad \lambda_1 \ge \lambda_2 \ge \lambda_3, \qquad n = v_3"/>
            <Terms items={[
                ["S", t("new term: covariance of the neighborhood", "새로 추가된 항. 이웃한 점들의 covariance")],
                ["p_j,\\ \\bar p", t("the k nearest points, the point itself included, and their mean", "자기 자신을 포함한 가장 가까운 점 k개와 그 평균")],
                ["\\lambda_m,\\ v_m", t("eigenvalues of S and their unit eigenvectors", "S의 eigenvalue와 unit eigenvector")],
                ["n", t("estimated normal. Its sign is arbitrary and does not affect the squared residuals", "추정한 normal. 부호는 정해지지 않으며 residual의 제곱에는 영향이 없다")],
            ]}/>
            <T
                en={<>
                    <p>
                        By the Rayleigh quotient the minimum is <InlineMath math="\lambda_3"/>, attained at the eigenvector of
                        the smallest eigenvalue. The choice of <InlineMath math="k"/> is a compromise. With range noise{" "}
                        <InlineMath math="\sigma_r"/> and a neighborhood whose points spread with the standard deviation{" "}
                        <InlineMath math="s"/> along a direction in the surface, the normal tilts in that direction by a
                        random angle of standard deviation about <InlineMath math="\sigma_r / (s\sqrt{k})"/>, the error of the
                        slope of a fitted line. With <InlineMath math="\sigma_r = 0.02"/> m, <InlineMath math="s = 0.3"/> m
                        and <InlineMath math="k = 20"/> this is 0.015 rad, or 0.9°. A larger <InlineMath math="k"/> reduces it
                        and mixes the points of two walls near a corner.
                    </p>
                    <p>
                        A spinning LiDAR spreads its points unevenly: they are dense along a ring and far apart between
                        rings. If all <InlineMath math="k"/> neighbors lie on one ring, they form a line,{" "}
                        <InlineMath math="\lambda_2 \approx \lambda_3"/>, and the normal is arbitrary around that line.
                        Segal et al. used <InlineMath math="k = 20"/>, and so does the implementation here. In five
                        scans of the hall the median error of the normals is 3.7° with <InlineMath math="k = 10"/> and 3.0°
                        with <InlineMath math="k = 20"/>. About 17% of them are wrong by more than 10° in both cases.
                    </p>
                </>}
                ko={<>
                    <p>
                        Rayleigh quotient의 성질에 따라 최솟값은 <InlineMath math="\lambda_3"/>이고, 가장 작은 eigenvalue의 eigenvector에서 얻는다. <InlineMath math="k"/>는 두 가지를
                        절충해 정한다. range noise가 <InlineMath math="\sigma_r"/>이고 이웃한 점들이 표면의 한 방향으로 표준편차 <InlineMath math="s"/>만큼 퍼져 있으면, normal은 그 방향으로
                        표준편차 약 <InlineMath math="\sigma_r / (s\sqrt{k})"/>의 각도만큼 기운다. 직선을 맞출 때 기울기의 오차와 같은 식이다. <InlineMath math="\sigma_r = 0.02"/> m,{" "}
                        <InlineMath math="s = 0.3"/> m, <InlineMath math="k = 20"/>이면 0.015 rad, 곧 0.9°다. <InlineMath math="k"/>를 키우면 이 오차는 줄지만 모서리 근처에서 두 벽의 점이
                        섞인다.
                    </p>
                    <p>
                        회전하는 LiDAR의 점은 고르게 퍼져 있지 않다. 한 ring 안에서는 촘촘하고 ring 사이는 멀다. 이웃한 점 <InlineMath math="k"/>개가 모두 한 ring에 있으면 점들이 직선을 이루어{" "}
                        <InlineMath math="\lambda_2 \approx \lambda_3"/>이 되고, normal은 그 직선 둘레의 아무 방향이나 될 수 있다. Segal et al.은 <InlineMath math="k = 20"/>을 썼고 여기의
                        구현도 같다. 홀의 스캔 다섯 개에서 normal 오차의 median은 <InlineMath math="k = 10"/>이면 3.7°, <InlineMath math="k = 20"/>이면 3.0°다. 두 경우 모두 약 17%의 점에서
                        10° 넘게 틀린다.
                    </p>
                </>}
            />

            <h2>{t("Robust Weights", "Robust weight")}</h2>
            <T
                en={<p>
                    Some source points have no counterpart in the target, because they were hidden or out of range. The
                    distance <InlineMath math="d_{\max}"/> removes the pairs that are far apart. A robust loss reduces the
                    influence of the remaining ones gradually. With the squared error <InlineMath math="q = e^\top M e"/> the
                    Cauchy loss gives
                </p>}
                ko={<p>
                    가려졌거나 측정 범위를 벗어난 점처럼, source의 어떤 점은 target에 대응하는 점이 없다. 거리 <InlineMath math="d_{\max}"/>는 멀리 떨어진 짝을 없앤다. robust loss는 남은 짝의 영향을
                    오차에 따라 줄인다. 제곱 오차를 <InlineMath math="q = e^\top M e"/>라고 할 때 Cauchy loss와 그 weight는 다음과 같다.
                </p>}
            />
            <BlockMath math="\rho_c(q) = c \log\Bigl(1 + \frac{q}{c}\Bigr), \qquad w = \rho_c'(q) = \frac{c}{c + q}"/>
            <Terms items={[
                ["q", <T en={<>new term: squared error <InlineMath math="e^\top M e"/> of a pair, without unit</>} ko={<>새로 추가된 항. 짝의 제곱 오차 <InlineMath math="e^\top M e"/>. 단위가 없다</>}/>],
                ["\\rho_c", t("new term: Cauchy loss, close to q for small errors and logarithmic for large ones", "새로 추가된 항. Cauchy loss. 오차가 작으면 q에 가깝고 크면 로그로 커진다")],
                ["c", t("new term: threshold. A pair with q = c has the weight 1/2", "새로 추가된 항. threshold. q = c인 짝의 weight는 1/2이다")],
                ["w", t("weight that enters the normal equations", "normal equation에 들어가는 weight")],
            ]}/>
            <T
                en={<p>
                    Solving the weighted normal equations with weights from the last iterate is iteratively reweighted least
                    squares, whose decrease of the robust cost is proved in <PageLink slug="robust_backend"/>. In a test
                    where a tenth of the source points lies on an object that the target does not contain, the weight
                    removes most of the error. The scenarios of this page have a static scene, so they are run without it.
                </p>}
                ko={<p>
                    앞 iterate의 오차로 weight를 정하고 normal equation을 푸는 방법이 iteratively reweighted least squares다. robust 비용이 줄어든다는 증명은{" "}
                    <PageLink slug="robust_backend"/>에 있다. source 점의 10분의 1이 target에 없는 물체 위에 있는 시험에서는 이 weight로 오차가 대부분 없어졌다. 이 페이지의 시나리오는 장면이 정지해 있으므로
                    weight를 쓰지 않는다.
                </p>}
            />

            <h2>Generalized ICP</h2>
            <T
                en={<p>
                    Point-to-plane uses the surface of the target only. Generalized ICP models both points as noisy samples of
                    a surface. Each pair consists of Gaussian measurements of two true points that correspond exactly under
                    the true pose <InlineMath math="T^*"/>:
                </p>}
                ko={<p>
                    point-to-plane은 target의 표면만 쓴다. Generalized ICP에서는 두 점을 모두 표면을 측정한 noise 있는 sample로 본다. 짝지은 두 측정은 실제 pose <InlineMath math="T^*"/>에서
                    정확히 겹치는 두 참점을 Gaussian noise와 함께 측정한 값이다.
                </p>}
            />
            <BlockMath math="a_i \sim \mathcal N(\hat a_i,\ C_i^A), \qquad b_i \sim \mathcal N(\hat b_i,\ C_i^B), \qquad \hat b_i = R^* \hat a_i + t^*"/>
            <Terms items={[
                ["a_i,\\ b_i", t("measured source point and its paired target point", "측정한 source 점과 짝지은 target 점")],
                ["\\hat a_i,\\ \\hat b_i", t("new term: true points behind the measurements", "새로 추가된 항. 측정 뒤에 있는 참점")],
                ["C_i^A,\\ C_i^B", t("new term: covariances of the two measurements, each in its own frame", "새로 추가된 항. 두 측정의 covariance. 각자 자기 frame에서 나타낸다")],
                ["R^*,\\ t^*", t("rotation and translation of the true pose", "실제 pose의 회전과 병진")],
            ]}/>
            <T
                en={<p>
                    The difference is a linear function of two independent Gaussian vectors. Its mean is zero under the true
                    pose, and the covariances add. The maximum likelihood estimate follows from the negative logarithm of the
                    density:
                </p>}
                ko={<p>
                    두 점의 차이는 독립인 Gaussian vector 두 개의 선형 함수다. 실제 pose에서는 평균이 0이고 covariance는 두 항의 합이다. density에 −log를 취하면 maximum likelihood 추정을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{aligned} e_i(T^*) &\sim \mathcal N\bigl(0,\ C_i^B + R^* C_i^A R^{*\top}\bigr) \\ T_{\mathrm{ML}} &= \arg\min_T \sum_i e_i(T)^\top \underbrace{\bigl(C_i^B + R\,C_i^A R^\top\bigr)^{-1}}_{M_i}\, e_i(T) \end{aligned}"/>
            <Terms items={[
                ["e_i(T)", <T en={<>difference <InlineMath math="R a_i + t - b_i"/> of the pair under the pose <InlineMath math="T"/></>} ko={<>pose <InlineMath math="T"/>에서 짝지은 두 점의 차이 <InlineMath math="R a_i + t - b_i"/></>}/>],
                ["M_i", t("information matrix of the difference, which enters the normal equations", "두 점의 차이의 information matrix. normal equation에 들어간다")],
                ["C_i^A,\\ C_i^B", t("covariances of the source point and of the target point", "source 점과 target 점의 covariance")],
                ["T_{\\mathrm{ML}}", t("new term: maximum likelihood pose for the given pairs", "새로 추가된 항. 주어진 짝에 대한 maximum likelihood pose")],
            ]}/>
            <T
                en={<p>
                    Two terms are left out here, as in the paper. The density also contains{" "}
                    <InlineMath math="\log\det(C_i^B + R C_i^A R^\top)"/>, which depends on <InlineMath math="R"/>, and the
                    derivative of <InlineMath math="M_i"/> with respect to <InlineMath math="R"/> is ignored in each
                    iteration. The nearest neighbor is still found by the Euclidean distance, so that a k-d tree can be used.
                </p>}
                ko={<p>
                    여기서는 논문과 같이 두 항을 뺐다. density에는 <InlineMath math="R"/>에 따라 달라지는 <InlineMath math="\log\det(C_i^B + R C_i^A R^\top)"/>도 있다. 또한 반복마다{" "}
                    <InlineMath math="M_i"/>를 <InlineMath math="R"/>로 미분한 항을 무시한다. 짝은 여전히 Euclidean distance로 찾는다. 그래야 k-d tree를 쓸 수 있다.
                </p>}
            />
            <Proof title={t("Point-to-point and point-to-plane are special cases", "Point-to-point와 point-to-plane은 특수한 경우다")}>
                <T
                    en={<p>
                        Step 1. Set <InlineMath math="C_i^A = 0"/> and <InlineMath math="C_i^B = \sigma^2 I"/>. Then{" "}
                        <InlineMath math="M_i = I/\sigma^2"/>, the cost is <InlineMath math="\sum_i \|e_i\|^2/\sigma^2"/>, and
                        its minimizer is that of point-to-point ICP.
                    </p>}
                    ko={<p>
                        1단계. <InlineMath math="C_i^A = 0"/>, <InlineMath math="C_i^B = \sigma^2 I"/>로 두면 <InlineMath math="M_i = I/\sigma^2"/>이다. 비용은{" "}
                        <InlineMath math="\sum_i \|e_i\|^2/\sigma^2"/>이고, 이를 최소로 만드는 pose는 point-to-point ICP의 해와 같다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 2. Keep <InlineMath math="C_i^A = 0"/>. Give the target point the variance{" "}
                        <InlineMath math="\sigma^2"/> along its normal and <InlineMath math="\tau^2"/> in the surface. The two
                        projectors <InlineMath math="n n^\top"/> and <InlineMath math="I - n n^\top"/> are orthogonal, so the
                        inverse is taken in each part:
                    </p>}
                    ko={<p>
                        2단계. <InlineMath math="C_i^A = 0"/>은 그대로 두고, target 점의 분산을 normal 방향으로 <InlineMath math="\sigma^2"/>, 표면 안에서{" "}
                        <InlineMath math="\tau^2"/>으로 둔다. projector <InlineMath math="n n^\top"/>와 <InlineMath math="I - n n^\top"/>는 서로 직교하므로 부분마다 역을 취하면 된다.
                    </p>}
                />
                <BlockMath math="C_i^B = \sigma^2\, n n^\top + \tau^2 (I - n n^\top) \quad\Longrightarrow\quad M_i = \frac{1}{\sigma^2}\, n n^\top + \frac{1}{\tau^2}(I - n n^\top)"/>
                <Terms items={[
                    ["\\sigma,\\ \\tau", t("standard deviation along the normal, and new term: inside the surface", "normal 방향의 표준편차. 새로 추가된 항 τ는 표면 안에서의 표준편차다")],
                    ["n", t("unit normal of the target surface at the pair", "짝지은 점에서 target 표면의 unit normal")],
                    ["C_i^B,\\ M_i", t("covariance of the target point and information matrix of the difference", "target 점의 covariance와, 두 점의 차이의 information matrix")],
                ]}/>
                <T
                    en={<p>
                        Step 3. Let <InlineMath math="\tau \to \infty"/>: the position inside the surface becomes unknown,
                        and
                    </p>}
                    ko={<p>
                        3단계. <InlineMath math="\tau \to \infty"/>로 보내면 표면 안에서의 위치를 전혀 모르는 경우가 되고, 비용은 다음 값으로 수렴한다.
                    </p>}
                />
                <BlockMath math="e_i^\top M_i\, e_i = \frac{(n^\top e_i)^2}{\sigma^2} + \frac{\|(I - n n^\top) e_i\|^2}{\tau^2} \ \longrightarrow\ \frac{(n^\top e_i)^2}{\sigma^2}"/>
                <Terms items={[
                    ["n^\\top e_i", t("distance to the tangent plane, the point-to-plane residual", "접평면까지의 거리, 곧 point-to-plane residual")],
                    ["(I - n n^\\top)\\,e_i", t("component of the difference along the surface", "두 점의 차이에서 표면을 따르는 성분")],
                    ["\\sigma,\\ \\tau", t("standard deviations along the normal and inside the surface", "normal 방향과 표면 안에서의 표준편차")],
                ]}/>
                <T
                    en={<p>
                        This is the point-to-plane cost. The covariance itself has no limit, so point-to-plane is a limiting
                        case and not a member of the family. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        이 값이 point-to-plane의 비용이다. covariance 자체는 수렴하지 않으므로 point-to-plane은 극한으로만 얻는다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <h3>{t("The Covariance of a Surface Point", "표면 위 점의 covariance")}</h3>
            <T
                en={<p>
                    For scans of surfaces Segal et al. give both points a small variance <InlineMath math="\varepsilon"/>{" "}
                    along the normal and the variance 1 inside the surface, since a scan samples the surface at an unknown
                    place. Only the normals enter:
                </p>}
                ko={<p>
                    스캔은 표면의 어디를 맞혔는지 모르는 sample이다. 그래서 Segal et al.은 두 점 모두에 normal 방향으로는 작은 분산 <InlineMath math="\varepsilon"/>을, 표면 안에서는 분산 1을 준다. 그러면 normal만
                    알면 된다.
                </p>}
            />
            <BlockMath math="C = I - (1 - \varepsilon)\, n n^\top, \qquad M = \Bigl( 2I - (1-\varepsilon)\bigl( n_B n_B^\top + \tilde n_A \tilde n_A^\top \bigr) \Bigr)^{-1}, \qquad \tilde n_A = R\, n_A"/>
            <Terms items={[
                ["\\varepsilon", <T en={<>new term: variance along the normal. The code uses <InlineMath math="\varepsilon = \sigma^2"/> with <InlineMath math="\sigma = 0.03"/> m</>} ko={<>새로 추가된 항. normal 방향의 분산. 코드에서는 <InlineMath math="\sigma = 0.03"/> m로 두고 <InlineMath math="\varepsilon = \sigma^2"/>을 쓴다</>}/>],
                ["n_A,\\ n_B", t("unit normals at the source point and at the target point, each in its own frame", "source 점과 target 점의 unit normal. 각자 자기 frame에서 나타낸다")],
                ["\\tilde n_A", t("new term: source normal turned into the target frame", "새로 추가된 항. target frame으로 돌린 source의 normal")],
                ["C,\\ M", t("covariance of one surface point, and information matrix of the pair", "표면 위 점 하나의 covariance와 짝의 information matrix")],
            ]}/>
            <T
                en={<p>
                    Replacing the eigenvalues of a measured covariance by fixed ones also avoids the inversion of a nearly
                    singular matrix, for which <PageLink slug="ndt"/> uses a lower bound. The eigenvalues of{" "}
                    <InlineMath math="M^{-1}"/> show how two normals that differ by the angle <InlineMath math="\theta"/>{" "}
                    share the information. The matrix <InlineMath math="n_B n_B^\top + \tilde n_A \tilde n_A^\top"/> has the
                    eigenvectors <InlineMath math="n_B \pm \tilde n_A"/> with the eigenvalues{" "}
                    <InlineMath math="1 \pm \cos\theta"/>, and it vanishes on <InlineMath math="n_B \times \tilde n_A"/>:
                </p>}
                ko={<p>
                    측정한 covariance의 eigenvalue를 정해진 값으로 바꾸면 거의 singular인 행렬을 뒤집는 일도 피한다. <PageLink slug="ndt"/>에서는 같은 이유로 eigenvalue에 하한을 둔다.{" "}
                    <InlineMath math="M^{-1}"/>의 eigenvalue를 보면 두 normal이 각도 <InlineMath math="\theta"/>만큼 어긋날 때 information이 어떻게 달라지는지 알 수 있다.{" "}
                    <InlineMath math="n_B n_B^\top + \tilde n_A \tilde n_A^\top"/>의 eigenvector는 <InlineMath math="n_B \pm \tilde n_A"/>이고 eigenvalue는{" "}
                    <InlineMath math="1 \pm \cos\theta"/>다. <InlineMath math="n_B \times \tilde n_A"/> 방향에서는 0이다.
                </p>}
            />
            <BlockMath math="\operatorname{eig}(M^{-1}) = \Bigl\{\ 2 - (1-\varepsilon)(1 + \cos\theta),\quad 2 - (1-\varepsilon)(1 - \cos\theta),\quad 2\ \Bigr\}"/>
            <Terms items={[
                ["\\theta", t("new term: angle between the two normals under the current pose", "새로 추가된 항. 현재 pose에서 두 normal 사이의 각도")],
                ["\\varepsilon", t("variance along the normal", "normal 방향의 분산")],
                ["\\operatorname{eig}(M^{-1})", t("variances of the difference along the sum of the normals, along their difference, and along the line where the planes meet", "두 normal의 합, 차, 두 평면이 만나는 직선 방향으로 두 점의 차이가 갖는 분산")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> With <InlineMath math="\varepsilon = 0.0009"/> and equal normals the
                        information along the normal is <InlineMath math="1/0.0018 = 556"/> and in the surface{" "}
                        <InlineMath math="1/2"/>. At <InlineMath math="\theta = 10°"/> the first eigenvalue is{" "}
                        <InlineMath math="2 - 0.9991 \cdot 1.98481 = 0.0170"/>, and the information falls to 59. At{" "}
                        <InlineMath math="\theta = 90°"/>, a floor point paired with a wall point, all three are at most 1.
                        Such a pair has practically no weight against a correct one. Point-to-plane would count it fully.
                    </p>
                    <p>
                        The cost is the length of <InlineMath math="e"/> measured with <InlineMath math="M"/>, so only the
                        ratio of the two variances matters. A small <InlineMath math="\varepsilon"/> approaches a
                        plane-to-plane distance and makes the result sensitive to errors of the normals. A value near 1
                        returns to point-to-point.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="\varepsilon = 0.0009"/>이고 두 normal이 같으면 information은 normal 방향으로 <InlineMath math="1/0.0018 = 556"/>, 표면
                        안에서 <InlineMath math="1/2"/>이다. <InlineMath math="\theta = 10°"/>이면 첫 eigenvalue가{" "}
                        <InlineMath math="2 - 0.9991 \cdot 1.98481 = 0.0170"/>이 되어 information이 59로 줄어든다. 바닥의 점이 벽의 점과 짝지어진 <InlineMath math="\theta = 90°"/>에서는 셋 다 1
                        이하다. 이런 짝은 올바른 짝에 비해 사실상 weight가 없다. point-to-plane이라면 이 짝도 그대로 반영한다.
                    </p>
                    <p>
                        비용은 <InlineMath math="M"/>으로 잰 <InlineMath math="e"/>의 길이이므로 두 분산의 비만 결과에 영향을 준다. <InlineMath math="\varepsilon"/>이 작으면 평면 사이의 거리에 가까워지고
                        normal의 오차에 민감해진다. 1에 가까우면 point-to-point로 돌아간다.
                    </p>
                </>}
            />

            <h2>{t("Directions That the Data Do Not Determine", "데이터로 정해지지 않는 방향")}</h2>
            <T
                en={<p>
                    In the corridor example the first row of <InlineMath math="H"/> is zero. With real normals it is only
                    small, and the step along the corridor becomes a small random number divided by another. The
                    eigendecomposition <InlineMath math="H = \sum_j \lambda_j v_j v_j^\top"/> separates the directions. A step{" "}
                    <InlineMath math="x"/> along the unit vector <InlineMath math="v_j"/> raises the linearized cost by{" "}
                    <InlineMath math="\lambda_j x^2"/>, so <InlineMath math="1/\lambda_j"/> is the variance of the estimate in
                    this direction. Zhang, Kaess and Singh (2016) update only the directions with a large eigenvalue:
                </p>}
                ko={<p>
                    복도 예제에서는 <InlineMath math="H"/>의 첫 행이 0이다. 추정한 normal로 만들면 0은 아니고 작은 값이며, 복도 방향의 갱신량은 작고 무작위에 가까운 두 수의 비가 된다. 방향을 나누려면
                    eigendecomposition <InlineMath math="H = \sum_j \lambda_j v_j v_j^\top"/>을 쓴다. unit vector <InlineMath math="v_j"/> 방향으로 <InlineMath math="x"/>만큼
                    움직이면 선형화한 비용이 <InlineMath math="\lambda_j x^2"/>만큼 커진다. 따라서 <InlineMath math="1/\lambda_j"/>이 그 방향 추정의 분산이다. Zhang, Kaess, Singh(2016)은
                    eigenvalue가 큰 방향만 갱신한다.
                </p>}
            />
            <BlockMath math="x = \sum_{j\,:\ \lambda_j > \kappa\,\Lambda} \frac{v_j^\top b}{\lambda_j}\, v_j, \qquad \Lambda = \frac{1}{\sigma^2}\sum_i w_i"/>
            <Terms items={[
                ["\\lambda_j,\\ v_j", t("eigenvalues and unit eigenvectors of H", "H의 eigenvalue와 unit eigenvector")],
                ["\\kappa", t("new term: threshold, compared with the eigenvalue that a direction would have if every pair constrained it fully", "새로 추가된 항. threshold. 모든 짝이 그 방향을 온전히 구속할 때의 eigenvalue에 대한 비율이다")],
                ["\\Lambda", t("new term: information of all pairs together along their normals", "새로 추가된 항. 모든 짝이 normal 방향으로 갖는 information의 합")],
                ["b", t("right side of the normal equations", "normal equation의 우변")],
                ["w_i,\\ \\sigma", t("weights of the pairs and standard deviation along the normal", "짝의 weight와 normal 방향의 표준편차")],
            ]}/>
            <T
                en={<>
                    <p>
                        The pose keeps its initial value in the remaining directions. For consecutive scans this value is the
                        motion of the previous pair, so the robot is assumed to keep its velocity along the corridor. If
                        odometry or an IMU is available, its prediction is used instead. The page{" "}
                        <PageLink slug="ndt"/> bounds a direction by a fixed eigenvalue in the same situation, and Gelfand et
                        al. (2003) use the same eigenvectors to choose which points to align.
                    </p>
                    <p>
                        The residuals differ in what <InlineMath math="\lambda_{\min}"/> reveals. The point-to-point
                        translation block is <InlineMath math="\sum_i w_i I/\sigma^2 = \Lambda I"/> in every scene. The matrix
                        reports a well-determined motion in a corridor as well, although the pairs only hold the scan where
                        it is. A test of the eigenvalues therefore requires one of the other two residuals. For GICP each
                        pair contributes <InlineMath math="1/2"/> inside the surface, so <InlineMath math="\lambda_{\min}/\Lambda"/>{" "}
                        does not fall below <InlineMath math="\sigma^2/2 = 0.00045"/>, and <InlineMath math="\kappa"/> has to
                        be larger than that.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="\lambda_{\min}/\Lambda"/></th><th>corridor, middle</th><th>corridor, near an end</th><th>hall</th></tr></thead>
                        <tbody>
                            <tr><td>point-to-plane</td><td>0.0034 to 0.0067</td><td>0.010 or more</td><td>0.019 or more</td></tr>
                            <tr><td>GICP</td><td>0.0007 to 0.0015</td><td>0.0020 or more</td><td>0.0046 or more</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Exact normals would give zero for point-to-plane in the middle of the corridor. The value 0.004
                        is the mean square of the x component of the estimated normals, which corresponds to an angle of
                        about 3.6°. The threshold <InlineMath math="\kappa = 0.002"/> separates the two places for GICP. For
                        point-to-plane it lies below the values of both places and detects nothing. The value{" "}
                        <InlineMath math="\kappa = 0.01"/> lies between the two places and is still too small. While the robot
                        leaves the range of an end wall, few points of the wall are left, and the last motions computed from
                        them are wrong. The threshold removes the direction only after these motions, and the wrong velocity,
                        here −0.12 m per scan, is kept through the corridor. With{" "}
                        <InlineMath math="\kappa = 0.02"/> the direction is removed earlier. The eigenvalues mix meters and radians, so a
                        threshold also depends on the unit of length and on the point about which the rotation is measured.
                    </p>
                </>}
                ko={<>
                    <p>
                        나머지 방향에서는 pose가 초기값을 유지한다. 연속한 스캔에서 초기값은 직전 쌍의 움직임이므로, 로봇이 복도 방향의 속도를 유지한다고 가정하는 셈이다. odometry나 IMU가 있으면 그 예측을 쓴다.{" "}
                        <PageLink slug="ndt"/>에서는 같은 상황에서 eigenvalue의 하한을 정한다. Gelfand et al.(2003)은 같은 eigenvector로 어느 점을 정렬에 쓸지 고른다.
                    </p>
                    <p>
                        <InlineMath math="\lambda_{\min}"/>으로 알 수 있는 것은 residual마다 다르다. point-to-point의 병진 블록은 어떤 장면에서도 <InlineMath math="\sum_i w_i I/\sigma^2 = \Lambda I"/>다.
                        복도에서도 움직임이 잘 정해진 것처럼 나오지만, 실제로는 짝들이 스캔을 지금 자리에 붙잡아 둘 뿐이다. 따라서 eigenvalue로 검사하려면 나머지 두 residual 가운데 하나를 써야 한다. GICP에서는 짝마다
                        표면 안에서 <InlineMath math="1/2"/>만큼 기여하므로 <InlineMath math="\lambda_{\min}/\Lambda"/>이 <InlineMath math="\sigma^2/2 = 0.00045"/> 아래로 내려가지 않는다.{" "}
                        <InlineMath math="\kappa"/>는 이보다 커야 한다.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="\lambda_{\min}/\Lambda"/></th><th>복도 가운데</th><th>복도 끝 근처</th><th>홀</th></tr></thead>
                        <tbody>
                            <tr><td>point-to-plane</td><td>0.0034–0.0067</td><td>0.010 이상</td><td>0.019 이상</td></tr>
                            <tr><td>GICP</td><td>0.0007–0.0015</td><td>0.0020 이상</td><td>0.0046 이상</td></tr>
                        </tbody>
                    </table>
                    <p>
                        normal이 정확하면 복도 가운데에서 point-to-plane의 값은 0이다. 0.004는 추정한 normal의 x 성분을 제곱해 평균한 값이고 각도로는 약 3.6°다. GICP에서는{" "}
                        <InlineMath math="\kappa = 0.002"/>가 두 장소를 구분한다. point-to-plane에서는 이 값이 두 장소의 값보다 모두 작아 아무 방향도 걸러 내지 못한다.{" "}
                        <InlineMath math="\kappa = 0.01"/>은 두 장소의 값 사이에 있지만 역시 작다. 로봇이 끝 벽에서 멀어지면 벽의 점이 몇 개만 남고, 그 점으로 구한 마지막 움직임은 틀린다. threshold는 그 뒤에야 이 방향을 빼므로
                        잘못된 속도(여기서는 스캔당 −0.12 m)가 복도를 지나는 내내 유지된다. <InlineMath math="\kappa = 0.02"/>면 이 방향을 더 일찍 뺀다. eigenvalue에는 m와 rad가 섞여 있으므로, threshold는 길이의 단위와 회전의 중심에 따라서도 달라진다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<p>
                    The residual decides how fast the iteration converges. Consider surfaces that are planes and sampled
                    densely, a correct rotation and a translation error <InlineMath math="\delta"/>. Let{" "}
                    <InlineMath math="F"/> be the mean of <InlineMath math="n_i n_i^\top"/> over the source points.
                </p>}
                ko={<p>
                    반복이 얼마나 빨리 수렴하는지는 residual에 달려 있다. 표면이 촘촘히 측정한 평면들이고, 회전은 맞고 병진만 <InlineMath math="\delta"/>만큼 틀렸다고 하자. source 점 전체에서{" "}
                    <InlineMath math="n_i n_i^\top"/>를 평균한 행렬을 <InlineMath math="F"/>라고 한다.
                </p>}
            />
            <BlockMath math="\text{point-to-point:}\quad \delta^+ = (I - F)\,\delta, \qquad\qquad \text{point-to-plane:}\quad \delta^+ = 0, \qquad F = \frac1n \sum_i n_i n_i^\top"/>
            <Terms items={[
                ["\\delta,\\ \\delta^+", t("new term: translation error before and after one iteration", "새로 추가된 항. 반복 한 번 전과 후의 병진 오차")],
                ["F", t("new term: mean of the projectors on the normals. Its eigenvalues are the shares of the points that face each direction and sum to 1", "새로 추가된 항. normal로의 projector의 평균. eigenvalue는 각 방향을 향한 점의 비율이고 합은 1이다")],
                ["n_i,\\ n", t("unit normal of a source point, and number of source points", "source 점의 unit normal과 source 점의 개수")],
            ]}/>
            <Proof title={t("Convergence on planes", "평면에서의 수렴")}>
                <T
                    en={<p>
                        Step 1, pairs. The nearest point of a densely sampled plane is the foot of the perpendicular. The
                        difference contains only the normal part of the error:
                    </p>}
                    ko={<p>
                        1단계, 짝. 촘촘히 측정한 평면에서 가장 가까운 점은 수선의 발이다. 그래서 두 점의 차이에는 오차의 normal 성분만 남는다.
                    </p>}
                />
                <BlockMath math="e_i = n_i n_i^\top \delta"/>
                <Terms items={[
                    ["e_i", t("difference between the moved source point and its pair", "옮긴 source 점과 짝지은 점의 차이")],
                    ["n_i", t("normal of the plane of this pair", "그 짝이 놓인 평면의 normal")],
                    ["\\delta", t("translation error of the current pose", "현재 pose의 병진 오차")],
                ]}/>
                <T
                    en={<p>
                        Step 2, point-to-point. The step that minimizes <InlineMath math="\sum_i \|e_i + \rho\|^2"/> is the
                        negative mean of the differences:
                    </p>}
                    ko={<p>
                        2단계, point-to-point. <InlineMath math="\sum_i \|e_i + \rho\|^2"/>을 최소로 만드는 갱신은 차이의 평균에 −1을 곱한 것이다.
                    </p>}
                />
                <BlockMath math="\rho = -\frac1n\sum_i n_i n_i^\top \delta = -F\delta, \qquad \delta^+ = \delta + \rho = (I - F)\,\delta"/>
                <Terms items={[
                    ["\\rho", t("translation step", "병진 갱신량")],
                    ["F", t("mean of the projectors on the normals", "normal로의 projector의 평균")],
                    ["\\delta,\\ \\delta^+", t("error before and after the step", "갱신 전과 후의 오차")],
                ]}/>
                <T
                    en={<p>
                        Step 3, point-to-plane. The cost is <InlineMath math="\sum_i (n_i^\top(\delta + \rho))^2"/>. It is
                        zero at <InlineMath math="\rho = -\delta"/>, and this is the only minimizer if{" "}
                        <InlineMath math="F"/> is invertible. Hence <InlineMath math="\delta^+ = 0"/>.
                    </p>}
                    ko={<p>
                        3단계, point-to-plane. 비용은 <InlineMath math="\sum_i (n_i^\top(\delta + \rho))^2"/>이다. <InlineMath math="\rho = -\delta"/>에서 0이 되고,{" "}
                        <InlineMath math="F"/>가 invertible이면 최소인 점은 이것뿐이다. 따라서 <InlineMath math="\delta^+ = 0"/>이다.
                    </p>}
                />
                <T
                    en={<p>
                        Step 4, rotation. With a rotation error the point-to-plane residual <InlineMath math="n_i^\top(R a_i + t) - n_i^\top b_i"/>{" "}
                        is a fixed function of the pose as long as every point stays paired with its plane, because{" "}
                        <InlineMath math="n_i^\top b_i"/> is the same for all points of the plane. The iteration is then the
                        Gauss-Newton method on a fixed problem whose residual vanishes at the solution, and it converges
                        quadratically near a solution with invertible <InlineMath math="H"/>.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        4단계, 회전. 회전도 틀렸을 때를 보자. <InlineMath math="n_i^\top b_i"/>는 한 평면의 모든 점에서 같으므로, 점마다 짝지은 평면이 바뀌지 않는 동안 point-to-plane residual{" "}
                        <InlineMath math="n_i^\top(R a_i + t) - n_i^\top b_i"/>는 pose의 고정된 함수다. 그러면 반복은 해에서 residual이 0인 고정된 문제에 Gauss-Newton을 쓰는 것과 같고,{" "}
                        <InlineMath math="H"/>가 invertible인 해 근처에서 quadratic으로 수렴한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Three orthogonal planes hold 60%, 30% and 10% of the points. The
                        point-to-point error along the three normals shrinks by the factors 0.4, 0.7 and 0.9 per iteration. A
                        simulated case with an offset of 0.1 m along each axis gave 0.0068, 0.0342 and 0.0725 m after three
                        iterations, and the formula gives 0.0064, 0.0343 and 0.0729 m. If only 2% of the points lie on the
                        end wall of a corridor, reducing the error along the corridor to a tenth takes{" "}
                        <InlineMath math="\ln 0.1/\ln 0.98 \approx 114"/> iterations.
                    </p>
                    <p>
                        The comparison below uses the LiDAR of the hall scenario. Sixteen pairs of consecutive scans are
                        aligned from a start pose that is wrong by the given distance in a random horizontal direction and by
                        the given yaw. The rejection distance is 1 m or twice the offset, whichever is larger. A run succeeds
                        if it ends within 15 cm and 1.7° of the true motion. The iterations are counted until the pose is
                        within 5 mm and 0.1° of its final value.
                    </p>
                    <table>
                        <thead><tr><th>Start error</th><th>point-to-point</th><th>point-to-plane</th><th>GICP</th></tr></thead>
                        <tbody>
                            <tr><td>0.1 m, 2°</td><td>15 of 16, 6 iterations</td><td>16 of 16, 2</td><td>16 of 16, 2</td></tr>
                            <tr><td>0.3 m, 6°</td><td>15 of 16, 12</td><td>16 of 16, 3</td><td>16 of 16, 2</td></tr>
                            <tr><td>0.6 m, 12°</td><td>15 of 16, 16</td><td>16 of 16, 4</td><td>16 of 16, 2.5</td></tr>
                            <tr><td>1.0 m, 20°</td><td>15 of 16, 21</td><td>16 of 16, 5</td><td>16 of 16, 3</td></tr>
                            <tr><td>1.5 m, 30°</td><td>13 of 16, 26</td><td>16 of 16, 6</td><td>16 of 16, 4</td></tr>
                            <tr><td>RMS position error</td><td>3.9 to 5.5 cm</td><td>1.9 cm</td><td>0.9 to 1.2 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The iteration counts are medians. The last row covers the successful runs. The motion of the sensor during
                        the scan is not corrected and is a part of the error of all three.
                    </p>
                    <ul>
                        <li>
                            <strong>Cost.</strong> The k-d tree takes <InlineMath math="O(m \log m)"/>, the normals{" "}
                            <InlineMath math="O(k\,(n + m)\log m)"/> on average, and an iteration{" "}
                            <InlineMath math="O(n \log m)"/> for the pairs plus <InlineMath math="O(n)"/> for the sums. The 6
                            × 6 eigendecomposition has a constant cost. In the browser a scan of 2880 points takes about 25 ms,
                            including its normals, with every fourth source point in use.
                        </li>
                        <li>
                            <strong>Termination.</strong> The cost changes whenever a pair changes, so it need not decrease
                            for point-to-plane and GICP. The monotone convergence proved for point-to-point does not carry
                            over. In the hall 27 of 235 scan pairs alternate between two sets of pairs whose costs differ by
                            less than 1%, and the iteration limit ends them.
                        </li>
                        <li>
                            <strong>Covariance.</strong> <InlineMath math="H^{-1}"/> is the covariance of the pose if the
                            pairs are correct and their errors independent. It leaves out the error of the pairing and is
                            usually too small.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 서로 직교하는 세 평면에 점이 60%, 30%, 10%씩 있으면, 세 normal 방향의 point-to-point 오차는 반복마다 0.4배, 0.7배, 0.9배가 된다. 축마다 0.1 m씩 어긋난 상태에서
                        시뮬레이션하면 세 번 반복한 뒤의 오차가 0.0068, 0.0342, 0.0725 m이고, 식으로 계산한 값은 0.0064, 0.0343, 0.0729 m다. 복도의 끝 벽에 점이 2%만 있으면 복도 방향의 오차를 10분의 1로
                        줄이는 데 <InlineMath math="\ln 0.1/\ln 0.98 \approx 114"/>번이 걸린다.
                    </p>
                    <p>
                        아래 표는 홀 시나리오의 LiDAR로 비교한 결과다. 연속한 스캔 16쌍을 정렬한다. 시작 pose는 실제 움직임에서 무작위로 고른 수평 방향으로 주어진 거리만큼, yaw는 주어진 각도만큼 틀리게 한다. 짝을 버리는 거리는 1 m와 시작
                        거리 오차의 두 배 가운데 큰 값이다. 실제 움직임에서 15 cm, 1.7° 안에 끝나면 성공으로 본다. 반복 횟수는 pose가 최종값에서 5 mm, 0.1° 안에 들어올 때까지 센다.
                    </p>
                    <table>
                        <thead><tr><th>시작 오차</th><th>point-to-point</th><th>point-to-plane</th><th>GICP</th></tr></thead>
                        <tbody>
                            <tr><td>0.1 m, 2°</td><td>16쌍 중 15쌍, 6번</td><td>16쌍, 2번</td><td>16쌍, 2번</td></tr>
                            <tr><td>0.3 m, 6°</td><td>16쌍 중 15쌍, 12번</td><td>16쌍, 3번</td><td>16쌍, 2번</td></tr>
                            <tr><td>0.6 m, 12°</td><td>16쌍 중 15쌍, 16번</td><td>16쌍, 4번</td><td>16쌍, 2.5번</td></tr>
                            <tr><td>1.0 m, 20°</td><td>16쌍 중 15쌍, 21번</td><td>16쌍, 5번</td><td>16쌍, 3번</td></tr>
                            <tr><td>1.5 m, 30°</td><td>16쌍 중 13쌍, 26번</td><td>16쌍, 6번</td><td>16쌍, 4번</td></tr>
                            <tr><td>위치 오차의 RMS</td><td>3.9–5.5 cm</td><td>1.9 cm</td><td>0.9–1.2 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        반복 횟수는 median이고, 마지막 행은 성공한 실행만 센 값이다. 스캔하는 동안의 센서 움직임은 보정하지 않았으므로 세 방법의 오차에 모두 들어 있다.
                    </p>
                    <ul>
                        <li>
                            <strong>비용.</strong> k-d tree를 만드는 데 <InlineMath math="O(m \log m)"/>, normal을 구하는 데 평균 <InlineMath math="O(k\,(n + m)\log m)"/>이 든다. 반복마다 짝짓기에{" "}
                            <InlineMath math="O(n \log m)"/>, 합을 구하는 데 <InlineMath math="O(n)"/>이 든다. 6 × 6 eigendecomposition의 비용은 일정하다. 점 2880개인 스캔 하나를 처리하는 데 normal까지
                            포함해 브라우저에서 약 25 ms가 걸린다. source 점은 넷 중 하나만 쓴다.
                        </li>
                        <li>
                            <strong>종료.</strong> point-to-plane과 GICP에서는 짝이 바뀔 때 비용이 커질 수도 있다. point-to-point에서 증명한 단조 수렴은 여기서 성립하지 않는다. 홀에서는 235쌍 가운데 27쌍이 비용이
                            1%도 다르지 않은 두 짝짓기를 번갈아 오가다가 반복 횟수의 상한에서 끝난다.
                        </li>
                        <li>
                            <strong>Covariance.</strong> 짝이 모두 맞고 오차가 독립이면 <InlineMath math="H^{-1}"/>이 pose의 covariance다. 짝을 잘못 지은 데서 오는 오차가 빠져 있어 대개 실제보다 작다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm keeps a k-d tree and one normal per point for each scan. The normals of a scan are computed
                    once and serve twice, first for the source and then for the target of the next pair.
                </p>}
                ko={<p>
                    스캔마다 k-d tree와 점별 normal을 저장한다. normal은 스캔마다 한 번만 구하면 되고, 처음에는 source로, 다음 쌍에서는 target으로 쓴다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Build the tree and the normals. A k-d tree splits the points at the median of one coordinate after
                        another, and a query visits only the cells that can contain a closer point (Bentley, 1975).</li>
                    <li>Pair by the Euclidean distance under the current pose. Drop pairs beyond{" "}
                        <InlineMath math="d_{\max}"/>.</li>
                    <li>Compute the information matrix of the pair. For point-to-point and point-to-plane replace this line
                        by <InlineMath math="I/\sigma^2"/> or <InlineMath math="n n^\top/\sigma^2"/>. The source normal must
                        be turned by the current rotation.</li>
                    <li>Add the pair to the normal equations. The Jacobian uses the moved point{" "}
                        <InlineMath math="y_i"/>, since the step is applied on the left.</li>
                    <li>Solve in the eigenvectors of <InlineMath math="H"/> and leave out the weak ones. Forming the step in
                        the original coordinates and setting single components to zero would not be the same, since a weak
                        direction is rarely parallel to an axis.</li>
                </ol>}
                ko={<ol>
                    <li>tree와 normal을 만든다. k-d tree는 좌표축을 번갈아 가며 median에서 점을 나누고, 탐색할 때는 더 가까운 점이 있을 수 있는 칸만 방문한다(Bentley, 1975).</li>
                    <li>현재 pose에서 Euclidean distance로 짝짓는다. <InlineMath math="d_{\max}"/>보다 먼 짝은 버린다.</li>
                    <li>짝의 information matrix를 구한다. point-to-point와 point-to-plane에서는 이 줄을 <InlineMath math="I/\sigma^2"/>이나 <InlineMath math="n n^\top/\sigma^2"/>으로
                        바꾼다. source의 normal은 현재 회전으로 돌려야 한다.</li>
                    <li>짝을 normal equation에 더한다. 갱신을 왼쪽에 곱하므로 Jacobian에는 옮긴 점 <InlineMath math="y_i"/>를 쓴다.</li>
                    <li><InlineMath math="H"/>의 eigenvector로 풀면서 약한 방향은 뺀다. 원래 좌표에서 갱신량을 구한 뒤 성분 하나를 0으로 두는 것과는 다르다. 약한 방향이 좌표축과 나란한 경우는 드물다.</li>
                </ol>}
            />
            <h3>{t("Results on Two Scenarios", "두 시나리오의 결과")}</h3>
            <T
                en={<>
                    <p>
                        Each scan is aligned to the previous one and the motions are composed. The table lists the RMS error of
                        the relative motion of one pair and the RMS error of the position over the whole run.
                    </p>
                    <table>
                        <thead><tr><th>Residual</th><th>hall, per pair</th><th>hall, position</th><th>corridor, per pair</th><th>corridor, position</th></tr></thead>
                        <tbody>
                            <tr><td>point-to-point</td><td>5.1 cm, 0.97°</td><td>3.60 m</td><td>12.8 cm</td><td>4.58 m</td></tr>
                            <tr><td>point-to-plane, <InlineMath math="\kappa = 0.01"/></td><td>2.4 cm, 0.59°</td><td>1.12 m</td><td>20.2 cm</td><td>19.2 m</td></tr>
                            <tr><td>point-to-plane, <InlineMath math="\kappa = 0.02"/></td><td>2.4 cm, 0.58°</td><td>1.12 m</td><td>5.9 cm</td><td>3.43 m</td></tr>
                            <tr><td>GICP, <InlineMath math="\kappa = 0.002"/></td><td>0.9 cm, 0.41°</td><td>1.19 m</td><td>2.5 cm</td><td>2.14 m</td></tr>
                            <tr><td>GICP, <InlineMath math="\kappa = 0"/></td><td>0.9 cm, 0.41°</td><td>1.19 m</td><td>22.1 cm</td><td>11.5 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        In the hall the position error of point-to-plane and GICP is dominated by a fast turn, in which the
                        scans are distorted by the motion (<PageLink slug="motion_distortion"/>). In the first
                        3 s of the run the error is 1.05 m for point-to-point, 0.12 m for point-to-plane and 0.05 m for GICP. In the
                        corridor the point-to-point scan stays close to the previous one instead of following the robot. GICP
                        with the threshold relies on the constant velocity there. Without the threshold the undetermined
                        step accumulates to 11.5 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        스캔마다 직전 스캔에 맞추고 그 움직임을 합성한다. 표에는 한 쌍의 상대적인 움직임의 RMS 오차와, 전체 실행에서 위치의 RMS 오차를 적었다.
                    </p>
                    <table>
                        <thead><tr><th>Residual</th><th>홀, 한 쌍</th><th>홀, 위치</th><th>복도, 한 쌍</th><th>복도, 위치</th></tr></thead>
                        <tbody>
                            <tr><td>point-to-point</td><td>5.1 cm, 0.97°</td><td>3.60 m</td><td>12.8 cm</td><td>4.58 m</td></tr>
                            <tr><td>point-to-plane, <InlineMath math="\kappa = 0.01"/></td><td>2.4 cm, 0.59°</td><td>1.12 m</td><td>20.2 cm</td><td>19.2 m</td></tr>
                            <tr><td>point-to-plane, <InlineMath math="\kappa = 0.02"/></td><td>2.4 cm, 0.58°</td><td>1.12 m</td><td>5.9 cm</td><td>3.43 m</td></tr>
                            <tr><td>GICP, <InlineMath math="\kappa = 0.002"/></td><td>0.9 cm, 0.41°</td><td>1.19 m</td><td>2.5 cm</td><td>2.14 m</td></tr>
                            <tr><td>GICP, <InlineMath math="\kappa = 0"/></td><td>0.9 cm, 0.41°</td><td>1.19 m</td><td>22.1 cm</td><td>11.5 m</td></tr>
                        </tbody>
                    </table>
                    <p>
                        홀에서 point-to-plane과 GICP의 위치 오차는 대부분 빠르게 회전하는 구간에서 생긴다. 이때는 스캔이 움직임 때문에 일그러진다(<PageLink slug="motion_distortion"/>). 실행의 처음
                        3 s 동안 오차는 point-to-point 1.05 m, point-to-plane 0.12 m, GICP 0.05 m다. 복도에서 point-to-point로 맞춘 스캔은 로봇을 따라가지 않고 직전 스캔 가까이에 머문다.
                        threshold를 쓰는 GICP는 이 구간에서 등속도에 의존한다. threshold가 없으면 정해지지 않는 방향의 갱신이 쌓여 오차가 11.5 m가 된다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Two consecutive LiDAR scans are aligned from a start pose with an adjustable error. The blue points are the
                    previous scan and the pink points the new scan at the current iterate. Points near the ceiling are not
                    drawn. The chart compares the three residuals from the same start. In the corridor the motion along
                    the corridor is not determined for the scans near the middle, and a yellow arrow marks the
                    direction that was left out of the update. Set the threshold to 0 to update all directions.
                </p>}
                ko={<p>
                    연속한 LiDAR 스캔 두 개를 정렬한다. 시작 pose의 오차는 조절할 수 있다. 파란 점은 직전 스캔, 분홍색 점은 지금 iterate의 pose로 옮긴 새 스캔이다. 천장 근처의 점은 그리지 않는다. 그래프는 같은 시작
                    pose에서 세 residual을 비교한다. 복도의 가운데에서는 복도 방향의 움직임이 정해지지 않으며, 갱신에서 뺀 방향을 노란 화살표로 나타낸다. threshold를 0으로 두면 모든 방향을 갱신한다.
                </p>}
            />
            <ScanPairDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The three residuals share one loop and differ in the matrix <InlineMath math="M"/>. The normal equations,
                    the 3 × 3 eigendecomposition and the truncated solution are in the core module alignment, and the k-d tree
                    is in core as well, since the pages on LiDAR odometry use both.
                </p>}
                ko={<p>
                    세 residual은 반복문 하나를 함께 쓰고 행렬 <InlineMath math="M"/>만 다르다. normal equation, 3 × 3 eigendecomposition, 약한 방향을 뺀 풀이는 core의 alignment에 있다. k-d tree도
                    LiDAR odometry 페이지에서 함께 쓰므로 core에 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/registration/gicp.py", pyImpl), file("python/slam/core/alignment.py", pyAlignment),
                    file("python/slam/core/kdtree.py", pyTree)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/registration/gicp.hpp", cppHeader), file("cpp/src/registration/gicp.cpp", cppImpl),
                    file("cpp/src/core/alignment.cpp", cppAlignment), file("cpp/src/core/kdtree.cpp", cppTree)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    Y. Chen, G. Medioni,{" "}
                    <a href="https://doi.org/10.1016/0262-8856(92)90066-C" target="_blank" rel="noopener noreferrer"><em>Object
                    Modelling by Registration of Multiple Range Images</em></a>, Image and Vision Computing 10(3):145–155,
                    1992 — {t("the point-to-plane residual", "point-to-plane residual")}.
                </li>
                <li>
                    A. Segal, D. Haehnel, S. Thrun,{" "}
                    <a href="https://doi.org/10.15607/RSS.2009.V.021" target="_blank" rel="noopener noreferrer"><em>Generalized-ICP</em></a>,
                    Robotics: Science and Systems V, 2009 — {t("the probabilistic model and its special cases", "확률 모델과 특수한 경우")}.
                </li>
                <li>
                    J. Zhang, M. Kaess, S. Singh,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2016.7487211" target="_blank" rel="noopener noreferrer"><em>On Degeneracy
                    of Optimization-Based State Estimation Problems</em></a>, Proc. IEEE Int. Conf. on Robotics and
                    Automation (ICRA), 809–816, 2016 — {t("updates restricted to the determined directions", "정해지는 방향만 갱신하는 방법")}.
                </li>
                <li>
                    N. Gelfand, L. Ikemoto, S. Rusinkiewicz, M. Levoy,{" "}
                    <a href="https://doi.org/10.1109/IM.2003.1240258" target="_blank" rel="noopener noreferrer"><em>Geometrically
                    Stable Sampling for the ICP Algorithm</em></a>, Proc. Int. Conf. on 3-D Digital Imaging and Modeling
                    (3DIM), 260–267, 2003 — {t("the eigenvectors of the point-to-plane matrix", "point-to-plane 행렬의 eigenvector")}.
                </li>
                <li>
                    P. J. Besl, N. D. McKay,{" "}
                    <a href="https://doi.org/10.1109/34.121791" target="_blank" rel="noopener noreferrer"><em>A Method for
                    Registration of 3-D Shapes</em></a>, IEEE Transactions on Pattern Analysis and Machine Intelligence
                    14(2):239–256, 1992 — point-to-point ICP.
                </li>
                <li>
                    J. L. Bentley,{" "}
                    <a href="https://doi.org/10.1145/361002.361007" target="_blank" rel="noopener noreferrer"><em>Multidimensional
                    Binary Search Trees Used for Associative Searching</em></a>, Communications of the ACM 18(9):509–517,
                    1975 — k-d tree.
                </li>
            </ol>
        </>
    )
}

export default GicpPage
