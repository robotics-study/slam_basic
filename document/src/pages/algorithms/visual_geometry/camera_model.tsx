import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import CameraDemo from "../../../components/panels/visual_geometry/CameraDemo";
import CalibrationDemo from "../../../components/panels/visual_geometry/CalibrationDemo";
import pyModel from "../../../../../python/slam/visual_geometry/camera_model.py?raw";
import pyDlt from "../../../../../python/slam/visual_geometry/dlt.py?raw";
import pyCamera from "../../../../../python/slam/core/camera.py?raw";
import cppModel from "../../../../../cpp/src/visual_geometry/camera_model.cpp?raw";
import cppDlt from "../../../../../cpp/src/visual_geometry/dlt.cpp?raw";
import cppCamera from "../../../../../cpp/src/core/camera.cpp?raw";

const PSEUDOCODE = `function Calibrate(M_1..M_n, m_1..m_k):
    for each view i:
        H_i = DLT(M, m_i)                         # 1
    stack v12' b = 0, (v11 - v22)' b = 0 over i
    b = null vector                               # 2
    K = Intrinsics(b);  d = 0                     # 3
    for each view i:
        [r1 r2 t] = s K^-1 H_i                    # 4
        T_i = (NearestRotation(r1, r2, r1 x r2), t)
    minimize over K, d, T_1..T_k                  # 5
        sum_ij |m_ij - project(K, d, T_i M_j)|^2
    return K, d, T_1..T_k`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const CameraModelPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A camera model predicts the pixel at which a point in space appears. Every visual method needs this
                    function, its derivatives, and the values of its parameters. This page derives the pinhole model
                    with lens distortion, then estimates the parameters from images of a checkerboard by the method of
                    Zhang (2000).
                </p>}
                ko={<p>
                    카메라 모델은 공간 속의 점이 어느 픽셀에 맺히는지 예측하는 함수다. 영상을 쓰는 모든 방법에는 이 함수와 그 미분, 그리고 파라미터의 값이 필요하다. 이 페이지에서는 lens
                    distortion이 있는 pinhole 모델을 유도한 뒤, checkerboard를 찍은 영상에서 Zhang(2000)의 방법으로 파라미터를 추정한다.
                </p>}
            />

            <h2>{t("The Pinhole Camera", "Pinhole 카메라")}</h2>
            <T
                en={<p>
                    The camera frame has its origin at the center of the camera, the <InlineMath math="Z"/> axis along
                    the viewing direction, <InlineMath math="X"/> to the right and <InlineMath math="Y"/> down. Light
                    travels from a point through the center onto a plane at the distance <InlineMath math="f"/>. By
                    similar triangles its image is at <InlineMath math="(fX/Z,\, fY/Z)"/>. Measured in pixels from the
                    upper left corner, this is
                </p>}
                ko={<p>
                    카메라 좌표계의 원점은 카메라 중심이다. <InlineMath math="Z"/>축은 카메라가 보는 방향, <InlineMath math="X"/>축은 오른쪽,{" "}
                    <InlineMath math="Y"/>축은 아래쪽이다. 점에서 나온 빛은 중심을 지나 거리 <InlineMath math="f"/>에 있는 평면에 닿는다. 닮은 삼각형에서 상의 위치는{" "}
                    <InlineMath math="(fX/Z,\, fY/Z)"/>다. 왼쪽 위 모서리를 기준으로 픽셀로 나타내면 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} u = f_x \frac{X}{Z} + c_x, \qquad v = f_y \frac{Y}{Z} + c_y, \\[6pt] Z \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K\, X_c, \qquad K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}, \qquad X_c = R^\top (X_w - t) \end{gathered}"/>
            <Terms items={[
                ["u,\\ v", t("pixel coordinates, u to the right and v down", "픽셀 좌표. u는 오른쪽, v는 아래쪽이다")],
                ["X_c = (X, Y, Z)", t("point in the camera frame. Z is its depth", "카메라 좌표의 점. Z가 깊이다")],
                ["f_x,\\ f_y", t("focal length in units of pixel width and pixel height", "픽셀의 가로와 세로를 단위로 나타낸 focal length")],
                ["c_x,\\ c_y", t("principal point, the pixel on the optical axis", "principal point. optical axis 위의 픽셀이다")],
                ["K", t("intrinsic matrix. Its parameters belong to the camera and do not change when it moves", "intrinsic matrix. 카메라 고유의 값이며 카메라가 움직여도 바뀌지 않는다")],
                ["R,\\ t", t("extrinsic parameters: rotation and position of the camera in the world", "extrinsic parameter. world에서 카메라의 회전과 위치")],
                ["X_w", t("point in the world frame", "world frame의 점")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> With <InlineMath math="f_x = f_y = 400"/>,{" "}
                    <InlineMath math="(c_x, c_y) = (320, 240)"/> and <InlineMath math="X_c = (0.5, -0.25, 2)"/>, the
                    normalized point is <InlineMath math="(0.25, -0.125)"/> and the pixel is{" "}
                    <InlineMath math="(400 \cdot 0.25 + 320,\; -400 \cdot 0.125 + 240) = (420, 190)"/>. The point{" "}
                    <InlineMath math="(1, -0.5, 4)"/> gives the same pixel.
                </p>}
                ko={<p>
                    <strong>예제.</strong> <InlineMath math="f_x = f_y = 400"/>, <InlineMath math="(c_x, c_y) = (320, 240)"/>,{" "}
                    <InlineMath math="X_c = (0.5, -0.25, 2)"/>이면 normalized image point는 <InlineMath math="(0.25, -0.125)"/>이고 픽셀은{" "}
                    <InlineMath math="(400 \cdot 0.25 + 320,\; -400 \cdot 0.125 + 240) = (420, 190)"/>이다. 점{" "}
                    <InlineMath math="(1, -0.5, 4)"/>도 같은 픽셀에 맺힌다.
                </p>}
            />

            <h2>{t("The Projection Jacobian", "Projection의 Jacobian")}</h2>
            <T
                en={<p>
                    Estimators linearize the projection. Differentiating <InlineMath math="u"/> and{" "}
                    <InlineMath math="v"/> with the quotient rule gives the derivative with respect to the point. For
                    the pose, the camera is perturbed on the right,{" "}
                    <InlineMath math="T \operatorname{Exp}(\xi)"/> with <InlineMath math="\xi = (\rho, \phi)"/>, as on
                    the page <PageLink slug="lie_groups"/>. The point in the camera frame becomes{" "}
                    <InlineMath math="\operatorname{Exp}(-\xi)\, X_c \approx X_c - \rho - \phi \times X_c"/>, and the chain
                    rule gives
                </p>}
                ko={<p>
                    추정기는 projection을 선형화한다. <InlineMath math="u"/>와 <InlineMath math="v"/>를 몫의 미분법으로 미분하면 점에 대한 미분을 얻는다. pose에 대해서는{" "}
                    <PageLink slug="lie_groups"/> 페이지에서처럼 카메라를 오른쪽에서 perturb한 <InlineMath math="T \operatorname{Exp}(\xi)"/>,{" "}
                    <InlineMath math="\xi = (\rho, \phi)"/>를 쓴다. 카메라 좌표의 점은{" "}
                    <InlineMath math="\operatorname{Exp}(-\xi)\, X_c \approx X_c - \rho - \phi \times X_c"/>가 되고, chain rule에 따라 다음을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{gathered} J_\pi = \frac{\partial (u, v)}{\partial X_c} = \begin{bmatrix} f_x / Z & 0 & -f_x X / Z^2 \\ 0 & f_y / Z & -f_y Y / Z^2 \end{bmatrix}, \\[6pt] \frac{\partial (u, v)}{\partial \xi} = J_\pi \begin{bmatrix} -I & [X_c]_\times \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["J_\\pi", t("new term: 2 × 3 Jacobian of the pixel with respect to the point", "새로 추가된 항. 점에 대한 픽셀의 2 × 3 Jacobian")],
                ["\\xi", <T en={<>new term: perturbation of the camera pose, translation <InlineMath math="\rho"/> and rotation <InlineMath math="\phi"/> in the camera frame</>} ko={<>새로 추가된 항. 카메라 pose의 perturbation. 카메라 좌표의 translation <InlineMath math="\rho"/>와 회전 <InlineMath math="\phi"/>다</>}/>],
                ["[X_c]_\\times", t("skew-symmetric matrix of the point", "점의 skew-symmetric matrix")],
                ["X,\\ Y,\\ Z", <T en={<>components of the point <InlineMath math="X_c"/> in the camera frame</>} ko={<>카메라 좌표의 점 <InlineMath math="X_c"/>의 성분</>}/>],
                ["f_x,\\ f_y", t("focal lengths in pixels", "픽셀로 나타낸 focal length")],
                ["I", t("3 × 3 identity matrix", "3 × 3 단위행렬")],
            ]}/>
            <T
                en={<p>For the point of the example,</p>}
                ko={<p>예제의 점에서는 다음과 같다.</p>}
            />
            <BlockMath math="J_\pi = \begin{bmatrix} 200 & 0 & -50 \\ 0 & 200 & 25 \end{bmatrix}, \qquad \frac{\partial (u, v)}{\partial \xi} = \begin{bmatrix} -200 & 0 & 50 & -12.5 & -425 & -50 \\ 0 & -200 & -25 & 406.25 & 12.5 & -100 \end{bmatrix}"/>
            <Terms items={[
                ["J_\\pi", t("change of the pixel per meter of motion of the point", "점이 1 m 움직일 때 픽셀의 변화")],
                ["\\partial (u, v) / \\partial \\xi", t("change per meter (first three columns) and per radian (last three columns) of camera motion", "카메라가 1 m 움직일 때(앞의 세 열)와 1 rad 회전할 때(뒤의 세 열)의 변화")],
            ]}/>
            <T
                en={<p>
                    A sideways motion of 1 cm moves this pixel by 2 pixels, and a turn of 1° about the vertical axis
                    moves it by 7.4. The columns of the translation are divided by the depth, and those of the rotation
                    depend only on the direction <InlineMath math="(X/Z, Y/Z)"/>. Far points therefore measure the
                    rotation of a camera and say little about its translation.
                </p>}
                ko={<p>
                    옆으로 1 cm 움직이면 이 픽셀은 2픽셀 이동하고, 수직축을 중심으로 1° 돌면 7.4픽셀 이동한다. translation의 열은 깊이로 나뉘지만 회전의 열은 방향{" "}
                    <InlineMath math="(X/Z, Y/Z)"/>에만 의존한다. 따라서 먼 점으로는 카메라의 회전을 잘 알 수 있지만 translation은 거의 알 수 없다.
                </p>}
            />

            <h2>{t("Lens Distortion", "Lens distortion")}</h2>
            <T
                en={<p>
                    A real lens does not map straight lines to straight lines. The model of Brown (1966) displaces the
                    normalized image point before it is scaled to pixels. The radial part depends on the distance from
                    the optical axis. The tangential part describes a lens that is not exactly parallel to the sensor:
                </p>}
                ko={<p>
                    실제 렌즈에서는 곧은 선의 상이 곧지 않다. Brown(1966)의 모델은 픽셀로 바꾸기 전에 normalized image point를 옮긴다. radial 항은 optical axis에서
                    떨어진 거리에 의존하고, tangential 항은 렌즈가 센서와 정확히 평행하지 않을 때의 효과를 나타낸다.
                </p>}
            />
            <BlockMath math="\begin{gathered} r^2 = x^2 + y^2, \qquad L(r) = 1 + k_1 r^2 + k_2 r^4, \\[4pt] x_d = x\,L(r) + 2 p_1 x y + p_2 (r^2 + 2x^2), \\ y_d = y\,L(r) + p_1 (r^2 + 2y^2) + 2 p_2 x y, \\[4pt] u = f_x x_d + c_x, \qquad v = f_y y_d + c_y \end{gathered}"/>
            <Terms items={[
                ["x,\\ y", <T en={<>normalized image point <InlineMath math="(X/Z, Y/Z)"/></>} ko={<>normalized image point <InlineMath math="(X/Z, Y/Z)"/></>}/>],
                ["r", t("new term: distance from the optical axis at depth 1", "새로 추가된 항. 깊이 1에서 optical axis까지의 거리")],
                ["k_1,\\ k_2", t("new term: radial coefficients. A negative k₁ pulls the corners inward (barrel distortion)", "새로 추가된 항. radial 계수. k₁이 음수이면 모서리가 안쪽으로 당겨진다(barrel distortion)")],
                ["p_1,\\ p_2", t("new term: tangential coefficients", "새로 추가된 항. tangential 계수")],
                ["x_d,\\ y_d", t("new term: distorted normalized point", "새로 추가된 항. distortion을 적용한 normalized image point")],
                ["f_x,\\ f_y,\\ c_x,\\ c_y", t("focal lengths and principal point", "focal length와 principal point")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> With <InlineMath math="k_1 = -0.2"/> the point{" "}
                        <InlineMath math="(0.25, -0.125)"/> has <InlineMath math="r^2 = 0.078125"/> and{" "}
                        <InlineMath math="L = 0.984375"/>. The distorted point is (0.24609, −0.12305), and the pixel moves
                        from (420, 190) to (418.44, 190.78). The shift grows with <InlineMath math="r^3"/>. In the corner
                        of an image of 640 × 480 pixels with <InlineMath math="f = 420"/>, where{" "}
                        <InlineMath math="r = 0.95"/>, it is 73 pixels.
                    </p>
                    <p>
                        <strong>Inverse.</strong> Removing the distortion means solving a polynomial system for{" "}
                        <InlineMath math="(x, y)"/>. The implementation uses Newton's method with the 2 × 2 derivative of
                        the distortion. The polynomial is a valid lens only while the distorted radius grows with the
                        true radius, that is where the derivative of <InlineMath math="r L(r)"/> is positive:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="k_1 = -0.2"/>이면 점 <InlineMath math="(0.25, -0.125)"/>에서{" "}
                        <InlineMath math="r^2 = 0.078125"/>, <InlineMath math="L = 0.984375"/>다. distortion을 적용한 점은 (0.24609,
                        −0.12305)이고 픽셀은 (420, 190)에서 (418.44, 190.78)로 옮겨진다. 이동량은 <InlineMath math="r^3"/>에 비례해 커진다.{" "}
                        <InlineMath math="f = 420"/>인 640 × 480 영상의 모서리에서는 <InlineMath math="r = 0.95"/>이고 이동량은 73픽셀이다.
                    </p>
                    <p>
                        <strong>역변환.</strong> distortion을 없애려면 <InlineMath math="(x, y)"/>에 대한 다항식 연립방정식을 풀어야 한다. 구현에서는 distortion의 2 ×
                        2 미분을 써서 Newton's method로 푼다. 이 다항식은 실제 반지름이 커질 때 distortion을 거친 반지름도 커지는 범위, 곧{" "}
                        <InlineMath math="r L(r)"/>의 미분이 양수인 범위에서만 렌즈를 나타낸다.
                    </p>
                </>}
            />
            <BlockMath math="\frac{d}{dr}\bigl(r + k_1 r^3 + k_2 r^5\bigr) = 1 + 3 k_1 r^2 + 5 k_2 r^4 > 0"/>
            <Terms items={[
                ["r", t("distance from the optical axis at depth 1", "깊이 1에서 optical axis까지의 거리")],
                ["k_1,\\ k_2", t("radial coefficients", "radial 계수")],
            ]}/>
            <T
                en={<p>
                    For <InlineMath math="k_1 = -0.2"/> and <InlineMath math="k_2 = 0"/> the limit is{" "}
                    <InlineMath math="r = \sqrt{1/0.6} = 1.29"/>. Beyond it, points at two different angles fall on the
                    same pixel. Points outside this radius must be discarded before the projection, or directions far
                    outside the field of view appear inside the image.
                </p>}
                ko={<p>
                    <InlineMath math="k_1 = -0.2"/>, <InlineMath math="k_2 = 0"/>이면 한계는{" "}
                    <InlineMath math="r = \sqrt{1/0.6} = 1.29"/>다. 이를 넘으면 각도가 다른 두 점이 같은 픽셀에 맺힌다. 이 반지름 밖의 점은 projection하기 전에 버려야 한다.
                    그러지 않으면 시야에서 크게 벗어난 방향의 점이 영상 안에 나타난다.
                </p>}
            />

            <h2>{t("The Direct Linear Transformation", "Direct linear transformation")}</h2>
            <T
                en={<p>
                    Calibration starts from images of a plane. Let the plane be <InlineMath math="Z_w = 0"/>. The third
                    column of the rotation is then multiplied by zero, and the projection of a point{" "}
                    <InlineMath math="M = (X_w, Y_w, 1)"/> is a 3 × 3 matrix, a <strong>homography</strong>:
                </p>}
                ko={<p>
                    calibration은 평면을 찍은 영상에서 시작한다. 이 평면을 <InlineMath math="Z_w = 0"/>이라고 하자. 그러면 회전의 셋째 열에는 0이 곱해지고, 점{" "}
                    <InlineMath math="M = (X_w, Y_w, 1)"/>의 projection은 3 × 3 행렬인 <strong>homography</strong>가 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} m \sim H M, \qquad H \sim K \begin{bmatrix} r_1 & r_2 & t \end{bmatrix}, \\[6pt] \begin{bmatrix} X_w & Y_w & 1 & 0 & 0 & 0 & -u X_w & -u Y_w & -u \\ 0 & 0 & 0 & X_w & Y_w & 1 & -v X_w & -v Y_w & -v \end{bmatrix} h = 0 \end{gathered}"/>
            <Terms items={[
                ["m", <T en={<>new term: pixel in homogeneous coordinates, <InlineMath math="(u, v, 1)"/></>} ko={<>새로 추가된 항. homogeneous coordinates로 나타낸 픽셀 <InlineMath math="(u, v, 1)"/></>}/>],
                ["M", t("new term: point of the plane in homogeneous coordinates", "새로 추가된 항. homogeneous coordinates로 나타낸 평면 위의 점")],
                ["H,\\ h", t("new term: homography, and its nine entries row by row", "새로 추가된 항. homography와 그 원소 아홉 개를 행 순서로 늘어놓은 벡터")],
                ["r_1,\\ r_2,\\ t", t("first two columns of the rotation and the translation that take the plane to the camera frame", "평면을 카메라 좌표로 옮기는 회전의 첫 두 열과 translation")],
                ["K", t("intrinsic matrix", "intrinsic matrix")],
                ["\\sim", t("equal up to a nonzero factor", "0이 아닌 배수를 무시하면 같다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The two rows follow by dividing the first and second component of <InlineMath math="HM"/> by the
                        third and multiplying out. They are linear in <InlineMath math="h"/>, which gives the method its
                        name, <strong>direct linear transformation</strong> (DLT). Nine entries up to a common factor are
                        eight unknowns, so four points determine <InlineMath math="H"/> if no three of them are on a line.
                        With more points and noise, the equations have no exact solution except{" "}
                        <InlineMath math="h = 0"/>, and the DLT minimizes <InlineMath math="\lVert Ah \rVert"/> under{" "}
                        <InlineMath math="\lVert h \rVert = 1"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="HM"/>의 첫째와 둘째 성분을 셋째 성분으로 나눈 식을 정리하면 두 행이 나온다. 두 식은 <InlineMath math="h"/>에 대해 linear이므로 이
                        방법을 <strong>direct linear transformation</strong>(DLT)이라고 한다. 원소 아홉 개에서 공통 배수를 빼면 미지수는 여덟 개이므로, 어느 세
                        점도 한 직선 위에 있지 않은 점 네 개로 <InlineMath math="H"/>가 정해진다. 점이 더 많고 noise가 있으면 <InlineMath math="h = 0"/> 외에는
                        정확한 해가 없으므로, DLT는 <InlineMath math="\lVert h \rVert = 1"/>에서 <InlineMath math="\lVert Ah \rVert"/>를 최소화한다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (the minimizer is a singular vector)", "명제 (최소가 되는 벡터는 singular vector다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> Let <InlineMath math="A = U S V^\top"/> be the singular value decomposition
                        with <InlineMath math="s_1 \ge \dots \ge s_n \ge 0"/>. Among all unit vectors,{" "}
                        <InlineMath math="\lVert Ah \rVert"/> is smallest for the last column{" "}
                        <InlineMath math="v_n"/> of <InlineMath math="V"/>, with the value <InlineMath math="s_n"/>.{" "}
                        <strong>Proof.</strong> Write <InlineMath math="h = Vy"/>. Since <InlineMath math="V"/> is
                        orthogonal, <InlineMath math="\lVert y \rVert = 1"/>, and{" "}
                        <InlineMath math="\lVert Ah \rVert^2 = \sum_i s_i^2 y_i^2 \ge s_n^2 \sum_i y_i^2 = s_n^2"/>. Equality
                        holds for <InlineMath math="y = (0, \dots, 0, 1)"/>. The solution is unique up to sign if{" "}
                        <InlineMath math="s_{n-1} > s_n"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> <InlineMath math="A = U S V^\top"/>가 singular value decomposition이고{" "}
                        <InlineMath math="s_1 \ge \dots \ge s_n \ge 0"/>이라고 하자. 단위벡터 가운데 <InlineMath math="\lVert Ah \rVert"/>가 가장 작은 것은{" "}
                        <InlineMath math="V"/>의 마지막 열 <InlineMath math="v_n"/>이고 그 값은 <InlineMath math="s_n"/>이다. <strong>증명.</strong>{" "}
                        <InlineMath math="h = Vy"/>라고 쓰자. <InlineMath math="V"/>가 직교행렬이므로 <InlineMath math="\lVert y \rVert = 1"/>이고{" "}
                        <InlineMath math="\lVert Ah \rVert^2 = \sum_i s_i^2 y_i^2 \ge s_n^2 \sum_i y_i^2 = s_n^2"/>이다. 등호는{" "}
                        <InlineMath math="y = (0, \dots, 0, 1)"/>에서 성립한다. <InlineMath math="s_{n-1} > s_n"/>이면 해는 부호를 제외하고 유일하다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> The corners (0, 0), (1, 0), (0, 1), (1, 1) of a square are seen at (0, 0),
                        (1, 0), (0, 1) and (2/3, 2/3). The solution, scaled to <InlineMath math="h_{33} = 1"/>, has the
                        rows (2, 0, 0), (0, 2, 0) and (1, 1, 1). For the corner (1, 1) it gives{" "}
                        <InlineMath math="(2, 2, 3) \sim (2/3, 2/3)"/>. The center (0.5, 0.5) maps to (0.5, 0.5), which is
                        not the center of the four image points, because a homography does not preserve ratios of
                        lengths.
                    </p>
                    <p>
                        The columns of <InlineMath math="A"/> contain products of pixels and coordinates and differ by
                        orders of magnitude. The points are therefore shifted and scaled before the equations are built.
                        The effect of this normalization is measured on the page <PageLink slug="epipolar_geometry"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 정사각형의 꼭짓점 (0, 0), (1, 0), (0, 1), (1, 1)이 영상의 (0, 0), (1, 0), (0, 1), (2/3, 2/3)에 맺혔다.{" "}
                        <InlineMath math="h_{33} = 1"/>로 맞춘 해의 세 행은 (2, 0, 0), (0, 2, 0), (1, 1, 1)이다. 꼭짓점 (1, 1)을 넣으면{" "}
                        <InlineMath math="(2, 2, 3) \sim (2/3, 2/3)"/>이 된다. 중심 (0.5, 0.5)는 (0.5, 0.5)로 옮겨지는데, 이는 네 상의 중심이 아니다.
                        homography는 길이의 비를 보존하지 않기 때문이다.
                    </p>
                    <p>
                        <InlineMath math="A"/>의 열에는 픽셀과 좌표의 곱이 들어 있어 크기가 몇 자릿수씩 다르다. 그래서 식을 세우기 전에 점들을 옮기고 크기를 맞춘다. 이
                        normalization의 효과는 <PageLink slug="epipolar_geometry"/> 페이지에서 측정한다.
                    </p>
                </>}
            />

            <h2>{t("Calibration from Images of a Plane", "평면의 영상을 쓰는 calibration")}</h2>
            <T
                en={<p>
                    Zhang (2000) recovers <InlineMath math="K"/> from the homographies of a plane in several poses. The
                    columns <InlineMath math="r_1"/> and <InlineMath math="r_2"/> are orthogonal and have the same
                    length. With <InlineMath math="r_i \sim K^{-1} h_i"/> these two facts become equations for one
                    symmetric matrix <InlineMath math="B"/>:
                </p>}
                ko={<p>
                    Zhang(2000)은 여러 자세로 놓은 평면의 homography에서 <InlineMath math="K"/>를 구한다. 두 열 <InlineMath math="r_1"/>과{" "}
                    <InlineMath math="r_2"/>는 서로 직교하고 길이가 같다. <InlineMath math="r_i \sim K^{-1} h_i"/>이므로 두 성질은 대칭행렬{" "}
                    <InlineMath math="B"/> 하나에 대한 식이 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} h_1^\top B\, h_2 = 0, \qquad h_1^\top B\, h_1 = h_2^\top B\, h_2, \\[6pt] B = K^{-\top} K^{-1} \sim \begin{bmatrix} \frac{1}{f_x^2} & 0 & -\frac{c_x}{f_x^2} \\[8pt] 0 & \frac{1}{f_y^2} & -\frac{c_y}{f_y^2} \\[8pt] -\frac{c_x}{f_x^2} & -\frac{c_y}{f_y^2} & \frac{c_x^2}{f_x^2} + \frac{c_y^2}{f_y^2} + 1 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["h_1,\\ h_2", t("new term: first and second column of H", "새로 추가된 항. H의 첫째 열과 둘째 열")],
                ["B", t("new term: symmetric matrix of the intrinsics, known only up to a factor", "새로 추가된 항. intrinsic parameter로 이루어진 대칭행렬. 배수를 제외하고 정해진다")],
                ["K", t("intrinsic matrix without skew", "skew가 없는 intrinsic matrix")],
                ["f_x,\\ f_y,\\ c_x,\\ c_y", t("focal lengths and principal point", "focal length와 principal point")],
            ]}/>
            <T
                en={<p>
                    <InlineMath math="B"/> has five different nonzero entries and a free factor, hence four unknowns. Each
                    view gives two equations, so two views suffice. The stacked equations are again solved for a null
                    vector, and the intrinsics follow entry by entry:
                </p>}
                ko={<p>
                    <InlineMath math="B"/>에는 0이 아닌 서로 다른 원소가 다섯 개 있고 배수가 자유로우므로 미지수는 네 개다. 영상 한 장이 식 두 개를 주므로 영상 두 장이면 충분하다. 식을 모두
                    쌓아 null vector를 구하면 intrinsic parameter가 원소별로 나온다.
                </p>}
            />
            <BlockMath math="\begin{gathered} c_x = -\frac{B_{13}}{B_{11}}, \qquad c_y = -\frac{B_{23}}{B_{22}}, \qquad \lambda = B_{33} - \frac{B_{13}^2}{B_{11}} - \frac{B_{23}^2}{B_{22}}, \\[6pt] f_x = \sqrt{\lambda / B_{11}}, \qquad f_y = \sqrt{\lambda / B_{22}} \end{gathered}"/>
            <Terms items={[
                ["B_{ij}", <T en={<>entries of <InlineMath math="B"/> with an arbitrary common factor</>} ko={<>임의의 공통 배수가 곱해진 <InlineMath math="B"/>의 원소</>}/>],
                ["\\lambda", t("new term: that common factor", "새로 추가된 항. 그 공통 배수")],
                ["f_x,\\ f_y,\\ c_x,\\ c_y", t("focal lengths and principal point", "focal length와 principal point")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Check with numbers.</strong> For <InlineMath math="f_x = f_y = 400"/> and{" "}
                        <InlineMath math="(320, 240)"/>, scaled so that <InlineMath math="B_{11} = 1"/>, the entries are{" "}
                        <InlineMath math="B_{22} = 1"/>, <InlineMath math="B_{13} = -320"/>,{" "}
                        <InlineMath math="B_{23} = -240"/> and <InlineMath math="B_{33} = 320\,000"/>. Then{" "}
                        <InlineMath math="\lambda = 320\,000 - 102\,400 - 57\,600 = 160\,000"/> and{" "}
                        <InlineMath math="f_x = \sqrt{160\,000} = 400"/>.
                    </p>
                    <p>
                        <strong>Refinement.</strong> The closed form minimizes an algebraic error and ignores the
                        distortion. Its result is the initial value of the maximum likelihood estimate, which minimizes
                        the reprojection error over the intrinsics, <InlineMath math="k_1"/>,{" "}
                        <InlineMath math="k_2"/> and the pose of the plane in every view:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>수치 확인.</strong> <InlineMath math="f_x = f_y = 400"/>, 중심이 <InlineMath math="(320, 240)"/>인 카메라에서{" "}
                        <InlineMath math="B_{11} = 1"/>로 맞추면 <InlineMath math="B_{22} = 1"/>, <InlineMath math="B_{13} = -320"/>,{" "}
                        <InlineMath math="B_{23} = -240"/>, <InlineMath math="B_{33} = 320\,000"/>이다. 따라서{" "}
                        <InlineMath math="\lambda = 320\,000 - 102\,400 - 57\,600 = 160\,000"/>이고{" "}
                        <InlineMath math="f_x = \sqrt{160\,000} = 400"/>이다.
                    </p>
                    <p>
                        <strong>Refinement.</strong> closed-form solution은 algebraic error를 최소화하고 distortion을 무시한다. 이 결과를 initial
                        guess로 삼아 maximum likelihood 추정을 구한다. intrinsic parameter, <InlineMath math="k_1"/>,{" "}
                        <InlineMath math="k_2"/>, 그리고 영상마다의 평면의 pose에 대해 reprojection error를 최소화한다.
                    </p>
                </>}
            />
            <BlockMath math="\min_{K,\,k_1,\,k_2,\,T_1, \dots, T_k}\ \sum_{i=1}^{k} \sum_{j=1}^{n} \bigl\lVert m_{ij} - \pi(K, k_1, k_2,\, T_i M_j) \bigr\rVert^2"/>
            <Terms items={[
                ["m_{ij}", t("measured pixel of corner j in view i", "영상 i에서 측정한 모서리 j의 픽셀")],
                ["M_j", t("known position of the corner on the plane", "평면 위에서 알고 있는 모서리의 위치")],
                ["T_i", t("new term: pose of the plane in the camera frame of view i", "새로 추가된 항. 영상 i의 카메라 좌표에서 본 평면의 pose")],
                ["\\pi", t("projection with distortion", "distortion을 포함한 projection")],
                ["K,\\ k_1,\\ k_2", t("intrinsic matrix and radial coefficients, common to all views", "모든 영상이 공유하는 intrinsic matrix와 radial 계수")],
                ["k,\\ n", t("number of views and of corners", "영상의 수와 모서리의 수")],
            ]}/>
            <T
                en={<p>
                    <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink> solves this problem. The
                    inverse of <InlineMath math="J^\top J"/>, multiplied by the variance of the residuals, estimates the
                    covariance of the parameters.
                </p>}
                ko={<p>
                    이 문제는 <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink>로 푼다. <InlineMath math="J^\top J"/>의
                    역행렬에 residual의 분산을 곱하면 파라미터의 covariance를 추정할 수 있다.
                </p>}
            />

            <h2>{t("The Choice of Views", "영상의 선택")}</h2>
            <T
                en={<p>
                    Two views do not help if the planes are parallel. In the extreme case that the board only slides or
                    turns within its plane, the views determine nothing new:
                </p>}
                ko={<p>
                    두 평면이 평행하면 영상이 두 장이어도 도움이 되지 않는다. board가 자기 평면 안에서 회전하거나 평행이동하기만 하면 새로운 정보가 생기지 않는다.
                </p>}
            />
            <Proof title={t("Proposition (parallel planes add no constraint)", "명제 (평행한 평면은 constraint를 더하지 않는다)")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> If the planes of two views are parallel, the two equations of the second view
                        follow from those of the first (Zhang 2000). <strong>Proof.</strong> Parallel planes have the same
                        normal, so the first two columns of the rotations differ by a rotation within the plane:{" "}
                        <InlineMath math="r_1' = c\, r_1 + s\, r_2"/> and <InlineMath math="r_2' = -s\, r_1 + c\, r_2"/> with{" "}
                        <InlineMath math="c^2 + s^2 = 1"/>. The columns <InlineMath math="h_1', h_2'"/> are the same
                        combinations of <InlineMath math="h_1, h_2"/>, up to a common factor. With{" "}
                        <InlineMath math="g = h_1^\top B h_2"/> and{" "}
                        <InlineMath math="d = h_1^\top B h_1 - h_2^\top B h_2"/>, multiplying out gives{" "}
                        <InlineMath math="h_1'^\top B h_2' = (c^2 - s^2)\, g - cs\, d"/> and{" "}
                        <InlineMath math="h_1'^\top B h_1' - h_2'^\top B h_2' = 4cs\, g + (c^2 - s^2)\, d"/>. Both vanish
                        whenever <InlineMath math="g = d = 0"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> 두 영상의 평면이 평행하면 둘째 영상의 두 식은 첫째 영상의 식에서 나온다(Zhang 2000). <strong>증명.</strong> 평행한 평면은 법선이 같으므로
                        두 회전의 첫 두 열은 평면 안의 회전만큼만 다르다. 곧 <InlineMath math="c^2 + s^2 = 1"/>인{" "}
                        <InlineMath math="r_1' = c\, r_1 + s\, r_2"/>, <InlineMath math="r_2' = -s\, r_1 + c\, r_2"/>다. 공통 배수를 제외하면{" "}
                        <InlineMath math="h_1', h_2'"/>도 <InlineMath math="h_1, h_2"/>를 같은 방식으로 조합한 것이다.{" "}
                        <InlineMath math="g = h_1^\top B h_2"/>, <InlineMath math="d = h_1^\top B h_1 - h_2^\top B h_2"/>라고 두고 전개하면{" "}
                        <InlineMath math="h_1'^\top B h_2' = (c^2 - s^2)\, g - cs\, d"/>,{" "}
                        <InlineMath math="h_1'^\top B h_1' - h_2'^\top B h_2' = 4cs\, g + (c^2 - s^2)\, d"/>다.{" "}
                        <InlineMath math="g = d = 0"/>이면 둘 다 0이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        Nearly parallel planes are almost as bad. The table shows the error of{" "}
                        <InlineMath math="f_x = 420"/> for boards of 8 × 6 corners, 0.1 m apart, at a distance of about 1 m.
                        The boards are tilted by 25° to 35°, the pixel noise is 0.3, and the lens has{" "}
                        <InlineMath math="k_1 = -0.25"/>, <InlineMath math="k_2 = 0.06"/>. Each entry is the median over 30
                        noise samples. The last column is the standard deviation that the refinement reports.
                    </p>
                    <table>
                        <thead><tr><th>views</th><th>closed form</th><th>refined</th><th>reported σ</th></tr></thead>
                        <tbody>
                        <tr><td>2</td><td>10.7 px</td><td>1.5 px</td><td>2.4 px</td></tr>
                        <tr><td>5</td><td>23.3 px</td><td>1.2 px</td><td>1.3 px</td></tr>
                        <tr><td>10</td><td>13.4 px</td><td>0.4 px</td><td>0.8 px</td></tr>
                        <tr><td>5, tilt × 0.3</td><td>112.7 px</td><td>7.4 px</td><td>7.6 px</td></tr>
                        <tr><td>5, tilt × 0.1</td><td>no solution</td><td>–</td><td>–</td></tr>
                        </tbody>
                    </table>
                    <p>
                        More views do not reduce the error of the closed form, because the ignored distortion causes it.
                        Without distortion its error for five views is 0.8 pixels. With tilts of about 3° the same
                        distortion makes <InlineMath math="\lambda / B_{11}"/> negative in all 30 runs, also when the pixels
                        have no noise, and there is no focal length. Without distortion the closed form has a solution in
                        all 30 runs at these tilts.
                    </p>
                </>}
                ko={<>
                    <p>
                        거의 평행한 평면도 비슷하게 나쁘다. 표는 <InlineMath math="f_x = 420"/>의 오차다. board는 모서리가 8 × 6개이고 간격이 0.1 m이며 약 1 m 앞에 있다.
                        board의 기울기는 25°에서 35° 사이, 픽셀 noise는 0.3이고, 렌즈는 <InlineMath math="k_1 = -0.25"/>,{" "}
                        <InlineMath math="k_2 = 0.06"/>이다. 각 값은 noise를 30번 다시 뽑아 구한 median이다. 마지막 열은 refinement에서 계산한 표준편차다.
                    </p>
                    <table>
                        <thead><tr><th>영상 수</th><th>closed form</th><th>refinement 후</th><th>계산한 σ</th></tr></thead>
                        <tbody>
                        <tr><td>2</td><td>10.7 px</td><td>1.5 px</td><td>2.4 px</td></tr>
                        <tr><td>5</td><td>23.3 px</td><td>1.2 px</td><td>1.3 px</td></tr>
                        <tr><td>10</td><td>13.4 px</td><td>0.4 px</td><td>0.8 px</td></tr>
                        <tr><td>5, 기울기 × 0.3</td><td>112.7 px</td><td>7.4 px</td><td>7.6 px</td></tr>
                        <tr><td>5, 기울기 × 0.1</td><td>해 없음</td><td>–</td><td>–</td></tr>
                        </tbody>
                    </table>
                    <p>
                        영상을 늘려도 closed-form solution의 오차는 줄지 않는다. 무시한 distortion이 오차의 원인이기 때문이다. distortion이 없으면 영상 다섯 장에서 오차는
                        0.8픽셀이다. 기울기가 3° 정도이면 같은 distortion 때문에 30번 모두 <InlineMath math="\lambda / B_{11}"/>이 음수가 되어 focal
                        length를 구할 수 없으며, noise가 없어도 마찬가지다. distortion이 없으면 이 기울기에서도 30번 모두 해가 나온다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<>
                    <ol>
                        <li>The DLT with normalized points gives one homography per view.</li>
                        <li><InlineMath math="v_{ab}"/> is the row for which <InlineMath math="v_{ab}^\top b = h_a^\top B h_b"/>. The
                            columns are scaled to unit length first, because the entries of <InlineMath math="B"/> differ by
                            the square of the focal length.</li>
                        <li>The formulas above. A negative value under a root means that the views do not determine the
                            camera.</li>
                        <li>The factor <InlineMath math="s"/> makes the columns unit vectors on average and puts the plane in
                            front of the camera. Noise makes them not exactly orthogonal, so the nearest rotation is
                            taken.</li>
                        <li>Levenberg-Marquardt with <InlineMath math="6 + 6k"/> unknowns.</li>
                    </ol>
                    <p>
                        The cost of a DLT is linear in the number of points, with a singular value decomposition of nine
                        columns. The refinement builds its normal equations in <InlineMath math="O(kn)"/> per iteration. The
                        poses of different views are not coupled, so the elimination is linear in{" "}
                        <InlineMath math="k"/>.
                    </p>
                </>}
                ko={<>
                    <ol>
                        <li>점들을 normalization한 뒤 DLT로 영상마다 homography를 구한다.</li>
                        <li><InlineMath math="v_{ab}"/>는 <InlineMath math="v_{ab}^\top b = h_a^\top B h_b"/>가 되는 행이다. <InlineMath math="B"/>의
                            원소는 focal length의 제곱만큼 크기가 다르므로 먼저 열의 길이를 1로 맞춘다.</li>
                        <li>위의 식을 쓴다. 근호 안이 음수이면 영상들이 카메라를 결정하지 못한다는 뜻이다.</li>
                        <li>배수 <InlineMath math="s"/>는 두 열의 평균 길이를 1로 만들고 평면을 카메라 앞에 놓는다. noise 때문에 두 열이 정확히 직교하지 않으므로 가장 가까운 회전을
                            쓴다.</li>
                        <li>미지수가 <InlineMath math="6 + 6k"/>개인 Levenberg-Marquardt다.</li>
                    </ol>
                    <p>
                        DLT의 계산량은 점의 수에 비례하며, 열이 아홉 개인 행렬의 singular value decomposition이 들어 있다. refinement는 반복마다{" "}
                        <InlineMath math="O(kn)"/>으로 normal equation을 만든다. 서로 다른 영상의 pose는 직접 얽히지 않으므로 소거의 계산량은{" "}
                        <InlineMath math="k"/>에 비례한다.
                    </p>
                </>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The camera moves through the room, and the image shows where the points and the lines on the far wall
                    appear. Clicking a point shows its ray and its coordinates in each stage of the model. The sliders for
                    the distortion bend the lines, most of all near the corners.
                </p>}
                ko={<p>
                    방 안에서 카메라를 옮기면 점들과 먼 벽의 선이 영상의 어디에 맺히는지 나타난다. 점을 누르면 그 점의 광선과 모델의 단계마다 바뀌는 좌표를 볼 수 있다. distortion
                    슬라이더를 움직이면 선이 휘며, 모서리에서 가장 많이 휜다.
                </p>}
            />
            <CameraDemo/>
            <T
                en={<p>
                    The second demo calibrates a camera from simulated images of a checkerboard. Reducing the tilt brings
                    the planes closer to parallel. The table compares the closed form, the refinement and the standard
                    deviation that the refinement reports.
                </p>}
                ko={<p>
                    둘째 데모에서는 checkerboard를 찍은 가상의 영상으로 카메라를 calibration한다. 기울기를 줄이면 평면들이 평행에 가까워진다. 표에서 closed-form
                    solution, refinement의 결과, refinement에서 계산한 표준편차를 비교한다.
                </p>}
            />
            <CalibrationDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>core/camera</code> holds the pinhole projection and its Jacobians, which the simulator and other
                    pages use. The distortion and the calibration are in <code>visual_geometry/camera_model</code>, and the
                    DLT is in <code>visual_geometry/dlt</code>. The null vectors come from a one-sided Jacobi singular value
                    decomposition in <code>core/linalg</code> (Hestenes 1958).
                </p>}
                ko={<p>
                    <code>core/camera</code>에는 시뮬레이터와 다른 페이지도 쓰는 pinhole projection과 그 Jacobian이 있다. distortion과 calibration은{" "}
                    <code>visual_geometry/camera_model</code>에, DLT는 <code>visual_geometry/dlt</code>에 있다. null vector는{" "}
                    <code>core/linalg</code>의 one-sided Jacobi singular value decomposition으로 구한다(Hestenes 1958).
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/camera_model.py", pyModel),
                    file("python/slam/visual_geometry/dlt.py", pyDlt),
                    file("python/slam/core/camera.py", pyCamera),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/visual_geometry/camera_model.cpp", cppModel),
                    file("cpp/src/visual_geometry/dlt.cpp", cppDlt),
                    file("cpp/src/core/camera.cpp", cppCamera),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    Z. Zhang,{" "}
                    <a href="https://doi.org/10.1109/34.888718" target="_blank" rel="noopener noreferrer"><em>A Flexible New
                    Technique for Camera Calibration</em></a>, IEEE Transactions on Pattern Analysis and Machine
                    Intelligence 22(11):1330–1334, 2000 — calibration from a plane.
                </li>
                <li>
                    R. Hartley, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1017/CBO9780511811685" target="_blank" rel="noopener noreferrer"><em>Multiple
                    View Geometry in Computer Vision</em></a>, 2nd ed., Cambridge University Press, 2004 — camera models and
                    the direct linear transformation.
                </li>
                <li>
                    D. C. Brown, <em>Decentering Distortion of Lenses</em>, Photogrammetric Engineering 32(3):444–462, 1966 —
                    radial and tangential distortion.
                </li>
                <li>
                    M. R. Hestenes,{" "}
                    <a href="https://doi.org/10.1137/0106005" target="_blank" rel="noopener noreferrer"><em>Inversion of
                    Matrices by Biorthogonalization and Related Results</em></a>, Journal of the Society for Industrial and
                    Applied Mathematics 6(1):51–90, 1958 — the one-sided Jacobi method.
                </li>
            </ol>
        </>
    )
}

export default CameraModelPage
