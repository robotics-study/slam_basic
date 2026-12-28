import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import RotationDemo from "../../../components/panels/foundations/RotationDemo";
import PoseUncertaintyDemo from "../../../components/panels/foundations/PoseUncertaintyDemo";
import pyGroup from "../../../../../python/slam/core/se3.py?raw";
import pyExample from "../../../../../python/slam/foundations/lie_groups.py?raw";
import cppHeader from "../../../../../cpp/include/slam/core/se3.hpp?raw";
import cppGroup from "../../../../../cpp/src/core/se3.cpp?raw";
import cppExample from "../../../../../cpp/src/foundations/lie_groups.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const LieGroupsPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    An estimator adds small corrections to its state and stores the uncertainty of the state as a
                    covariance matrix. Both operations assume a vector space, and rotations do not form one. This page
                    derives the tools that replace them: the exponential and the logarithm, the adjoint, the left and
                    right Jacobian, and the covariance of a pose. <PageLink slug="nonlinear_least_squares"/> uses
                    them for its update of rotations, and the{" "}
                    <PageLink section="visual_geometry">visual geometry</PageLink> pages use them for camera poses.
                </p>}
                ko={<p>
                    추정기는 상태에 작은 보정량을 더하고, 상태의 불확실성을 covariance 행렬로 저장한다. 두 연산 모두 vector space를 가정하지만 회전은 vector space를 이루지
                    않는다. 이 페이지에서는 이를 대신할 도구인 exponential과 logarithm, adjoint, left Jacobian과 right Jacobian, 그리고 pose의
                    covariance를 유도한다. <PageLink slug="nonlinear_least_squares"/>에서는 회전을 갱신할 때 이 도구를 쓰고,{" "}
                    <PageLink section="visual_geometry">visual geometry</PageLink> 섹션에서는 카메라의 pose를 다룰 때 쓴다.
                </p>}
            />

            <h2>{t("Rotations and Poses as Groups", "군으로 본 회전과 pose")}</h2>
            <T
                en={<p>
                    A rotation in <InlineMath math="n"/> dimensions is a matrix that preserves lengths and
                    orientation. A pose, also called a rigid transform, is a rotation followed by a translation. With{" "}
                    <InlineMath math="n = 2"/> for planar robots and <InlineMath math="n = 3"/> for motion in space,
                    the two sets are
                </p>}
                ko={<p>
                    <InlineMath math="n"/>차원의 회전은 길이와 방향성(orientation)을 보존하는 행렬이다. pose는 rigid transform이라고도 하며, 회전한 뒤 평행이동하는
                    변환이다. 평면 로봇에서는 <InlineMath math="n = 2"/>, 공간의 운동에서는 <InlineMath math="n = 3"/>이고 두 집합은 다음과 같다.
                </p>}
            />
            <BlockMath math="\begin{gathered} SO(n) = \{ R \in \mathbb{R}^{n \times n} : R^\top R = I,\ \det R = 1 \}, \\[4pt] SE(n) = \left\{ T = \begin{bmatrix} R & t \\ 0 & 1 \end{bmatrix} : R \in SO(n),\ t \in \mathbb{R}^n \right\}, \\[4pt] T_1 T_2 = \begin{bmatrix} R_1 R_2 & R_1 t_2 + t_1 \\ 0 & 1 \end{bmatrix}, \qquad T^{-1} = \begin{bmatrix} R^\top & -R^\top t \\ 0 & 1 \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["SO(n)", t("special orthogonal group, the rotations", "special orthogonal group. 회전의 집합")],
                ["SE(n)", t("special Euclidean group, the poses", "special Euclidean group. pose의 집합")],
                ["R,\\ t", t("rotation matrix and translation vector", "rotation matrix와 translation 벡터")],
                ["T", <T en={<>the pose as a matrix. <InlineMath math="T_{ab}"/> takes a point in frame <InlineMath math="b"/> to frame <InlineMath math="a"/></>} ko={<>행렬로 나타낸 pose. <InlineMath math="T_{ab}"/>는 좌표계 <InlineMath math="b"/>의 점을 좌표계 <InlineMath math="a"/>로 옮긴다</>}/>],
                ["I", t("identity matrix", "단위행렬")],
            ]}/>
            <T
                en={<p>
                    Products and inverses stay inside each set, so both are groups. They are also smooth surfaces in
                    the space of matrices, which makes them <strong>Lie groups</strong>. The dimensions are 1 for{" "}
                    <InlineMath math="SO(2)"/>, 3 for <InlineMath math="SE(2)"/>, 3 for{" "}
                    <InlineMath math="SO(3)"/> and 6 for <InlineMath math="SE(3)"/>. The sum of two rotation matrices
                    is in general not a rotation matrix, and for <InlineMath math="n = 3"/> the order of a product
                    matters.
                </p>}
                ko={<p>
                    곱과 역행렬이 같은 집합 안에 있으므로 둘 다 군(group)이다. 또한 행렬 공간 속의 매끄러운 곡면이므로 <strong>Lie group</strong>이다. 차원은{" "}
                    <InlineMath math="SO(2)"/>가 1, <InlineMath math="SE(2)"/>가 3, <InlineMath math="SO(3)"/>가 3,{" "}
                    <InlineMath math="SE(3)"/>가 6이다. rotation matrix 둘을 더한 결과는 일반적으로 rotation matrix가 아니며,{" "}
                    <InlineMath math="n = 3"/>이면 곱하는 순서에 따라 결과가 달라진다.
                </p>}
            />

            <h2>{t("The Exponential and the Logarithm", "Exponential과 logarithm")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="R(s)"/> be a smooth path of rotations. Differentiating{" "}
                    <InlineMath math="R^\top R = I"/> gives <InlineMath math="R^\top \dot R + \dot R^\top R = 0"/>, so{" "}
                    <InlineMath math="R^\top \dot R"/> is skew-symmetric and has three free entries. They are the
                    angular velocity <InlineMath math="\omega"/> in the body frame:
                </p>}
                ko={<p>
                    <InlineMath math="R(s)"/>가 회전들로 이루어진 매끄러운 경로라고 하자. <InlineMath math="R^\top R = I"/>를 미분하면{" "}
                    <InlineMath math="R^\top \dot R + \dot R^\top R = 0"/>이므로 <InlineMath math="R^\top \dot R"/>은
                    skew-symmetric이고 자유로운 원소가 셋이다. 이 세 원소가 body frame에서 나타낸 각속도 <InlineMath math="\omega"/>다.
                </p>}
            />
            <BlockMath math="\dot R = R\,[\omega]_\times, \qquad [\omega]_\times = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}, \qquad [\omega]_\times v = \omega \times v"/>
            <Terms items={[
                ["\\dot R", <T en={<>derivative of the path with respect to <InlineMath math="s"/></>} ko={<>경로를 <InlineMath math="s"/>로 미분한 값</>}/>],
                ["\\omega", t("angular velocity in the body frame", "body frame에서 나타낸 각속도")],
                ["[\\omega]_\\times", t("skew-symmetric matrix of a vector. These matrices form the Lie algebra so(3), the tangent space at the identity", "벡터의 skew-symmetric matrix. 이 행렬들이 Lie algebra so(3), 곧 항등원에서의 tangent space를 이룬다")],
                ["v", t("any vector", "임의의 벡터")],
            ]}/>
            <T
                en={<p>
                    If <InlineMath math="\omega"/> is constant, the solution that starts at the identity is a matrix
                    exponential. Its value at <InlineMath math="s = 1"/> defines{" "}
                    <InlineMath math="\operatorname{Exp}(\phi)"/> with <InlineMath math="\phi = \omega"/>. Write{" "}
                    <InlineMath math="\phi = \theta a"/> with a unit axis <InlineMath math="a"/>. The identity{" "}
                    <InlineMath math="a \times (a \times (a \times v)) = -a \times v"/> gives{" "}
                    <InlineMath math="[a]_\times^3 = -[a]_\times"/>, so all powers in the series reduce to{" "}
                    <InlineMath math="[a]_\times"/> and <InlineMath math="[a]_\times^2"/>. Collecting them yields the
                    series of the sine and the cosine:
                </p>}
                ko={<p>
                    <InlineMath math="\omega"/>가 일정하면 항등원에서 출발하는 해는 matrix exponential이다. <InlineMath math="s = 1"/>에서의 값을{" "}
                    <InlineMath math="\phi = \omega"/>에 대한 <InlineMath math="\operatorname{Exp}(\phi)"/>로 정의한다. 단위 축{" "}
                    <InlineMath math="a"/>를 써서 <InlineMath math="\phi = \theta a"/>라고 하자.{" "}
                    <InlineMath math="a \times (a \times (a \times v)) = -a \times v"/>이므로{" "}
                    <InlineMath math="[a]_\times^3 = -[a]_\times"/>이다. 따라서 급수의 모든 거듭제곱은 <InlineMath math="[a]_\times"/>와{" "}
                    <InlineMath math="[a]_\times^2"/>으로 줄어들고, 이 둘로 묶으면 sine과 cosine의 급수가 나온다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \operatorname{Exp}(\phi) &= \sum_{k=0}^{\infty} \frac{1}{k!}\,[\phi]_\times^k \\ &= I + \Bigl(\theta - \frac{\theta^3}{3!} + \cdots\Bigr)[a]_\times + \Bigl(\frac{\theta^2}{2!} - \frac{\theta^4}{4!} + \cdots\Bigr)[a]_\times^2 \\ &= I + \sin\theta\,[a]_\times + (1 - \cos\theta)\,[a]_\times^2 \end{aligned}"/>
            <Terms items={[
                ["\\phi", t("new term: rotation vector, the rotation axis multiplied by the angle", "새로 추가된 항. rotation vector. 회전축에 회전각을 곱한 벡터다")],
                ["\\theta,\\ a", <T en={<>new term: angle <InlineMath math="\theta = \lVert\phi\rVert"/> and unit axis <InlineMath math="a = \phi / \theta"/></>} ko={<>새로 추가된 항. 회전각 <InlineMath math="\theta = \lVert\phi\rVert"/>와 단위 회전축 <InlineMath math="a = \phi / \theta"/></>}/>],
                ["\\operatorname{Exp}", t("new term: exponential map, here with a vector as its argument", "새로 추가된 항. exponential map. 여기서는 벡터를 인자로 받는다")],
                ["k", t("index of the power series", "급수의 번호")],
                ["[\\,\\cdot\\,]_\\times", t("skew-symmetric matrix of a vector", "벡터의 skew-symmetric matrix")],
            ]}/>
            <T
                en={<>
                    <p>
                        The last line is <strong>Rodrigues' formula</strong>. For the axis{" "}
                        <InlineMath math="a = (0, 0, 1)"/> its upper left 2 × 2 block is the planar rotation with the
                        entries <InlineMath math="\cos\theta"/> and <InlineMath math="\pm\sin\theta"/>, so{" "}
                        <InlineMath math="SO(2)"/> is the special case of a fixed axis.
                    </p>
                    <p>
                        The logarithm inverts the map. Because <InlineMath math="[a]_\times"/> is skew-symmetric and{" "}
                        <InlineMath math="[a]_\times^2"/> is symmetric with trace −2,
                    </p>
                </>}
                ko={<>
                    <p>
                        마지막 줄이 <strong>Rodrigues 공식</strong>이다. 축이 <InlineMath math="a = (0, 0, 1)"/>이면 왼쪽 위 2 × 2 블록은 원소가{" "}
                        <InlineMath math="\cos\theta"/>와 <InlineMath math="\pm\sin\theta"/>인 평면 회전이 된다. 곧{" "}
                        <InlineMath math="SO(2)"/>는 축이 고정된 특수한 경우다.
                    </p>
                    <p>
                        logarithm은 이 사상의 역이다. <InlineMath math="[a]_\times"/>는 skew-symmetric이고{" "}
                        <InlineMath math="[a]_\times^2"/>은 trace가 −2인 대칭행렬이므로 다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="\operatorname{tr} R = 1 + 2\cos\theta, \qquad R - R^\top = 2 \sin\theta\,[a]_\times, \qquad \operatorname{Log}(R) = \theta a, \quad \theta \in [0, \pi]"/>
            <Terms items={[
                ["\\operatorname{tr} R", t("trace, the sum of the diagonal entries. It gives the angle", "trace. diagonal 원소의 합이며 여기서 각을 얻는다")],
                ["R - R^\\top", t("twice the skew-symmetric part of R. It gives the axis", "R의 skew-symmetric 부분의 두 배. 여기서 축을 얻는다")],
                ["\\operatorname{Log}", t("new term: logarithm, the rotation vector of R with the smallest angle", "새로 추가된 항. logarithm. R의 rotation vector 가운데 각이 가장 작은 것이다")],
                ["\\theta,\\ a", t("rotation angle and unit axis", "회전각과 단위 회전축")],
            ]}/>
            <T
                en={<>
                    <p>
                        The logarithm is unique for <InlineMath math="\theta < \pi"/>. At{" "}
                        <InlineMath math="\theta = \pi"/> the axes <InlineMath math="a"/> and{" "}
                        <InlineMath math="-a"/> describe the same rotation, so the map jumps there.
                    </p>
                    <p>
                        <strong>Poses.</strong> A pose that moves with constant body velocities{" "}
                        <InlineMath math="\rho"/> (linear) and <InlineMath math="\phi"/> (angular) satisfies{" "}
                        <InlineMath math="\dot T = T\,\xi^\wedge"/>. The powers of the matrix{" "}
                        <InlineMath math="\xi^\wedge"/> repeat the rotation block and carry one factor less in the
                        translation column:
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="\theta < \pi"/>이면 logarithm은 유일하다. <InlineMath math="\theta = \pi"/>에서는 축{" "}
                        <InlineMath math="a"/>와 <InlineMath math="-a"/>가 같은 회전을 나타내므로 이 사상은 불연속이다.
                    </p>
                    <p>
                        <strong>Pose.</strong> 일정한 body 속도 <InlineMath math="\rho"/>(선속도)와{" "}
                        <InlineMath math="\phi"/>(각속도)로 움직이는 pose는 <InlineMath math="\dot T = T\,\xi^\wedge"/>를 만족한다. 행렬{" "}
                        <InlineMath math="\xi^\wedge"/>를 거듭제곱하면 회전 블록은 그대로 거듭제곱되고, translation 열에는 그보다 하나 적은 거듭제곱이 곱해진다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} \xi^\wedge = \begin{bmatrix} [\phi]_\times & \rho \\ 0 & 0 \end{bmatrix}, \qquad (\xi^\wedge)^k = \begin{bmatrix} [\phi]_\times^k & [\phi]_\times^{k-1}\rho \\ 0 & 0 \end{bmatrix} \quad (k \ge 1), \\[6pt] \operatorname{Exp}(\xi) = \begin{bmatrix} \operatorname{Exp}(\phi) & J_l(\phi)\,\rho \\ 0 & 1 \end{bmatrix}, \\[6pt] J_l(\phi) = \sum_{k=0}^{\infty} \frac{[\phi]_\times^k}{(k+1)!} = I + \frac{1 - \cos\theta}{\theta^2}[\phi]_\times + \frac{\theta - \sin\theta}{\theta^3}[\phi]_\times^2 \end{gathered}"/>
            <Terms items={[
                ["\\xi", <T en={<>new term: tangent vector <InlineMath math="(\rho, \phi)"/> with the translation first, six components in space</>} ko={<>새로 추가된 항. translation을 앞에 둔 tangent vector <InlineMath math="(\rho, \phi)"/>. 공간에서는 성분이 여섯이다</>}/>],
                ["\\rho,\\ \\phi", t("linear part of the tangent vector, and the rotation vector", "tangent vector의 선형 부분과 rotation vector")],
                ["\\xi^\\wedge", t("new term: the 4 × 4 matrix of the tangent vector, an element of the Lie algebra se(3)", "새로 추가된 항. tangent vector를 나타내는 4 × 4 행렬. Lie algebra se(3)의 원소다")],
                ["J_l(\\phi)", t("new term: the left Jacobian of SO(3). Its name is explained in a later section", "새로 추가된 항. SO(3)의 left Jacobian. 이름의 뜻은 뒤에서 설명한다")],
                ["\\theta", <T en={<>rotation angle <InlineMath math="\lVert\phi\rVert"/></>} ko={<>회전각 <InlineMath math="\lVert\phi\rVert"/></>}/>],
                ["k", t("index of the power series", "급수의 번호")],
            ]}/>
            <T
                en={<>
                    <p>
                        The closed form of <InlineMath math="J_l"/> follows from the same reduction of powers. The
                        logarithm of a pose is <InlineMath math="\phi = \operatorname{Log}(R)"/> and{" "}
                        <InlineMath math="\rho = J_l(\phi)^{-1} t"/>. The inverse exists for{" "}
                        <InlineMath math="\theta < 2\pi"/>.
                    </p>
                    <p>
                        <strong>Example.</strong> A planar robot drives with the linear velocity{" "}
                        <InlineMath math="\pi/2"/> and the angular velocity <InlineMath math="\pi/2"/> for one unit of
                        time, that is <InlineMath math="\rho = (\pi/2, 0, 0)"/> and{" "}
                        <InlineMath math="\phi = (0, 0, \pi/2)"/>. The coefficients are{" "}
                        <InlineMath math="(1 - \cos\theta)/\theta = 2/\pi"/> and{" "}
                        <InlineMath math="\sin\theta/\theta = 2/\pi"/>, so
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="J_l"/>의 닫힌 식도 거듭제곱을 같은 방법으로 줄여서 얻는다. pose의 logarithm은{" "}
                        <InlineMath math="\phi = \operatorname{Log}(R)"/>, <InlineMath math="\rho = J_l(\phi)^{-1} t"/>다. 역행렬은{" "}
                        <InlineMath math="\theta < 2\pi"/>일 때 존재한다.
                    </p>
                    <p>
                        <strong>예제.</strong> 평면 로봇이 선속도 <InlineMath math="\pi/2"/>, 각속도 <InlineMath math="\pi/2"/>로 단위 시간 동안
                        주행한다. 곧 <InlineMath math="\rho = (\pi/2, 0, 0)"/>, <InlineMath math="\phi = (0, 0, \pi/2)"/>다. 계수는{" "}
                        <InlineMath math="(1 - \cos\theta)/\theta = 2/\pi"/>와 <InlineMath math="\sin\theta/\theta = 2/\pi"/>이므로
                        다음을 얻는다.
                    </p>
                </>}
            />
            <BlockMath math="J_l(\phi) = \begin{bmatrix} \tfrac{2}{\pi} & -\tfrac{2}{\pi} & 0 \\ \tfrac{2}{\pi} & \tfrac{2}{\pi} & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad t = J_l(\phi)\,\rho = \begin{bmatrix} 1 \\ 1 \\ 0 \end{bmatrix}, \qquad R = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}"/>
            <Terms items={[
                ["J_l(\\phi)", <T en={<>left Jacobian at the angle <InlineMath math="\pi/2"/> about the vertical axis</>} ko={<>수직축을 도는 각이 <InlineMath math="\pi/2"/>일 때의 left Jacobian</>}/>],
                ["\\rho", <T en={<>linear part <InlineMath math="(\pi/2, 0, 0)"/></>} ko={<>선형 부분 <InlineMath math="(\pi/2, 0, 0)"/></>}/>],
                ["t,\\ R", t("translation and rotation after one unit of time", "단위 시간 뒤의 translation과 회전")],
            ]}/>
            <T
                en={<p>
                    The robot has driven a quarter of the unit circle, of length <InlineMath math="\pi/2"/>, and ends
                    at (1, 1) with a heading of 90°. The exponential of a planar tangent vector is the arc of the{" "}
                    <PageLink slug="motion_models">velocity motion model</PageLink>.
                </p>}
                ko={<p>
                    로봇은 길이가 <InlineMath math="\pi/2"/>인 단위원의 1/4을 돌아 heading 90°로 (1, 1)에 도착한다. 평면 tangent vector의 exponential은{" "}
                    <PageLink slug="motion_models">velocity motion model</PageLink>의 호와 같다.
                </p>}
            />

            <h2>{t("Euler Angles and the Geodesic", "Euler angle과 geodesic")}</h2>
            <T
                en={<p>
                    Roll, pitch and yaw also describe a rotation with three numbers. They can be interpolated one by
                    one, but the result is not the motion one would expect from a straight line. With{" "}
                    <InlineMath math="R = R_z(\psi) R_y(\vartheta) R_x(\varphi)"/>, the body rates of the three
                    factors add up to
                </p>}
                ko={<p>
                    roll, pitch, yaw도 회전을 세 수로 나타낸다. 세 각을 하나씩 보간할 수 있지만, 그 결과는 직선 위를 등속으로 움직이는 운동과 다르다.{" "}
                    <InlineMath math="R = R_z(\psi) R_y(\vartheta) R_x(\varphi)"/>일 때 세 회전이 내는 body 각속도를 더하면 다음과 같다.
                </p>}
            />
            <BlockMath math="\omega = \begin{bmatrix} \dot\varphi - \dot\psi\sin\vartheta \\ \dot\vartheta\cos\varphi + \dot\psi\cos\vartheta\sin\varphi \\ -\dot\vartheta\sin\varphi + \dot\psi\cos\vartheta\cos\varphi \end{bmatrix}, \qquad \lVert\omega\rVert^2 = \dot\varphi^2 + \dot\vartheta^2 + \dot\psi^2 - 2\,\dot\varphi\,\dot\psi\,\sin\vartheta"/>
            <Terms items={[
                ["\\varphi,\\ \\vartheta,\\ \\psi", t("roll, pitch and yaw. A dot marks the derivative along the path", "roll, pitch, yaw. 위의 점은 경로를 따라 미분한 값이다")],
                ["\\omega", t("angular velocity in the body frame", "body frame에서 나타낸 각속도")],
                ["\\lVert\\omega\\rVert", t("rotation rate, the angle covered per unit of path parameter", "각속도의 크기. 경로 매개변수의 단위 길이마다 회전하는 각이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The rate depends on the pitch even if the three angles change at constant rates. At{" "}
                        <InlineMath math="\vartheta = 90°"/> only the difference{" "}
                        <InlineMath math="\dot\varphi - \dot\psi"/> remains. Roll and yaw then turn about the same
                        axis, and one direction of rotation can no longer be expressed. This singularity is called{" "}
                        <strong>gimbal lock</strong>.
                    </p>
                    <p>
                        The path with constant angular velocity uses the logarithm of the relative rotation:
                    </p>
                </>}
                ko={<>
                    <p>
                        세 각이 일정한 속도로 변해도 각속도의 크기는 pitch에 따라 달라진다. <InlineMath math="\vartheta = 90°"/>에서는 차{" "}
                        <InlineMath math="\dot\varphi - \dot\psi"/>만 남는다. 이때 roll과 yaw가 같은 축을 돌리므로 나타낼 수 없는 회전 방향이 하나 생긴다. 이
                        singularity를 <strong>gimbal lock</strong>이라고 한다.
                    </p>
                    <p>각속도가 일정한 경로는 두 회전 사이의 상대 회전에 logarithm을 취해 얻는다.</p>
                </>}
            />
            <BlockMath math="R(s) = R_0\,\operatorname{Exp}\bigl(s\,\operatorname{Log}(R_0^\top R_1)\bigr), \qquad 0 \le s \le 1"/>
            <Terms items={[
                ["R_0,\\ R_1", t("start and end orientation", "시작과 끝의 orientation")],
                ["R(s)", t("orientation on the geodesic", "geodesic 위의 orientation")],
                ["s", t("path parameter", "경로의 매개변수")],
                ["\\operatorname{Exp},\\ \\operatorname{Log}", t("exponential and logarithm of SO(3)", "SO(3)의 exponential과 logarithm")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> The start is the identity, and the end has the angles{" "}
                    <InlineMath math="(90°, 0°, 90°)"/>. The pitch stays zero, so the interpolated angles turn the body
                    at the rate <InlineMath math="\sqrt{90^2 + 90^2} = 127.3°"/>. The end rotation has trace 0, hence{" "}
                    <InlineMath math="\cos\theta = -\tfrac12"/> and the geodesic covers 120°. The two orientations at{" "}
                    <InlineMath math="s = \tfrac12"/> are 19.5° apart. The geodesic is the shortest path in every case:
                </p>}
                ko={<p>
                    <strong>예제.</strong> 시작은 항등원이고 끝의 각은 <InlineMath math="(90°, 0°, 90°)"/>다. pitch가 계속 0이므로 각을 보간하면
                    물체는 <InlineMath math="\sqrt{90^2 + 90^2} = 127.3°"/>의 속도로 회전한다. 끝 회전의 trace는 0이므로{" "}
                    <InlineMath math="\cos\theta = -\tfrac12"/>이고 geodesic은 120°를 회전한다. <InlineMath math="s = \tfrac12"/>에서 두
                    orientation은 19.5° 차이가 난다. geodesic은 어느 경우에나 가장 짧은 경로다.
                </p>}
            />
            <Proof title={t("Proposition (the geodesic is the shortest path)", "명제 (geodesic은 가장 짧은 경로다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Every smooth path from <InlineMath math="R_0"/> to{" "}
                            <InlineMath math="R_1"/> satisfies{" "}
                            <InlineMath math="\int_0^1 \lVert\omega\rVert\, ds \ge \lVert\operatorname{Log}(R_0^\top R_1)\rVert"/>,
                            and the path above attains the bound.
                        </p>
                        <p>
                            <strong>Proof.</strong> Let <InlineMath math="Q(s) = R_0^\top R(s)"/> have the angle{" "}
                            <InlineMath math="\theta(s)"/> and the axis <InlineMath math="a(s)"/>, and let{" "}
                            <InlineMath math="0 < \theta < \pi"/>. Differentiating{" "}
                            <InlineMath math="\operatorname{tr} Q = 1 + 2\cos\theta"/> along the path, with{" "}
                            <InlineMath math="\dot Q = Q[\omega]_\times"/>, gives
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="R_0"/>과 <InlineMath math="R_1"/>을 잇는 모든 매끄러운 경로는{" "}
                            <InlineMath math="\int_0^1 \lVert\omega\rVert\, ds \ge \lVert\operatorname{Log}(R_0^\top R_1)\rVert"/>를
                            만족하고, 위의 경로에서 등호가 성립한다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="Q(s) = R_0^\top R(s)"/>의 각을{" "}
                            <InlineMath math="\theta(s)"/>, 축을 <InlineMath math="a(s)"/>라 하고{" "}
                            <InlineMath math="0 < \theta < \pi"/>라고 하자. <InlineMath math="\dot Q = Q[\omega]_\times"/>를 써서{" "}
                            <InlineMath math="\operatorname{tr} Q = 1 + 2\cos\theta"/>를 경로를 따라 미분하면 다음과 같다.
                        </p>
                    </>}
                />
                <BlockMath math="-2\sin\theta\,\dot\theta = \operatorname{tr}\bigl(Q[\omega]_\times\bigr) = \sin\theta\,\operatorname{tr}\bigl([a]_\times[\omega]_\times\bigr) = -2\sin\theta\; a^\top\omega"/>
                <Terms items={[
                    ["Q", <T en={<>rotation relative to the start, <InlineMath math="R_0^\top R(s)"/></>} ko={<>시작에 대한 상대 회전 <InlineMath math="R_0^\top R(s)"/></>}/>],
                    ["\\theta,\\ a", <T en={<>angle and unit axis of <InlineMath math="Q"/></>} ko={<><InlineMath math="Q"/>의 회전각과 단위 회전축</>}/>],
                    ["\\omega", t("angular velocity in the body frame", "body frame에서 나타낸 각속도")],
                ]}/>
                <T
                    en={<p>
                        The symmetric part of <InlineMath math="Q"/> drops out because its product with a
                        skew-symmetric matrix has trace zero, and{" "}
                        <InlineMath math="[a]_\times[\omega]_\times = \omega a^\top - (a^\top\omega) I"/>. Hence{" "}
                        <InlineMath math="\dot\theta = a^\top\omega \le \lVert\omega\rVert"/>. At{" "}
                        <InlineMath math="\theta = 0"/> the same bound holds for the one-sided derivative of{" "}
                        <InlineMath math="\lVert\operatorname{Log} Q\rVert"/>. A path that reaches{" "}
                        <InlineMath math="\theta = \pi"/> has already covered at least <InlineMath math="\pi"/>, the
                        largest possible value of the right side. Integration gives the bound. On the geodesic,{" "}
                        <InlineMath math="\omega = \operatorname{Log}(R_0^\top R_1)"/> is constant and parallel to the
                        axis, so equality holds. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        대칭행렬과 skew-symmetric matrix를 곱한 행렬의 trace는 0이므로 <InlineMath math="Q"/>의 대칭 부분은 사라진다. 또한{" "}
                        <InlineMath math="[a]_\times[\omega]_\times = \omega a^\top - (a^\top\omega) I"/>다. 따라서{" "}
                        <InlineMath math="\dot\theta = a^\top\omega \le \lVert\omega\rVert"/>다. <InlineMath math="\theta = 0"/>에서는{" "}
                        <InlineMath math="\lVert\operatorname{Log} Q\rVert"/>의 한쪽 미분이 같은 부등식을 만족한다.{" "}
                        <InlineMath math="\theta = \pi"/>에 도달한 경로는 이미 우변의 최댓값인 <InlineMath math="\pi"/> 이상을 회전했다. 이를 적분하면
                        부등식을 얻는다. geodesic에서는 <InlineMath math="\omega = \operatorname{Log}(R_0^\top R_1)"/>이 일정하고 축과 나란하므로
                        등호가 성립한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Left and Right Perturbations", "왼쪽 perturbation과 오른쪽 perturbation")}</h2>
            <T
                en={<p>
                    An uncertain pose is a mean multiplied by a small random transform. The product does not commute,
                    so there are two conventions. The same pose can be written both ways, and the relation between
                    them defines the <strong>adjoint</strong>:
                </p>}
                ko={<p>
                    불확실한 pose는 평균에 작은 무작위 변환을 곱한 것이다. 곱셈의 순서를 바꿀 수 없으므로 표기법이 두 가지다. 같은 pose를 어느 쪽으로도 쓸 수 있고, 두 표기의 관계가{" "}
                    <strong>adjoint</strong>를 정의한다.
                </p>}
            />
            <BlockMath math="\begin{gathered} T = \bar T\,\operatorname{Exp}(\xi) = \operatorname{Exp}(\xi')\,\bar T, \qquad \bar T\,\operatorname{Exp}(\xi)\,\bar T^{-1} = \operatorname{Exp}(\operatorname{Ad}_{\bar T}\,\xi), \\[6pt] \xi' = \operatorname{Ad}_{\bar T}\,\xi, \qquad \operatorname{Ad}_T = \begin{bmatrix} R & [t]_\times R \\ 0 & R \end{bmatrix} \end{gathered}"/>
            <Terms items={[
                ["\\bar T", t("new term: mean pose", "새로 추가된 항. 평균 pose")],
                ["\\xi", t("right perturbation, expressed in the body frame of the mean", "오른쪽 perturbation. 평균 pose의 body frame에서 나타낸 값이다")],
                ["\\xi'", t("new term: left perturbation, expressed in the world frame", "새로 추가된 항. 왼쪽 perturbation. world frame에서 나타낸 값이다")],
                ["\\operatorname{Ad}_T", t("new term: adjoint matrix, 6 × 6 with the translation first", "새로 추가된 항. adjoint 행렬. translation을 앞에 둔 6 × 6 행렬이다")],
                ["R,\\ t", <T en={<>rotation and translation of <InlineMath math="T"/></>} ko={<><InlineMath math="T"/>의 회전과 translation</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The form of the adjoint follows from one matrix product. Conjugation passes through the power
                        series, so it is enough to conjugate <InlineMath math="\xi^\wedge"/>. The rotation block becomes{" "}
                        <InlineMath math="R[\phi]_\times R^\top = [R\phi]_\times"/>, and the translation column becomes{" "}
                        <InlineMath math="R\rho - [R\phi]_\times t = R\rho + t \times R\phi"/>. These are the two rows
                        of <InlineMath math="\operatorname{Ad}_T"/>.
                    </p>
                    <p>
                        The covariance changes with the convention:{" "}
                        <InlineMath math="\Sigma' = \operatorname{Ad}_{\bar T}\,\Sigma\,\operatorname{Ad}_{\bar T}^\top"/>.
                        A covariance is therefore incomplete without its convention. This repository uses right
                        perturbations and the order <InlineMath math="(\rho, \phi)"/>, as Solà et al. (2018) do.
                        Barfoot and Furgale (2014) use left perturbations. Some libraries put the rotation first.
                    </p>
                    <p>
                        <strong>Example.</strong> A robot stands at (2, 0) with heading 0, and only its heading is
                        uncertain, with the standard deviation 0.1 rad. The right perturbation has the single variance
                        0.01. In the left convention a heading error <InlineMath math="w"/> turns the world about the
                        origin, so its linear part must move the robot back by{" "}
                        <InlineMath math="t \times (0, 0, w) = (0, -2w, 0)"/>. In the components{" "}
                        <InlineMath math="(\rho_x, \rho_y, \phi_z)"/> the two covariances of the same distribution are
                    </p>
                </>}
                ko={<>
                    <p>
                        adjoint의 식은 행렬 곱 한 번으로 얻는다. 켤레 변환은 급수의 각 항에 그대로 적용되므로 <InlineMath math="\xi^\wedge"/>만 변환하면 된다. 회전
                        블록은 <InlineMath math="R[\phi]_\times R^\top = [R\phi]_\times"/>가 되고, translation 열은{" "}
                        <InlineMath math="R\rho - [R\phi]_\times t = R\rho + t \times R\phi"/>가 된다. 이것이{" "}
                        <InlineMath math="\operatorname{Ad}_T"/>의 두 행이다.
                    </p>
                    <p>
                        표기법이 바뀌면 covariance도{" "}
                        <InlineMath math="\Sigma' = \operatorname{Ad}_{\bar T}\,\Sigma\,\operatorname{Ad}_{\bar T}^\top"/>로 바뀐다. 그래서
                        covariance를 적을 때는 어느 표기법인지 함께 밝혀야 한다. 이 저장소는 Solà et al.(2018)처럼 오른쪽 perturbation과{" "}
                        <InlineMath math="(\rho, \phi)"/> 순서를 쓴다. Barfoot과 Furgale(2014)은 왼쪽 perturbation을 쓴다. 회전을 앞에 두는
                        라이브러리도 있다.
                    </p>
                    <p>
                        <strong>예제.</strong> 로봇이 heading 0으로 (2, 0)에 있고 heading만 불확실하며 표준편차는 0.1 rad이다. 오른쪽 perturbation에서는
                        0이 아닌 분산이 0.01 하나뿐이다. 왼쪽 표기에서 heading 오차 <InlineMath math="w"/>는 원점을 중심으로 world 전체를 돌린다. 따라서 선형 부분이
                        로봇을 <InlineMath math="t \times (0, 0, w) = (0, -2w, 0)"/>만큼 되돌려야 한다. 성분을{" "}
                        <InlineMath math="(\rho_x, \rho_y, \phi_z)"/>로 쓰면 같은 분포의 두 covariance는 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\Sigma = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & 0 \\ 0 & 0 & 0.01 \end{bmatrix}, \qquad \Sigma' = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0.04 & -0.02 \\ 0 & -0.02 & 0.01 \end{bmatrix}"/>
            <Terms items={[
                ["\\Sigma", t("covariance of the right perturbation", "오른쪽 perturbation의 covariance")],
                ["\\Sigma'", t("covariance of the left perturbation", "왼쪽 perturbation의 covariance")],
            ]}/>

            <h2>{t("The Left and Right Jacobian", "Left Jacobian과 right Jacobian")}</h2>
            <T
                en={<p>
                    Linearization needs the change of <InlineMath math="\operatorname{Exp}(\phi)"/> when its argument
                    changes. Because rotations do not commute,{" "}
                    <InlineMath math="\operatorname{Exp}(\phi + \delta)"/> differs from{" "}
                    <InlineMath math="\operatorname{Exp}(\phi)\operatorname{Exp}(\delta)"/>. To first order in{" "}
                    <InlineMath math="\delta"/> the difference is a matrix:
                </p>}
                ko={<p>
                    선형화하려면 인자가 변할 때 <InlineMath math="\operatorname{Exp}(\phi)"/>가 얼마나 변하는지 알아야 한다. 회전은 교환법칙을 따르지 않으므로{" "}
                    <InlineMath math="\operatorname{Exp}(\phi + \delta)"/>는{" "}
                    <InlineMath math="\operatorname{Exp}(\phi)\operatorname{Exp}(\delta)"/>와 다르다. <InlineMath math="\delta"/>의 1차까지 이
                    차이는 행렬 하나로 나타낼 수 있다.
                </p>}
            />
            <BlockMath math="\begin{gathered} \operatorname{Exp}(\phi + \delta) \approx \operatorname{Exp}\bigl(J_l(\phi)\,\delta\bigr)\operatorname{Exp}(\phi) \approx \operatorname{Exp}(\phi)\operatorname{Exp}\bigl(J_r(\phi)\,\delta\bigr), \\[6pt] J_l(\phi) = \int_0^1 \operatorname{Exp}(u\phi)\,du, \qquad J_r(\phi) = \operatorname{Exp}(\phi)^\top J_l(\phi) = J_l(-\phi) \end{gathered}"/>
            <Terms items={[
                ["\\phi,\\ \\delta", t("rotation vector and its small change", "rotation vector와 그 작은 변화")],
                ["J_l", t("left Jacobian. Its integral equals the series found for the translation of a pose", "left Jacobian. 이 적분은 앞에서 pose의 translation에 나온 급수와 같다")],
                ["J_r", t("new term: right Jacobian", "새로 추가된 항. right Jacobian")],
                ["u", t("integration variable", "적분 변수")],
            ]}/>
            <Proof title={t("Derivation of the left Jacobian", "Left Jacobian의 유도")}>
                <T
                    en={<p>
                        Let <InlineMath math="R(s, \varepsilon) = \operatorname{Exp}(s(\phi + \varepsilon\delta))"/>.
                        The matrix <InlineMath math="\partial_\varepsilon R\,R^\top"/> is skew-symmetric. Call its
                        vector <InlineMath math="w(s)"/> at <InlineMath math="\varepsilon = 0"/>. The path satisfies{" "}
                        <InlineMath math="\partial_s R = [\phi + \varepsilon\delta]_\times R"/>, since the exponential
                        commutes with its own argument. Exchanging the two derivatives,
                    </p>}
                    ko={<p>
                        <InlineMath math="R(s, \varepsilon) = \operatorname{Exp}(s(\phi + \varepsilon\delta))"/>라고 하자.{" "}
                        <InlineMath math="\partial_\varepsilon R\,R^\top"/>은 skew-symmetric이다. <InlineMath math="\varepsilon = 0"/>에서
                        이 행렬이 나타내는 벡터를 <InlineMath math="w(s)"/>라고 한다. exponential은 자기 인자와 교환되므로 이 경로는{" "}
                        <InlineMath math="\partial_s R = [\phi + \varepsilon\delta]_\times R"/>을 만족한다. 두 미분의 순서를 바꾸면 다음과 같다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \frac{d}{ds}[w]_\times &= \partial_\varepsilon(\partial_s R)\,R^\top + \partial_\varepsilon R\,(\partial_s R)^\top \\ &= [\delta]_\times + [\phi]_\times[w]_\times - [w]_\times[\phi]_\times = [\delta + \phi \times w]_\times \end{aligned}"/>
                <Terms items={[
                    ["w(s)", <T en={<>vector of <InlineMath math="\partial_\varepsilon R\,R^\top"/>, the first-order change on the left side</>} ko={<><InlineMath math="\partial_\varepsilon R\,R^\top"/>의 벡터. 왼쪽에 나타난 1차 변화다</>}/>],
                    ["\\varepsilon", t("size of the change of the argument", "인자가 변한 크기")],
                    ["\\phi,\\ \\delta", t("rotation vector and direction of its change", "rotation vector와 그 변화의 방향")],
                ]}/>
                <T
                    en={<p>
                        The linear equation <InlineMath math="\dot w = \phi \times w + \delta"/> with{" "}
                        <InlineMath math="w(0) = 0"/> has the solution{" "}
                        <InlineMath math="w(s) = \int_0^s \operatorname{Exp}((s - u)\phi)\,\delta\,du"/>. At{" "}
                        <InlineMath math="s = 1"/> this is <InlineMath math="J_l(\phi)\delta"/>, and integrating the
                        series of the exponential term by term gives the factor <InlineMath math="1/(k+1)!"/>. Moving
                        the perturbation to the right side multiplies it by{" "}
                        <InlineMath math="\operatorname{Exp}(\phi)^\top"/>, and{" "}
                        <InlineMath math="\int_0^1 \operatorname{Exp}((u - 1)\phi)\,du = \int_0^1 \operatorname{Exp}(-u\phi)\,du"/>{" "}
                        proves <InlineMath math="J_r(\phi) = J_l(-\phi)"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="w(0) = 0"/>인 선형 방정식 <InlineMath math="\dot w = \phi \times w + \delta"/>의 해는{" "}
                        <InlineMath math="w(s) = \int_0^s \operatorname{Exp}((s - u)\phi)\,\delta\,du"/>다.{" "}
                        <InlineMath math="s = 1"/>에서 이 값은 <InlineMath math="J_l(\phi)\delta"/>이고, exponential의 급수를 항별로 적분하면 계수{" "}
                        <InlineMath math="1/(k+1)!"/>이 나온다. perturbation을 오른쪽으로 옮기면{" "}
                        <InlineMath math="\operatorname{Exp}(\phi)^\top"/>이 곱해진다.{" "}
                        <InlineMath math="\int_0^1 \operatorname{Exp}((u - 1)\phi)\,du = \int_0^1 \operatorname{Exp}(-u\phi)\,du"/>이므로{" "}
                        <InlineMath math="J_r(\phi) = J_l(-\phi)"/>다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Take <InlineMath math="\phi = (0, 0, \pi/2)"/> and{" "}
                        <InlineMath math="\delta = (0.1, 0, 0)"/>. The right Jacobian is the transpose of the matrix in
                        the earlier example, so{" "}
                        <InlineMath math="J_r(\phi)\,\delta = (0.0637, -0.0637, 0)"/>. The exact value{" "}
                        <InlineMath math="\operatorname{Log}(\operatorname{Exp}(\phi)^\top\operatorname{Exp}(\phi + \delta)) = (0.0637, -0.0637, 0.0012)"/>{" "}
                        differs by a term of second order.
                    </p>
                    <p>
                        For poses the same derivation holds with the 6 × 6 matrices. The left Jacobian of{" "}
                        <InlineMath math="SE(3)"/> is block triangular, with <InlineMath math="J_l(\phi)"/> on the
                        diagonal and a 3 × 3 block that depends on both <InlineMath math="\rho"/> and{" "}
                        <InlineMath math="\phi"/>. Its closed form is given by Solà et al. (2018) and implemented in{" "}
                        <code>core/se3</code>.
                    </p>
                    <p>
                        <strong>Use in least squares.</strong> A measured relative pose <InlineMath math="Z"/> between
                        two poses has the residual{" "}
                        <InlineMath math="e = \operatorname{Log}(Z^{-1} T_i^{-1} T_j)"/>. Perturbing each pose on the
                        right and moving both perturbations to the right end gives its Jacobians:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="\phi = (0, 0, \pi/2)"/>, <InlineMath math="\delta = (0.1, 0, 0)"/>라고
                        하자. right Jacobian은 앞 예제에 나온 행렬의 전치행렬이므로{" "}
                        <InlineMath math="J_r(\phi)\,\delta = (0.0637, -0.0637, 0)"/>이다. 정확한 값{" "}
                        <InlineMath math="\operatorname{Log}(\operatorname{Exp}(\phi)^\top\operatorname{Exp}(\phi + \delta)) = (0.0637, -0.0637, 0.0012)"/>와의
                        차이는 2차 항이다.
                    </p>
                    <p>
                        pose에서도 6 × 6 행렬로 같은 유도를 할 수 있다. <InlineMath math="SE(3)"/>의 left Jacobian은 block triangular다.
                        diagonal에는 <InlineMath math="J_l(\phi)"/>가 있고, 나머지 3 × 3 블록은 <InlineMath math="\rho"/>와{" "}
                        <InlineMath math="\phi"/>에 모두 의존한다. 닫힌 식은 Solà et al.(2018)에 있으며 <code>core/se3</code>에 구현했다.
                    </p>
                    <p>
                        <strong>Least squares에서의 쓰임.</strong> 두 pose 사이의 relative pose <InlineMath math="Z"/>를 측정했을 때 residual은{" "}
                        <InlineMath math="e = \operatorname{Log}(Z^{-1} T_i^{-1} T_j)"/>다. 각 pose를 오른쪽에서 perturb하고 두 perturbation을
                        오른쪽 끝으로 옮기면 Jacobian을 얻는다.
                    </p>
                </>}
            />
            <BlockMath math="\frac{\partial e}{\partial \xi_j} = J_r^{-1}(e), \qquad \frac{\partial e}{\partial \xi_i} = -J_r^{-1}(e)\,\operatorname{Ad}_{T_j^{-1} T_i}"/>
            <Terms items={[
                ["e", t("residual, a tangent vector with six components", "residual. 성분이 여섯인 tangent vector다")],
                ["\\xi_i,\\ \\xi_j", <T en={<>new term: right perturbations of the poses <InlineMath math="T_i"/> and <InlineMath math="T_j"/></>} ko={<>새로 추가된 항. pose <InlineMath math="T_i"/>와 <InlineMath math="T_j"/>의 오른쪽 perturbation</>}/>],
                ["J_r^{-1}", t("inverse of the right Jacobian of SE(3), a 6 × 6 matrix", "SE(3)의 right Jacobian의 역행렬. 6 × 6 행렬이다")],
                ["\\operatorname{Ad}", t("adjoint matrix of the pose of i seen from j", "j에서 본 i의 pose의 adjoint 행렬")],
            ]}/>

            <h2>{t("Propagating the Covariance of a Pose", "Pose의 covariance 전파")}</h2>
            <T
                en={<p>
                    Two uncertain poses with independent errors are multiplied, for example the current estimate and
                    the next odometry step. The adjoint moves the first perturbation past the second mean:
                </p>}
                ko={<p>
                    오차가 서로 독립인 불확실한 pose 둘을 곱한다고 하자. 현재 추정에 다음 odometry 스텝을 곱하는 경우가 그 예다. adjoint를 써서 첫 perturbation을 두 번째 평균의
                    오른쪽으로 옮긴다.
                </p>}
            />
            <BlockMath math="\begin{gathered} T_1 T_2 = \bar T_1 \operatorname{Exp}(\xi_1)\,\bar T_2 \operatorname{Exp}(\xi_2) = \bar T_1 \bar T_2\,\operatorname{Exp}\bigl(\operatorname{Ad}_{\bar T_2^{-1}}\xi_1\bigr)\operatorname{Exp}(\xi_2), \\[6pt] \xi_{12} \approx \operatorname{Ad}_{\bar T_2^{-1}}\xi_1 + \xi_2, \qquad \Sigma_{12} = \operatorname{Ad}_{\bar T_2^{-1}}\,\Sigma_1\,\operatorname{Ad}_{\bar T_2^{-1}}^\top + \Sigma_2 \end{gathered}"/>
            <Terms items={[
                ["\\bar T_1,\\ \\bar T_2", t("mean poses", "평균 pose")],
                ["\\xi_1,\\ \\xi_2", t("independent right perturbations with zero mean", "평균이 0이고 서로 독립인 오른쪽 perturbation")],
                ["\\xi_{12}", <T en={<>new term: right perturbation of the product about <InlineMath math="\bar T_1\bar T_2"/></>} ko={<>새로 추가된 항. <InlineMath math="\bar T_1\bar T_2"/>에 대한 곱의 오른쪽 perturbation</>}/>],
                ["\\Sigma_1,\\ \\Sigma_2,\\ \\Sigma_{12}", t("their covariances", "각각의 covariance")],
                ["\\operatorname{Ad}", t("adjoint matrix", "adjoint 행렬")],
            ]}/>
            <T
                en={<>
                    <p>
                        The approximation is the product of the last two exponentials. Its neglected terms contain
                        products of <InlineMath math="\xi_1"/> and <InlineMath math="\xi_2"/>. For the inverse,{" "}
                        <InlineMath math="T^{-1} = \operatorname{Exp}(-\xi)\bar T^{-1} = \bar T^{-1}\operatorname{Exp}(-\operatorname{Ad}_{\bar T}\xi)"/>,
                        so its covariance is{" "}
                        <InlineMath math="\operatorname{Ad}_{\bar T}\Sigma\operatorname{Ad}_{\bar T}^\top"/>, without
                        an approximation.
                    </p>
                    <p>
                        <strong>Example.</strong> A robot drives two straight steps of 1 m, and each step has only a
                        heading error with the standard deviation 0.1 rad. After the first step the covariance in{" "}
                        <InlineMath math="(\rho_x, \rho_y, \phi_z)"/> has the single entry 0.01. The second mean has{" "}
                        <InlineMath math="\bar T_2^{-1}"/> with the translation (−1, 0), whose adjoint turns a heading
                        error <InlineMath math="w"/> into the sideways error <InlineMath math="w"/> at the new body:
                    </p>
                </>}
                ko={<>
                    <p>
                        근사가 들어가는 곳은 마지막 두 exponential의 곱이다. 생략한 항에는 <InlineMath math="\xi_1"/>과{" "}
                        <InlineMath math="\xi_2"/>의 곱이 들어 있다. 역변환은{" "}
                        <InlineMath math="T^{-1} = \operatorname{Exp}(-\xi)\bar T^{-1} = \bar T^{-1}\operatorname{Exp}(-\operatorname{Ad}_{\bar T}\xi)"/>이므로
                        근사 없이 covariance가 <InlineMath math="\operatorname{Ad}_{\bar T}\Sigma\operatorname{Ad}_{\bar T}^\top"/>다.
                    </p>
                    <p>
                        <strong>예제.</strong> 로봇이 1 m씩 두 스텝을 직진하고, 스텝마다 표준편차 0.1 rad의 heading 오차만 있다. 첫 스텝 뒤{" "}
                        <InlineMath math="(\rho_x, \rho_y, \phi_z)"/>의 covariance에서 0이 아닌 원소는 0.01 하나다. 두 번째 평균의 역변환{" "}
                        <InlineMath math="\bar T_2^{-1}"/>은 translation이 (−1, 0)이고, 그 adjoint는 heading 오차{" "}
                        <InlineMath math="w"/>를 새 body frame의 옆 방향 오차 <InlineMath math="w"/>로 바꾼다.
                    </p>
                </>}
            />
            <BlockMath math="\Sigma_{12} = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0.01 & 0.01 \\ 0 & 0.01 & 0.01 \end{bmatrix} + \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0 & 0 \\ 0 & 0 & 0.01 \end{bmatrix} = \begin{bmatrix} 0 & 0 & 0 \\ 0 & 0.01 & 0.01 \\ 0 & 0.01 & 0.02 \end{bmatrix}"/>
            <Terms items={[
                ["\\Sigma_{12}", <T en={<>covariance after two steps, in the components <InlineMath math="(\rho_x, \rho_y, \phi_z)"/></>} ko={<>두 스텝 뒤의 covariance. 성분은 <InlineMath math="(\rho_x, \rho_y, \phi_z)"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    The sideways standard deviation is 0.1 m, the first heading error times the second step length. For
                    planar poses this recursion and the one with the Jacobians of <InlineMath math="(x, y, \theta)"/> on
                    the page <PageLink slug="motion_models"/> describe the same first-order covariance in different
                    coordinates. What differs is the shape of the region that each Gaussian assigns to a pose.
                </p>}
                ko={<p>
                    옆 방향의 표준편차는 첫 heading 오차에 두 번째 스텝의 길이를 곱한 0.1 m다. 평면 pose에서는 이 점화식과 <PageLink slug="motion_models"/> 페이지에서{" "}
                    <InlineMath math="(x, y, \theta)"/>의 Jacobian으로 만든 점화식이 같은 1차 covariance를 서로 다른 좌표로 나타낸다. 다른 점은 각 Gaussian이 pose에
                    부여하는 영역의 모양이다.
                </p>}
            />

            <h2>{t("Where the First-Order Covariance Fails", "1차 covariance가 맞지 않는 경우")}</h2>
            <T
                en={<>
                    <p>
                        After a long drive with an uncertain heading, the possible positions lie on a curved band,
                        since every heading error leads to a different arc. An ellipse in{" "}
                        <InlineMath math="(x, y)"/> cannot follow the band. A Gaussian in the tangent space can,
                        because the exponential bends its level sets (Long et al. 2012). The table gives the share of
                        4000 simulated poses inside the 95% region of each Gaussian after 10 straight steps of 1 m. Each
                        step has the standard deviations 0.1 m forward, 0.05 m sideways and the listed heading error.
                    </p>
                    <table>
                        <thead><tr><th>heading σ per step</th><th>Gaussian in the tangent space</th><th>Gaussian in (x, y, θ)</th></tr></thead>
                        <tbody>
                        <tr><td>0.02 rad</td><td>95.0%</td><td>95.0%</td></tr>
                        <tr><td>0.05 rad</td><td>94.9%</td><td>94.5%</td></tr>
                        <tr><td>0.10 rad</td><td>93.7%</td><td>88.0%</td></tr>
                        <tr><td>0.15 rad</td><td>88.3%</td><td>74.7%</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Both use the same first-order covariance, and both fail when the heading error grows. With 20
                        steps, a heading error of 0.1 rad per step and only 0.02 m in the other directions, the regions
                        contain 45.4% and 22.3%. The accumulated heading then has a standard deviation of 26°, and the
                        neglected second-order terms are as large as the thin translation error. Barfoot and Furgale
                        (2014) add terms up to fourth order in the perturbations. An estimator avoids the problem by
                        correcting the pose before the heading error becomes large.
                    </p>
                </>}
                ko={<>
                    <p>
                        heading이 불확실한 채로 오래 주행하면 heading 오차마다 다른 호를 그리므로 가능한 위치가 휘어진 띠를 이룬다.{" "}
                        <InlineMath math="(x, y)"/> 위의 타원은 이 띠를 따라갈 수 없다. tangent space의 Gaussian은 exponential이 등위면을 휘게 하므로
                        따라갈 수 있다(Long et al. 2012). 표는 1 m씩 10스텝을 직진한 뒤, 시뮬레이션한 pose 4000개 가운데 각 Gaussian의 95% 영역에 든 비율이다. 스텝마다
                        표준편차는 전진 방향 0.1 m, 옆 방향 0.05 m이고 heading은 표에 적은 값이다.
                    </p>
                    <table>
                        <thead><tr><th>스텝당 heading σ</th><th>tangent space의 Gaussian</th><th>(x, y, θ)의 Gaussian</th></tr></thead>
                        <tbody>
                        <tr><td>0.02 rad</td><td>95.0%</td><td>95.0%</td></tr>
                        <tr><td>0.05 rad</td><td>94.9%</td><td>94.5%</td></tr>
                        <tr><td>0.10 rad</td><td>93.7%</td><td>88.0%</td></tr>
                        <tr><td>0.15 rad</td><td>88.3%</td><td>74.7%</td></tr>
                        </tbody>
                    </table>
                    <p>
                        두 방법은 같은 1차 covariance를 쓰며, heading 오차가 커지면 둘 다 맞지 않는다. 20스텝 동안 heading 오차가 스텝당 0.1 rad이고 나머지 방향은 0.02
                        m뿐이면 영역에 든 비율은 각각 45.4%와 22.3%다. 이때 누적된 heading의 표준편차는 26°이고, 생략한 2차 항이 얇은 translation 오차만큼 크다.
                        Barfoot과 Furgale(2014)은 perturbation의 4차 항까지 더한다. 추정기에서는 heading 오차가 커지기 전에 pose를 보정하면 이 문제를 피할 수
                        있다.
                    </p>
                </>}
            />

            <h2>{t("Numerical Evaluation", "수치 계산")}</h2>
            <T
                en={<ul>
                    <li>
                        <strong>Small angles.</strong> The coefficients{" "}
                        <InlineMath math="(1 - \cos\theta)/\theta^2"/> and{" "}
                        <InlineMath math="(\theta - \sin\theta)/\theta^3"/> subtract nearly equal numbers. The first
                        is computed as{" "}
                        <InlineMath math="\tfrac12\bigl(\sin(\theta/2)/(\theta/2)\bigr)^2"/>, which has no
                        subtraction, and the second by its Taylor series for <InlineMath math="\theta < 0.1"/>.
                    </li>
                    <li>
                        <strong>Angles near π.</strong> There <InlineMath math="R - R^\top"/> vanishes, and with it the
                        axis. The implementation converts <InlineMath math="R"/> to a unit quaternion, divides by its
                        largest component, and takes{" "}
                        <InlineMath math="\theta = 2\operatorname{atan2}(\lVert q_v\rVert, q_w)"/> from its vector and
                        scalar part.
                    </li>
                    <li>
                        <strong>Long products.</strong> Rounding errors make a product of many rotation matrices
                        slowly lose orthogonality. The nearest rotation in the Frobenius norm restores it (
                        <code>nearest_rotation</code> in <code>core/linalg</code>).
                    </li>
                    <li>
                        <strong>Cost.</strong> All functions on this page take a fixed number of operations. The 6 × 6
                        covariance recursion is the most expensive one.
                    </li>
                </ul>}
                ko={<ul>
                    <li>
                        <strong>작은 각.</strong> 계수 <InlineMath math="(1 - \cos\theta)/\theta^2"/>과{" "}
                        <InlineMath math="(\theta - \sin\theta)/\theta^3"/>은 거의 같은 두 수를 뺀다. 첫째는 뺄셈이 없는{" "}
                        <InlineMath math="\tfrac12\bigl(\sin(\theta/2)/(\theta/2)\bigr)^2"/>으로 계산하고, 둘째는{" "}
                        <InlineMath math="\theta < 0.1"/>에서 Taylor 급수로 계산한다.
                    </li>
                    <li>
                        <strong>π에 가까운 각.</strong> <InlineMath math="R - R^\top"/>이 0에 가까워져 축을 알 수 없게 된다. 구현에서는{" "}
                        <InlineMath math="R"/>을 단위 quaternion으로 바꾸되 가장 큰 성분으로 나누고, 벡터 부분과 스칼라 부분에서{" "}
                        <InlineMath math="\theta = 2\operatorname{atan2}(\lVert q_v\rVert, q_w)"/>를 구한다.
                    </li>
                    <li>
                        <strong>긴 곱.</strong> rotation matrix를 많이 곱하면 반올림 오차로 직교성이 조금씩 깨진다. Frobenius norm으로 가장 가까운 회전을 구하면
                        바로잡을 수 있다(<code>core/linalg</code>의 <code>nearest_rotation</code>).
                    </li>
                    <li>
                        <strong>계산량.</strong> 이 페이지의 함수는 모두 연산 횟수가 일정하다. 그중 6 × 6 covariance의 점화식이 가장 많은 계산을 한다.
                    </li>
                </ul>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The first figure turns the same body between two orientations, on the left by interpolating the
                    Euler angles and on the right along the geodesic. The chart shows the rotation rate of both. The
                    angles of the start and the end can be changed.
                </p>}
                ko={<p>
                    첫 그림에서는 같은 물체가 두 orientation 사이를 회전한다. 왼쪽은 Euler angle의 보간이고 오른쪽은 geodesic이다. 그래프에는 두 경로의 각속도가 나온다. 시작과
                    끝의 각을 바꿀 수 있다.
                </p>}
            />
            <RotationDemo/>
            <T
                en={<p>
                    The second figure compounds steps of 1 m with random errors. The vertical axis is the heading
                    relative to the mean, so each point is one planar pose. The green surface is the 95% region of the
                    Gaussian in the tangent space, and the red surface is the 95% region of the Gaussian in{" "}
                    <InlineMath math="(x, y, \theta)"/>. A larger heading error bends the cloud away from the red
                    ellipsoid first.
                </p>}
                ko={<p>
                    둘째 그림에서는 무작위 오차가 있는 1 m 스텝을 이어 붙인다. 세로축은 평균에 대한 heading이므로 점 하나가 평면 pose 하나를 나타낸다. 초록 면은 tangent space의
                    Gaussian이 나타내는 95% 영역이고, 빨간 면은 <InlineMath math="(x, y, \theta)"/>의 Gaussian이 나타내는 95% 영역이다. heading 오차를 키우면
                    점들이 빨간 타원체를 먼저 벗어난다.
                </p>}
            />
            <PoseUncertaintyDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>core/se3</code> holds the group operations, the exponential, the logarithm, the adjoint and
                    the Jacobians. <code>foundations/lie_groups</code> holds what this page compares: the two
                    interpolations and the propagation of covariances. The C++ version returns the same numbers bit
                    for bit, and the figures run a TypeScript copy that is checked against both.
                </p>}
                ko={<p>
                    <code>core/se3</code>에는 군 연산, exponential, logarithm, adjoint, Jacobian이 있다.{" "}
                    <code>foundations/lie_groups</code>에는 이 페이지에서 비교한 두 보간과 covariance 전파가 있다. C++ 구현은 Python과 비트까지 같은 값을
                    내고, 그림은 둘과 대조해 검증한 TypeScript 구현으로 계산한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/se3.py", pyGroup),
                    file("python/slam/foundations/lie_groups.py", pyExample),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/core/se3.hpp", cppHeader),
                    file("cpp/src/core/se3.cpp", cppGroup),
                    file("cpp/src/foundations/lie_groups.cpp", cppExample),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Solà, J. Deray, D. Atchuthan,{" "}
                    <a href="https://arxiv.org/abs/1812.01537" target="_blank" rel="noopener noreferrer"><em>A Micro Lie
                    Theory for State Estimation in Robotics</em></a>, arXiv:1812.01537, 2018 — conventions, adjoint and
                    Jacobians used on this page.
                </li>
                <li>
                    T. D. Barfoot, P. T. Furgale,{" "}
                    <a href="https://doi.org/10.1109/TRO.2014.2298059" target="_blank" rel="noopener noreferrer"><em>Associating
                    Uncertainty With Three-Dimensional Poses for Use in Estimation Problems</em></a>, IEEE Transactions
                    on Robotics 30(3):679–693, 2014 — covariance of compounded poses, with higher-order terms.
                </li>
                <li>
                    A. W. Long, K. C. Wolfe, M. J. Mashner, G. S. Chirikjian,{" "}
                    <a href="https://doi.org/10.15607/RSS.2012.VIII.034" target="_blank" rel="noopener noreferrer"><em>The
                    Banana Distribution is Gaussian: A Localization Study with Exponential Coordinates</em></a>,
                    Robotics: Science and Systems, 2012 — Gaussians in exponential coordinates for planar robots.
                </li>
                <li>
                    T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1017/9781009299909" target="_blank" rel="noopener noreferrer"><em>State
                    Estimation for Robotics</em></a>, 2nd ed., Cambridge University Press, 2024 — textbook treatment of
                    matrix Lie groups for estimation.
                </li>
            </ol>
        </>
    )
}

export default LieGroupsPage
