import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import DetectorDemo from "../../../components/panels/visual_geometry/DetectorDemo";
import MatchingDemo from "../../../components/panels/visual_geometry/MatchingDemo";
import pyCorner from "../../../../../python/slam/visual_geometry/corner_detection.py?raw";
import pyOrb from "../../../../../python/slam/visual_geometry/orb.py?raw";
import pyMatching from "../../../../../python/slam/core/matching.py?raw";
import cppCorner from "../../../../../cpp/src/visual_geometry/corner_detection.cpp?raw";
import cppOrb from "../../../../../cpp/src/visual_geometry/orb.cpp?raw";
import cppMatching from "../../../../../cpp/src/core/matching.cpp?raw";

const PSEUDOCODE = `function DetectAndMatch(I_1, I_2, N, t, D_max, r):
    for each image I in {I_1, I_2}:
        for each level l of the pyramid of I:
            F = FAST(I_l);  R = Harris(I_l)            # 1
            C = local maxima of F greater than t
            keep the N_l points of C with largest R    # 2
            for each kept point x:
                theta = atan2(m_01, m_10)              # 3
                d = BRIEF(smoothed I_l, x, theta)      # 4
    for each descriptor d_i of I_1:
        j, h_1, h_2 = nearest and second nearest in I_2  # 5
        if h_1 <= D_max and h_1 < r * h_2:
            if d_i is the nearest neighbor of d_j:     # 6
                add the match (i, j)`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const FeatureMatchingPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The geometry of two images starts from pixels that show the same point in space. This page describes how
                    such pairs are found. A <strong>detector</strong> selects points that can be found again in another image, a{" "}
                    <strong>descriptor</strong> summarizes the neighborhood of each point, and <strong>matching</strong> pairs
                    similar descriptors. The page derives the structure tensor and the detectors built on it, the selection of a
                    scale and an orientation, and the binary descriptor ORB. All images on this page are rendered from a known
                    scene, so every match can be checked.
                </p>}
                ko={<p>
                    두 영상의 기하는 공간의 같은 점을 보여 주는 픽셀 쌍에서 시작한다. 이 페이지에서는 그런 쌍을 찾는 방법을 다룬다. <strong>detector</strong>는 다른 영상에서도 다시 찾을 수
                    있는 점을 고르고, <strong>descriptor</strong>는 점 주변의 모습을 요약하며, <strong>matching</strong>은 비슷한 descriptor끼리 짝짓는다. structure tensor와 이를
                    쓰는 detector, scale과 orientation을 정하는 방법, binary descriptor인 ORB를 차례로 유도한다. 이 페이지의 영상은 모두 알고 있는 장면을 렌더링한 것이므로 match마다
                    정답을 확인할 수 있다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    Two images <InlineMath math="I_1"/> and <InlineMath math="I_2"/> show the same static scene from the camera
                    poses <InlineMath math="T_1"/> and <InlineMath math="T_2"/>. A pixel <InlineMath math="x"/> of the first image
                    shows the surface point <InlineMath math="X(x)"/>. Its true correspondence is
                </p>}
                ko={<p>
                    두 영상 <InlineMath math="I_1"/>과 <InlineMath math="I_2"/>는 움직이지 않는 같은 장면을 카메라 pose <InlineMath math="T_1"/>과{" "}
                    <InlineMath math="T_2"/>에서 본 것이다. 첫 영상의 픽셀 <InlineMath math="x"/>에는 표면 점 <InlineMath math="X(x)"/>가 보인다. 이 픽셀의 참 대응점은 다음과 같다.
                </p>}
            />
            <BlockMath math="x' = \pi\bigl(T_2^{-1} X(x)\bigr)"/>
            <Terms items={[
                ["x,\\ x'", t("pixel of the first image and its correspondence in the second", "첫 영상의 픽셀과 둘째 영상에서의 대응점")],
                ["X(x)", t("surface point that the pixel shows, in the world frame", "픽셀에 보이는 표면 점의 world 좌표")],
                ["T_2", t("pose of the second camera in the world frame", "world frame에서 둘째 카메라의 pose")],
                ["\\pi", t("projection from the camera frame to the image", "카메라 좌표에서 영상으로 가는 projection")],
            ]}/>
            <T
                en={<p>
                    Neither <InlineMath math="X"/> nor <InlineMath math="T_2"/> is known in practice, so the correspondence must be
                    found from gray values alone. The gray values around <InlineMath math="x"/> and{" "}
                    <InlineMath math="x'"/> differ because of the viewpoint, the illumination and the noise. A pair is counted as
                    correct here if the matched point lies within 3 pixels of <InlineMath math="x'"/>. <strong>Precision</strong> is
                    the fraction of the reported matches that are correct. <strong>Recall</strong> is the fraction of the possible
                    matches that are found, where a match is possible if both detectors selected the point (Mikolajczyk and Schmid
                    2005).
                </p>}
                ko={<p>
                    실제로는 <InlineMath math="X"/>도 <InlineMath math="T_2"/>도 모르므로 gray value만으로 대응점을 찾아야 한다. <InlineMath math="x"/>와{" "}
                    <InlineMath math="x'"/> 주변의 gray value는 시점, 조명, noise 때문에 서로 다르다. 여기서는 match된 점이 <InlineMath math="x'"/>에서 3픽셀 안에 있으면
                    맞은 것으로 센다. <strong>precision</strong>은 찾은 match 가운데 맞은 것의 비율이다. <strong>recall</strong>은 가능한 match 가운데 찾아낸 것의 비율이며,
                    두 영상의 detector가 모두 그 점을 골랐을 때 가능한 match라고 한다(Mikolajczyk와 Schmid 2005).
                </p>}
            />

            <h2>{t("The Structure Tensor", "Structure tensor")}</h2>
            <T
                en={<p>
                    A point can be localized if its neighborhood looks different after every small displacement. Let{" "}
                    <InlineMath math="W"/> be a window around the point with weights <InlineMath math="w"/> that sum to 1. The
                    weighted mean of the squared differences after a displacement <InlineMath math="d"/>, with the image replaced by
                    its first-order expansion, is
                </p>}
                ko={<p>
                    점의 주변이 어느 방향으로 조금만 옮겨도 다르게 보이면 그 점의 위치를 정할 수 있다. 점을 둘러싼 window를 <InlineMath math="W"/>, 합이 1인 weight를{" "}
                    <InlineMath math="w"/>라고 하자. <InlineMath math="d"/>만큼 옮겼을 때 차이의 제곱을 weight로 평균하고, 영상을 1차로 전개하면 다음 식을 얻는다.
                </p>}
            />
            <BlockMath math="\begin{aligned} E(d) &= \sum_{x \in W} w(x)\,\bigl(I(x + d) - I(x)\bigr)^2 \\ &\approx \sum_{x \in W} w(x)\,\bigl(\nabla I(x)^\top d\bigr)^2 = d^\top M d \end{aligned}"/>
            <BlockMath math="M = \sum_{x \in W} w(x)\, \nabla I(x)\, \nabla I(x)^\top = \begin{bmatrix} \overline{I_u^2} & \overline{I_u I_v} \\ \overline{I_u I_v} & \overline{I_v^2} \end{bmatrix}"/>
            <Terms items={[
                ["E(d)", t("mean squared difference after the displacement d", "d만큼 옮겼을 때 차이의 제곱 평균")],
                ["w(x)", t("weight of a pixel in the window, here Gaussian", "window 안의 픽셀의 weight. 여기서는 Gaussian이다")],
                ["\\nabla I = (I_u, I_v)", t("image gradient, computed by central differences", "영상의 gradient. central difference로 계산한다")],
                ["M", t("structure tensor, a symmetric positive semidefinite matrix", "structure tensor. symmetric positive semidefinite 행렬이다")],
                ["\\overline{\\,\\cdot\\,}", t("weighted mean over the window", "window 안의 weighted mean")],
            ]}/>
            <T
                en={<>
                    <p>
                        Let <InlineMath math="\lambda_1 \le \lambda_2"/> be the eigenvalues of <InlineMath math="M"/>. Over all
                        unit vectors <InlineMath math="d"/>, the quadratic form takes values between{" "}
                        <InlineMath math="\lambda_1"/> and <InlineMath math="\lambda_2"/>, and it attains them along the
                        eigenvectors. Three cases follow.
                    </p>
                    <ul>
                        <li>Both eigenvalues are small: the region is flat, and no displacement can be seen.</li>
                        <li>Only <InlineMath math="\lambda_2"/> is large: the point lies on an edge, and a displacement along the
                            edge cannot be seen. This is the aperture problem.</li>
                        <li>Both are large: every displacement changes the window. Such a point is called a corner.</li>
                    </ul>
                    <p>
                        <strong>Example.</strong> In a window on a vertical edge all gradients are{" "}
                        <InlineMath math="(10, 0)"/>. Then <InlineMath math="M = \mathrm{diag}(100, 0)"/>, so{" "}
                        <InlineMath math="E = 100"/> for <InlineMath math="d = (1, 0)"/> and <InlineMath math="E = 0"/> for{" "}
                        <InlineMath math="d = (0, 1)"/>. In a window on a corner one half of the weight has the gradient{" "}
                        <InlineMath math="(10, 0)"/> and the other half <InlineMath math="(0, 10)"/>. Then{" "}
                        <InlineMath math="M = \mathrm{diag}(50, 50)"/> and <InlineMath math="E = 50"/> for every unit
                        displacement.
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="M"/>의 eigenvalue를 <InlineMath math="\lambda_1 \le \lambda_2"/>라고 하자. 단위 vector <InlineMath math="d"/>에 대해 이
                        quadratic form은 <InlineMath math="\lambda_1"/>과 <InlineMath math="\lambda_2"/> 사이의 값을 가지며, eigenvector 방향에서 두 값에 이른다. 여기서 세 경우가 나온다.
                    </p>
                    <ul>
                        <li>두 eigenvalue가 모두 작다. 평평한 영역이며 어느 방향으로 옮겨도 차이가 보이지 않는다.</li>
                        <li><InlineMath math="\lambda_2"/>만 크다. edge 위의 점이며 edge를 따라 옮긴 것은 보이지 않는다. 이를 aperture problem이라고 한다.</li>
                        <li>둘 다 크다. 어느 방향으로 옮겨도 window가 달라진다. 이런 점을 corner라고 한다.</li>
                    </ul>
                    <p>
                        <strong>예제.</strong> 세로 edge 위의 window에서 gradient가 모두 <InlineMath math="(10, 0)"/>이라고 하자. 그러면{" "}
                        <InlineMath math="M = \mathrm{diag}(100, 0)"/>이므로 <InlineMath math="d = (1, 0)"/>에서 <InlineMath math="E = 100"/>이고{" "}
                        <InlineMath math="d = (0, 1)"/>에서 <InlineMath math="E = 0"/>이다. corner 위의 window에서 weight의 절반은 gradient가{" "}
                        <InlineMath math="(10, 0)"/>, 나머지 절반은 <InlineMath math="(0, 10)"/>이라고 하자. 그러면 <InlineMath math="M = \mathrm{diag}(50, 50)"/>이고 크기가 1인
                        모든 <InlineMath math="d"/>에서 <InlineMath math="E = 50"/>이다.
                    </p>
                </>}
            />

            <h2>{t("Harris and Shi-Tomasi", "Harris와 Shi-Tomasi")}</h2>
            <T
                en={<p>
                    Shi and Tomasi (1994) use the smaller eigenvalue as the response, because it is the smallest change over all
                    directions. Harris and Stephens (1988) avoid the square root in the eigenvalues and use the determinant and the
                    trace:
                </p>}
                ko={<p>
                    Shi와 Tomasi(1994)는 작은 쪽 eigenvalue를 response로 쓴다. 이 값이 모든 방향에서 본 변화의 최솟값이기 때문이다. Harris와 Stephens(1988)는 eigenvalue를 구할 때
                    필요한 제곱근을 피하려고 determinant와 trace를 쓴다.
                </p>}
            />
            <BlockMath math="\begin{aligned} \lambda_{1,2} &= \frac{a + c}{2} \mp \sqrt{\Bigl(\frac{a - c}{2}\Bigr)^2 + b^2}, \qquad M = \begin{bmatrix} a & b \\ b & c \end{bmatrix} \\ R &= \det M - k\,(\operatorname{tr} M)^2 = \lambda_1 \lambda_2 - k\,(\lambda_1 + \lambda_2)^2 \end{aligned}"/>
            <Terms items={[
                ["a,\\ b,\\ c", t("new term: entries of the structure tensor", "새로 추가된 항. structure tensor의 원소")],
                ["\\lambda_1", t("smaller eigenvalue, the response of Shi and Tomasi", "작은 쪽 eigenvalue. Shi와 Tomasi의 response다")],
                ["R", t("response of Harris and Stephens", "Harris와 Stephens의 response")],
                ["k", t("new term: constant, 0.04 on this page", "새로 추가된 항. 상수이며 이 페이지에서는 0.04다")],
            ]}/>
            <T
                en={<p>
                    With <InlineMath math="r = \lambda_2 / \lambda_1"/> the condition <InlineMath math="R > 0"/> becomes{" "}
                    <InlineMath math="r / (1 + r)^2 > k"/>, which depends on the ratio only. For <InlineMath math="k = 0.04"/> it
                    holds up to <InlineMath math="r = 22.96"/>. The left side is at most 1/4, so no point passes for{" "}
                    <InlineMath math="k \ge 0.25"/>. In the example the edge has <InlineMath math="R = 0 - 0.04 \cdot 100^2 = -400"/>{" "}
                    and the corner has <InlineMath math="R = 2500 - 0.04 \cdot 100^2 = 2100"/>. Detected points are the local maxima
                    of the response above a threshold.
                </p>}
                ko={<p>
                    <InlineMath math="r = \lambda_2 / \lambda_1"/>이라고 하면 조건 <InlineMath math="R > 0"/>은 <InlineMath math="r / (1 + r)^2 > k"/>가 되어 두 eigenvalue의
                    비에만 의존한다. <InlineMath math="k = 0.04"/>이면 <InlineMath math="r = 22.96"/>까지 성립한다. 좌변은 1/4을 넘지 못하므로{" "}
                    <InlineMath math="k \ge 0.25"/>이면 어떤 점도 통과하지 못한다. 앞의 예제에서 edge는 <InlineMath math="R = 0 - 0.04 \cdot 100^2 = -400"/>, corner는{" "}
                    <InlineMath math="R = 2500 - 0.04 \cdot 100^2 = 2100"/>이다. threshold보다 큰 response의 local maximum을 검출한 점으로 삼는다.
                </p>}
            />
            <Proof title={t("The eigenvalues do not change when the image is rotated", "영상을 회전해도 eigenvalue는 변하지 않는다")}>
                <T
                    en={<p>
                        Let <InlineMath math="I'(x) = I(Q^\top x)"/> with a rotation <InlineMath math="Q"/>. The chain rule gives{" "}
                        <InlineMath math="\nabla I'(x) = Q\, \nabla I(Q^\top x)"/>. The Gaussian weights depend only on the distance
                        from the center, so <InlineMath math="M' = Q M Q^\top"/>. This matrix has the same characteristic polynomial
                        as <InlineMath math="M"/>, hence the same eigenvalues, determinant and trace. For{" "}
                        <InlineMath math="I' = g I + o"/> the gradient is multiplied by <InlineMath math="g"/>. The eigenvalues are
                        then multiplied by <InlineMath math="g^2"/> and the Harris response by <InlineMath math="g^4"/>, while the
                        offset has no effect. The statement holds for continuous images. On a pixel grid a rotation requires
                        interpolation, and the values change slightly. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        rotation <InlineMath math="Q"/>에 대해 <InlineMath math="I'(x) = I(Q^\top x)"/>라고 하자. chain rule에서{" "}
                        <InlineMath math="\nabla I'(x) = Q\, \nabla I(Q^\top x)"/>다. Gaussian weight는 중심에서의 거리에만 의존하므로{" "}
                        <InlineMath math="M' = Q M Q^\top"/>이다. 이 행렬은 <InlineMath math="M"/>과 characteristic polynomial이 같으므로 eigenvalue, determinant, trace도
                        같다. <InlineMath math="I' = g I + o"/>이면 gradient에 <InlineMath math="g"/>가 곱해진다. 따라서 eigenvalue에는{" "}
                        <InlineMath math="g^2"/>, Harris response에는 <InlineMath math="g^4"/>가 곱해지고 offset은 영향을 주지 않는다. 이 결과는 연속인 영상에 대한 것이다. 픽셀 격자에서는
                        회전할 때 interpolation이 필요해서 값이 조금 달라진다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>FAST</h2>
            <T
                en={<p>
                    The structure tensor needs two derivatives and three smoothed images. The segment test of Rosten and Drummond
                    (2006) works on the gray values themselves. It compares a pixel <InlineMath math="x"/> with the 16 pixels{" "}
                    <InlineMath math="p_0, \dots, p_{15}"/> on a circle of radius 3. The pixel passes if at least nine contiguous
                    pixels of the circle are all brighter than <InlineMath math="I(x) + t"/> or all darker than{" "}
                    <InlineMath math="I(x) - t"/>. The largest threshold at which a pixel still passes serves as its response:
                </p>}
                ko={<p>
                    structure tensor에는 미분 두 번과 smoothing한 영상 세 장이 필요하다. Rosten과 Drummond(2006)의 segment test는 gray value를 직접 비교한다. 픽셀{" "}
                    <InlineMath math="x"/>를 반지름 3인 원 위의 픽셀 16개 <InlineMath math="p_0, \dots, p_{15}"/>와 비교한다. 원 위에서 이어진 아홉 개 이상의 픽셀이 모두{" "}
                    <InlineMath math="I(x) + t"/>보다 밝거나 모두 <InlineMath math="I(x) - t"/>보다 어두우면 통과한다. 통과할 수 있는 가장 큰 threshold를 그 픽셀의 response로 쓴다.
                </p>}
            />
            <BlockMath math="F(x) = \max_{s = 0, \dots, 15} \max\Bigl( \min_{i = 0, \dots, 8} \delta_{s+i},\ \min_{i = 0, \dots, 8} -\delta_{s+i} \Bigr), \qquad \delta_i = I(p_i) - I(x)"/>
            <Terms items={[
                ["F(x)", t("FAST response. The pixel passes the segment test for every t < F(x)", "FAST response. t < F(x)인 모든 t에서 segment test를 통과한다")],
                ["\\delta_i", t("difference between a pixel of the circle and the center, with the index modulo 16", "원 위의 픽셀과 중심의 차이. 번호는 16으로 나눈 나머지다")],
                ["s", t("first pixel of the arc", "arc가 시작되는 픽셀")],
            ]}/>
            <T
                en={<p>
                    Next to an edge that is parallel to a pixel axis, seven pixels of the circle lie on the other side, so the
                    requirement of nine excludes such edges. The test responds to small spots and to the steps of a slanted edge on
                    the pixel grid as well. ORB therefore uses FAST to find candidates and ranks them by the Harris response.
                </p>}
                ko={<p>
                    픽셀 축과 나란한 edge 옆에서는 원 위의 픽셀 일곱 개가 반대쪽에 놓이므로, 이어진 아홉 개를 요구하면 이런 edge가 제외된다. 하지만 작은 반점이나, 기울어진 edge가 픽셀 격자에서
                    만드는 계단에도 반응한다. 그래서 ORB는 FAST로 후보를 찾고 Harris response로 순위를 매긴다.
                </p>}
            />

            <h2>{t("Scale Space", "Scale space")}</h2>
            <T
                en={<p>
                    A window of fixed size covers a smaller part of the scene when the camera approaches. The size at which a
                    structure is described must therefore follow the image. The scale space of an image is the family of its
                    convolutions with Gaussians. It solves the heat equation in the variance{" "}
                    <InlineMath math="\tau = \sigma^2"/>:
                </p>}
                ko={<p>
                    window의 크기가 고정되어 있으면 카메라가 다가갈수록 장면의 더 작은 부분만 담긴다. 따라서 구조를 기술하는 크기를 영상에 맞춰 정해야 한다. 영상과 여러 Gaussian의
                    convolution을 모은 것을 scale space라고 한다. scale space는 variance <InlineMath math="\tau = \sigma^2"/>에 대한 heat equation의 해다.
                </p>}
            />
            <BlockMath math="L(\cdot, \tau) = G_\tau * I, \qquad \frac{\partial L}{\partial \tau} = \tfrac12 \nabla^2 L, \qquad D(x, \sigma) = \sigma^2\, \nabla^2 L(x, \sigma^2)"/>
            <Terms items={[
                ["G_\\tau", t("isotropic Gaussian with variance τ, integral 1", "variance가 τ인 isotropic Gaussian. 적분은 1이다")],
                ["L", t("scale space of the image", "영상의 scale space")],
                ["\\nabla^2", t("Laplacian, the sum of the two second derivatives", "Laplacian. 두 2차 미분의 합이다")],
                ["D(x, \\sigma)", t("scale-normalized Laplacian", "scale-normalized Laplacian")],
            ]}/>
            <T
                en={<p>
                    Derivatives of <InlineMath math="L"/> become smaller as <InlineMath math="\sigma"/> grows. The factor{" "}
                    <InlineMath math="\sigma^2"/> compensates for this: if the image is magnified by <InlineMath math="m"/>, the
                    value of <InlineMath math="D"/> at <InlineMath math="m\sigma"/> equals the former value at{" "}
                    <InlineMath math="\sigma"/>. An extremum of <InlineMath math="D"/> over <InlineMath math="\sigma"/> moves with
                    the magnification and defines the characteristic scale of a structure (Lindeberg 1998).
                </p>}
                ko={<p>
                    <InlineMath math="\sigma"/>가 커지면 <InlineMath math="L"/>의 미분은 작아진다. 계수 <InlineMath math="\sigma^2"/>이 이를 상쇄한다. 영상을{" "}
                    <InlineMath math="m"/>배로 확대하면 <InlineMath math="m\sigma"/>에서의 <InlineMath math="D"/>가 확대하기 전 <InlineMath math="\sigma"/>에서의 값과 같다. 따라서{" "}
                    <InlineMath math="\sigma"/>에 대한 <InlineMath math="D"/>의 극값은 확대 비율을 따라 옮겨 가며, 이 극값이 구조의 characteristic scale을 정한다(Lindeberg 1998).
                </p>}
            />
            <Proof title={t("A Gaussian blob selects its own scale", "Gaussian blob의 characteristic scale")}>
                <T
                    en={<p>
                        Let <InlineMath math="I(x) = A \exp(-|x|^2 / 2\sigma_0^2) = 2\pi\sigma_0^2 A\, G_{\sigma_0^2}(x)"/>. The
                        convolution of two Gaussians adds their variances, so{" "}
                        <InlineMath math="L = 2\pi\sigma_0^2 A\, G_{\sigma_0^2 + \sigma^2}"/>. At the center the Laplacian of{" "}
                        <InlineMath math="G_v"/> is <InlineMath math="-2/v"/> times its value <InlineMath math="1/(2\pi v)"/>.
                        Hence <InlineMath math="D(0, \sigma) = -2A\,\sigma^2\sigma_0^2 / (\sigma_0^2 + \sigma^2)^2"/>. With{" "}
                        <InlineMath math="q = \sigma^2/\sigma_0^2"/> this is <InlineMath math="-2A\, q/(1 + q)^2"/>. The derivative of{" "}
                        <InlineMath math="q/(1+q)^2"/> is <InlineMath math="(1 - q)/(1 + q)^3"/>, so the only extremum is at{" "}
                        <InlineMath math="q = 1"/>, that is, <InlineMath math="\sigma = \sigma_0"/>, with the value{" "}
                        <InlineMath math="-A/2"/>. The value does not depend on the size of the blob. For a disc of radius{" "}
                        <InlineMath math="\rho"/> the same computation gives <InlineMath math="\sigma = \rho/\sqrt2"/>. Both results
                        are part of the tests of the code. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="I(x) = A \exp(-|x|^2 / 2\sigma_0^2) = 2\pi\sigma_0^2 A\, G_{\sigma_0^2}(x)"/>라고 하자. 두 Gaussian의 convolution에서는 variance가
                        더해지므로 <InlineMath math="L = 2\pi\sigma_0^2 A\, G_{\sigma_0^2 + \sigma^2}"/>이다. 중심에서 <InlineMath math="G_v"/>의 Laplacian은 그 값{" "}
                        <InlineMath math="1/(2\pi v)"/>에 <InlineMath math="-2/v"/>를 곱한 것이다. 따라서{" "}
                        <InlineMath math="D(0, \sigma) = -2A\,\sigma^2\sigma_0^2 / (\sigma_0^2 + \sigma^2)^2"/>이다. <InlineMath math="q = \sigma^2/\sigma_0^2"/>로 쓰면{" "}
                        <InlineMath math="-2A\, q/(1 + q)^2"/>이다. <InlineMath math="q/(1+q)^2"/>의 미분은 <InlineMath math="(1 - q)/(1 + q)^3"/>이므로 극값은{" "}
                        <InlineMath math="q = 1"/>, 곧 <InlineMath math="\sigma = \sigma_0"/>에서만 나오고 그 값은 <InlineMath math="-A/2"/>다. 이 값은 blob의 크기와 무관하다. 반지름이{" "}
                        <InlineMath math="\rho"/>인 원판에서는 같은 계산으로 <InlineMath math="\sigma = \rho/\sqrt2"/>를 얻는다. 두 결과 모두 코드의 테스트로 확인한다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<p>
                    ORB uses a coarser method. It builds a pyramid in which every level is smaller than the previous one by a factor
                    of 1.2 and runs the detector on each level. The number of features per level is proportional to the area of the
                    level. A structure is then found on a level where its size fits the fixed window, with an error of at most half a
                    step between levels as long as the pyramid covers the change of scale.
                </p>}
                ko={<p>
                    ORB는 더 단순한 방법을 쓴다. 단계마다 1.2배씩 작아지는 pyramid를 만들고 각 단계에서 detector를 실행한다. 단계별 feature 수는 그 단계의 넓이에 비례하게 정한다. 그러면
                    구조의 크기가 고정된 window에 맞는 단계에서 그 구조를 찾게 된다. scale의 변화가 pyramid의 범위 안에 있으면 크기의 오차는 단계 사이 간격의 절반을 넘지 않는다.
                </p>}
            />

            <h2>{t("Orientation and Binary Descriptors", "Orientation과 binary descriptor")}</h2>
            <T
                en={<p>
                    A descriptor compares patches in a common orientation. ORB takes the direction from the corner to the intensity
                    centroid of the disc <InlineMath math="P"/> of radius 15 around it (Rublee et al. 2011). BRIEF (Calonder et al.
                    2010) then compares the gray values of 256 fixed pairs of pixels in the smoothed patch:
                </p>}
                ko={<p>
                    descriptor로 patch를 비교하려면 orientation을 맞추어야 한다. ORB는 corner에서, 그 둘레의 반지름 15인 원판 <InlineMath math="P"/>의 intensity centroid로 향하는
                    방향을 쓴다(Rublee et al. 2011). 이어서 BRIEF(Calonder et al. 2010)가 smoothing한 patch에서 미리 정한 픽셀 쌍 256개의 gray value를 비교한다.
                </p>}
            />
            <BlockMath math="\begin{aligned} m &= \sum_{y \in P} y\, I(x + y), \qquad \theta = \operatorname{atan2}(m_v, m_u) \\ b_k &= \begin{cases} 1 & \text{if } \tilde I(x + R_\theta\, p_k) < \tilde I(x + R_\theta\, q_k) \\ 0 & \text{otherwise} \end{cases} \qquad k = 1, \dots, 256 \end{aligned}"/>
            <Terms items={[
                ["m = (m_u, m_v)", t("new term: first moment of the gray values", "새로 추가된 항. gray value의 1차 moment")],
                ["\\theta", t("orientation of the feature", "feature의 orientation")],
                ["R_\\theta", t("rotation by θ in the image plane", "영상 평면에서 θ만큼의 rotation")],
                ["p_k,\\ q_k", t("offsets of the k-th pair, drawn once from a Gaussian", "k번째 쌍의 위치. Gaussian에서 한 번 뽑아 고정한다")],
                ["\\tilde I", t("image smoothed with σ = 2, so that single noisy pixels matter less", "σ = 2로 smoothing한 영상. 픽셀 하나의 noise가 주는 영향을 줄인다")],
                ["b_k", t("bit k of the descriptor", "descriptor의 비트 k")],
            ]}/>
            <T
                en={<p>
                    If the image is rotated by <InlineMath math="\alpha"/>, every offset in the sum becomes{" "}
                    <InlineMath math="R_\alpha y"/>, so <InlineMath math="m' = R_\alpha m"/> and{" "}
                    <InlineMath math="\theta' = \theta + \alpha"/>. The rotated pattern then reads the same scene points as before.
                    An increasing function of the gray values, such as a gain and an offset, changes no comparison. The published
                    ORB selects its pairs by learning, so that the bits are uncorrelated. The implementation here draws them from a
                    Gaussian as in BRIEF, and it rounds <InlineMath math="\theta"/> to multiples of 12° as ORB does.
                </p>}
                ko={<p>
                    영상을 <InlineMath math="\alpha"/>만큼 회전하면 합 안의 위치가 모두 <InlineMath math="R_\alpha y"/>가 되므로{" "}
                    <InlineMath math="m' = R_\alpha m"/>이고 <InlineMath math="\theta' = \theta + \alpha"/>다. 따라서 회전한 pattern은 전과 같은 장면 점을 읽는다. gain이나 offset처럼 gray
                    value를 단조 증가하게 바꾸는 변환은 어떤 비교의 결과도 바꾸지 않는다. 논문의 ORB는 비트 사이의 상관이 작아지도록 학습으로 쌍을 고른다. 여기의 구현은 BRIEF처럼
                    Gaussian에서 쌍을 뽑고, <InlineMath math="\theta"/>는 ORB와 같이 12°의 배수로 반올림한다.
                </p>}
            />

            <h2>SIFT</h2>
            <T
                en={<>
                    <p>
                        The scale-invariant feature transform (Lowe 2004) uses the same steps with other choices. It detects extrema
                        of a difference of Gaussians over position and scale. By the heat equation this difference approximates the
                        scale-normalized Laplacian up to a constant factor:
                    </p>
                </>}
                ko={<>
                    <p>
                        scale-invariant feature transform(SIFT, Lowe 2004)도 같은 단계를 거치지만 각 단계의 방법이 다르다. 위치와 scale에 대한 difference of Gaussians의 극값을 검출한다.
                        heat equation에 따라 이 차이는 상수배를 제외하면 scale-normalized Laplacian의 근사다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} L(x, \kappa^2\sigma^2) - L(x, \sigma^2) &\approx (\kappa^2 - 1)\,\sigma^2\, \frac{\partial L}{\partial \tau} = \frac{\kappa^2 - 1}{2}\, \sigma^2\, \nabla^2 L \\ &\approx (\kappa - 1)\, D(x, \sigma) \end{aligned}"/>
            <Terms items={[
                ["\\kappa", t("new term: ratio of two neighboring scales, close to 1", "새로 추가된 항. 이웃한 두 scale의 비. 1에 가깝다")],
                ["D(x, \\sigma)", t("scale-normalized Laplacian from above", "앞에서 정의한 scale-normalized Laplacian")],
            ]}/>
            <T
                en={<p>
                    The orientation is the peak of a histogram of gradient directions. The descriptor divides the patch into 4 × 4
                    cells and stores a histogram of eight gradient directions for each, which gives 128 numbers. They are normalized
                    and compared by the Euclidean distance. A SIFT descriptor carries more information than 256 bits and takes longer
                    to compute and to compare. The repository implements ORB only.
                </p>}
                ko={<p>
                    orientation은 gradient 방향의 histogram에서 가장 높은 값으로 정한다. descriptor는 patch를 4 × 4개의 cell로 나누고 cell마다 여덟 방향의 gradient histogram을 저장하므로
                    숫자 128개가 된다. 이를 normalization하고 Euclidean distance로 비교한다. SIFT descriptor는 256비트보다 많은 정보를 담지만 계산과 비교에 시간이 더 걸린다. 이
                    저장소에는 ORB만 구현되어 있다.
                </p>}
            />

            <h2>{t("Matching and Its Tests", "Matching과 검사")}</h2>
            <T
                en={<p>
                    Two binary descriptors are compared by the Hamming distance, the number of different bits. For a descriptor{" "}
                    <InlineMath math="a_i"/> of the first image let <InlineMath math="h_1"/> be the distance to its nearest neighbor{" "}
                    <InlineMath math="b_j"/> in the second image and <InlineMath math="h_2"/> the distance to the second nearest. The
                    pair is accepted under three conditions:
                </p>}
                ko={<p>
                    binary descriptor 두 개는 서로 다른 비트의 수인 Hamming distance로 비교한다. 첫 영상의 descriptor <InlineMath math="a_i"/>에서 둘째 영상의 nearest neighbor{" "}
                    <InlineMath math="b_j"/>까지의 거리를 <InlineMath math="h_1"/>, 두 번째로 가까운 descriptor까지의 거리를 <InlineMath math="h_2"/>라고 하자. 다음 세 조건을 만족하는 쌍만
                    받아들인다.
                </p>}
            />
            <BlockMath math="h_1 \le D_{\max}, \qquad h_1 < r\, h_2, \qquad i = \arg\min_{l}\, H(a_l, b_j)"/>
            <Terms items={[
                ["H(a, b)", t("Hamming distance, computed as the number of ones in a XOR b", "Hamming distance. a XOR b에서 1의 수로 계산한다")],
                ["h_1,\\ h_2", t("distances to the nearest and the second nearest descriptor", "가장 가까운 descriptor와 두 번째로 가까운 descriptor까지의 거리")],
                ["D_{\\max}", t("new term: largest accepted distance, 64 on this page", "새로 추가된 항. 받아들이는 가장 큰 거리. 이 페이지에서는 64다")],
                ["r", t("new term: threshold of the ratio test, 0.8 on this page", "새로 추가된 항. ratio test의 threshold. 이 페이지에서는 0.8이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>The bound on the distance.</strong> The distance between two independent random descriptors follows
                        the binomial distribution <InlineMath math="B(256, \tfrac12)"/> with mean 128 and standard deviation 8. The
                        probability of a distance of at most 64 is <InlineMath math="2.4 \cdot 10^{-16}"/>, and the nearest of 300
                        random descriptors has an expected distance of 105. If instead each bit of a true pair flips with probability
                        0.1, the distance is <InlineMath math="25.6 \pm 4.8"/>. Real descriptors are not independent, since
                        neighboring pixels and similar corners give similar bits. The bound therefore removes few wrong matches in
                        the measurements below.
                    </p>
                    <p>
                        <strong>The ratio test.</strong> Lowe (2004) compares with the second nearest neighbor. If the two distances
                        are close, the image contains two similar candidates, and the decision between them is uncertain.
                    </p>
                    <p>
                        <strong>The mutual test.</strong> Several points of the first image can choose the same point of the second.
                        At most one of them is correct. The test keeps only the pair in which both points choose each other.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>거리의 상한.</strong> 서로 독립인 무작위 descriptor 사이의 거리는 평균이 128, 표준편차가 8인 binomial distribution{" "}
                        <InlineMath math="B(256, \tfrac12)"/>를 따른다. 거리가 64 이하일 확률은 <InlineMath math="2.4 \cdot 10^{-16}"/>이고, 무작위 descriptor 300개 가운데 가장 가까운 것까지의
                        거리의 기댓값은 105다. 반면 참인 쌍에서 비트가 각각 0.1의 확률로 뒤집힌다면 거리는 <InlineMath math="25.6 \pm 4.8"/>이다. 실제 descriptor는 독립이 아니다. 이웃한 픽셀과
                        비슷한 corner에서 비슷한 비트가 나오기 때문이다. 그래서 아래 측정에서 이 상한이 걸러 내는 틀린 match는 적다.
                    </p>
                    <p>
                        <strong>Ratio test.</strong> Lowe(2004)는 두 번째로 가까운 descriptor와 비교한다. 두 거리가 비슷하면 영상에 비슷한 후보가 둘 있다는 뜻이므로 어느 쪽이 맞는지
                        확실하지 않다.
                    </p>
                    <p>
                        <strong>Mutual test.</strong> 첫 영상의 여러 점이 둘째 영상의 같은 점을 고를 수 있다. 그 가운데 맞는 것은 많아야 하나다. 이 검사는 두 점이 서로를 고른 쌍만 남긴다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <p>
                        Detection costs <InlineMath math="O(P)"/> for an image of <InlineMath math="P"/> pixels, and description
                        costs 512 reads per feature. Matching all pairs costs <InlineMath math="O(N_1 N_2)"/>, which is 90,000
                        comparisons for 300 features per image. Larger sets need an index or a prediction of the position from the
                        motion.
                    </p>
                    <p>
                        The tables were measured on rendered images of 240 × 180 pixels with a focal length of 200 pixels and gray
                        value noise of <InlineMath math="\sigma = 3"/>. The scene is the corner of a room with a box. Each row is the
                        total over three random textures with 300 features per image. In the first table the second camera is moved by
                        0.4 m to the right and 0.1 m forward and turned by 7° to the left.
                    </p>
                    <table>
                        <thead><tr><th>tests</th><th>precision</th><th>recall</th><th>precision, repeated texture</th><th>recall, repeated texture</th></tr></thead>
                        <tbody>
                        <tr><td>none</td><td>0.65</td><td>0.75</td><td>0.26</td><td>0.30</td></tr>
                        <tr><td>distance ≤ 64</td><td>0.66</td><td>0.75</td><td>0.26</td><td>0.29</td></tr>
                        <tr><td>distance and mutual</td><td>0.90</td><td>0.50</td><td>0.48</td><td>0.18</td></tr>
                        <tr><td>distance and ratio</td><td>0.94</td><td>0.50</td><td>0.38</td><td>0.18</td></tr>
                        <tr><td>all three</td><td>0.96</td><td>0.39</td><td>0.56</td><td>0.13</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Each test raises the precision and lowers the recall. In the last two columns the two walls carry one small
                        tile over and over. No test repairs this case, and almost half of the accepted matches are wrong.
                    </p>
                    <p>
                        The second and the third table use all three tests and vary the motion. A pure roll of the camera shows the
                        effect of the orientation, and a motion toward the wall shows the effect of the pyramid.
                    </p>
                    <table>
                        <thead><tr><th>roll</th><th>unrotated pattern: precision</th><th>recall</th><th>rotated pattern: precision</th><th>recall</th></tr></thead>
                        <tbody>
                        <tr><td>0°</td><td>1.00</td><td>0.86</td><td>1.00</td><td>0.86</td></tr>
                        <tr><td>10°</td><td>0.99</td><td>0.29</td><td>1.00</td><td>0.48</td></tr>
                        <tr><td>20°</td><td>0.78</td><td>0.05</td><td>0.99</td><td>0.44</td></tr>
                        <tr><td>45°</td><td>0.00</td><td>0.00</td><td>0.99</td><td>0.49</td></tr>
                        <tr><td>180°</td><td>0.00</td><td>0.00</td><td>1.00</td><td>0.84</td></tr>
                        </tbody>
                    </table>
                    <table>
                        <thead><tr><th>forward motion</th><th>1 level: precision</th><th>recall</th><th>8 levels: precision</th><th>recall</th></tr></thead>
                        <tbody>
                        <tr><td>0.5 m</td><td>0.95</td><td>0.46</td><td>0.98</td><td>0.42</td></tr>
                        <tr><td>1.0 m</td><td>0.76</td><td>0.19</td><td>0.89</td><td>0.35</td></tr>
                        <tr><td>1.5 m</td><td>0.31</td><td>0.11</td><td>0.80</td><td>0.31</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The back wall is 4 m from the first camera, so a motion of 1.5 m magnifies it by 4 / 2.5 = 1.6. At a roll of
                        180° the pixel grid maps onto itself, and the recall returns to its value without motion.
                    </p>
                </>}
                ko={<>
                    <p>
                        픽셀이 <InlineMath math="P"/>개인 영상에서 detection의 비용은 <InlineMath math="O(P)"/>이고, descriptor는 feature마다 픽셀을 512번 읽는다. 모든 쌍을 비교하는
                        matching의 비용은 <InlineMath math="O(N_1 N_2)"/>이며, 영상마다 feature가 300개이면 90,000번 비교한다. feature가 더 많으면 index를 쓰거나 움직임에서 위치를
                        예측해야 한다.
                    </p>
                    <p>
                        표의 값은 240 × 180픽셀, focal length 200픽셀, gray value noise <InlineMath math="\sigma = 3"/>으로 렌더링한 영상에서 측정했다. 장면은 상자가 놓인 방의 모서리다. 각
                        행은 영상마다 feature를 300개씩 찾아 무작위 texture 세 가지의 결과를 합한 것이다. 첫째 표에서는 둘째 카메라가 오른쪽으로 0.4 m, 앞으로 0.1 m 움직이고 왼쪽으로 7°
                        회전했다.
                    </p>
                    <table>
                        <thead><tr><th>검사</th><th>precision</th><th>recall</th><th>precision, 되풀이되는 texture</th><th>recall, 되풀이되는 texture</th></tr></thead>
                        <tbody>
                        <tr><td>없음</td><td>0.65</td><td>0.75</td><td>0.26</td><td>0.30</td></tr>
                        <tr><td>거리 ≤ 64</td><td>0.66</td><td>0.75</td><td>0.26</td><td>0.29</td></tr>
                        <tr><td>거리, mutual</td><td>0.90</td><td>0.50</td><td>0.48</td><td>0.18</td></tr>
                        <tr><td>거리, ratio</td><td>0.94</td><td>0.50</td><td>0.38</td><td>0.18</td></tr>
                        <tr><td>셋 모두</td><td>0.96</td><td>0.39</td><td>0.56</td><td>0.13</td></tr>
                        </tbody>
                    </table>
                    <p>
                        검사를 더할 때마다 precision은 높아지고 recall은 낮아진다. 마지막 두 열에서는 두 벽이 작은 타일 하나를 되풀이한다. 어떤 검사로도 이 경우를 해결하지 못하며, 받아들인
                        match의 거의 절반이 틀린다.
                    </p>
                    <p>
                        둘째와 셋째 표에서는 세 검사를 모두 쓰고 움직임을 바꾼다. 카메라의 위치를 그대로 둔 roll에서는 orientation의 효과가, 벽으로 다가가는 움직임에서는 pyramid의 효과가 나타난다.
                    </p>
                    <table>
                        <thead><tr><th>roll</th><th>회전하지 않은 pattern: precision</th><th>recall</th><th>회전한 pattern: precision</th><th>recall</th></tr></thead>
                        <tbody>
                        <tr><td>0°</td><td>1.00</td><td>0.86</td><td>1.00</td><td>0.86</td></tr>
                        <tr><td>10°</td><td>0.99</td><td>0.29</td><td>1.00</td><td>0.48</td></tr>
                        <tr><td>20°</td><td>0.78</td><td>0.05</td><td>0.99</td><td>0.44</td></tr>
                        <tr><td>45°</td><td>0.00</td><td>0.00</td><td>0.99</td><td>0.49</td></tr>
                        <tr><td>180°</td><td>0.00</td><td>0.00</td><td>1.00</td><td>0.84</td></tr>
                        </tbody>
                    </table>
                    <table>
                        <thead><tr><th>앞으로 이동</th><th>1단계: precision</th><th>recall</th><th>8단계: precision</th><th>recall</th></tr></thead>
                        <tbody>
                        <tr><td>0.5 m</td><td>0.95</td><td>0.46</td><td>0.98</td><td>0.42</td></tr>
                        <tr><td>1.0 m</td><td>0.76</td><td>0.19</td><td>0.89</td><td>0.35</td></tr>
                        <tr><td>1.5 m</td><td>0.31</td><td>0.11</td><td>0.80</td><td>0.31</td></tr>
                        </tbody>
                    </table>
                    <p>
                        뒤쪽 벽은 첫 카메라에서 4 m 떨어져 있으므로 1.5 m 다가가면 4 / 2.5 = 1.6배로 커진다. roll이 180°이면 픽셀 격자가 자기 자신과 겹치므로 recall이 움직이지 않았을 때의
                        값으로 돌아온다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>The FAST response selects candidates and the Harris response ranks them. The window of the structure tensor
                        has <InlineMath math="\sigma = 1.5"/>.</li>
                    <li><InlineMath math="N_l"/> is proportional to the area of level <InlineMath math="l"/>. For 300 features on
                        four levels the numbers are 119, 83, 58 and 40.</li>
                    <li>The moments are sums over the disc of radius 15, so points within 16 pixels of the border are left out.</li>
                    <li>The pattern is stored for 30 rotations. Each bit then costs two memory reads and one comparison.</li>
                    <li>Every descriptor is compared with every other one. A comparison is an XOR and a bit count of eight 32-bit
                        words.</li>
                    <li>The nearest neighbors of the second image in the first are computed once for all pairs.</li>
                </ol>}
                ko={<ol>
                    <li>FAST response로 후보를 고르고 Harris response로 순위를 매긴다. structure tensor의 window는 <InlineMath math="\sigma = 1.5"/>다.</li>
                    <li><InlineMath math="N_l"/>은 단계 <InlineMath math="l"/>의 넓이에 비례한다. 네 단계에서 feature를 300개 찾을 때 단계별 수는 119, 83, 58, 40이다.</li>
                    <li>moment는 반지름 15인 원판에서 구한 합이다. 따라서 가장자리에서 16픽셀 안에 있는 점은 제외한다.</li>
                    <li>pattern은 30개의 회전에 대해 미리 저장한다. 그러면 비트 하나에 메모리를 두 번 읽고 한 번 비교하면 된다.</li>
                    <li>모든 descriptor를 서로 비교한다. 비교 한 번은 32비트 단어 여덟 개의 XOR과 비트 세기다.</li>
                    <li>둘째 영상의 점마다 첫 영상에서 찾은 nearest neighbor는 한 번만 계산해 모든 쌍에 쓴다.</li>
                </ol>}
            />

            <h2>{t("Limits", "한계")}</h2>
            <T
                en={<ul>
                    <li><strong>Repeated texture.</strong> The ratio test assumes that a second candidate looks as similar as the
                        first. Two copies of a tile are seen at different distances and angles, so the wrong copy can be clearly
                        nearer than the correct one. The mutual test fails when the correct point was not detected in one of the
                        images. The remaining errors are removed by a geometric model, as on the pages{" "}
                        <PageLink slug="ransac"/> and <PageLink slug="epipolar_geometry"/>.</li>
                    <li><strong>Low texture.</strong> On a uniform wall no response exceeds the threshold. A lower threshold
                        returns points of the noise, which cannot be found again.</li>
                    <li><strong>Large change of viewpoint.</strong> A rotation and a scale do not describe a patch seen at an
                        oblique angle. With an increasing baseline and a compensating turn, the recall in the scene above drops from
                        0.50 at 0.2 m to 0.25 at 1.2 m.</li>
                    <li><strong>Depth edges.</strong> At the border of an object the patch contains the background, which moves
                        differently. Such corners, and the crossings of edges at different depths, are not points of the
                        scene.</li>
                </ul>}
                ko={<ul>
                    <li><strong>되풀이되는 texture.</strong> ratio test는 두 번째 후보가 첫 번째만큼 비슷해 보인다고 가정한다. 그러나 같은 타일도 거리와 각도에 따라 다르게 보이므로 틀린
                        타일이 옳은 타일보다 뚜렷하게 가까울 수 있다. 한쪽 영상에서 옳은 점이 검출되지 않으면 mutual test도 실패한다. 남은 오류는 기하 모델로 제거하며,{" "}
                        <PageLink slug="ransac"/>과 <PageLink slug="epipolar_geometry"/> 페이지에서 다룬다.</li>
                    <li><strong>texture가 적은 표면.</strong> 균일한 벽에서는 response가 threshold를 넘지 않는다. threshold를 낮추면 noise에서 생긴 점이 나오는데, 이런 점은 다시 찾을 수
                        없다.</li>
                    <li><strong>시점의 큰 변화.</strong> 비스듬히 본 patch의 변화는 rotation과 scale만으로 나타낼 수 없다. 위의 장면에서 baseline을 늘리고 그만큼 카메라를 돌리면 recall이
                        0.2 m에서 0.50이고 1.2 m에서는 0.25로 낮아진다.</li>
                    <li><strong>깊이가 끊기는 곳.</strong> 물체의 경계에서는 patch에 배경이 함께 들어오고, 배경은 물체와 다르게 움직인다. 이런 corner와, 깊이가 다른 두 edge가 영상에서
                        교차하는 점은 장면에 실재하는 점이 아니다.</li>
                </ul>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The first demo raises an image to a surface whose height is the detector response. For Harris the height is the
                    signed square root of the response, which has the units of an eigenvalue. Choose a pixel on a wall, an edge and a
                    corner and compare the eigenvalues in the table. The curve shows the scale-normalized Laplacian at the chosen
                    pixel. The threshold of Harris and Shi-Tomasi is a percentage of the largest response. The pink pixels are the
                    circle of the segment test.
                </p>}
                ko={<p>
                    첫째 demo는 영상을 detector response의 높이만큼 올린 표면으로 보인다. Harris의 높이는 response의 부호를 유지한 제곱근이며 eigenvalue와 단위가 같다. 벽, edge, corner의
                    픽셀을 각각 골라 표의 eigenvalue를 비교해 보자. 곡선은 고른 픽셀의 scale-normalized Laplacian이다. Harris와 Shi-Tomasi의 threshold는 가장 큰 response에 대한 백분율이다.
                    분홍색 픽셀은 segment test의 원이다.
                </p>}
            />
            <DetectorDemo/>
            <T
                en={<p>
                    The second demo matches two rendered views. A wrong match appears in the scene as a line between the two surface
                    points that were paired. Switch off the tests, repeat the texture, or roll the camera with and without the
                    rotated pattern. The curves keep the other settings and vary only the ratio.
                </p>}
                ko={<p>
                    둘째 demo는 렌더링한 두 영상을 match한다. 틀린 match는 장면에서 잘못 짝지은 두 표면 점을 잇는 선으로 나타난다. 검사를 끄거나, texture를 되풀이하거나, pattern의 회전을 켜고 끈 채
                    카메라를 roll해 보자. 아래 곡선은 다른 설정을 그대로 두고 ratio만 바꾼 결과다.
                </p>}
            />
            <MatchingDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The images come from <a href={`${REPO}/blob/main/python/slam/core/render.py`} target="_blank" rel="noopener noreferrer"><code>core/render</code></a>,
                    which casts four rays per pixel onto textured rectangles. The textures are random rectangles and ellipses from the
                    generator of the simulator, and no photographs are used. Filter weights and the rotated pattern are
                    integers, so Python, C++ and the browser produce the same bytes, features and matches. The page{" "}
                    <PageLink slug="appearance_based"/> uses the same matching.
                </p>}
                ko={<p>
                    영상은 <a href={`${REPO}/blob/main/python/slam/core/render.py`} target="_blank" rel="noopener noreferrer"><code>core/render</code></a>에서 만든다. texture를 입힌
                    사각형에 픽셀마다 광선 네 개를 쏘아 값을 구한다. texture는 시뮬레이터의 난수로 만든 사각형과 타원이며 사진은 쓰지 않는다. filter의 weight와 회전한 pattern이 정수이므로
                    Python, C++, 브라우저에서 같은 byte, feature, match가 나온다. <PageLink slug="appearance_based"/> 페이지에서도 같은 matching을 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/corner_detection.py", pyCorner),
                    file("python/slam/visual_geometry/orb.py", pyOrb),
                    file("python/slam/core/matching.py", pyMatching),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/visual_geometry/corner_detection.cpp", cppCorner),
                    file("cpp/src/visual_geometry/orb.cpp", cppOrb),
                    file("cpp/src/core/matching.cpp", cppMatching),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>C. Harris, M. Stephens, <a href="https://doi.org/10.5244/C.2.23" target="_blank" rel="noopener noreferrer"><em>A Combined Corner and Edge Detector</em></a>, Alvey Vision Conference, pp. 23.1–23.6, 1988.</li>
                <li>J. Shi, C. Tomasi, <a href="https://doi.org/10.1109/CVPR.1994.323794" target="_blank" rel="noopener noreferrer"><em>Good Features to Track</em></a>, CVPR, pp. 593–600, 1994.</li>
                <li>E. Rosten, T. Drummond, <a href="https://doi.org/10.1007/11744023_34" target="_blank" rel="noopener noreferrer"><em>Machine Learning for High-Speed Corner Detection</em></a>, ECCV, pp. 430–443, 2006 — FAST.</li>
                <li>T. Lindeberg, <a href="https://doi.org/10.1023/A:1008045108935" target="_blank" rel="noopener noreferrer"><em>Feature Detection with Automatic Scale Selection</em></a>, IJCV 30(2), pp. 79–116, 1998.</li>
                <li>D. G. Lowe, <a href="https://doi.org/10.1023/B:VISI.0000029664.99615.94" target="_blank" rel="noopener noreferrer"><em>Distinctive Image Features from Scale-Invariant Keypoints</em></a>, IJCV 60(2), pp. 91–110, 2004 — SIFT and the ratio test.</li>
                <li>M. Calonder, V. Lepetit, C. Strecha, P. Fua, <a href="https://doi.org/10.1007/978-3-642-15561-1_56" target="_blank" rel="noopener noreferrer"><em>BRIEF: Binary Robust Independent Elementary Features</em></a>, ECCV, pp. 778–792, 2010.</li>
                <li>E. Rublee, V. Rabaud, K. Konolige, G. Bradski, <a href="https://doi.org/10.1109/ICCV.2011.6126544" target="_blank" rel="noopener noreferrer"><em>ORB: An Efficient Alternative to SIFT or SURF</em></a>, ICCV, pp. 2564–2571, 2011.</li>
                <li>K. Mikolajczyk, C. Schmid, <a href="https://doi.org/10.1109/TPAMI.2005.188" target="_blank" rel="noopener noreferrer"><em>A Performance Evaluation of Local Descriptors</em></a>, IEEE TPAMI 27(10), pp. 1615–1630, 2005.</li>
            </ol>
        </>
    )
}

export default FeatureMatchingPage
