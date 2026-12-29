import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import PnpDemo from "../../../components/panels/visual_geometry/PnpDemo";
import pyPnp from "../../../../../python/slam/visual_geometry/perspective_n_point.py?raw";
import pyReprojection from "../../../../../python/slam/core/reprojection.py?raw";
import pySimilarity from "../../../../../python/slam/core/similarity.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_geometry/perspective_n_point.hpp?raw";
import cppPnp from "../../../../../cpp/src/visual_geometry/perspective_n_point.cpp?raw";
import cppReprojection from "../../../../../cpp/src/core/reprojection.cpp?raw";
import cppSimilarity from "../../../../../cpp/src/core/similarity.cpp?raw";

const PSEUDOCODE = `function EstimatePose(X_1..X_n, m_1..m_n, threshold):
    best = none
    repeat until enough samples for the best inlier ratio:
        draw three matches i, j, k                         # 1
        for v in real roots of the quartic:                # 2
            s = distances from v, polished by Newton steps
            (R, c) = pose that moves the camera-frame triangle to the world triangle
            inliers = {i : |m_i - project(R'(X_i - c))| <= threshold}   # 3
            if more inliers than best: best = (R, c), inliers
    repeat until the inliers do not change:                # 4
        (R, c) = minimize sum over inliers of |m_i - project(R'(X_i - c))|^2
        inliers = matches within the threshold
    return (R, c), inliers, (sum J_i' J_i / sigma^2)^-1    # 5`

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PerspectiveNPointPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Once a map contains points with known positions, a single image is enough to locate the camera. The
                    problem of finding the pose of a calibrated camera from <InlineMath math="n"/> points and their images is
                    called <strong>perspective-n-point</strong> (PnP). A visual SLAM system solves it for every new
                    frame (<PageLink slug="visual_odometry"/>).
                    This page derives the solutions for three points and for many points, the minimization of the
                    reprojection error that follows, and the treatment of wrong matches.
                </p>}
                ko={<p>
                    지도에 위치를 아는 점들이 있으면 영상 한 장으로 카메라의 위치를 구할 수 있다. calibration된 카메라의 pose를 점 <InlineMath math="n"/>개와 그 상에서 구하는 문제를{" "}
                    <strong>perspective-n-point</strong>(PnP)라고 한다. visual SLAM 시스템은 새 frame마다 이 문제를 푼다(<PageLink slug="visual_odometry"/>). 이 페이지에서는 점이 세 개일 때와 여러 개일 때의 해, 그
                    뒤에 이어지는 reprojection error의 최소화, 틀린 match를 다루는 방법을 유도한다.
                </p>}
            />

            <h2>{t("Three Points and Their Distances", "세 점까지의 거리")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are points <InlineMath math="X_1, \dots, X_n"/> in the world frame and their
                        pixels in one image. The camera is calibrated, so each pixel gives a unit vector{" "}
                        <InlineMath math="f_i"/> toward the point (<PageLink slug="camera_model"/>).{" "}
                        <strong>Sought</strong> are the rotation <InlineMath math="R"/> and the center{" "}
                        <InlineMath math="c"/> of the camera with <InlineMath math="X_i = c + s_i R f_i"/> for some distances{" "}
                        <InlineMath math="s_i > 0"/>.
                    </p>
                    <p>
                        A pose has six degrees of freedom and a pixel gives two equations, so at least three points are
                        needed. For three points, the camera center and two of them form a triangle. Its side between the
                        points is known from the map, and the angle at the camera is known from the image. The law of cosines
                        gives one equation per pair:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 world frame의 점 <InlineMath math="X_1, \dots, X_n"/>과 영상 한 장에서 이 점들의 픽셀이다. 카메라가 calibration되어 있으므로 픽셀마다
                        점을 향한 단위벡터 <InlineMath math="f_i"/>를 안다(<PageLink slug="camera_model"/>). <strong>구하는 것</strong>은 어떤 거리{" "}
                        <InlineMath math="s_i > 0"/>에 대해 <InlineMath math="X_i = c + s_i R f_i"/>를 만족하는 카메라의 회전 <InlineMath math="R"/>과 중심{" "}
                        <InlineMath math="c"/>다.
                    </p>
                    <p>
                        pose는 6자유도이고 픽셀 하나는 식 두 개를 주므로 점이 적어도 세 개 필요하다. 점이 세 개면 카메라 중심과 그중 두 점이 삼각형을 이룬다. 두 점 사이의 변은 지도에서, 카메라
                        쪽의 각은 영상에서 알 수 있다. law of cosines에서 두 점의 쌍마다 식이 하나씩 나온다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} s_2^2 + s_3^2 - 2 s_2 s_3 \cos\alpha &= a^2 \\ s_1^2 + s_3^2 - 2 s_1 s_3 \cos\beta &= b^2 \\ s_1^2 + s_2^2 - 2 s_1 s_2 \cos\gamma &= c_{12}^2 \end{aligned}"/>
            <Terms items={[
                ["s_1,\\ s_2,\\ s_3", t("new term: unknown distances from the camera center to the points", "새로 추가된 항. 카메라 중심에서 점까지의 거리. 구하려는 값이다")],
                ["a,\\ b,\\ c_{12}", <T en={<>new term: known sides <InlineMath math="|X_2 - X_3|"/>, <InlineMath math="|X_1 - X_3|"/> and <InlineMath math="|X_1 - X_2|"/></>} ko={<>새로 추가된 항. 알고 있는 변 <InlineMath math="|X_2 - X_3|"/>, <InlineMath math="|X_1 - X_3|"/>, <InlineMath math="|X_1 - X_2|"/></>}/>],
                ["\\alpha,\\ \\beta,\\ \\gamma", <T en={<>new term: angles between the rays, with <InlineMath math="\cos\alpha = f_2^\top f_3"/>, <InlineMath math="\cos\beta = f_1^\top f_3"/> and <InlineMath math="\cos\gamma = f_1^\top f_2"/></>} ko={<>새로 추가된 항. 광선 사이의 각. <InlineMath math="\cos\alpha = f_2^\top f_3"/>, <InlineMath math="\cos\beta = f_1^\top f_3"/>, <InlineMath math="\cos\gamma = f_1^\top f_2"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    The rotation has disappeared from the problem. The three equations are quadratic and can be reduced to one
                    equation of degree four. This solution goes back to Grunert (1841) and is compared with five others by
                    Haralick et al. (1994). Kneip et al. (2011) obtain a quartic for the pose directly, without the
                    distances.
                </p>}
                ko={<p>
                    회전은 문제에서 사라졌다. 이 세 이차식은 4차식 하나로 줄일 수 있다. 이 해법은 Grunert(1841)에서 시작되었으며, Haralick et al.(1994)이 다른 다섯 가지와 비교했다. Kneip et
                    al.(2011)은 거리를 거치지 않고 pose에 대한 4차식을 바로 얻는다.
                </p>}
            />

            <h2>{t("The Quartic of P3P", "P3P의 4차식")}</h2>
            <T
                en={<p>
                    Write <InlineMath math="s_2 = u s_1"/> and <InlineMath math="s_3 = v s_1"/>. The first distance then follows
                    from the second equation, and <InlineMath math="u"/> is a rational function of <InlineMath math="v"/>:
                </p>}
                ko={<p>
                    <InlineMath math="s_2 = u s_1"/>, <InlineMath math="s_3 = v s_1"/>로 둔다. 그러면 둘째 식에서 첫 거리를 얻고, <InlineMath math="u"/>는{" "}
                    <InlineMath math="v"/>의 유리함수가 된다.
                </p>}
            />
            <BlockMath math="\begin{gathered} s_1^2 = \frac{b^2}{S(v)}, \qquad u = \frac{N(v)}{D(v)}, \\[4pt] D^2 + N^2 - 2\cos\gamma\,N D - r\,S\,D^2 = 0 \end{gathered}"/>
            <Terms items={[
                ["u,\\ v", <T en={<>new term: ratios <InlineMath math="s_2/s_1"/> and <InlineMath math="s_3/s_1"/></>} ko={<>새로 추가된 항. 비 <InlineMath math="s_2/s_1"/>과 <InlineMath math="s_3/s_1"/></>}/>],
                ["S(v)", <T en={<>new term: <InlineMath math="1 + v^2 - 2v\cos\beta"/></>} ko={<>새로 추가된 항. <InlineMath math="1 + v^2 - 2v\cos\beta"/></>}/>],
                ["N(v)", <T en={<>new term: <InlineMath math="(q-1)v^2 - 2q\cos\beta\,v + 1 + q"/></>} ko={<>새로 추가된 항. <InlineMath math="(q-1)v^2 - 2q\cos\beta\,v + 1 + q"/></>}/>],
                ["D(v)", <T en={<>new term: <InlineMath math="2(\cos\gamma - v\cos\alpha)"/></>} ko={<>새로 추가된 항. <InlineMath math="2(\cos\gamma - v\cos\alpha)"/></>}/>],
                ["q,\\ r", <T en={<>new term: known ratios <InlineMath math="(a^2 - c_{12}^2)/b^2"/> and <InlineMath math="c_{12}^2/b^2"/></>} ko={<>새로 추가된 항. 알고 있는 비 <InlineMath math="(a^2 - c_{12}^2)/b^2"/>과 <InlineMath math="c_{12}^2/b^2"/></>}/>],
            ]}/>
            <Proof title={t("Derivation of the quartic", "4차식의 유도")}>
                <T
                    en={<p>
                        Insert the ratios in the three equations and divide the first and the third one by the second one. This
                        removes <InlineMath math="s_1"/>:
                    </p>}
                    ko={<p>
                        세 식에 비를 대입하고 첫째 식과 셋째 식을 둘째 식으로 나누면 <InlineMath math="s_1"/>이 없어진다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} u^2 + v^2 - 2uv\cos\alpha &= \tfrac{a^2}{b^2}\,S(v) \\ 1 + u^2 - 2u\cos\gamma &= \tfrac{c_{12}^2}{b^2}\,S(v) \end{aligned}"/>
                <Terms items={[
                    ["u,\\ v", t("ratios of the distances", "거리의 비")],
                    ["S(v)", <InlineMath math="1 + v^2 - 2v\cos\beta"/>],
                    ["a,\\ b,\\ c_{12}", t("sides of the triangle of the three points", "세 점이 이루는 삼각형의 변")],
                    ["\\alpha,\\ \\gamma", t("angles between the rays to points 2 and 3, and to points 1 and 2", "점 2와 3, 점 1과 2를 향한 광선 사이의 각")],
                ]}/>
                <T
                    en={<p>
                        Subtract the second line from the first. The terms <InlineMath math="u^2"/> cancel, and what remains is
                        linear in <InlineMath math="u"/>:
                    </p>}
                    ko={<p>
                        첫 줄에서 둘째 줄을 뺀다. <InlineMath math="u^2"/>이 상쇄되고 <InlineMath math="u"/>에 대해 linear한 식이 남는다.
                    </p>}
                />
                <BlockMath math="v^2 - 1 + 2u(\cos\gamma - v\cos\alpha) = q\,S(v) \;\;\Longrightarrow\;\; u\,D(v) = q\,S(v) - v^2 + 1 = N(v)"/>
                <Terms items={[
                    ["q", <InlineMath math="(a^2 - c_{12}^2)/b^2"/>],
                    ["D(v)", <InlineMath math="2(\cos\gamma - v\cos\alpha)"/>],
                    ["N(v)", t("the quadratic in v on the right-hand side", "우변에 있는 v의 이차식")],
                ]}/>
                <T
                    en={<p>
                        Insert <InlineMath math="u = N/D"/> in the second line and multiply by <InlineMath math="D^2"/>. Since{" "}
                        <InlineMath math="N"/> and <InlineMath math="S"/> have degree 2 and <InlineMath math="D"/> has degree 1,
                        the result has degree 4 in <InlineMath math="v"/>. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        둘째 줄에 <InlineMath math="u = N/D"/>를 대입하고 <InlineMath math="D^2"/>을 곱한다. <InlineMath math="N"/>과 <InlineMath math="S"/>는 2차,{" "}
                        <InlineMath math="D"/>는 1차이므로 결과는 <InlineMath math="v"/>에 대한 4차식이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        A quartic has at most four real roots, so three points allow <strong>at most four poses</strong>. For
                        each root, the distances give the three points in the camera frame,{" "}
                        <InlineMath math="Y_i = s_i f_i"/>. This triangle is congruent to the one in the world. Attach to both
                        the same right-handed axes, one along the first side, one along the normal and one orthogonal to
                        these. If the axes form the columns of <InlineMath math="F_w"/> and <InlineMath math="F_c"/>, then{" "}
                        <InlineMath math="R = F_w F_c^\top"/> and <InlineMath math="c = X_1 - R\,Y_1"/>.
                    </p>
                    <p>
                        <strong>Example.</strong> The points form an equilateral triangle with side{" "}
                        <InlineMath math="2\sqrt 3"/>, and the camera is at the distance 4 from each of them (Fischler and Bolles
                        1981). All cosines are <InlineMath math="(16 + 16 - 12)/32 = 5/8"/>, <InlineMath math="q = 0"/> and{" "}
                        <InlineMath math="r = 1"/>. The quartic is
                    </p>
                </>}
                ko={<>
                    <p>
                        4차식의 실근은 많아야 네 개이므로 점 세 개에서 나오는 <strong>pose는 최대 네 개</strong>다. 근마다 거리를 알면 카메라 좌표의 세 점{" "}
                        <InlineMath math="Y_i = s_i f_i"/>를 얻는다. 이 삼각형은 world의 삼각형과 합동이다. 두 삼각형에 같은 방법으로 오른손 좌표축을 붙인다. 축 하나는 첫 변, 하나는
                        법선 방향이고 나머지는 둘에 수직이다. 축을 열로 갖는 행렬을 <InlineMath math="F_w"/>, <InlineMath math="F_c"/>라고 하면{" "}
                        <InlineMath math="R = F_w F_c^\top"/>, <InlineMath math="c = X_1 - R\,Y_1"/>이다.
                    </p>
                    <p>
                        <strong>예제.</strong> 점들이 한 변이 <InlineMath math="2\sqrt 3"/>인 정삼각형을 이루고, 카메라는 세 점에서 모두 거리 4만큼 떨어져 있다(Fischler와 Bolles 1981).
                        cosine은 모두 <InlineMath math="(16 + 16 - 12)/32 = 5/8"/>이고 <InlineMath math="q = 0"/>, <InlineMath math="r = 1"/>이다. 4차식은 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="-\tfrac{9}{16}\bigl(v^4 - \tfrac{25}{4}v^3 + \tfrac{21}{2}v^2 - \tfrac{25}{4}v + 1\bigr) = -\tfrac{9}{16}\,(v-1)^2\,(v-4)\,(v - \tfrac14)"/>
            <Terms items={[
                ["v", <T en={<>ratio <InlineMath math="s_3/s_1"/> of the distances</>} ko={<>거리의 비 <InlineMath math="s_3/s_1"/></>}/>],
            ]}/>
            <T
                en={<p>
                    At the double root <InlineMath math="v = 1"/> both <InlineMath math="N"/> and <InlineMath math="D"/> vanish, and{" "}
                    <InlineMath math="u"/> comes from the quadratic{" "}
                    <InlineMath math="1 + u^2 - \tfrac54 u = S(1) = \tfrac34"/>, that is{" "}
                    <InlineMath math="u = 1"/> or <InlineMath math="u = \tfrac14"/>. The four solutions are{" "}
                    <InlineMath math="(s_1, s_2, s_3) = (4,4,4), (4,1,4), (4,4,1), (1,4,4)"/>. All of them satisfy the equations,
                    since <InlineMath math="4^2 + 1^2 - 2\cdot4\cdot1\cdot\tfrac58 = 12"/>. An implementation that only divides{" "}
                    <InlineMath math="N"/> by <InlineMath math="D"/> misses two of them. A fourth point selects the correct
                    solution.
                </p>}
                ko={<p>
                    중근 <InlineMath math="v = 1"/>에서는 <InlineMath math="N"/>과 <InlineMath math="D"/>가 모두 0이다. 이때 <InlineMath math="u"/>는 이차식{" "}
                    <InlineMath math="1 + u^2 - \tfrac54 u = S(1) = \tfrac34"/>에서 구하며, <InlineMath math="u = 1"/> 또는 <InlineMath math="u = \tfrac14"/>이다. 해 네 개는{" "}
                    <InlineMath math="(s_1, s_2, s_3) = (4,4,4), (4,1,4), (4,4,1), (1,4,4)"/>다. <InlineMath math="4^2 + 1^2 - 2\cdot4\cdot1\cdot\tfrac58 = 12"/>이므로 모두 식을
                    만족한다. <InlineMath math="N"/>을 <InlineMath math="D"/>로 나누기만 하는 구현은 이 가운데 두 개를 놓친다. 옳은 해는 넷째 점으로 고른다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Measured.</strong> For 2000 random triples 2.5 to 5.5 m in front of the camera, without noise, the
                    number of solutions was 1 in 87 cases, 2 in 1811, 3 in 10 and 4 in 92.
                </p>}
                ko={<p>
                    <strong>측정.</strong> 카메라 앞 2.5 m에서 5.5 m 사이에 무작위로 놓은 점 세 개를 noise 없이 2000번 풀었을 때, 해의 수는 1개가 87번, 2개가 1811번, 3개가 10번, 4개가 92번이었다.
                </p>}
            />

            <h2>{t("Many Points: EPnP", "점이 많을 때: EPnP")}</h2>
            <T
                en={<p>
                    With more than three points, the noise of all measurements should be averaged. EPnP (Lepetit, Moreno-Noguer
                    and Fua 2009) does so with a number of unknowns that does not depend on{" "}
                    <InlineMath math="n"/>. Every point is written as a combination of four{" "}
                    <strong>control points</strong>, which are the centroid and one point along each principal axis of the
                    point set:
                </p>}
                ko={<p>
                    점이 세 개보다 많으면 모든 측정의 noise를 평균하는 편이 낫다. EPnP(Lepetit, Moreno-Noguer와 Fua 2009)는 미지수의 수를 <InlineMath math="n"/>과 무관하게 유지하면서 이를
                    수행한다. 모든 점을 네 <strong>control point</strong>의 조합으로 쓴다. control point는 centroid와, 점 집합의 principal axis마다 놓은 점 하나씩이다.
                </p>}
            />
            <BlockMath math="X_i = \sum_{j=1}^{4} \alpha_{ij}\,C_j, \quad \sum_{j=1}^{4}\alpha_{ij} = 1 \qquad\Longrightarrow\qquad Y_i = \sum_{j=1}^{4} \alpha_{ij}\,K_j"/>
            <Terms items={[
                ["X_i,\\ Y_i", t("new term: point i in the world frame and in the camera frame", "새로 추가된 항. 점 i의 world 좌표와 카메라 좌표")],
                ["C_j,\\ K_j", t("new term: control point j in the world frame, which is known, and in the camera frame, which is sought", "새로 추가된 항. control point j의 world 좌표와 카메라 좌표. 앞의 것은 알고 뒤의 것을 구한다")],
                ["\\alpha_{ij}", t("new term: barycentric coordinates, computed from the world coordinates", "새로 추가된 항. barycentric coordinates. world 좌표에서 계산한다")],
            ]}/>
            <T
                en={<p>
                    The coefficients are the same in both frames because they sum to 1:{" "}
                    <InlineMath math="Y_i = R^\top(X_i - c) = \sum_j \alpha_{ij} R^\top (C_j - c)"/>. The image point{" "}
                    <InlineMath math="(x_i, y_i)"/> requires that the first two components of <InlineMath math="Y_i"/> equal{" "}
                    <InlineMath math="x_i"/> and <InlineMath math="y_i"/> times the third one. These are two linear equations per
                    point in the 12 coordinates of the control points:
                </p>}
                ko={<p>
                    계수의 합이 1이므로 두 좌표계에서 계수가 같다. <InlineMath math="Y_i = R^\top(X_i - c) = \sum_j \alpha_{ij} R^\top (C_j - c)"/>이기 때문이다. image point{" "}
                    <InlineMath math="(x_i, y_i)"/>에서 <InlineMath math="Y_i"/>의 앞 두 성분은 셋째 성분에 <InlineMath math="x_i"/>, <InlineMath math="y_i"/>를 곱한 값과 같아야 한다. 따라서
                    control point의 좌표 12개에 대한 linear 식이 점마다 두 개 나온다.
                </p>}
            />
            <BlockMath math="\sum_{j=1}^{4} \alpha_{ij} \begin{bmatrix} 1 & 0 & -x_i \\ 0 & 1 & -y_i \end{bmatrix} K_j = 0 \;\;(i = 1..n) \qquad\Longleftrightarrow\qquad M k = 0"/>
            <Terms items={[
                ["x_i,\\ y_i", t("new term: normalized image coordinates of point i", "새로 추가된 항. 점 i의 normalized image 좌표")],
                ["k", <T en={<>new term: the 12 coordinates of <InlineMath math="K_1, \dots, K_4"/> in one vector</>} ko={<>새로 추가된 항. <InlineMath math="K_1, \dots, K_4"/>의 좌표 12개를 모은 벡터</>}/>],
                ["M", <T en={<>new term: matrix of these equations, <InlineMath math="2n \times 12"/></>} ko={<>새로 추가된 항. 이 식들의 행렬. <InlineMath math="2n \times 12"/>다</>}/>],
                ["\\alpha_{ij},\\ K_j", t("coefficients and control points in the camera frame", "계수와, 카메라 좌표의 control point")],
            ]}/>
            <T
                en={<p>
                    Multiplying all depths by a factor does not change the image, so <InlineMath math="M"/> has a null space of at
                    least one dimension. With few points or with nearly parallel rays, more singular values are small. The
                    solution is therefore sought as a combination of the last <InlineMath math="N"/> singular vectors, whose
                    coefficients follow from the known distances between the control points:
                </p>}
                ko={<p>
                    모든 깊이에 같은 수를 곱해도 영상은 그대로이므로 <InlineMath math="M"/>의 null space는 적어도 1차원이다. 점이 적거나 광선들이 평행에 가까우면 작은 singular value가 더 늘어난다.
                    그래서 해를 마지막 singular vector <InlineMath math="N"/>개의 조합으로 두고, 그 계수를 control point 사이의 알려진 거리에서 구한다.
                </p>}
            />
            <BlockMath math="k = \sum_{m=1}^{N} \beta_m v_m, \qquad \Bigl\lVert \sum_{m=1}^{N} \beta_m \bigl(v_m^{[a]} - v_m^{[b]}\bigr) \Bigr\rVert^2 = \lVert C_a - C_b \rVert^2 \quad (a < b)"/>
            <Terms items={[
                ["v_m", <T en={<>new term: right singular vector of <InlineMath math="M"/> for the <InlineMath math="m"/>-th smallest singular value</>} ko={<>새로 추가된 항. <InlineMath math="M"/>에서 <InlineMath math="m"/>번째로 작은 singular value의 right singular vector</>}/>],
                ["v_m^{[a]}", <T en={<>new term: its three entries that belong to control point <InlineMath math="a"/></>} ko={<>새로 추가된 항. 그중 control point <InlineMath math="a"/>에 해당하는 성분 세 개</>}/>],
                ["\\beta_m", t("new term: coefficients to be found", "새로 추가된 항. 구하려는 계수")],
                ["N", t("new term: assumed dimension of the null space", "새로 추가된 항. 가정한 null space의 차원")],
            ]}/>
            <T
                en={<>
                    <p>
                        These are six equations. They are linear in the products{" "}
                        <InlineMath math="\beta_m\beta_l"/>, of which there are 1, 3 and 6 for{" "}
                        <InlineMath math="N = 1, 2, 3"/>. The linear solution starts a Gauss-Newton iteration over{" "}
                        <InlineMath math="\beta"/> alone. The camera coordinates of all points follow, and the pose is the rigid
                        transform between the two point sets, which has a closed form (Horn 1987, see also{" "}
                        <PageLink slug="icp"/>). The value of <InlineMath math="N"/> with the smallest reprojection error is kept.
                    </p>
                    <p>
                        If all points lie in a plane, the third principal axis has the length zero. Three control points are then
                        enough, <InlineMath math="M"/> has 9 columns, and three distances remain. The implementation treats the cases{" "}
                        <InlineMath math="N \le 3"/> and requires five points. The case <InlineMath math="N = 4"/> of the
                        original paper, which is needed for four points, is left out.
                    </p>
                </>}
                ko={<>
                    <p>
                        식은 여섯 개이고 곱 <InlineMath math="\beta_m\beta_l"/>에 대해 linear하다. 곱의 수는 <InlineMath math="N = 1, 2, 3"/>에서 각각 1, 3, 6이다. linear solution에서 시작해{" "}
                        <InlineMath math="\beta"/>만을 변수로 Gauss-Newton을 반복한다. 그러면 모든 점의 카메라 좌표를 알게 되고, pose는 두 점 집합 사이의 rigid transform이므로 closed form으로
                        구한다(Horn 1987, <PageLink slug="icp"/> 참고). <InlineMath math="N"/>은 reprojection error가 가장 작은 것을 고른다.
                    </p>
                    <p>
                        모든 점이 한 평면에 있으면 셋째 principal axis의 길이가 0이다. 이때는 control point가 세 개면 충분하고, <InlineMath math="M"/>의 열은 9개, 거리의 식은 세 개가 된다. 이
                        저장소의 구현은 <InlineMath math="N \le 3"/>만 다루며 점이 다섯 개 이상 있어야 한다. 원 논문에서 점이 네 개일 때 필요한 <InlineMath math="N = 4"/>는 뺐다.
                    </p>
                </>}
            />

            <h2>{t("Minimizing the Reprojection Error", "Reprojection error의 최소화")}</h2>
            <T
                en={<p>
                    EPnP minimizes the algebraic error <InlineMath math="|Mk|"/>, in which a distant point has a larger weight. For
                    independent Gaussian pixel errors, the maximum likelihood estimate minimizes the reprojection error. The
                    pose is updated on the right by an increment <InlineMath math="\xi = (\rho, \phi)"/> of{" "}
                    <InlineMath math="SE(3)"/> (<PageLink slug="lie_groups"/>):
                </p>}
                ko={<p>
                    EPnP가 최소화하는 algebraic error <InlineMath math="|Mk|"/>에서는 먼 점의 비중이 커진다. 픽셀 오차가 서로 독립인 Gaussian이면 maximum likelihood 추정은 reprojection error를
                    최소화한다. pose는 <InlineMath math="SE(3)"/>의 증분 <InlineMath math="\xi = (\rho, \phi)"/>를 오른쪽에 곱해 갱신한다(<PageLink slug="lie_groups"/>).
                </p>}
            />
            <BlockMath math="\begin{gathered} \min_{T} \sum_{i} \lVert e_i \rVert^2, \qquad e_i = m_i - \pi(Y_i), \quad Y_i = T^{-1} X_i, \\[4pt] T \leftarrow T\,\operatorname{Exp}(\xi), \qquad \frac{\partial e_i}{\partial \xi} = -J_\pi(Y_i)\,\bigl[\, -I \;\; [Y_i]_\times \,\bigr] \end{gathered}"/>
            <Terms items={[
                ["T", <T en={<>new term: pose of the camera in the world frame, <InlineMath math="(R, c)"/></>} ko={<>새로 추가된 항. world frame에서 카메라의 pose <InlineMath math="(R, c)"/></>}/>],
                ["m_i", t("new term: measured pixel of point i", "새로 추가된 항. 점 i의 측정한 픽셀")],
                ["\\pi,\\ J_\\pi", t("new term: projection to a pixel and its 2 × 3 Jacobian", "새로 추가된 항. 픽셀로 가는 projection과 그 2 × 3 Jacobian")],
                ["Y_i", t("point i in the camera frame", "카메라 좌표의 점 i")],
                ["\\rho,\\ \\phi", t("new term: increments of translation and rotation in the camera frame", "새로 추가된 항. 카메라 좌표에서 translation과 회전의 증분")],
                ["[Y_i]_\\times", <T en={<>new term: matrix of the cross product, <InlineMath math="[Y]_\times \phi = Y \times \phi"/></>} ko={<>새로 추가된 항. cross product의 행렬. <InlineMath math="[Y]_\times \phi = Y \times \phi"/>다</>}/>],
            ]}/>
            <T
                en={<p>
                    The bracket is the derivative of <InlineMath math="Y_i"/>: when the camera moves by{" "}
                    <InlineMath math="\rho"/> and turns by <InlineMath math="\phi"/>, the point moves by{" "}
                    <InlineMath math="-\rho - \phi \times Y_i = -\rho + Y_i \times \phi"/> in the camera frame. The problem is solved by{" "}
                    <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink> with six unknowns. At the minimum,{" "}
                    <InlineMath math="\sigma^2(\sum_i J_i^\top J_i)^{-1}"/> is the covariance of the pose to first order, with{" "}
                    <InlineMath math="J_i = \partial e_i/\partial\xi"/>.
                </p>}
                ko={<p>
                    대괄호 부분은 <InlineMath math="Y_i"/>의 미분이다. 카메라가 <InlineMath math="\rho"/>만큼 움직이고 <InlineMath math="\phi"/>만큼 돌면 카메라 좌표에서 점은{" "}
                    <InlineMath math="-\rho - \phi \times Y_i = -\rho + Y_i \times \phi"/>만큼 움직인다. 미지수가 여섯 개인 이 문제는{" "}
                    <PageLink slug="nonlinear_least_squares">Levenberg-Marquardt</PageLink>로 푼다. 최솟값에서 pose의 1차 covariance는{" "}
                    <InlineMath math="J_i = \partial e_i/\partial\xi"/>라고 할 때 <InlineMath math="\sigma^2(\sum_i J_i^\top J_i)^{-1}"/>이다.
                </p>}
            />
            <table>
                <thead><tr>
                    <th>{t("points", "점의 수")}</th><th>{t("EPnP, position", "EPnP, 위치")}</th><th>{t("refined, position", "refinement 뒤, 위치")}</th>
                    <th>{t("EPnP, rotation", "EPnP, 회전")}</th><th>{t("refined, rotation", "refinement 뒤, 회전")}</th>
                </tr></thead>
                <tbody>
                    <tr><td>6</td><td>115 mm</td><td>45 mm</td><td>1.45°</td><td>0.62°</td></tr>
                    <tr><td>10</td><td>60 mm</td><td>27 mm</td><td>0.78°</td><td>0.39°</td></tr>
                    <tr><td>20</td><td>27 mm</td><td>18 mm</td><td>0.37°</td><td>0.27°</td></tr>
                    <tr><td>100</td><td>10 mm</td><td>6.7 mm</td><td>0.14°</td><td>0.10°</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The table lists root mean square errors over 100 random scenes with points at depths of 2.5 to 5.5 m, a focal
                    length of 420 pixels and a pixel noise of 1 pixel. The refinement removes a third to 60% of the error.
                </p>}
                ko={<p>
                    표는 무작위 장면 100개에서 구한 root mean square 오차다. 점의 깊이는 2.5 m에서 5.5 m, focal length는 420픽셀, 픽셀 noise는 1픽셀이다. refinement를 거치면 오차가 3분의 1에서
                    60%까지 줄어든다.
                </p>}
            />

            <h2>{t("Degenerate Configurations", "Degenerate한 배치")}</h2>
            <T
                en={<ul>
                    <li><strong>Collinear points.</strong> A rotation about their common line changes no image. The pose is not
                        determined, for any number of points on the line.</li>
                    <li><strong>The danger cylinder.</strong> Let the circle through the three points be the base of a cylinder
                        perpendicular to their plane. If the camera center lies on this cylinder, two solutions of P3P coincide
                        and the derivative of the three distance equations is singular (Wang, Hu and Zhang 2019). A small error
                        in the image then gives a large error of the pose. The tests of the repository confirm the vanishing
                        determinant numerically. Additional points remove the problem unless they lie on the same
                        surface.</li>
                    <li><strong>Coplanar points.</strong> The pose is determined by four of them in general position. When the
                        plane is far away or seen frontally, a second pose with the plane tilted the other way has nearly the same
                        reprojection error. In 100 scenes with 6 points on a plane at 4 m and 1 pixel of noise, the refined
                        position was wrong by more than 0.3 m in 19 cases. With 20 points this did not happen.</li>
                    <li><strong>Distant points.</strong> They determine the rotation well and the position poorly. For 30 points
                        within ±1 m of the optical axis and ±0.5 m of the given depth, a focal length of 400 pixels and 1 pixel of
                        noise, the predicted standard deviation of the sideways position is 6 mm at a depth of 2 m, 25 mm at 4 m
                        and 104 mm at 8 m. The spread in depth is what separates a translation from a rotation. If all points are
                        at 4 m, the value there is 72 mm.</li>
                </ul>}
                ko={<ul>
                    <li><strong>한 직선 위의 점.</strong> 그 직선을 축으로 돌려도 영상은 그대로다. 직선 위의 점이 몇 개이든 pose가 정해지지 않는다.</li>
                    <li><strong>danger cylinder.</strong> 세 점을 지나는 원을 밑면으로 하고 세 점의 평면에 수직인 원기둥을 생각한다. 카메라 중심이 이 원기둥 위에 있으면 P3P의 해 두 개가 겹치고,
                        거리에 대한 세 식의 미분이 singular가 된다(Wang, Hu와 Zhang 2019). 이때는 영상의 작은 오차가 pose의 큰 오차로 이어진다. 저장소의 테스트에서 determinant가 0이 되는
                        것을 수치로 확인했다. 점을 더 쓰면 이 문제는 없어진다. 단 그 점들도 같은 곡면 위에 있으면 그대로 남는다.</li>
                    <li><strong>한 평면 위의 점.</strong> 일반적인 위치에 있는 점 네 개면 pose가 정해진다. 평면이 멀거나 정면으로 보이면, 평면이 반대쪽으로 기운 두 번째 pose의 reprojection error도
                        거의 같다. 4 m 떨어진 평면 위의 점 6개와 1픽셀의 noise로 만든 장면 100개 가운데 19개에서 refinement 뒤의 위치 오차가 0.3 m를 넘었다. 점이 20개일 때는 이런 경우가
                        없었다.</li>
                    <li><strong>먼 점.</strong> 회전은 잘 정해지지만 위치는 그렇지 않다. optical axis에서 ±1 m, 주어진 깊이에서 ±0.5 m 안에 있는 점 30개를 focal length 400
                        픽셀, noise 1픽셀인 카메라로 볼 때, 예측한 옆 방향 위치의 표준편차는 깊이 2 m에서 6 mm, 4 m에서 25 mm, 8 m에서 104 mm다. 이동과 회전은
                        점들의 깊이 차이로 구별한다. 점이 모두 4 m에 있으면 그 값은 72 mm다.</li>
                </ul>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li>P3P takes constant time. The mean number of tested poses per sample is about two.</li>
                    <li>EPnP builds and folds the <InlineMath math="2n \times 12"/> matrix in <InlineMath math="O(n)"/>, and
                        everything after it has a fixed size.</li>
                    <li>Each iteration of the refinement is <InlineMath math="O(n)"/> plus the solution of a{" "}
                        <InlineMath math="6 \times 6"/> system.</li>
                    <li>The refinement converges to the nearest local minimum. EPnP or RANSAC decides which one that is.</li>
                    <li>The covariance treats the map points as exact. If their errors are not negligible, poses and points are
                        estimated together (<PageLink slug="bundle_adjustment"/>).</li>
                </ul>}
                ko={<ul>
                    <li>P3P의 계산량은 일정하다. 표본마다 시험하는 pose는 평균 두 개쯤이다.</li>
                    <li>EPnP는 <InlineMath math="2n \times 12"/> 행렬을 <InlineMath math="O(n)"/>에 만들고 접으며, 그 뒤의 계산은 크기가 고정되어 있다.</li>
                    <li>refinement의 반복 한 번은 <InlineMath math="O(n)"/>에 <InlineMath math="6 \times 6"/> system의 풀이를 더한 것이다.</li>
                    <li>refinement는 가장 가까운 local minimum으로 수렴한다. 어느 minimum으로 갈지는 EPnP나 RANSAC이 정한다.</li>
                    <li>이 covariance는 지도 점이 정확하다고 본 값이다. 지도 점의 오차를 무시할 수 없으면 pose와 점을 함께 추정한다(<PageLink slug="bundle_adjustment"/>).</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Matches between an image and a map contain errors, and one wrong match can move the least-squares solution
                    arbitrarily far. P3P is therefore the minimal solver inside <PageLink slug="ransac"/>, and the refinement runs
                    on the consensus set.
                </p>}
                ko={<p>
                    영상과 지도 사이의 match에는 틀린 것이 섞여 있고, 하나만 틀려도 least-squares의 해가 얼마든지 멀리 움직일 수 있다. 그래서 P3P를 <PageLink slug="ransac"/>의 최소 표본
                    solver로 쓰고, refinement는 consensus set에 대해 수행한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Three matches are the smallest sample. With half of the matches wrong, a confidence of 99% takes 35 samples
                        of three matches, against 293 samples of six and 1177 samples of eight.</li>
                    <li>Between two roots of the derivative a polynomial is monotone, so bisection finds every real root. Newton
                        steps on the law of cosines remove the rounding error of the roots.</li>
                    <li>Every solution of a sample is tested. The wrong ones among them gain no support from the other matches. The
                        error is measured in pixels, and points behind the camera do not count.</li>
                    <li>A model from three noisy points misses good matches, so the inliers are determined again after the
                        refinement.</li>
                    <li>The covariance is needed when the pose is combined with other measurements.</li>
                </ol>}
                ko={<ol>
                    <li>match 세 개가 가장 작은 표본이다. match의 절반이 틀렸을 때 99%의 confidence를 얻으려면 세 개짜리 표본은 35개, 여섯 개짜리는 293개, 여덟 개짜리는 1177개가 필요하다.</li>
                    <li>도함수의 두 근 사이에서 다항식은 단조이므로 bisection으로 실근을 모두 찾는다. law of cosines에 대한 Newton step으로 근의 반올림 오차를 없앤다.</li>
                    <li>표본의 해를 모두 시험한다. 그중 틀린 해는 다른 match의 지지를 얻지 못한다. 오차는 픽셀로 재고, 카메라 뒤에 놓이는 점은 세지 않는다.</li>
                    <li>noise가 있는 점 세 개로 만든 모델은 옳은 match를 놓치므로, refinement 뒤에 inlier를 다시 정한다.</li>
                    <li>covariance는 이 pose를 다른 측정과 합칠 때 필요하다.</li>
                </ol>}
            />
            <T
                en={<p>
                    <strong>Practical choice.</strong> The threshold is set to about three standard deviations of the pixel error. In
                    a tracking system, the pose predicted from the previous frame is usually close enough to start the refinement
                    directly, and P3P with RANSAC is used after tracking was lost. In 50 scenes with 60 matches, half of them
                    wrong, and 1 pixel of noise, the median number of samples was 53. The median position error was 30 mm for the
                    best three-point model and 11 mm after the refinement. The number exceeds 35 because a sample of three correct
                    but noisy points does not gather all inliers.
                </p>}
                ko={<p>
                    <strong>실제로 쓸 때.</strong> threshold는 픽셀 오차의 표준편차의 세 배쯤으로 둔다. tracking 중에는 앞 frame에서 예측한 pose가 충분히 가까우므로 보통 refinement를 바로 시작한다.
                    P3P와 RANSAC은 tracking을 잃은 뒤에 쓴다. match 60개 가운데 절반이 틀리고 noise가 1픽셀인 장면 50개에서 표본 수의 중앙값은 53이었다. 위치 오차의 중앙값은 가장 좋은 세 점
                    모델에서 30 mm, refinement 뒤에 11 mm였다. 표본 수가 35보다 많은 이유는, 옳은 점 세 개로 된 표본도 noise 때문에 inlier를 모두 모으지 못하기 때문이다.
                </p>}
            />

            <h2>{t("Demo", "Demo")}</h2>
            <T
                en={<p>
                    The robot carries a camera through a room whose points are known. With three points, the buttons select among
                    the solutions of P3P. All of them explain the three blue points exactly, and only one also explains the fourth
                    point. In the second mode some matches are wrong. EPnP averages over all matches and is pulled away, while
                    RANSAC rejects the wrong ones and the refinement uses the rest.
                </p>}
                ko={<p>
                    로봇이 카메라를 들고, 점의 위치를 아는 방 안에 서 있다. 점이 세 개일 때는 버튼으로 P3P의 해를 고른다. 어느 해든 파란 점 세 개를 정확히 설명하지만 넷째 점까지 설명하는 해는 하나다. 둘째
                    모드에서는 일부 match가 틀렸다. EPnP는 모든 match를 평균하므로 크게 어긋난다. RANSAC은 틀린 match를 버리고, 나머지로 refinement를 한다.
                </p>}
            />
            <PnpDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    <code>core/reprojection</code> holds the residual that this page shares with bundle adjustment, and{" "}
                    <code>core/similarity</code> the alignment of two point sets. The tests check the four solutions of the example,
                    exact recovery without noise for general and coplanar points, the predicted covariance against 60 repetitions,
                    and the rejection of wrong matches. The Python and C++ tests share the same doubles.
                </p>}
                ko={<p>
                    <code>core/reprojection</code>에는 bundle adjustment와 함께 쓰는 residual이, <code>core/similarity</code>에는 두 점 집합의 정렬이 있다. 테스트에서는 예제의 해 네 개, 일반적인 점과
                    한 평면 위의 점에서 noise가 없을 때의 정확한 복원, 60번 되풀이한 결과와 예측한 covariance의 일치, 틀린 match의 제거를 확인한다. Python과 C++ 테스트는 같은 double 값을 공유한다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_geometry/perspective_n_point.py", pyPnp),
                    file("python/slam/core/reprojection.py", pyReprojection),
                    file("python/slam/core/similarity.py", pySimilarity),
                ]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_geometry/perspective_n_point.hpp", cppHeader),
                    file("cpp/src/visual_geometry/perspective_n_point.cpp", cppPnp),
                    file("cpp/src/core/reprojection.cpp", cppReprojection),
                    file("cpp/src/core/similarity.cpp", cppSimilarity),
                ]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    R. M. Haralick, C.-N. Lee, K. Ottenberg, M. Nölle,{" "}
                    <a href="https://doi.org/10.1007/BF02028352" target="_blank" rel="noopener noreferrer"><em>Review and Analysis of
                    Solutions of the Three Point Perspective Pose Estimation Problem</em></a>, International Journal of Computer
                    Vision 13(3):331–356, 1994 — the quartic of Grunert and five other solutions.
                </li>
                <li>
                    M. A. Fischler, R. C. Bolles,{" "}
                    <a href="https://doi.org/10.1145/358669.358692" target="_blank" rel="noopener noreferrer"><em>Random Sample
                    Consensus: A Paradigm for Model Fitting with Applications to Image Analysis and Automated
                    Cartography</em></a>, Communications of the ACM 24(6):381–395, 1981 — RANSAC for the location determination
                    problem and the example with four solutions.
                </li>
                <li>
                    L. Kneip, D. Scaramuzza, R. Siegwart,{" "}
                    <a href="https://doi.org/10.1109/CVPR.2011.5995464" target="_blank" rel="noopener noreferrer"><em>A Novel
                    Parametrization of the Perspective-Three-Point Problem for a Direct Computation of Absolute Camera Position and
                    Orientation</em></a>, CVPR, pp. 2969–2976, 2011 — the pose without intermediate distances.
                </li>
                <li>
                    V. Lepetit, F. Moreno-Noguer, P. Fua,{" "}
                    <a href="https://doi.org/10.1007/s11263-008-0152-6" target="_blank" rel="noopener noreferrer"><em>EPnP: An Accurate
                    O(n) Solution to the PnP Problem</em></a>, International Journal of Computer Vision 81(2):155–166, 2009 —
                    control points and the null space.
                </li>
                <li>
                    B. K. P. Horn,{" "}
                    <a href="https://doi.org/10.1364/JOSAA.4.000629" target="_blank" rel="noopener noreferrer"><em>Closed-Form Solution
                    of Absolute Orientation Using Unit Quaternions</em></a>, Journal of the Optical Society of America A 4(4):629–642,
                    1987 — alignment of two point sets.
                </li>
                <li>
                    B. Wang, H. Hu, C. Zhang,{" "}
                    <a href="https://arxiv.org/abs/1906.08598" target="_blank" rel="noopener noreferrer"><em>Companion Surface of Danger
                    Cylinder and Its Role in Solution Variation of P3P Problem</em></a>, arXiv:1906.08598, 2019 — solutions near the
                    danger cylinder.
                </li>
            </ol>
        </>
    )
}

export default PerspectiveNPointPage
