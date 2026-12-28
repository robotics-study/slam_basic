import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";

// visual_geometry 섹션 소개 — 카메라 영상 속의 점에서 카메라의 움직임과 3D 점을 구하는 기하.
const VisualGeometry = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The earlier sections use a LiDAR, which measures distances. A camera is smaller and cheaper, but one
                    image contains no distances. This section derives how the motion of a camera and the positions of
                    points in space follow from two or more images. The results are the measurement models and the
                    initial values of visual SLAM (<PageLink slug="visual_odometry"/>, <PageLink slug="orb_slam"/>).
                </p>}
                ko={<p>
                    앞의 섹션에서는 거리를 재는 LiDAR를 썼다. 카메라는 더 작고 저렴하지만 영상 한 장에는 거리 정보가 없다. 이 섹션에서는 두 장 이상의 영상에서 카메라의 움직임과
                    공간 속 점의 위치를 구하는 방법을 유도한다. 그 결과는 visual SLAM(<PageLink slug="visual_odometry"/>, <PageLink slug="orb_slam"/>)의 measurement model과 initial guess로 쓰인다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    A camera is at unknown poses and sees points at unknown positions. The input is a set of pixels
                    with their matches, that is, which pixels in different images show the same point. The output is
                    the pose of each camera and the position of each point. The measurement model for one pixel is
                </p>}
                ko={<p>
                    카메라의 pose도 점의 위치도 모르는 상태에서 카메라가 점들을 본다. 입력은 픽셀들과 그 matching, 곧 서로 다른 영상에서 어느 픽셀들이 같은 점인지다. 출력은 각 카메라의
                    pose와 각 점의 위치다. 픽셀 하나의 measurement model은 다음과 같다.
                </p>}
            />
            <BlockMath math="z_{ij} = \pi\bigl(T_i^{-1} X_j\bigr) + v_{ij}, \qquad v_{ij} \sim \mathcal N(0, \sigma^2 I)"/>
            <Terms items={[
                ["z_{ij}", <T en={<>pixel at which camera <InlineMath math="i"/> sees point <InlineMath math="j"/></>} ko={<>카메라 <InlineMath math="i"/>에서 점 <InlineMath math="j"/>가 보이는 픽셀</>}/>],
                ["\\pi", t("projection from the camera frame to the image", "카메라 좌표에서 영상으로 가는 projection")],
                ["T_i", t("pose of the camera in the world frame", "world frame에서 카메라의 pose")],
                ["X_j", t("position of the point in the world frame", "world frame에서 점의 위치")],
                ["v_{ij},\\ \\sigma", t("pixel error and its standard deviation, typically 0.5 to 1 pixel", "픽셀 오차와 그 표준편차. 보통 0.5에서 1픽셀이다")],
                ["I", t("2 × 2 identity matrix", "2 × 2 단위행렬")],
            ]}/>
            <T
                en={<p>
                    The least-squares problem over all poses and points is solved iteratively, as on the page{" "}
                    <PageLink slug="nonlinear_least_squares"/>. The iteration needs an initial value close to the
                    solution. The pages of this section derive the closed-form and linear methods that provide it, and
                    they show which quantities cannot be recovered from images.
                </p>}
                ko={<p>
                    모든 pose와 점에 대한 least-squares 문제는 <PageLink slug="nonlinear_least_squares"/> 페이지의 방법으로 반복해서 푼다. 이 반복에는 해에 가까운
                    initial guess가 필요하다. 이 섹션에서는 initial guess를 구하는 closed-form solution과 linear 방법을 유도하고, 영상만으로는 구할 수 없는 양이 무엇인지
                    보인다.
                </p>}
            />

            <h2>{t("A Pixel as a Ray", "광선으로 본 픽셀")}</h2>
            <T
                en={<p>
                    All points on a line through the center of the camera fall on the same pixel. A pixel therefore
                    measures a direction. Vectors that differ only in a nonzero factor describe the same direction,
                    and such vectors are called <strong>homogeneous coordinates</strong>:
                </p>}
                ko={<p>
                    카메라 중심을 지나는 직선 위의 점은 모두 같은 픽셀에 맺힌다. 따라서 픽셀이 측정하는 것은 방향이다. 0이 아닌 배수만 다른 벡터는 같은 방향을 나타내며, 이런 벡터를{" "}
                    <strong>homogeneous coordinates</strong>라고 한다.
                </p>}
            />
            <BlockMath math="\begin{bmatrix} x \\ y \\ 1 \end{bmatrix} \sim \begin{bmatrix} \lambda x \\ \lambda y \\ \lambda \end{bmatrix} \quad (\lambda \ne 0), \qquad p = \begin{bmatrix} X/Z \\ Y/Z \\ 1 \end{bmatrix} \sim \begin{bmatrix} X \\ Y \\ Z \end{bmatrix}, \qquad l^\top p = 0"/>
            <Terms items={[
                ["\\sim", t("equal up to a nonzero factor", "0이 아닌 배수를 무시하면 같다")],
                ["\\lambda", t("the factor. For a point in front of a camera it is the depth", "그 배수. 카메라 앞의 점에서는 깊이다")],
                ["X,\\ Y,\\ Z", t("point in the camera frame, with Z along the optical axis", "카메라 좌표의 점. Z는 optical axis 방향이다")],
                ["p", t("normalized image point, the image at depth 1", "normalized image point. 깊이 1에 놓인 상이다")],
                ["l", t("line in the image: all points p whose product with l vanishes", "영상 속의 직선. l과의 곱이 0인 모든 점 p다")],
            ]}/>
            <T
                en={<p>
                    In these coordinates the perspective division disappears and many relations between images become
                    linear in the unknowns. Such a relation has the form <InlineMath math="A h = 0"/>, where{" "}
                    <InlineMath math="A"/> is built from pixels and <InlineMath math="h"/> collects the entries of an
                    unknown matrix. Its solution is a singular vector of <InlineMath math="A"/>, and this step appears
                    on most of the pages.
                </p>}
                ko={<p>
                    이 좌표를 쓰면 깊이로 나누는 연산이 사라지고, 영상 사이의 여러 관계가 미지수에 대해 linear가 된다. 이런 관계는 <InlineMath math="A h = 0"/> 꼴이다.{" "}
                    <InlineMath math="A"/>는 픽셀로 만든 행렬이고 <InlineMath math="h"/>는 구하려는 행렬의 원소를 모은 벡터다. 해는{" "}
                    <InlineMath math="A"/>의 singular vector이며, 대부분의 페이지에서 이 계산을 쓴다.
                </p>}
            />

            <h2>{t("Structure and Motion from Two Images", "두 영상에서 구하는 구조와 움직임")}</h2>
            <T
                en={<>
                    <p>For two images of a scene that does not move, the computation has five steps.</p>
                    <ol>
                        <li>The camera is calibrated, so that pixels can be converted to directions.</li>
                        <li>Points are matched between the images. Some matches are wrong, and RANSAC separates them from
                            the correct ones.</li>
                        <li>The correct matches determine the relative pose of the two cameras by the epipolar
                            constraint, except for the length of the translation.</li>
                        <li>With known poses, each match is triangulated to a point in space.</li>
                        <li>Poses and points are refined together. Further images are added by locating their camera against
                            the points found so far.</li>
                    </ol>
                    <p>
                        Two limits hold for every method. The images of one camera do not determine the scale of the
                        scene. The depth of a point is uncertain when the two rays to it are nearly parallel. The
                        examples use the correct answer from the simulator to measure errors, and they take
                        the matches as given, except on the page <PageLink slug="feature_matching"/>.
                    </p>
                </>}
                ko={<>
                    <p>움직이지 않는 장면을 찍은 영상 두 장이 있을 때 계산은 다섯 단계로 이루어진다.</p>
                    <ol>
                        <li>카메라를 calibration해 픽셀을 방향으로 바꿀 수 있게 한다.</li>
                        <li>두 영상의 점을 서로 matching한다. 일부는 틀린 matching이고, RANSAC으로 옳은 matching과 구분한다.</li>
                        <li>옳은 matching과 epipolar constraint로 두 카메라의 relative pose를 구한다. translation의 길이는 구할 수 없다.</li>
                        <li>pose를 알면 matching마다 triangulation으로 공간 속의 점을 구한다.</li>
                        <li>pose와 점을 함께 최적화한다. 영상이 더 있으면 지금까지 구한 점에서 그 카메라의 pose를 구해 더한다.</li>
                    </ol>
                    <p>
                        어떤 방법을 쓰더라도 두 가지 한계가 있다. 카메라 한 대의 영상으로는 장면의 scale을 알 수 없다. 또한 점을 향한 두 광선이 평행에 가까우면 그 점의 깊이가
                        불확실하다. 예제에서는 시뮬레이터가 아는 정답으로 오차를 재며, <PageLink slug="feature_matching"/> 페이지를 제외하면 matching은 주어졌다고 가정한다.
                    </p>
                </>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="camera_model"/></strong>: the pinhole projection and its Jacobians, lens
                        distortion, the direct linear transformation, and calibration with a checkerboard.</li>
                    <li><strong><PageLink slug="feature_matching"/></strong>: detecting points that can be found again in
                        another image, describing them, and matching the descriptors.</li>
                    <li><strong><PageLink slug="ransac"/></strong>: fitting a model to data with outliers, and the number
                        of samples that this takes.</li>
                    <li><strong><PageLink slug="epipolar_geometry"/></strong>: the relative pose of two cameras from
                        matched points, and the cases in which it is not determined.</li>
                    <li><strong><PageLink slug="triangulation"/></strong>: the position of a point from two or more
                        images, the uncertainty of its depth, and the inverse depth.</li>
                    <li><strong><PageLink slug="perspective_n_point"/></strong>: the pose of a camera from points whose
                        positions are known.</li>
                    <li><strong><PageLink slug="bundle_adjustment"/></strong>: the joint estimate of all poses and points,
                        and the structure that makes it affordable.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="camera_model"/></strong>: pinhole projection과 그 Jacobian, lens distortion, direct
                        linear transformation, checkerboard를 쓰는 calibration.</li>
                    <li><strong><PageLink slug="feature_matching"/></strong>: 다른 영상에서도 다시 찾을 수 있는 점의 검출, descriptor, descriptor의
                        matching.</li>
                    <li><strong><PageLink slug="ransac"/></strong>: outlier가 섞인 데이터에 모델을 맞추는 방법과 여기에 필요한 표본의 수.</li>
                    <li><strong><PageLink slug="epipolar_geometry"/></strong>: matching한 점에서 구하는 두 카메라의 relative pose와, 이 pose가 정해지지
                        않는 경우.</li>
                    <li><strong><PageLink slug="triangulation"/></strong>: 두 장 이상의 영상에서 구하는 점의 위치, 깊이의 불확실성, inverse depth.</li>
                    <li><strong><PageLink slug="perspective_n_point"/></strong>: 위치를 아는 점에서 구하는 카메라의 pose.</li>
                    <li><strong><PageLink slug="bundle_adjustment"/></strong>: 모든 pose와 점을 함께 추정하는 방법과, 이를 빠르게 풀 수 있게 하는 구조.</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    R. Hartley, A. Zisserman,{" "}
                    <a href="https://doi.org/10.1017/CBO9780511811685" target="_blank" rel="noopener noreferrer"><em>Multiple
                    View Geometry in Computer Vision</em></a>, 2nd ed., Cambridge University Press, 2004 — textbook for
                    the whole section.
                </li>
            </ol>
        </>
    )
}

export default VisualGeometry
