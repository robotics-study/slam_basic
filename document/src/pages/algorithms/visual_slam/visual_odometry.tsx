import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import VisualDemo from "../../../components/panels/visual_slam/VisualDemo";
import pyImpl from "../../../../../python/slam/visual_slam/visual_odometry.py?raw";
import pyFront from "../../../../../python/slam/visual_slam/front_end.py?raw";
import pyMap from "../../../../../python/slam/visual_slam/feature_map.py?raw";
import cppHeader from "../../../../../cpp/include/slam/visual_slam/visual_odometry.hpp?raw";
import cppImpl from "../../../../../cpp/src/visual_slam/visual_odometry.cpp?raw";
import cppFront from "../../../../../cpp/src/visual_slam/front_end.cpp?raw";
import cppMap from "../../../../../cpp/src/visual_slam/feature_map.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `for each frame k with features F:
    # 1 start of the map
    if there is no map:
        stereo:    keyframe 0 = F;  points from the disparities
        monocular: wait until the median parallax to the first frame is 3 degrees;
                   essential matrix, triangulation, bundle adjustment
        continue

    # 2 pose of the frame
    P = points seen from the latest W keyframes
    M = matches between the descriptors of F and P
    T_k = RANSAC(P3P, M);  refine T_k on the inliers with the Huber loss

    # 3 lost frame
    if fewer than 8 inliers:
        T_k = T_(k-1) (T_(k-2)^-1 T_(k-1))

    # 4 keyframe
    if inliers < 0.9 * (points of the last keyframe):
        insert F as a keyframe
        new points from the disparities and from pairs of keyframes

        # 5 local bundle adjustment
        adjust the latest W keyframes and their points, older keyframes fixed
        drop observations with a large error

    # 6 output
    store T_k relative to the last keyframe`

const VisualOdometryPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Visual odometry estimates the path of a camera from its images, one frame after another (Nistér, Naroditsky
                    &amp; Bergen, 2004). It takes the place of wheel odometry on robots that walk, fly or slip. This page
                    assembles the parts derived in the section Visual Geometry into a complete estimator: matching, the pose
                    against known points, keyframes, new points and local bundle adjustment. It then derives how the errors of
                    the heading and of the scale accumulate, and measures both on a simulated drive with a stereo camera and
                    with a single one.
                </p>}
                ko={<p>
                    visual odometry는 영상을 한 장씩 받아 카메라의 경로를 추정한다(Nistér, Naroditsky &amp; Bergen, 2004). 걷거나 날거나 바퀴가 미끄러지는 로봇에서 wheel odometry를 대신한다. 이 페이지에서는 Visual Geometry 섹션에서
                    유도한 matching, 아는 점으로 구하는 pose, keyframe, 새 점, local bundle adjustment를 하나의 추정기로 조립한다. 이어서 heading과 scale의 오차가 어떻게 쌓이는지 유도하고, 시뮬레이션 주행에서 stereo 카메라와
                    카메라 한 대의 오차를 측정한다.
                </p>}
            />

            <h2>{t("Motion from 3D-to-2D Matches", "3D-to-2D match로 구하는 움직임")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Given</strong> are a calibrated camera and frames with features. A feature is a pixel with a binary
                        descriptor, and in a stereo camera also the column in the right image. <strong>Sought</strong> is the pose{" "}
                        <InlineMath math="T_k"/> of the camera at every frame. The motion between two frames can be computed from
                        three kinds of matches:
                    </p>
                    <table>
                        <thead><tr><th>Matches</th><th>Method</th><th>Property</th></tr></thead>
                        <tbody>
                            <tr><td>2D to 2D</td><td><PageLink slug="epipolar_geometry"/></td><td>no points needed, translation without length</td></tr>
                            <tr><td>3D to 3D</td><td>alignment of two point sets</td><td>closed form, suffers from the depth error of both sets</td></tr>
                            <tr><td>3D to 2D</td><td><PageLink slug="perspective_n_point"/></td><td>minimizes the error in the image</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The depth of a triangulated point is much less certain than its direction. For a stereo camera with focal
                        length <InlineMath math="f"/> and baseline <InlineMath math="b"/>, the depth follows from the disparity,
                        and its error grows with the square of the depth:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어진 것</strong>은 calibration된 카메라와, feature가 들어 있는 frame이다. feature는 binary descriptor가 붙은 픽셀이고, stereo 카메라에서는 오른쪽 영상에서의 열도 함께 있다.{" "}
                        <strong>구하는 것</strong>은 frame마다의 카메라 pose <InlineMath math="T_k"/>다. 두 frame 사이의 움직임은 세 종류의 match로 구할 수 있다.
                    </p>
                    <table>
                        <thead><tr><th>match</th><th>방법</th><th>성질</th></tr></thead>
                        <tbody>
                            <tr><td>2D-to-2D</td><td><PageLink slug="epipolar_geometry"/></td><td>점이 없어도 되지만 translation의 길이를 모른다</td></tr>
                            <tr><td>3D-to-3D</td><td>두 점 집합의 정렬</td><td>closed form이지만 양쪽 점의 깊이 오차를 모두 받는다</td></tr>
                            <tr><td>3D-to-2D</td><td><PageLink slug="perspective_n_point"/></td><td>영상에서의 오차를 최소화한다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        triangulation으로 얻은 점은 방향보다 깊이가 훨씬 부정확하다. focal length가 <InlineMath math="f"/>, baseline이 <InlineMath math="b"/>인 stereo 카메라에서는 disparity로 깊이를 구하며, 오차가
                        깊이의 제곱에 비례해 커진다.
                    </p>
                </>}
            />
            <BlockMath math="z = \frac{f b}{d}, \qquad \sigma_z \approx \left\lvert \frac{\partial z}{\partial d} \right\rvert \sigma_d = \frac{z^2}{f b}\,\sigma_d"/>
            <Terms items={[
                ["z,\\ \\sigma_z", t("new term: depth of the point in the camera frame and its standard deviation", "새로 추가된 항. 카메라 좌표에서 점의 깊이와 그 표준편차")],
                ["d,\\ \\sigma_d", t("new term: disparity, the difference of the columns in the left and the right image, and its standard deviation", "새로 추가된 항. 왼쪽과 오른쪽 영상에서의 열의 차이인 disparity와 그 표준편차")],
                ["f,\\ b", t("new term: focal length in pixels and distance between the two cameras", "새로 추가된 항. 픽셀 단위의 focal length와 두 카메라 사이의 거리")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> The simulated camera has <InlineMath math="f = 420"/> px and{" "}
                        <InlineMath math="b = 0.12"/> m, so <InlineMath math="fb = 50.4"/> px m. A point at 3 m has the disparity
                        16.8 px. An error of 1 px in each column gives <InlineMath math="\sigma_d = \sqrt 2"/> px and{" "}
                        <InlineMath math="\sigma_z = 9 \cdot 1.41 / 50.4 = 0.25"/> m. The same pixel error moves the point sideways by
                        only <InlineMath math="3/420 = 0.007"/> m. Points with a disparity below 5 px, which are farther than 10 m,
                        are not created.
                    </p>
                    <p>
                        The third kind of match avoids this problem, since a wrong depth of an old point hardly changes its pixel
                        when the camera moves a little. The estimator therefore matches the descriptors of a new frame to the
                        points of the map (<PageLink slug="feature_matching"/>), removes wrong matches with P3P inside{" "}
                        <PageLink slug="ransac"/>, and minimizes the reprojection error of the inliers:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예.</strong> 시뮬레이션의 카메라는 <InlineMath math="f = 420"/> px, <InlineMath math="b = 0.12"/> m이므로 <InlineMath math="fb = 50.4"/> px m다. 3 m 떨어진 점의 disparity는 16.8 px이다.
                        두 열에 각각 1 px의 오차가 있으면 <InlineMath math="\sigma_d = \sqrt 2"/> px이고 <InlineMath math="\sigma_z = 9 \cdot 1.41 / 50.4 = 0.25"/> m다. 같은 픽셀 오차가 점을 옆으로 옮기는 거리는{" "}
                        <InlineMath math="3/420 = 0.007"/> m에 그친다. disparity가 5 px보다 작은 점, 곧 10 m보다 먼 점은 만들지 않는다.
                    </p>
                    <p>
                        3D-to-2D match는 이 문제를 피한다. 카메라가 조금 움직일 때는 앞서 만든 점의 깊이가 틀려도 픽셀이 거의 바뀌지 않기 때문이다. 그래서 추정기는 새 frame의 descriptor를 지도의 점과
                        짝짓고(<PageLink slug="feature_matching"/>), 틀린 match를 P3P를 넣은 <PageLink slug="ransac"/>으로 제거한 다음, inlier의 reprojection error를 최소화한다.
                    </p>
                </>}
            />
            <BlockMath math="T_k = \arg\min_{T \in SE(3)} \sum_{j \in \mathcal I_k} \rho\Bigl( \bigl\lVert z_{kj} - \pi\bigl(T^{-1} X_j\bigr) \bigr\rVert^2 \Bigr)"/>
            <Terms items={[
                ["T_k", t("new term: pose of the camera at frame k in the world frame", "새로 추가된 항. frame k에서 world 좌표로 나타낸 카메라의 pose")],
                ["X_j", t("new term: map point j in the world frame, kept fixed here", "새로 추가된 항. 지도 점 j의 world 좌표. 여기서는 고정한다")],
                ["z_{kj}", t("new term: pixel of the feature matched to point j, with the column in the right image if there is one", "새로 추가된 항. 점 j와 짝지은 feature의 픽셀. 오른쪽 영상의 열이 있으면 함께 쓴다")],
                ["\\pi", t("new term: projection of a point in the camera frame to the image", "새로 추가된 항. 카메라 좌표의 점을 영상으로 옮기는 projection")],
                ["\\mathcal I_k", t("new term: matches whose reprojection error is below 5 px", "새로 추가된 항. reprojection error가 5 px보다 작은 match")],
                ["\\rho", t("new term: Huber loss with a width of 2 px", "새로 추가된 항. 폭이 2 px인 Huber loss")],
            ]}/>
            <T
                en={<p>
                    The set <InlineMath math="\mathcal I_k"/> is determined again after each solution until it no longer changes. If
                    fewer than 8 matches agree, the frame is lost, and the pose continues with the last motion.
                </p>}
                ko={<p>
                    집합 <InlineMath math="\mathcal I_k"/>는 풀 때마다 다시 정하고, 더 바뀌지 않으면 멈춘다. 맞는 match가 8개보다 적으면 그 frame에서는 tracking을 잃은 것으로 보고, 직전의 움직임을 이어서 pose를 예측한다.
                </p>}
            />

            <h2>{t("Keyframes", "Keyframe")}</h2>
            <T
                en={<>
                    <p>
                        New points require parallax, and consecutive frames have little of it. If every frame were added to the map,
                        the points would be triangulated from almost parallel rays (<PageLink slug="triangulation"/>), and the
                        adjustment would be repeated for nearly the same images. Only selected frames, the{" "}
                        <strong>keyframes</strong>, extend the map. The other frames are located against it and add nothing.
                    </p>
                    <p>
                        A frame becomes a keyframe when it still sees fewer than 90 % of the points that the last keyframe sees. This
                        ratio is the one of ORB-SLAM (Mur-Artal et al., 2015). It adapts to the motion: many keyframes in a turn,
                        few while the view stays the same. A keyframe adds points in two ways. A stereo feature without a
                        point gets one from its disparity. Features that match between two keyframes give one by triangulation
                        if the rays form an angle of at least 1.5° and both reprojection errors are below 5 px.
                    </p>
                    <p>
                        The right ratio depends on the overlap of the views. In the simulation a frame shows 47 features on average,
                        and the robot turns by several degrees between frames. The table lists medians over 40 seeds with the
                        stereo camera. The error is the ATE after alignment, defined below:
                    </p>
                    <table>
                        <thead><tr><th>Ratio</th><th>Keyframes</th><th>Aligned ATE</th><th>Error per 1 m</th></tr></thead>
                        <tbody>
                            <tr><td>0.9</td><td>42</td><td>2.3 cm</td><td>2.1 cm, 0.28°</td></tr>
                            <tr><td>0.7</td><td>25</td><td>4.5 cm</td><td>3.6 cm, 0.52°</td></tr>
                            <tr><td>0.5</td><td>17.5</td><td>7.0 cm</td><td>6.3 cm, 0.90°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        With 0.5, tracking was lost for one or two frames in nine of the 40 runs, with 0.7 in one run. In a camera stream with 30 frames per second and a
                        thousand features, the share of frames that become keyframes is much smaller.
                    </p>
                </>}
                ko={<>
                    <p>
                        새 점을 만들려면 parallax가 필요한데, 이웃한 frame 사이에는 parallax가 작다. 모든 frame을 지도에 넣으면 거의 평행한 광선으로 점을 구하게 되고(<PageLink slug="triangulation"/>), 거의 같은 영상으로 adjustment를 되풀이하게
                        된다. 그래서 골라낸 frame인 <strong>keyframe</strong>만 지도를 넓힌다. 나머지 frame은 지도로 자기 pose만 구하고 지도에는 아무것도 더하지 않는다.
                    </p>
                    <p>
                        마지막 keyframe에 보이는 점 가운데 90%보다 적게 보이면 그 frame을 keyframe으로 삼는다. 이 비율은 ORB-SLAM의 값이다(Mur-Artal et al., 2015). 이 기준은 움직임에 맞추어 달라져서, 회전할 때는 keyframe이 많아지고 보이는
                        장면이 그대로면 적어진다. keyframe은 두 가지 방법으로 점을 더한다. 점이 없는 stereo feature는 disparity로 점을 만든다. 두 keyframe에서 서로 짝지은 feature는 광선의 각이 1.5° 이상이고 두 reprojection error가 모두 5 px보다
                        작으면 triangulation으로 점을 만든다.
                    </p>
                    <p>
                        알맞은 비율은 영상이 겹치는 정도에 따라 다르다. 시뮬레이션에서는 frame에 feature가 평균 47개 보이고 frame 사이에 로봇이 몇 도씩 회전한다. 표는 stereo 카메라로 seed 40개를 실행한 중앙값이다. 오차는 뒤에서 정의하는,
                        정렬한 뒤의 ATE다.
                    </p>
                    <table>
                        <thead><tr><th>비율</th><th>keyframe</th><th>정렬한 ATE</th><th>1 m당 오차</th></tr></thead>
                        <tbody>
                            <tr><td>0.9</td><td>42</td><td>2.3 cm</td><td>2.1 cm, 0.28°</td></tr>
                            <tr><td>0.7</td><td>25</td><td>4.5 cm</td><td>3.6 cm, 0.52°</td></tr>
                            <tr><td>0.5</td><td>17.5</td><td>7.0 cm</td><td>6.3 cm, 0.90°</td></tr>
                        </tbody>
                    </table>
                    <p>
                        0.5에서는 40번 가운데 아홉 번, 0.7에서는 한 번, frame 한두 개 동안 tracking을 잃었다. 초당 30장을 찍고 feature가 천 개쯤 되는 실제 카메라에서는 keyframe이 되는 frame의 비율이 훨씬 작다.
                    </p>
                </>}
            />

            <h2>{t("The Start of the Map", "지도의 시작")}</h2>
            <T
                en={<>
                    <p>
                        A stereo camera builds its first points from one frame. A single camera needs two frames with sufficient
                        parallax. The estimator matches each new frame to the first one, computes the relative pose from the
                        essential matrix, and triangulates the matches. As soon as the median angle between the rays reaches
                        3°, the frames received so far become the first keyframes, and a bundle adjustment refines them together.
                    </p>
                    <p>
                        The essential matrix gives the translation only up to its length, and later images do not add this information.
                        Let all camera centers and points be multiplied by the same factor <InlineMath math="s > 0"/>. The pixel of
                        every point stays the same:
                    </p>
                </>}
                ko={<>
                    <p>
                        stereo 카메라는 frame 하나로 첫 점들을 만든다. 카메라가 한 대면 parallax가 충분한 두 frame이 필요하다. 추정기는 새 frame을 첫 frame과 짝짓고, essential matrix로 relative pose를 구해 match를 triangulation한다. 광선 사이
                        각의 중앙값이 3°에 이르면 그때까지 받은 frame을 첫 keyframe들로 삼고 bundle adjustment로 함께 다듬는다.
                    </p>
                    <p>
                        essential matrix로는 translation의 길이를 알 수 없고, 영상이 더 들어와도 이 길이는 정해지지 않는다. 모든 카메라 중심과 점에 같은 수 <InlineMath math="s > 0"/>를 곱해 보면 모든 점의 픽셀이 그대로다.
                    </p>
                </>}
            />
            <BlockMath math="\pi\bigl( R^\top (s X - s c) \bigr) = \pi\bigl( s\,R^\top (X - c) \bigr) = \pi\bigl( R^\top (X - c) \bigr)"/>
            <Terms items={[
                ["R,\\ c", t("new term: rotation and center of the camera in the world frame", "새로 추가된 항. world 좌표에서 카메라의 회전과 중심")],
                ["X", t("new term: a map point in the world frame", "새로 추가된 항. 지도 점의 world 좌표")],
                ["s", t("new term: common factor of all distances", "새로 추가된 항. 모든 거리에 공통으로 곱한 수")],
                ["\\pi", t("projection, which divides by the depth and therefore cancels a factor", "projection. 깊이로 나누므로 공통 인자가 사라진다")],
            ]}/>
            <T
                en={<p>
                    For a stereo pair the baseline <InlineMath math="b"/> does not change with <InlineMath math="s"/>, so the disparity
                    becomes <InlineMath math="fb/(sz)"/> and determines the scale. For a single camera one distance has to come from
                    elsewhere. Here the wheel odometry between the first and the last of the initial frames supplies it. Its
                    relative error remains in the scale of the entire map. <PageLink slug="bundle_adjustment"/> derives all
                    seven freedoms that the images leave open.
                </p>}
                ko={<p>
                    stereo 카메라의 baseline <InlineMath math="b"/>는 <InlineMath math="s"/>에 따라 바뀌지 않는다. 그래서 disparity가 <InlineMath math="fb/(sz)"/>로 달라져 scale이 정해진다. 카메라가 한 대면 거리 하나를 다른 곳에서
                    얻어야 한다. 여기서는 처음과 마지막 초기 frame 사이의 wheel odometry를 쓴다. 그 상대 오차는 지도 전체의 scale에 남는다. 영상으로 정해지지 않는 일곱 자유도는 <PageLink slug="bundle_adjustment"/>에서 모두
                    유도한다.
                </p>}
            />

            <h2>{t("Local Bundle Adjustment", "Local bundle adjustment")}</h2>
            <T
                en={<p>
                    The pose of a frame uses the points as if they were exact, and the points were computed from poses. After every
                    new keyframe a bundle adjustment removes this contradiction for the latest part of the map:
                </p>}
                ko={<p>
                    frame의 pose를 구할 때는 점이 정확하다고 보았는데, 그 점은 다시 pose로 구한 것이다. 새 keyframe을 넣을 때마다 지도의 최근 부분에서 bundle adjustment로 둘을 함께 맞춘다.
                </p>}
            />
            <BlockMath math="\min_{\{T_i\}_{i \in \mathcal W},\ \{X_j\}_{j \in \mathcal P}} \ \sum_{j \in \mathcal P}\ \sum_{i \in \mathcal V_j} \rho\Bigl( \bigl\lVert z_{ij} - \pi\bigl(T_i^{-1} X_j\bigr) \bigr\rVert^2 \Bigr)"/>
            <Terms items={[
                ["\\mathcal W", t("new term: the latest W keyframes, whose poses are variables", "새로 추가된 항. 최근 W개의 keyframe. pose가 변수다")],
                ["\\mathcal P", t("new term: points seen from at least one keyframe of the window", "새로 추가된 항. window의 keyframe 가운데 하나라도 보는 점")],
                ["\\mathcal V_j", t("new term: all keyframes that see point j. The poses of those outside the window stay fixed", "새로 추가된 항. 점 j를 보는 모든 keyframe. window 밖의 keyframe은 pose를 고정한다")],
                ["T_i,\\ X_j,\\ z_{ij}", t("pose of keyframe i, position of point j, and the pixel of the point in the keyframe", "keyframe i의 pose, 점 j의 위치, keyframe에서 점이 맺힌 픽셀")],
                ["\\rho,\\ \\pi", t("Huber loss and projection", "Huber loss와 projection")],
            ]}/>
            <T
                en={<>
                    <p>
                        The fixed keyframes join the window to the older map and hold its position and scale. The points are
                        eliminated with the Schur complement, so the system to be solved has{" "}
                        <InlineMath math="6W"/> unknowns. At the beginning the window covers the whole map and only the first keyframe is
                        fixed. For a single camera the scale is then open, so the result is scaled back to the distance with which
                        the map was started. Afterward observations with an error above 5 px are removed.
                    </p>
                    <table>
                        <thead><tr><th>Window W</th><th>Aligned ATE, stereo</th><th>Aligned ATE, monocular</th><th>Time, stereo</th></tr></thead>
                        <tbody>
                            <tr><td>2</td><td>2.8 cm</td><td>18.2 cm</td><td>0.31 s</td></tr>
                            <tr><td>3</td><td>2.7 cm</td><td>10.6 cm</td><td>0.37 s</td></tr>
                            <tr><td>5</td><td>2.3 cm</td><td>8.8 cm</td><td>0.52 s</td></tr>
                            <tr><td>10</td><td>2.4 cm</td><td>7.0 cm</td><td>0.82 s</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The table shows medians over 40 seeds. The time is that of the TypeScript version for all 54 frames. In a
                        turn a point is visible in few keyframes, so a window above five brings nothing for the stereo camera. The
                        single camera profits longer, because it determines depth only from several views.
                    </p>
                </>}
                ko={<>
                    <p>
                        고정한 keyframe은 window를 앞의 지도에 이어 주고 위치와 scale을 붙잡아 둔다. 점은 Schur complement로 소거하므로 풀어야 할 system의 미지수는 <InlineMath math="6W"/>개다. 처음에는 window가 지도 전체를 덮어 첫 keyframe만 고정된다. 이때 카메라가 한 대면 scale이 정해지지 않으므로, 결과를 지도를 시작할 때의 거리에 맞추어 되돌린다. 다 풀고 나면 오차가 5 px보다 큰 관측을
                        제거한다.
                    </p>
                    <table>
                        <thead><tr><th>window W</th><th>정렬한 ATE, stereo</th><th>정렬한 ATE, monocular</th><th>시간, stereo</th></tr></thead>
                        <tbody>
                            <tr><td>2</td><td>2.8 cm</td><td>18.2 cm</td><td>0.31 s</td></tr>
                            <tr><td>3</td><td>2.7 cm</td><td>10.6 cm</td><td>0.37 s</td></tr>
                            <tr><td>5</td><td>2.3 cm</td><td>8.8 cm</td><td>0.52 s</td></tr>
                            <tr><td>10</td><td>2.4 cm</td><td>7.0 cm</td><td>0.82 s</td></tr>
                        </tbody>
                    </table>
                    <p>
                        표는 seed 40개의 중앙값이고, 시간은 TypeScript 구현으로 frame 54개를 모두 처리한 시간이다. 회전할 때는 한 점이 keyframe 몇 개에만 보이므로 stereo에서는 window를 5보다 키워도 나아지지 않는다. 카메라 한 대는 여러
                        시점에서 보아야 깊이를 알 수 있어 window를 키운 효과가 더 이어진다.
                    </p>
                </>}
            />

            <h2>{t("Drift of the Heading and of the Scale", "Heading과 scale의 drift")}</h2>
            <T
                en={<p>
                    The latest points come from the latest poses. An error in a keyframe is therefore passed on to all later ones, as in
                    dead reckoning (<PageLink slug="slam_problem"/>). A single camera has one more quantity that drifts. The length of
                    a new translation is measured relative to the known points, with a small relative error, and all points
                    created afterward inherit it. Consider a straight path of <InlineMath math="N"/> steps, in which every step
                    adds an error to the heading and to the logarithm of the scale:
                </p>}
                ko={<p>
                    최근의 점은 최근의 pose에서 나온다. 그래서 dead reckoning처럼 한 keyframe의 오차가 뒤의 모든 keyframe으로 이어진다(<PageLink slug="slam_problem"/>). 카메라가 한 대면 scale에도 drift가 생긴다. 새 translation의
                    길이는 이미 아는 점을 기준으로 재므로 작은 상대 오차가 있고, 그 뒤에 만드는 점은 모두 이 오차를 물려받는다. <InlineMath math="N"/>개의 스텝으로 된 곧은 경로에서 스텝마다 heading과 scale의 log에 오차가 더해진다고 하자.
                </p>}
            />
            <BlockMath math="\theta_k = \sum_{i=1}^{k} \varepsilon_i, \qquad \ln s_k = \sum_{i=1}^{k} \eta_i, \qquad p_N = \ell \sum_{k=1}^{N} s_k \begin{bmatrix} \cos\theta_k \\ \sin\theta_k \end{bmatrix}"/>
            <Terms items={[
                ["\\theta_k,\\ \\varepsilon_i", <T en={<>new term: error of the heading in step k and the part added in step i, with standard deviation <InlineMath math="\sigma_\theta"/></>} ko={<>새로 추가된 항. 스텝 k에서 heading의 오차와, 스텝 i에서 더해진 양. 표준편차는 <InlineMath math="\sigma_\theta"/>다</>}/>],
                ["s_k,\\ \\eta_i", <T en={<>new term: ratio of the estimated to the true length in step k and the part added to its logarithm in step i, with standard deviation <InlineMath math="\sigma_s"/></>} ko={<>새로 추가된 항. 스텝 k에서 실제 길이에 대한 추정 길이의 비와, 스텝 i에서 그 log에 더해진 양. 표준편차는 <InlineMath math="\sigma_s"/>다</>}/>],
                ["\\ell,\\ N", t("new term: true length of a step and number of steps", "새로 추가된 항. 스텝의 실제 길이와 스텝의 수")],
                ["p_N", t("new term: estimated position after N steps. The true position is (Nℓ, 0)", "새로 추가된 항. N 스텝 뒤의 추정 위치. 실제 위치는 (Nℓ, 0)이다")],
            ]}/>
            <T
                en={<p>
                    <strong>Theorem 1.</strong> If all <InlineMath math="\varepsilon_i"/> and <InlineMath math="\eta_i"/> are independent
                    with mean zero, then to first order the heading errors move the end sideways and the scale errors move
                    it along the path, with
                </p>}
                ko={<p>
                    <strong>정리 1.</strong> 모든 <InlineMath math="\varepsilon_i"/>와 <InlineMath math="\eta_i"/>가 서로 독립이고 평균이 0이면, 1차 근사에서 heading의 오차는 끝점을 옆으로, scale의 오차는 경로 방향으로 옮긴다. 표준편차는
                    다음과 같다.
                </p>}
            />
            <BlockMath math="\sigma_\perp = \ell\,\sigma_\theta\,g(N), \qquad \sigma_\parallel = \ell\,\sigma_s\,g(N), \qquad g(N) = \sqrt{\frac{N(N+1)(2N+1)}{6}} \approx \frac{N^{3/2}}{\sqrt 3}"/>
            <Terms items={[
                ["\\sigma_\\perp,\\ \\sigma_\\parallel", t("new term: standard deviations of the end position across and along the path", "새로 추가된 항. 끝점 위치의 표준편차. 각각 경로에 수직인 방향과 경로 방향이다")],
                ["\\sigma_\\theta,\\ \\sigma_s", t("new term: standard deviations of one heading error in radians and of one relative scale error", "새로 추가된 항. 스텝 하나에서 생기는 heading 오차(라디안)와 scale의 상대 오차의 표준편차")],
                ["g(N)", t("new term: growth with the number of steps", "새로 추가된 항. 스텝 수에 따른 증가")],
                ["\\ell", t("length of a step", "스텝의 길이")],
            ]}/>
            <Proof title={t("Proof of Theorem 1", "정리 1의 증명")}>
                <T
                    en={<p>For small errors <InlineMath math="s_k \approx 1 + \sum_{i \le k} \eta_i"/>,{" "}
                        <InlineMath math="\cos\theta_k \approx 1"/> and <InlineMath math="\sin\theta_k \approx \theta_k"/>. Without the
                        products of two errors,</p>}
                    ko={<p>오차가 작으면 <InlineMath math="s_k \approx 1 + \sum_{i \le k} \eta_i"/>, <InlineMath math="\cos\theta_k \approx 1"/>,{" "}
                        <InlineMath math="\sin\theta_k \approx \theta_k"/>다. 두 오차의 곱을 버리면 다음과 같다.</p>}
                />
                <BlockMath math="p_N - \begin{bmatrix} N\ell \\ 0 \end{bmatrix} \approx \ell \sum_{k=1}^{N} \sum_{i=1}^{k} \begin{bmatrix} \eta_i \\ \varepsilon_i \end{bmatrix} = \ell \sum_{i=1}^{N} (N - i + 1) \begin{bmatrix} \eta_i \\ \varepsilon_i \end{bmatrix}"/>
                <Terms items={[
                    ["p_N,\\ N\\ell", t("estimated end and true distance", "추정한 끝점과 실제 거리")],
                    ["\\eta_i,\\ \\varepsilon_i", t("errors added in step i to the logarithm of the scale and to the heading", "스텝 i에서 scale의 log와 heading에 더해진 오차")],
                    ["N - i + 1", t("new term: number of steps that contain the error of step i", "새로 추가된 항. 스텝 i의 오차를 포함하는 스텝의 수")],
                ]}/>
                <T
                    en={<p>The terms are independent, so the variances add. With <InlineMath math="m = N - i + 1"/>,</p>}
                    ko={<p>항들이 독립이므로 분산을 더한다. <InlineMath math="m = N - i + 1"/>로 놓으면 다음과 같다.</p>}
                />
                <BlockMath math="\sigma_\perp^2 = \ell^2 \sigma_\theta^2 \sum_{m=1}^{N} m^2 = \ell^2 \sigma_\theta^2\, \frac{N(N+1)(2N+1)}{6}"/>
                <Terms items={[
                    ["\\sigma_\\perp^2", <T en={<>variance across the path. The variance along the path has <InlineMath math="\sigma_s"/> in place of <InlineMath math="\sigma_\theta"/></>} ko={<>경로에 수직인 방향의 분산. 경로 방향의 분산은 <InlineMath math="\sigma_\theta"/> 자리에 <InlineMath math="\sigma_s"/>를 넣은 것이다</>}/>],
                    ["\\ell,\\ \\sigma_\\theta", t("length of a step and standard deviation of one heading error", "스텝의 길이와 heading 오차 하나의 표준편차")],
                    ["m", t("new term: weight of an error, from N for the first step to 1 for the last", "새로 추가된 항. 오차의 가중치. 첫 스텝이 N, 마지막 스텝이 1이다")],
                ]}/>
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> For <InlineMath math="N = 50"/> steps of 0.25 m,{" "}
                        <InlineMath math="g = 207"/>. A heading error of 0.3° per step gives{" "}
                        <InlineMath math="\sigma_\perp = 0.27"/> m after 12.5 m. A scale error of 1 % per step gives{" "}
                        <InlineMath math="\sigma_\parallel = 0.52"/> m. A simulation of 40000 paths with the exact expressions gave
                        0.270 m and 0.517 m.
                    </p>
                    <p>
                        The error grows with <InlineMath math="N^{3/2}"/>, faster than the distance. Early errors count most, since they turn or
                        stretch everything that follows. A stereo camera has only the heading part. No choice of the
                        window removes the drift. That requires a measurement that joins the present to the past, a loop closure
                        (<PageLink slug="orb_slam"/>).
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예.</strong> 0.25 m 스텝이 <InlineMath math="N = 50"/>개면 <InlineMath math="g = 207"/>이다. 스텝마다 heading에 0.3°의 오차가 있으면 12.5 m 뒤에 <InlineMath math="\sigma_\perp = 0.27"/> m가 된다. scale에
                        1%의 오차가 있으면 <InlineMath math="\sigma_\parallel = 0.52"/> m다. 근사하지 않은 식으로 경로 40000개를 시뮬레이션한 값은 0.270 m와 0.517 m였다.
                    </p>
                    <p>
                        오차는 <InlineMath math="N^{3/2}"/>으로, 거리보다 빠르게 커진다. 앞에서 생긴 오차일수록 뒤의 경로를 모두 돌리거나 늘이므로 영향이 크다. stereo 카메라에는 heading의 drift만 있다. window를 어떻게 정해도 drift는
                        없어지지 않는다. 없애려면 현재와 과거를 잇는 측정, 곧 loop closure가 필요하다(<PageLink slug="orb_slam"/>).
                    </p>
                </>}
            />

            <h2>{t("Measured Drift", "측정한 drift")}</h2>
            <T
                en={<>
                    <p>
                        In the simulation the robot drives 13.2 m around a block in a room, a little more than one lap, and takes 54
                        frames. The pixels have a noise of 1 px, 5 % of the features are at a wrong pixel, and about four
                        features per frame belong to no point. Two metrics of <PageLink slug="trajectory_evaluation"/> describe the
                        result. The <strong>ATE</strong> is the RMS distance between the estimated and the true positions. The{" "}
                        <strong>RPE</strong> compares the motion over sections of 1 m. The aligned ATE is computed after the best
                        similarity transform, which removes a wrong heading at the start and a wrong scale. The table contains the
                        median over 40 seeds, with the smallest and the largest value in parentheses:
                    </p>
                    <table>
                        <thead><tr><th></th><th>ATE (cm)</th><th>Aligned ATE (cm)</th><th>RPE over 1 m</th><th>Runs with lost frames</th></tr></thead>
                        <tbody>
                            <tr><td>wheel odometry</td><td>25.9 (13.3–58.0)</td><td></td><td>5.8 cm, 2.38°</td><td></td></tr>
                            <tr><td>stereo</td><td>4.3 (1.7–12.6)</td><td>2.3 (1.4–5.1)</td><td>2.1 cm, 0.28°</td><td>0 of 40</td></tr>
                            <tr><td>monocular</td><td>32.6 (8.2–120.0)</td><td>8.8 (2.8–23.2)</td><td>11.3 cm, 0.61°</td><td>3 of 40</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The stereo camera drifts about eight times less in heading than the wheels. The path of the single camera has a
                        good shape and a wrong size: the true path is between 0.83 and 1.61 times as long as the estimated one.
                        This factor contains the error of the wheel odometry over the first few frames and the drift of the
                        scale after them. In two of the 40 runs the tracking was lost after 15 and 18 frames
                        and returned 33 and 36 frames later, when the robot was back at its start. In a third run it was lost for
                        one frame.
                    </p>
                </>}
                ko={<>
                    <p>
                        시뮬레이션에서 로봇은 방 가운데의 기둥 둘레를 한 바퀴 조금 넘게, 13.2 m를 달리며 frame 54개를 찍는다. 픽셀의 noise는 1 px이고, feature의 5%는 엉뚱한 픽셀에 있으며, frame마다 네 개쯤은 어떤 점에도 속하지 않는다. 결과는{" "}
                        <PageLink slug="trajectory_evaluation"/>의 두 지표로 나타낸다. <strong>ATE</strong>는 추정한 위치와 실제 위치 사이 거리의 RMS다. <strong>RPE</strong>는 1 m 구간마다 움직임을 비교한다. 정렬한 ATE는 가장 잘 맞는
                        similarity transform을 적용한 뒤의 값이어서, 처음의 heading 오차와 scale 오차가 빠진다. 표는 seed 40개의 중앙값이고 괄호 안은 최솟값과 최댓값이다.
                    </p>
                    <table>
                        <thead><tr><th></th><th>ATE (cm)</th><th>정렬한 ATE (cm)</th><th>1 m 구간의 RPE</th><th>tracking을 잃은 실행</th></tr></thead>
                        <tbody>
                            <tr><td>wheel odometry</td><td>25.9 (13.3–58.0)</td><td></td><td>5.8 cm, 2.38°</td><td></td></tr>
                            <tr><td>stereo</td><td>4.3 (1.7–12.6)</td><td>2.3 (1.4–5.1)</td><td>2.1 cm, 0.28°</td><td>40번 중 0번</td></tr>
                            <tr><td>monocular</td><td>32.6 (8.2–120.0)</td><td>8.8 (2.8–23.2)</td><td>11.3 cm, 0.61°</td><td>40번 중 3번</td></tr>
                        </tbody>
                    </table>
                    <p>
                        stereo 카메라의 heading drift는 바퀴의 약 8분의 1이다. 카메라 한 대로 구한 경로는 모양이 맞지만 크기가 틀리다. 실제 경로의 길이는 추정한 경로의 0.83배에서 1.61배 사이다. 이 배율에는 처음 몇 frame 동안의 wheel odometry 오차와 그
                        뒤에 생긴 scale의 drift가 함께 들어 있다. 40번 가운데 두 번은 15 frame과 18 frame 뒤에 tracking을 잃었다가, 33 frame과 36 frame이 지나 로봇이 출발한 곳에 돌아왔을 때 되찾았다. 다른 한 번은 frame 하나 동안만 잃었다.
                    </p>
                </>}
            />

            <h2>{t("Differences from Published Systems", "발표된 시스템과의 차이")}</h2>
            <T
                en={<>
                    <p>The estimator follows the common structure of feature-based systems. The following parts are left out or replaced:</p>
                    <ul>
                        <li><strong>Images.</strong> The simulator supplies pixels, descriptors and the column in the right image. Detection,
                            description, image pyramids and the search along the rows of a stereo pair do not take place. Blur,
                            changes of light and scenes without texture therefore have no effect here.</li>
                        <li><strong>Number of features.</strong> There are about 47 features per frame instead of several hundred or more. The thresholds
                            for inliers are lower for this reason.</li>
                        <li><strong>Start with one camera.</strong> Only the essential matrix is computed. Systems for general scenes also
                            estimate a homography, which describes planar scenes, and choose between the two. The known length
                            from the wheel odometry is an addition.</li>
                        <li><strong>Frame rate.</strong> The frames are 0.25 m apart. A real camera at 30 Hz sees much smaller motions and
                            can track features from frame to frame.</li>
                        <li><strong>Marginalization.</strong> Older keyframes stay fixed. Sliding-window systems replace them by a prior
                            (<PageLink slug="sliding_window"/>).</li>
                    </ul>
                    <p>The numbers on this page describe this version and cannot be compared with those of published systems.</p>
                </>}
                ko={<>
                    <p>이 추정기는 feature를 쓰는 시스템의 일반적인 구조를 따른다. 다음 부분은 빼거나 바꾸었다.</p>
                    <ul>
                        <li><strong>영상.</strong> 픽셀, descriptor, 오른쪽 영상의 열은 시뮬레이터가 준다. feature 검출과 descriptor 계산, image pyramid, stereo 영상의 행을 따라 짝을 찾는 과정이 없다. 따라서 영상의 흐림, 밝기 변화, 무늬 없는 장면의
                            영향도 나타나지 않는다.</li>
                        <li><strong>Feature의 수.</strong> frame마다 수백 개 이상이 아니라 약 47개다. 그래서 inlier 수의 threshold를 낮추었다.</li>
                        <li><strong>카메라 한 대의 시작.</strong> essential matrix만 계산한다. 일반적인 장면을 다루는 시스템은 평면인 장면을 나타내는 homography도 구해 둘 중 하나를 고른다. 첫 거리를 wheel odometry에서 얻는 것은 여기서 더한
                            것이다.</li>
                        <li><strong>Frame rate.</strong> frame 사이의 간격이 0.25 m다. 30 Hz의 실제 카메라에서는 움직임이 훨씬 작아 feature를 frame마다 따라갈 수 있다.</li>
                        <li><strong>Marginalization.</strong> 앞의 keyframe은 고정해 둔다. sliding-window 시스템은 이를 prior로 바꾼다(<PageLink slug="sliding_window"/>).</li>
                    </ul>
                    <p>이 페이지의 수치는 이 구현의 결과이며, 발표된 시스템의 수치와 비교할 수 없다.</p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost of a frame.</strong> For <InlineMath math="n"/> features and <InlineMath math="m"/> points in the
                        window, matching compares <InlineMath math="nm"/> pairs of descriptors. A RANSAC trial costs{" "}
                        <InlineMath math="O(n)"/>, and so does an iteration of the refinement.</li>
                    <li><strong>Cost of a keyframe.</strong> Local bundle adjustment costs{" "}
                        <InlineMath math="O(W^3 + W^2 m)"/> per iteration. It is independent of the length of the path. The map itself
                        grows with the distance.</li>
                    <li><strong>Measured time.</strong> The C++ program needs 0.32 s for the 54 frames, including the simulation, which is 6 ms per
                        frame on an Apple M1 Max.</li>
                    <li><strong>Failure cases.</strong> A pure rotation gives a single camera no parallax and no new points. Too few or
                        only distant points leave the translation uncertain. Moving objects that fill the image are
                        consistent among themselves and can win the RANSAC vote.</li>
                    <li><strong>Choice of the parameters.</strong> The threshold of 5 px has to cover the pixel noise and the error of the
                        points together. With 3 px the single camera lost
                        frames in seven of ten runs, with 5 px in one and with 8 px in none. A window
                        of three to ten keyframes is sufficient. The parallax for a new point is a compromise between certain
                        depth and the number of points.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Frame 하나의 비용.</strong> feature가 <InlineMath math="n"/>개, window의 점이 <InlineMath math="m"/>개면 matching에서 descriptor를 <InlineMath math="nm"/>번 비교한다. RANSAC의 시도 한 번과 refinement의 반복 한
                        번은 각각 <InlineMath math="O(n)"/>이다.</li>
                    <li><strong>Keyframe 하나의 비용.</strong> local bundle adjustment는 반복마다 <InlineMath math="O(W^3 + W^2 m)"/>이고 경로의 길이와 관계없다. 지도의 크기는 거리에 따라 늘어난다.</li>
                    <li><strong>측정한 시간.</strong> C++ 프로그램은 시뮬레이션까지 포함해 frame 54개를 0.32 s에 처리한다. Apple M1 Max에서 frame마다 6 ms다.</li>
                    <li><strong>실패하는 경우.</strong> 제자리에서 회전하기만 하면 카메라 한 대로는 parallax가 없어 새 점을 만들 수 없다. 점이 너무 적거나 먼 점뿐이면 translation이 부정확하다. 움직이는 물체가 화면을 채우면 그 위의 점들이 서로 일관되므로
                        RANSAC에서 이길 수 있다.</li>
                    <li><strong>파라미터 정하기.</strong> threshold 5 px은 픽셀 noise와 점 자체의 오차를 함께 허용해야 한다. 카메라 한 대로 실행한 열 번 가운데 tracking을 잃은 것은 3 px에서 일곱 번, 5 px에서 한 번이었고 8 px에서는 없었다. window는 keyframe 3개에서 10개면 충분하다. 새 점에 요구하는
                        parallax가 크면 깊이가 정확해지는 대신 점의 수가 줄어든다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is a list of keyframes and a list of points. A keyframe stores its pose, its features and the point of
                    each feature. A point stores its position, one descriptor and the keyframes that see it. Every frame stores
                    its pose relative to a keyframe.
                </p>}
                ko={<p>
                    상태는 keyframe의 목록과 점의 목록이다. keyframe에는 pose와 feature, 그리고 feature마다 대응하는 점을 저장한다. 점에는 위치, descriptor 하나, 그 점을 보는 keyframe들을 저장한다. frame은 모두 어떤 keyframe을 기준으로 한
                    pose를 저장한다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Start the map. The stereo camera needs one frame. The single camera keeps all waiting frames, since bundle
                        adjustment over several views determines the first points better than two views do.</li>
                    <li>Compute the pose from the matches with the points of the window. RANSAC needs no prediction, so it also works
                        after an unexpected motion.</li>
                    <li>Continue with the last motion if the frame is lost. The stereo camera inserts such a frame as a keyframe and
                        builds new points, so it recovers with the error of the prediction. The single camera
                        cannot extend a map that it does not see and waits.</li>
                    <li>Insert a keyframe before too few known points remain. A feature that resembles a known point and contradicts
                        its position creates no new point. Two points with the same descriptor would fail the ratio test
                        in every later frame.</li>
                    <li>Adjust the window and remove the observations that no longer fit.</li>
                    <li>Store the relative pose. When a later adjustment moves the keyframe, the frames attached to it move as
                        well.</li>
                </ol>}
                ko={<ol>
                    <li>지도를 시작한다. stereo 카메라는 frame 하나면 된다. 카메라 한 대는 기다리는 동안의 frame을 모두 남긴다. 두 시점보다 여러 시점으로 bundle adjustment를 할 때 첫 점들이 더 정확하기 때문이다.</li>
                    <li>window의 점과 지은 match로 pose를 구한다. RANSAC에는 예측이 필요 없으므로 예상하지 못한 움직임 뒤에도 동작한다.</li>
                    <li>tracking을 잃으면 직전의 움직임을 이어 간다. stereo 카메라는 그 frame도 keyframe으로 넣고 새 점을 만들어, 예측의 오차를 안은 채 다시 시작한다. 카메라 한 대는 보이지 않는 지도를 넓힐 수 없으므로 기다린다.</li>
                    <li>아는 점이 너무 적어지기 전에 keyframe을 넣는다. 아는 점과 닮았지만 위치가 맞지 않는 feature로는 새 점을 만들지 않는다. descriptor가 같은 점이 둘 있으면 뒤의 모든 frame에서 ratio test를 통과하지 못하기 때문이다.</li>
                    <li>window를 adjustment하고 맞지 않게 된 관측을 제거한다.</li>
                    <li>keyframe을 기준으로 한 pose를 저장한다. 뒤의 adjustment에서 keyframe이 움직이면 거기에 붙은 frame도 함께 움직인다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The robot moves along the true path. The estimated path of the camera is drawn with a small frustum at every
                    keyframe. The chart shows the position error over the distance, once for the estimate at the
                    time of the frame and once for the path corrected by the present map. Switch to the single camera and
                    align the path with the truth to separate the shape from the scale. Drag the scene to rotate it.
                </p>}
                ko={<p>
                    로봇은 실제 경로를 따라 움직인다. 추정한 카메라 경로에는 keyframe마다 작은 frustum을 그렸다. 그래프는 거리에 따른 위치 오차로, frame이 들어온 때의 추정과 지금의 지도로 고친 경로를 함께 보인다. monocular로 바꾸고 실제 경로에 맞추면 경로의
                    모양과 scale을 따로 볼 수 있다. 장면을 끌면 회전한다.
                </p>}
            />
            <VisualDemo algorithm="visual_odometry"/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The module visual_odometry chooses the window. The steps shared with <PageLink slug="orb_slam"/> are in front_end,
                    which handles a frame, and in feature_map, which holds the keyframes and points. The solvers for the
                    pose, the triangulation and the bundle adjustment come from the section Visual Geometry.
                </p>}
                ko={<p>
                    visual_odometry 모듈은 window를 정한다. <PageLink slug="orb_slam"/>과 함께 쓰는 부분은 두 모듈에 있다. front_end는 frame 하나를 처리하고, feature_map은 keyframe과 점을 관리한다. pose, triangulation, bundle adjustment의
                    풀이는 Visual Geometry 섹션의 것을 쓴다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/visual_slam/visual_odometry.py", pyImpl), file("python/slam/visual_slam/front_end.py", pyFront),
                    file("python/slam/visual_slam/feature_map.py", pyMap)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/include/slam/visual_slam/visual_odometry.hpp", cppHeader), file("cpp/src/visual_slam/visual_odometry.cpp", cppImpl),
                    file("cpp/src/visual_slam/front_end.cpp", cppFront), file("cpp/src/visual_slam/feature_map.cpp", cppMap)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    D. Nistér, O. Naroditsky, J. Bergen,{" "}
                    <a href="https://doi.org/10.1109/CVPR.2004.1315094" target="_blank" rel="noopener noreferrer"><em>Visual
                    Odometry</em></a>, Proc. IEEE Conf. on Computer Vision and Pattern Recognition (CVPR), vol. 1, 652–659, 2004 — {t("pose from 3D-to-2D matches inside RANSAC", "RANSAC 안에서 3D-to-2D match로 구하는 pose")}.
                </li>
                <li>
                    D. Scaramuzza, F. Fraundorfer,{" "}
                    <a href="https://doi.org/10.1109/MRA.2011.943233" target="_blank" rel="noopener noreferrer"><em>Visual Odometry
                    [Tutorial]</em></a>, IEEE Robotics &amp; Automation Magazine 18(4):80–92, 2011 — {t("the three kinds of matches, keyframes, drift", "세 종류의 match, keyframe, drift")}.
                </li>
                <li>
                    F. Fraundorfer, D. Scaramuzza,{" "}
                    <a href="https://doi.org/10.1109/MRA.2012.2182810" target="_blank" rel="noopener noreferrer"><em>Visual Odometry:
                    Part II: Matching, Robustness, Optimization, and Applications</em></a>, IEEE Robotics &amp; Automation
                    Magazine 19(2):78–90, 2012 — {t("outliers and windowed bundle adjustment", "outlier와 windowed bundle adjustment")}.
                </li>
                <li>
                    G. Klein, D. Murray,{" "}
                    <a href="https://doi.org/10.1109/ISMAR.2007.4538852" target="_blank" rel="noopener noreferrer"><em>Parallel
                    Tracking and Mapping for Small AR Workspaces</em></a>, Proc. IEEE/ACM Int. Symp. on Mixed and Augmented
                    Reality (ISMAR), 2007 — {t("keyframes and separate mapping", "keyframe과 따로 도는 mapping")}.
                </li>
                <li>
                    R. Mur-Artal, J. M. M. Montiel, J. D. Tardós,{" "}
                    <a href="https://doi.org/10.1109/TRO.2015.2463671" target="_blank" rel="noopener noreferrer"><em>ORB-SLAM: A
                    Versatile and Accurate Monocular SLAM System</em></a>, IEEE Transactions on Robotics 31(5):1147–1163, 2015 — {t("the rule for keyframes", "keyframe을 고르는 기준")}.
                </li>
                <li>
                    H. Strasdat, J. M. M. Montiel, A. J. Davison,{" "}
                    <a href="https://doi.org/10.15607/RSS.2010.VI.010" target="_blank" rel="noopener noreferrer"><em>Scale
                    Drift-Aware Large Scale Monocular SLAM</em></a>, Robotics: Science and Systems VI, 2010 — {t("the drift of the scale", "scale의 drift")}.
                </li>
            </ol>
        </>
    )
}

export default VisualOdometryPage
