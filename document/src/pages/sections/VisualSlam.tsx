import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";

// visual_slam 섹션 소개 — 카메라 영상의 열에서 움직임과 지도를 함께 추정하는 시스템.
const VisualSlam = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The section Visual Geometry solves single problems: the motion between two images, the position of a
                    point, the pose of a camera in front of known points. This section combines the solutions into systems
                    that process a whole sequence of images. The robot carries a camera, starts without a map, and estimates
                    its path and the points it sees while it moves.
                </p>}
                ko={<p>
                    Visual Geometry 섹션에서는 두 영상 사이의 움직임, 점의 위치, 아는 점 앞에 있는 카메라의 pose를 하나씩 구했다. 이 섹션에서는 이 해법들을 모아 영상의 열 전체를 처리하는 시스템을 만든다. 카메라를 단 로봇은 지도 없이 출발하고,
                    움직이면서 자신의 경로와 눈에 보이는 점을 함께 추정한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The input is a sequence of frames. Each frame contains features, which are pixels with a descriptor. The output
                    is the pose of the camera at every frame and a map of points. Both minimize the reprojection error:
                </p>}
                ko={<p>
                    입력은 frame의 열이다. frame에는 feature, 곧 descriptor가 붙은 픽셀이 들어 있다. 출력은 frame마다의 카메라 pose와 점으로 된 지도이며, 둘은 reprojection error를 최소화한다.
                </p>}
            />
            <BlockMath math="\{T_i^*\},\ \{X_j^*\} = \arg\min \sum_{(i,j)} \rho\Bigl( \bigl\lVert z_{ij} - \pi\bigl(T_i^{-1} X_j\bigr) \bigr\rVert^2 \Bigr)"/>
            <Terms items={[
                ["T_i", t("pose of the camera in the world at frame i", "frame i에서 world 좌표로 나타낸 카메라의 pose")],
                ["X_j", t("position of map point j in the world", "지도 점 j의 world 좌표")],
                ["z_{ij}", t("pixel at which frame i shows point j", "frame i에서 점 j가 맺힌 픽셀")],
                ["\\pi", t("projection of a point in the camera frame to a pixel", "카메라 좌표의 점을 픽셀로 옮기는 projection")],
                ["\\rho", t("robust loss that limits the influence of wrong pairs", "잘못 지은 짝의 영향을 줄이는 robust loss")],
            ]}/>
            <T
                en={<p>
                    This is <PageLink slug="bundle_adjustment"/>, with two additional difficulties. The pairs{" "}
                    <InlineMath math="(i, j)"/> are unknown and have to be found by comparing descriptors. The sum grows with every
                    frame, while the pose is needed before the next one arrives.
                </p>}
                ko={<p>
                    이 식은 <PageLink slug="bundle_adjustment"/>이고, 여기에 어려움이 두 가지 더 있다. 어느 픽셀이 어느 점인지, 곧 쌍 <InlineMath math="(i, j)"/>를 모르므로 descriptor를 비교해 찾아야 한다. 또 frame이
                    들어올 때마다 항이 늘어나는데 pose는 다음 frame이 오기 전에 필요하다.
                </p>}
            />

            <h2>{t("Visual Odometry and Visual SLAM", "Visual odometry와 visual SLAM")}</h2>
            <T
                en={<>
                    <table>
                        <thead><tr><th></th><th>Visual odometry</th><th>Visual SLAM</th></tr></thead>
                        <tbody>
                            <tr><td>purpose</td><td>path of the camera</td><td>path and a consistent map</td></tr>
                            <tr><td>part of the map in use</td><td>latest keyframes</td><td>all keyframes that show the same place</td></tr>
                            <tr><td>place seen before</td><td>enters the map a second time</td><td>recognized, closes a loop</td></tr>
                            <tr><td>error over the distance</td><td>grows</td><td>grows until a loop is closed</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The distance between the two positions of a stereo pair is known and gives the map its scale. The images of
                        a single camera do not determine the scale, and its estimate also drifts. An IMU or wheel odometry
                        can supply it (<PageLink slug="imu_preintegration"/>).
                    </p>
                </>}
                ko={<>
                    <table>
                        <thead><tr><th></th><th>Visual odometry</th><th>Visual SLAM</th></tr></thead>
                        <tbody>
                            <tr><td>목적</td><td>카메라의 경로</td><td>경로와 모순 없는 지도</td></tr>
                            <tr><td>사용하는 지도</td><td>최근 keyframe</td><td>같은 곳이 보이는 모든 keyframe</td></tr>
                            <tr><td>전에 본 장소</td><td>지도에 한 번 더 들어간다</td><td>알아보고 loop를 닫는다</td></tr>
                            <tr><td>거리에 따른 오차</td><td>커진다</td><td>loop를 닫을 때까지 커진다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        stereo 카메라는 두 카메라 사이의 거리를 알기 때문에 지도의 scale이 정해진다. 카메라가 한 대면 영상으로 scale을 알 수 없고, 추정한 scale에도 drift가 생긴다. 이때는 IMU나 wheel odometry로 scale을 얻을 수
                        있다(<PageLink slug="imu_preintegration"/>).
                    </p>
                </>}
            />

            <h2>{t("Filters and Keyframes", "Filter와 keyframe")}</h2>
            <T
                en={<p>
                    The number of variables can be limited in two ways. A filter keeps only the latest pose and all points, with their
                    joint covariance, as in <PageLink slug="ekf_slam"/>. A keyframe-based system keeps a selection of the frames
                    with all their points and drops the frames between them. Strasdat, Montiel &amp; Davison (2012) compared the two
                    for monocular cameras. The accuracy increases mainly with the number of points and only little with the
                    number of frames. The cost of the filter grows with the cube of the number of points, that of bundle
                    adjustment linearly. Both systems of this section use keyframes.
                </p>}
                ko={<p>
                    변수의 수를 제한하는 방법은 두 가지다. filter는 <PageLink slug="ekf_slam"/>처럼 가장 최근의 pose와 모든 점, 그리고 그 joint covariance만 남긴다. keyframe을 쓰는 시스템은 frame 일부를 골라 그 점과 함께 남기고 그
                    사이의 frame은 버린다. Strasdat, Montiel &amp; Davison(2012)은 카메라 한 대인 경우에 두 방법을 비교했다. 정확도는 주로 점의 수에 따라 좋아지고 frame의 수에는 조금만 영향을 받는다. 점의 수에 대해 filter의 비용은 세제곱으로,
                    bundle adjustment의 비용은 선형으로 는다. 이 섹션의 두 시스템은 모두 keyframe을 쓴다.
                </p>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="visual_odometry"/></strong>: pose of every frame against the latest points, keyframes,
                        local bundle adjustment, and the drift of the pose and of the scale.</li>
                    <li><strong><PageLink slug="orb_slam"/></strong>: a map organized by shared points, detection of places seen
                        before, and the correction of a loop with similarity transforms.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="visual_odometry"/></strong>: 최근의 점으로 구하는 frame마다의 pose, keyframe, local bundle adjustment, pose와 scale의 drift.</li>
                    <li><strong><PageLink slug="orb_slam"/></strong>: 함께 보는 점으로 연결한 지도, 전에 본 장소의 검출, similarity transform으로 하는 loop의 보정.</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Scaramuzza, F. Fraundorfer,{" "}
                    <a href="https://doi.org/10.1109/MRA.2011.943233" target="_blank" rel="noopener noreferrer"><em>Visual Odometry
                    [Tutorial]</em></a>, IEEE Robotics &amp; Automation Magazine 18(4):80–92, 2011 — {t("overview of visual odometry", "visual odometry의 개관")}.
                </li>
                <li>
                    H. Strasdat, J. M. M. Montiel, A. J. Davison,{" "}
                    <a href="https://doi.org/10.1016/j.imavis.2012.02.009" target="_blank" rel="noopener noreferrer"><em>Visual SLAM:
                    Why Filter?</em></a>, Image and Vision Computing 30(2):65–77, 2012 — {t("comparison of filters and keyframes", "filter와 keyframe의 비교")}.
                </li>
            </ol>
        </>
    )
}

export default VisualSlam
