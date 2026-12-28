import {T, useTr} from "../../../libs/i18n";
import {REPO} from "../../../libs/source";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import Pseudocode from "../../../components/Pseudocode";
import DistortionDemo from "../../../components/panels/lidar_odometry/DistortionDemo";
import pyDeskew from "../../../../../python/slam/core/deskew.py?raw";
import pyImpl from "../../../../../python/slam/lidar_odometry/motion_distortion.py?raw";
import pyLidar from "../../../../../python/slam/core/lidar.py?raw";
import cppDeskew from "../../../../../cpp/src/core/deskew.cpp?raw";
import cppHeader from "../../../../../cpp/include/slam/lidar_odometry/motion_distortion.hpp?raw";
import cppImpl from "../../../../../cpp/src/lidar_odometry/motion_distortion.cpp?raw";

const file = (name: string, code: string) => ({name, code, href: `${REPO}/blob/main/${name}`})

const PSEUDOCODE = `# 1 motion during the sweep
constant velocity:  xi = Log(M) / D          # M = motion of a sweep
gyroscope:          R_K = I;  for k = K-1 ... 0:
                        R_k = R_(k+1) Exp(-(w_k - b_g) dt)
                    v = velocity from the previous sweep, turned into the end frame

for each column c, measured at the offset d_c <= 0:
    # 2 pose of the body at that time, in the end frame
    E = Exp(d_c xi)                          # constant velocity
    E = (interpolated R at d_c,  d_c v)      # gyroscope
    # 3 every point of the column
    for each return p of the column:
        p_end = E (T_body_lidar p)`

const MotionDistortionPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A camera with a global shutter records all pixels at one time. A spinning LiDAR fires its beams one after
                    another, and a full turn takes about 0.1 s. A robot that walks at 1.3 m/s moves 13 cm in this time, and a
                    turn of the body moves distant points much further. A sweep assembled without regard to the motion is
                    therefore a distorted picture of the scene. This page describes what the sensor measures, derives the
                    correction of the distortion, which is called deskewing, and derives the error that remains when the
                    motion used for it is only approximately known.
                </p>}
                ko={<p>
                    global shutter 카메라는 모든 픽셀을 같은 시각에 기록한다. 반면 회전하는 LiDAR는 빔을 차례로 쏘며, 한 바퀴를 도는 데 약 0.1 s가 걸린다. 1.3 m/s로 걷는 로봇은 그동안 13 cm를 움직이고, 몸을 돌리면
                    멀리 있는 점은 이보다 훨씬 많이 움직인다. 그래서 움직임을 고려하지 않고 모은 sweep은 장면의 일그러진 모습이다. 이 페이지에서는 센서가 측정하는 값을 정리하고, 왜곡을 보정하는 deskewing을 유도한다. 이어서 보정에 쓰는
                    움직임이 정확하지 않을 때 남는 오차를 유도한다.
                </p>}
            />
            <T
                en={<p>
                    <strong>Given</strong> are the returns of one sweep with their time stamps and an estimate of the motion
                    during the sweep. <strong>Sought</strong> are the coordinates that the same points would have if all of
                    them had been measured at the end of the sweep. The scene is assumed to be static, and the clocks of the
                    LiDAR and of the other sensors to agree.
                </p>}
                ko={<p>
                    <strong>주어지는 것</strong>은 sweep 하나의 점과 점마다의 측정 시각, 그리고 sweep 동안의 움직임에 대한 추정이다. <strong>구하는 것</strong>은 모든 점을 sweep이 끝나는 순간에
                    측정했다면 얻었을 좌표다. 장면은 움직이지 않고, LiDAR와 다른 센서의 시계가 맞는다고 가정한다.
                </p>}
            />

            <h2>{t("The Geometry of a Scan", "스캔의 기하")}</h2>
            <T
                en={<p>
                    A multi-beam LiDAR holds a column of lasers at fixed elevation angles and turns it about a vertical axis.
                    The returns of one laser form a <em>ring</em>. One turn is called a <em>sweep</em> here. The sensor
                    reports the range, the ring and the azimuth, and the point follows from spherical coordinates:
                </p>}
                ko={<p>
                    multi-beam LiDAR는 고도각이 정해진 레이저를 세로로 한 줄 놓고 수직축 둘레로 돌린다. 레이저 하나가 만든 점들이 <em>ring</em>이고, 여기서는 한 바퀴를 <em>sweep</em>이라고 부른다. 센서는
                    range, ring, azimuth를 알려 주며, 점의 위치는 구면좌표로 계산한다.
                </p>}
            />
            <BlockMath math="p = r \begin{bmatrix} \cos\epsilon_i \cos\alpha_c \\ \cos\epsilon_i \sin\alpha_c \\ \sin\epsilon_i \end{bmatrix}, \qquad \alpha_c = -\pi + \frac{2\pi c}{C}, \qquad d_c = \frac{c + 1 - C}{C}\, D"/>
            <Terms items={[
                ["p", t("new term: return in the LiDAR frame at the time of its measurement", "새로 추가된 항. 측정한 시각의 LiDAR frame에서 나타낸 점")],
                ["r", t("new term: measured range (m)", "새로 추가된 항. 측정한 range (m)")],
                ["\\epsilon_i", t("new term: elevation angle of ring i", "새로 추가된 항. ring i의 고도각")],
                ["\\alpha_c", t("new term: azimuth of column c, 0 to C − 1", "새로 추가된 항. column c의 azimuth. c는 0부터 C − 1까지다")],
                ["d_c", t("new term: time offset of column c from the end of the sweep (s), zero for the last column and negative before", "새로 추가된 항. sweep의 끝에서 잰 column c의 시각(s). 마지막 column에서 0이고 그 앞에서는 음수다")],
                ["D,\\ C", t("new term: duration of a sweep (s) and number of columns in it", "새로 추가된 항. sweep의 길이(s)와 column의 개수")],
            ]}/>
            <T
                en={<>
                    <p>
                        All beams of a column are treated as simultaneous. The spacing of the points is uneven. Along a ring it
                        is <InlineMath math="r\,\Delta\alpha"/>, and between rings <InlineMath math="r\,\Delta\epsilon"/>. The
                        simulated sensor has 16 rings from −15° to 15° and 180 columns in 0.1 s, so both angles are 2° and
                        both distances are 17 cm at a range of 5 m. Real sensors with 16 rings have a horizontal step near
                        0.2°, which gives 1.7 cm along a ring and the same 17 cm across. A sensor mounted 1.3 m above
                        the floor sees the floor from <InlineMath math="1.3/\tan 15° = 4.9"/> m outward only.
                    </p>
                </>}
                ko={<>
                    <p>
                        한 column의 빔은 동시에 쏜 것으로 본다. 점의 간격은 고르지 않다. ring을 따라서는 <InlineMath math="r\,\Delta\alpha"/>, ring 사이에서는{" "}
                        <InlineMath math="r\,\Delta\epsilon"/>이다. 시뮬레이션하는 센서는 −15°에서 15° 사이의 ring 16개와 0.1 s 동안의 column 180개로 이루어져 있다. 두 각도가 모두 2°이므로 5 m 거리에서
                        간격은 둘 다 17 cm다. ring이 16개인 실제 센서의 수평 간격은 0.2° 정도이며, 이때 ring을 따라서는 1.7 cm, ring 사이는 똑같이 17 cm다. 바닥에서 1.3 m 높이에 단 센서는{" "}
                        <InlineMath math="1.3/\tan 15° = 4.9"/> m보다 먼 바닥만 본다.
                    </p>
                </>}
            />

            <h2>{t("Points Measured at Different Times", "서로 다른 시각에 측정한 점")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="T(s)"/> be the pose of the body in the world at the time <InlineMath math="s"/> from
                    the end of the sweep, and let points be given in the body frame. A static point has one position in the
                    world. Equating it for the time of measurement and for the end of the sweep gives its place in the end
                    frame:
                </p>}
                ko={<p>
                    sweep의 끝에서 잰 시각 <InlineMath math="s"/>에 world에서 본 body의 pose를 <InlineMath math="T(s)"/>라고 하고, 점은 body frame에서 나타낸다. 움직이지 않는 점의 world 좌표는
                    하나뿐이다. 측정한 시각과 sweep이 끝난 시각에서 이 좌표를 같게 놓으면, 끝 시각의 frame에서 점이 있어야 할 자리를 얻는다.
                </p>}
            />
            <BlockMath math="T(0)\,p^{\text{end}} = T(d)\,p \quad\Longrightarrow\quad p^{\text{end}} = E(d)\,p, \qquad E(d) = T(0)^{-1}\, T(d)"/>
            <Terms items={[
                ["T(s)", t("pose of the body in the world at the time s from the end of the sweep", "sweep의 끝에서 잰 시각 s에 world에서 본 body의 pose")],
                ["p", t("point in the body frame at the time d of its measurement", "측정한 시각 d의 body frame에서 나타낸 점")],
                ["p^{\\text{end}}", t("new term: the same point in the body frame at the end of the sweep", "새로 추가된 항. 같은 점을 sweep이 끝난 시각의 body frame에서 나타낸 것")],
                ["E(d)", t("new term: pose of the body at the time d, seen from the end of the sweep", "새로 추가된 항. sweep이 끝난 시각의 body에서 본, 시각 d의 body pose")],
            ]}/>
            <T
                en={<p>
                    Without a correction, <InlineMath math="p"/> itself is used in the place of{" "}
                    <InlineMath math="p^{\text{end}}"/>. With a constant body velocity{" "}
                    <InlineMath math="v"/> and angular rate <InlineMath math="\omega"/>, the first-order difference is
                </p>}
                ko={<p>
                    보정하지 않으면 <InlineMath math="p^{\text{end}}"/> 자리에 <InlineMath math="p"/>를 그대로 쓰게 된다. body 좌표의 속도 <InlineMath math="v"/>와 각속도{" "}
                    <InlineMath math="\omega"/>가 일정하면, 1차 근사로 두 점의 차이는 다음과 같다.
                </p>}
            />
            <BlockMath math="p - p^{\text{end}} \approx -d\,(v + \omega \times p)"/>
            <Terms items={[
                ["v,\\ \\omega", t("velocity (m/s) and angular rate (rad/s) of the body, in body axes", "body 좌표로 나타낸 body의 속도(m/s)와 각속도(rad/s)")],
                ["d", t("time offset of the point, between −D and 0", "점의 시각. −D와 0 사이다")],
                ["p,\\ p^{\\text{end}}", t("point as measured, and in the frame at the end of the sweep", "측정한 그대로의 점과, sweep이 끝난 시각의 frame에서 나타낸 점")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> A robot walks at <InlineMath math="v = (1.25, 0, 0)"/> m/s and turns at 30°/s,{" "}
                        <InlineMath math="\omega = (0, 0, 0.524)"/> rad/s. A point 5 m ahead that was measured at the start of
                        the sweep, <InlineMath math="d = -0.1"/> s, has{" "}
                        <InlineMath math="\omega \times p = (0, 2.62, 0)"/> m/s. It is misplaced by{" "}
                        <InlineMath math="0.1 \cdot (1.25, 2.62, 0) = (0.125, 0.262, 0)"/> m, 29 cm in total. The range noise
                        of the sensor is 2 cm.
                    </p>
                    <p>
                        The rotation part grows with the distance, the translation part does not. The first and the last column
                        of a sweep look in almost the same direction but are <InlineMath math="D"/> apart in time. A wall in this
                        direction therefore shows a step of <InlineMath math="D\,(v + \omega \times p)"/>, and the walls around
                        the robot appear bent.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 로봇이 <InlineMath math="v = (1.25, 0, 0)"/> m/s로 걸으면서 30°/s, 곧 <InlineMath math="\omega = (0, 0, 0.524)"/> rad/s로 돈다. sweep이 시작할
                        때(<InlineMath math="d = -0.1"/> s) 측정한 5 m 앞의 점에서 <InlineMath math="\omega \times p = (0, 2.62, 0)"/> m/s다. 이 점은{" "}
                        <InlineMath math="0.1 \cdot (1.25, 2.62, 0) = (0.125, 0.262, 0)"/> m, 모두 29 cm만큼 잘못 놓인다. 센서의 range noise는 2 cm다.
                    </p>
                    <p>
                        회전에서 오는 부분은 거리에 비례해 커지고 병진에서 오는 부분은 거리와 무관하다. sweep의 첫 column과 마지막 column은 거의 같은 방향을 보지만 시각은 <InlineMath math="D"/>만큼 다르다. 그래서 이 방향에
                        있는 벽은 <InlineMath math="D\,(v + \omega \times p)"/>만큼 어긋나 끊어져 보이고, 로봇을 둘러싼 벽은 휘어 보인다.
                    </p>
                </>}
            />

            <h2>{t("Deskewing with a Constant Velocity", "등속도로 하는 deskewing")}</h2>
            <T
                en={<p>
                    The simplest model keeps the body velocity constant during the sweep. If the body moved by{" "}
                    <InlineMath math="M"/> in a sweep, the motion in a part of the sweep is the same part of its twist
                    (<PageLink slug="lie_groups"/>):
                </p>}
                ko={<p>
                    가장 간단한 모델은 sweep 동안 body velocity가 일정하다고 본다. body가 sweep 하나 동안 <InlineMath math="M"/>만큼 움직였다면, sweep의 일부 동안에는 twist의 같은 비율만큼
                    움직인다(<PageLink slug="lie_groups"/>).
                </p>}
            />
            <BlockMath math="E(d) = \operatorname{Exp}\Bigl( \frac{d}{D}\, \operatorname{Log} M \Bigr), \qquad E(0) = I, \qquad E(-D) = M^{-1}"/>
            <Terms items={[
                ["M", t("new term: motion during a sweep: pose at its end, seen from its start", "새로 추가된 항. sweep 동안의 움직임. sweep이 시작할 때의 body에서 본, 끝날 때의 pose")],
                ["\\operatorname{Log} M", t("twist of this motion: three translation and three rotation components", "이 움직임의 twist. 병진 성분 셋과 회전 성분 셋이다")],
                ["E(d)", t("pose of the body at the time d, seen from the end of the sweep", "sweep이 끝난 시각의 body에서 본, 시각 d의 body pose")],
                ["D", t("duration of the sweep", "sweep의 길이")],
            ]}/>
            <T
                en={<>
                    <p>There are two sources for <InlineMath math="M"/>.</p>
                    <ul>
                        <li>
                            <strong>The previous sweep.</strong> Its motion is known from the last registration. The sweep can be
                            corrected before it is aligned, but the velocity may have changed since. KISS-ICP (Vizzo et al.,
                            2023) works in this way.
                        </li>
                        <li>
                            <strong>This sweep.</strong> The motion of the current sweep is what registration estimates, so the
                            correction and the registration depend on each other. Either both are repeated in turn, or the
                            motion is a variable of the registration itself and every point is moved according to its time
                            stamp. LOAM does the latter (<PageLink slug="loam"/>). CT-ICP (Dellenbach et al., 2022)
                            estimates the poses at the start and at the end of each sweep and interpolates between them.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <p><InlineMath math="M"/>을 얻는 방법은 두 가지다.</p>
                    <ul>
                        <li>
                            <strong>직전 sweep.</strong> 움직임을 지난 registration에서 이미 구했다. 정렬하기 전에 sweep을 보정할 수 있지만 그 사이에 속도가 바뀌었을 수 있다. KISS-ICP(Vizzo et al.,
                            2023)가 이 방법을 쓴다.
                        </li>
                        <li>
                            <strong>이번 sweep.</strong> 이번 sweep의 움직임은 registration으로 구하려는 값이므로 보정과 registration이 서로를 필요로 한다. 둘을 번갈아 반복하거나, 움직임을 registration의 변수로 두고
                            점마다 측정한 시각에 맞게 옮긴다. LOAM이 뒤의 방법을 쓴다(<PageLink slug="loam"/>). CT-ICP(Dellenbach et al., 2022)는 sweep마다 시작 pose와 끝 pose를 추정하고 그
                            사이를 보간한다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("Deskewing with a Gyroscope", "Gyroscope로 하는 deskewing")}</h2>
            <T
                en={<p>
                    An IMU delivers about twenty samples during a sweep (<PageLink slug="imu_model"/>). The rotation is integrated
                    backward from the end of the sweep. Let the samples be at the times{" "}
                    <InlineMath math="d_0 < d_1 < \dots < d_K = 0"/>:
                </p>}
                ko={<p>
                    IMU는 sweep 하나 동안 sample을 스무 개쯤 준다(<PageLink slug="imu_model"/>). 회전은 sweep의 끝에서 뒤로 적분한다. sample의 시각을{" "}
                    <InlineMath math="d_0 < d_1 < \dots < d_K = 0"/>이라고 하자.
                </p>}
            />
            <BlockMath math="\begin{aligned} R_K &= I, \qquad R_k = R_{k+1} \operatorname{Exp}\bigl( -(\bar\omega_k - b_g)\, (d_{k+1} - d_k) \bigr), \qquad \bar\omega_k = \tfrac12 (\tilde\omega_k + \tilde\omega_{k+1}) \\ E(d) &= \bigl( R(d),\ d\, v_{\text{end}} \bigr) \end{aligned}"/>
            <Terms items={[
                ["R_k", t("new term: orientation of the body at sample k, seen from the end of the sweep. R(d) interpolates between samples with the same rate", "새로 추가된 항. sweep이 끝난 시각의 body에서 본, sample k에서의 자세. 두 sample 사이의 R(d)는 같은 각속도로 보간한다")],
                ["\\tilde\\omega_k", t("angular rate measured at sample k (rad/s)", "sample k에서 측정한 각속도 (rad/s)")],
                ["b_g", t("gyroscope bias, estimated beforehand", "미리 추정한 gyroscope bias")],
                ["v_{\\text{end}}", t("new term: velocity of the body, in the frame at the end of the sweep", "새로 추가된 항. sweep이 끝난 시각의 frame에서 나타낸 body의 속도")],
                ["d_k,\\ d", t("times of the samples and of the point, from the end of the sweep", "sweep의 끝에서 잰 sample과 점의 시각")],
            ]}/>
            <T
                en={<p>
                    The gyroscope does not measure the velocity. It is taken from the motion of the previous sweep and assumed to
                    be constant in the world: the displacement of the previous sweep is divided by <InlineMath math="D"/> and
                    turned into the end frame by the integrated rotation. The accelerometer could update the velocity, but
                    this needs the direction of gravity and the bias, so it belongs to a filter that estimates these
                    quantities (<PageLink slug="error_state_kf"/>).
                </p>}
                ko={<p>
                    gyroscope는 속도를 측정하지 않는다. 속도는 직전 sweep의 움직임에서 얻고 world에서 일정하다고 가정한다. 직전 sweep의 변위를 <InlineMath math="D"/>로 나누고, 적분한 회전으로 끝 시각의 frame에
                    옮긴다. accelerometer로 속도를 갱신할 수도 있지만 중력의 방향과 bias를 알아야 한다. 이는 두 값을 함께 추정하는 filter에서 다룬다(<PageLink slug="error_state_kf"/>).
                </p>}
            />

            <h2>{t("The Remaining Error", "보정 뒤에 남는 오차")}</h2>
            <T
                en={<p>
                    Assume that the motions <InlineMath math="M"/> are known exactly. The corrections still leave an error,
                    because the velocity changes. Let <InlineMath math="\xi = (v, \omega)"/> be the body velocity at the end of
                    the sweep and let it change at the constant rate <InlineMath math="\dot\xi"/>. To the lowest orders in the
                    time, the corrected point differs from the correct one by a twist applied to the point:
                </p>}
                ko={<p>
                    움직임 <InlineMath math="M"/>을 정확히 안다고 해도 속도가 변하기 때문에 오차가 남는다. sweep이 끝날 때의 body velocity를 <InlineMath math="\xi = (v, \omega)"/>라 하고, 일정한 비율{" "}
                    <InlineMath math="\dot\xi"/>로 변한다고 하자. 시간의 낮은 차수까지 보면, 보정한 점과 올바른 점의 차이는 점에 적용한 twist로 나타난다.
                </p>}
            />
            <BlockMath math="\Delta p = \varepsilon_\rho + \varepsilon_\phi \times p, \qquad \varepsilon = \begin{cases} -d\,\xi - \tfrac12 d^2\,\dot\xi & \text{no correction} \\[2pt] -\tfrac12\, d\,(d + 3D)\,\dot\xi & \text{velocity of the previous sweep} \\[2pt] -\tfrac12\, d\,(d + D)\,\dot\xi & \text{velocity of this sweep} \end{cases}"/>
            <Terms items={[
                ["\\Delta p", t("new term: corrected point minus correct point, in the frame at the end of the sweep", "새로 추가된 항. 보정한 점에서 올바른 점을 뺀 것. sweep이 끝난 시각의 frame에서 나타낸다")],
                ["\\varepsilon = (\\varepsilon_\\rho, \\varepsilon_\\phi)", t("new term: error twist, translation and rotation part", "새로 추가된 항. 오차의 twist. 병진 부분과 회전 부분이다")],
                ["\\xi,\\ \\dot\\xi", t("body velocity at the end of the sweep, and new term: its rate of change", "sweep이 끝날 때의 body velocity. 새로 추가된 항 ξ̇은 그 변화율이다")],
                ["d,\\ D", t("time offset of the point (−D ≤ d ≤ 0) and duration of the sweep", "점의 시각(−D ≤ d ≤ 0)과 sweep의 길이")],
            ]}/>
            <Proof title={t("Derivation of the remaining error", "남는 오차의 유도")}>
                <T
                    en={<p>
                        Step 1, true motion. The pose obeys <InlineMath math="\dot T = T\,\xi(s)^\wedge"/> with{" "}
                        <InlineMath math="\xi(s) = \xi + s\,\dot\xi"/>. The logarithm of the solution is the integral of the
                        velocity plus commutators of velocities at different times. The first commutator term is of the order{" "}
                        <InlineMath math="d^3\,[\dot\xi, \xi]"/>, so
                    </p>}
                    ko={<p>
                        1단계, 실제 움직임. pose는 <InlineMath math="\dot T = T\,\xi(s)^\wedge"/>, <InlineMath math="\xi(s) = \xi + s\,\dot\xi"/>를 만족한다. 해의 logarithm은 속도의 적분에, 서로 다른
                        시각의 속도 사이의 commutator를 더한 것이다. 첫 commutator 항의 크기는 <InlineMath math="d^3\,[\dot\xi, \xi]"/> 정도이므로 다음이 성립한다.
                    </p>}
                />
                <BlockMath math="E(d) = \operatorname{Exp}\Bigl( \int_0^d \xi(s)\,ds + O(d^3) \Bigr) = \operatorname{Exp}\bigl( d\,\xi + \tfrac12 d^2\,\dot\xi + O(d^3) \bigr)"/>
                <Terms items={[
                    ["E(d)", t("true pose of the body at the time d, seen from the end of the sweep", "sweep이 끝난 시각의 body에서 본, 시각 d의 실제 body pose")],
                    ["\\xi(s)", t("body velocity at the time s, linear in s", "시각 s의 body velocity. s의 1차식이다")],
                    ["\\xi,\\ \\dot\\xi", t("velocity at the end of the sweep and its rate of change", "sweep이 끝날 때의 속도와 그 변화율")],
                ]}/>
                <T
                    en={<p>
                        Step 2, velocities in use. The motion of a sweep divided by <InlineMath math="D"/> is the mean velocity,
                        which for a linear velocity is the value in the middle. The middle of this sweep lies{" "}
                        <InlineMath math="D/2"/> before its end, the middle of the previous one{" "}
                        <InlineMath math="3D/2"/>:
                    </p>}
                    ko={<p>
                        2단계, 보정에 쓰는 속도. sweep의 움직임을 <InlineMath math="D"/>로 나누면 평균 속도이고, 속도가 1차식이면 한가운데의 값과 같다. 이번 sweep의 한가운데는 끝에서 <InlineMath math="D/2"/> 앞,
                        직전 sweep의 한가운데는 <InlineMath math="3D/2"/> 앞이다.
                    </p>}
                />
                <BlockMath math="\xi_{\text{this}} = \xi - \tfrac12 D\,\dot\xi, \qquad \xi_{\text{previous}} = \xi - \tfrac32 D\,\dot\xi"/>
                <Terms items={[
                    ["\\xi_{\\text{this}},\\ \\xi_{\\text{previous}}", t("mean velocities of the current and of the previous sweep", "이번 sweep과 직전 sweep의 평균 속도")],
                    ["\\xi,\\ \\dot\\xi,\\ D", t("velocity at the end of the sweep, its rate of change, and the duration of a sweep", "sweep이 끝날 때의 속도, 그 변화율, sweep의 길이")],
                ]}/>
                <T
                    en={<p>
                        Step 3, difference. The correction uses <InlineMath math="d\,\xi'"/> with one of these velocities, or
                        zero. Subtracting the exponent of step 1 gives
                    </p>}
                    ko={<p>
                        3단계, 차이. 보정에는 이 가운데 한 속도나 0을 <InlineMath math="\xi'"/>으로 하여 <InlineMath math="d\,\xi'"/>을 쓴다. 여기서 1단계의 지수를 뺀다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} \varepsilon &= d\,\xi' - d\,\xi - \tfrac12 d^2\dot\xi \\ \xi' = \xi - \tfrac32 D\dot\xi:\quad \varepsilon &= -\tfrac32 dD\,\dot\xi - \tfrac12 d^2\dot\xi = -\tfrac12 d(d + 3D)\,\dot\xi \\ \xi' = \xi - \tfrac12 D\dot\xi:\quad \varepsilon &= -\tfrac12 dD\,\dot\xi - \tfrac12 d^2\dot\xi = -\tfrac12 d(d + D)\,\dot\xi \end{aligned}"/>
                <Terms items={[
                    ["\\xi'", t("velocity used by the correction", "보정에 쓰는 속도")],
                    ["\\varepsilon", t("difference of the exponents, to first order the twist between the two positions", "두 지수의 차이. 1차 근사로 두 위치 사이의 twist다")],
                    ["d,\\ D", t("time offset of the point and duration of the sweep", "점의 시각과 sweep의 길이")],
                ]}/>
                <T
                    en={<p>
                        Step 4, point. A small twist <InlineMath math="(\varepsilon_\rho, \varepsilon_\phi)"/> moves{" "}
                        <InlineMath math="p"/> by <InlineMath math="\varepsilon_\rho + \varepsilon_\phi \times p"/>. The
                        rotation accumulated within the sweep changes this only by products of small quantities.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        4단계, 점. 작은 twist <InlineMath math="(\varepsilon_\rho, \varepsilon_\phi)"/>는 점 <InlineMath math="p"/>를{" "}
                        <InlineMath math="\varepsilon_\rho + \varepsilon_\phi \times p"/>만큼 옮긴다. sweep 안에서 쌓인 회전은 작은 양끼리의 곱만큼만 이 값을 바꾼다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <T
                en={<>
                    <p>Three conclusions follow.</p>
                    <ul>
                        <li>
                            Both corrections are exact for a constant velocity. A fast but steady turn is harmless, and the error
                            comes from starting and stopping it.
                        </li>
                        <li>
                            The velocity of the previous sweep has its largest error at the start of the sweep, where the
                            coefficient is <InlineMath math="D^2"/>. The velocity of this sweep has zero error at both ends and
                            the largest coefficient <InlineMath math="D^2/8"/> in the middle. The root mean squares over the
                            sweep are <InlineMath math="0.652\,D^2"/> and <InlineMath math="0.091\,D^2"/>, a ratio of 7.
                        </li>
                        <li>
                            The remaining error grows with the square of the sweep duration, the uncorrected one linearly.
                        </li>
                    </ul>
                    <p>
                        <strong>Example.</strong> A robot begins to turn with 2 rad/s² and looks at a wall 5 m away,{" "}
                        <InlineMath math="D = 0.1"/> s. With the velocity of the previous sweep the first points are wrong by{" "}
                        <InlineMath math="0.01 \cdot 2 \cdot 5 = 0.10"/> m. With the velocity of this sweep the error is at most{" "}
                        <InlineMath math="0.10/8 = 0.0125"/> m.
                    </p>
                    <p>
                        For the gyroscope the rotation has none of these terms. A bias error{" "}
                        <InlineMath math="\delta b"/> turns the points by <InlineMath math="\delta b\,|d|"/>. With 0.01 rad/s
                        this is 5 mm at 5 m, and the correction works without a precise bias. The translation uses the
                        previous velocity and has the error of the second line for the acceleration of the body alone, up to{" "}
                        <InlineMath math="D^2 |a|"/>, or 1 cm at 1 m/s².
                    </p>
                </>}
                ko={<>
                    <p>여기서 세 가지를 알 수 있다.</p>
                    <ul>
                        <li>속도가 일정하면 두 보정 모두 정확하다. 빠르더라도 일정하게 돌면 문제가 없고, 오차는 회전을 시작하거나 멈출 때 생긴다.</li>
                        <li>
                            직전 sweep의 속도를 쓰면 sweep이 시작하는 점에서 오차가 가장 크고 계수는 <InlineMath math="D^2"/>이다. 이번 sweep의 속도를 쓰면 양 끝의 오차가 0이고 한가운데에서 계수가 가장 커{" "}
                            <InlineMath math="D^2/8"/>이다. sweep 전체의 root mean square는 각각 <InlineMath math="0.652\,D^2"/>과 <InlineMath math="0.091\,D^2"/>으로 7배 차이가 난다.
                        </li>
                        <li>남는 오차는 sweep 길이의 제곱에 비례하고, 보정하지 않은 오차는 길이에 비례한다.</li>
                    </ul>
                    <p>
                        <strong>예제.</strong> 로봇이 5 m 떨어진 벽을 보면서 2 rad/s²으로 회전을 시작한다. <InlineMath math="D = 0.1"/> s다. 직전 sweep의 속도를 쓰면 첫 점들이{" "}
                        <InlineMath math="0.01 \cdot 2 \cdot 5 = 0.10"/> m 어긋난다. 이번 sweep의 속도를 쓰면 오차가 <InlineMath math="0.10/8 = 0.0125"/> m를 넘지 않는다.
                    </p>
                    <p>
                        gyroscope를 쓰면 회전에는 이 항들이 없다. bias의 오차 <InlineMath math="\delta b"/>는 점을 <InlineMath math="\delta b\,|d|"/>만큼 돌린다. 0.01 rad/s이면 5 m 거리에서 5 mm이므로
                        bias를 정밀하게 몰라도 보정이 된다. 병진에는 직전 속도를 쓰므로 body의 가속도에 대해서만 둘째 줄의 오차가 남는다. 최대 <InlineMath math="D^2 |a|"/>이고 1 m/s²에서 1 cm다.
                    </p>
                </>}
            />

            <h2>{t("Errors Measured Against the True Motion", "실제 운동과 비교한 오차")}</h2>
            <T
                en={<>
                    <p>
                        The scenario hall01_lidar_loop is a walk of 23.5 s through a hall of 16 m by 12 m. Between 10.5 s and 12.9
                        s the body turns once around at up to 3.6 rad/s. Every sweep is corrected in four ways and compared with
                        the correction by the simulated true motion. The motions of the previous and of this sweep are exact
                        here, so the numbers show the error of the models and not that of a registration. The gyroscope has noise
                        and a drifting bias, of which the start value is known.
                    </p>
                    <table>
                        <thead><tr><th>Correction</th><th>RMS error</th><th>predicted</th><th>largest sweep RMS</th><th>during the turn</th><th>other sweeps</th></tr></thead>
                        <tbody>
                            <tr><td>none</td><td>26.8 cm</td><td>26.6 cm</td><td>104.9 cm</td><td>54.8 cm</td><td>15.4 cm</td></tr>
                            <tr><td>velocity of the previous sweep</td><td>3.29 cm</td><td>3.25 cm</td><td>13.8 cm</td><td>7.16 cm</td><td>1.51 cm</td></tr>
                            <tr><td>velocity of this sweep</td><td>0.48 cm</td><td>0.47 cm</td><td>1.79 cm</td><td>1.02 cm</td><td>0.24 cm</td></tr>
                            <tr><td>gyroscope</td><td>0.55 cm</td><td></td><td>1.37 cm</td><td>0.54 cm</td><td>0.55 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The predictions use the first-order formula with the true velocity and its mean rate of change in each
                        sweep. The turn is the interval from 10 s to 14 s. The error of the previous velocity is largest at 12.8 s,
                        when the turn ends, and only 1.8 cm at 11.8 s, when it is fastest. The gyroscope error does not
                        depend on the turn. Without the correction of the bias it is 0.63 cm.
                    </p>
                    <p>
                        The second table confirms the dependence on the sweep duration, for points at 5 m in four directions along
                        the same trajectory.
                    </p>
                    <table>
                        <thead><tr><th>D</th><th>none</th><th>previous sweep</th><th>this sweep</th></tr></thead>
                        <tbody>
                            <tr><td>0.05 s</td><td>15.5 cm</td><td>0.96 cm</td><td>0.13 cm</td></tr>
                            <tr><td>0.1 s</td><td>30.9 cm</td><td>3.82 cm</td><td>0.50 cm</td></tr>
                            <tr><td>0.2 s</td><td>61.5 cm</td><td>15.2 cm</td><td>2.00 cm</td></tr>
                            <tr><td>0.4 s</td><td>119.7 cm</td><td>57.7 cm</td><td>7.92 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>Limits.</strong> The analysis assumes that the velocity is smooth within a sweep. The foot
                        contacts of a legged robot and the vibration of a drone change it several times in 0.1 s. A model
                        with one velocity per sweep cannot follow this, and the gyroscope is needed for the rotation. An
                        offset between the clocks of the LiDAR and the IMU acts like a change of{" "}
                        <InlineMath math="d"/> and brings back a part of the uncorrected error. Moving objects are measured
                        at different places as well, and no correction for the motion of the sensor removes this.
                    </p>
                </>}
                ko={<>
                    <p>
                        hall01_lidar_loop는 16 m × 12 m 크기의 홀을 23.5 s 동안 걷는 시나리오다. 10.5 s와 12.9 s 사이에는 몸을 최대 3.6 rad/s로 한 바퀴 돌린다. sweep마다 네 가지로 보정하고, 시뮬레이션의 실제 움직임으로
                        보정한 결과와 비교한다. 여기서는 직전 sweep과 이번 sweep의 움직임을 정확히 안다고 둔다. 따라서 표의 값은 registration이 아니라 모델의 오차다. gyroscope에는 noise와 천천히 변하는 bias가 있고, bias의
                        시작값은 안다.
                    </p>
                    <table>
                        <thead><tr><th>보정</th><th>RMS 오차</th><th>예측</th><th>sweep별 RMS의 최댓값</th><th>회전하는 동안</th><th>나머지 sweep</th></tr></thead>
                        <tbody>
                            <tr><td>없음</td><td>26.8 cm</td><td>26.6 cm</td><td>104.9 cm</td><td>54.8 cm</td><td>15.4 cm</td></tr>
                            <tr><td>직전 sweep의 속도</td><td>3.29 cm</td><td>3.25 cm</td><td>13.8 cm</td><td>7.16 cm</td><td>1.51 cm</td></tr>
                            <tr><td>이번 sweep의 속도</td><td>0.48 cm</td><td>0.47 cm</td><td>1.79 cm</td><td>1.02 cm</td><td>0.24 cm</td></tr>
                            <tr><td>gyroscope</td><td>0.55 cm</td><td></td><td>1.37 cm</td><td>0.54 cm</td><td>0.55 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        예측은 sweep마다 실제 속도와 그 평균 변화율을 1차 식에 넣어 계산한 값이다. 회전하는 동안은 10 s와 14 s 사이를 가리킨다. 직전 속도를 쓴 오차는 회전이 끝나는 12.8 s에 가장 크고, 가장 빨리 도는 11.8 s에는
                        1.8 cm에 그친다. gyroscope의 오차는 회전과 관계가 없다. bias를 빼지 않으면 0.63 cm가 된다.
                    </p>
                    <p>
                        다음 표는 sweep의 길이에 따른 변화를 확인한 것이다. 같은 trajectory에서 네 방향으로 5 m 떨어진 점을 썼다.
                    </p>
                    <table>
                        <thead><tr><th>D</th><th>없음</th><th>직전 sweep</th><th>이번 sweep</th></tr></thead>
                        <tbody>
                            <tr><td>0.05 s</td><td>15.5 cm</td><td>0.96 cm</td><td>0.13 cm</td></tr>
                            <tr><td>0.1 s</td><td>30.9 cm</td><td>3.82 cm</td><td>0.50 cm</td></tr>
                            <tr><td>0.2 s</td><td>61.5 cm</td><td>15.2 cm</td><td>2.00 cm</td></tr>
                            <tr><td>0.4 s</td><td>119.7 cm</td><td>57.7 cm</td><td>7.92 cm</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>한계.</strong> 이 분석은 sweep 안에서 속도가 매끄럽게 변한다고 가정한다. 보행 로봇의 발이 땅에 닿을 때나 드론이 진동할 때는 0.1 s 안에 속도가 여러 번 바뀐다. sweep마다 속도 하나를 쓰는 모델로는
                        따라갈 수 없으므로 회전에는 gyroscope가 필요하다. LiDAR와 IMU의 시계가 어긋나면 <InlineMath math="d"/>가 틀린 것과 같아서 보정하지 않은 오차의 일부가 되살아난다. 움직이는 물체도 시각마다 다른 자리에서
                        측정되는데, 센서의 움직임을 보정해도 이 왜곡은 남는다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Cost.</strong> All points of a column share one pose, so a sweep of <InlineMath math="n"/>{" "}
                        points in <InlineMath math="C"/> columns needs <InlineMath math="C"/> exponentials and{" "}
                        <InlineMath math="n"/> rigid transforms, <InlineMath math="O(n + C)"/>. The gyroscope adds{" "}
                        <InlineMath math="O(K)"/> for the samples. In the browser all four corrections of 2880 points
                        and their comparison take 9 ms.</li>
                    <li><strong>Choice of the reference time.</strong> The end of the sweep suits an online system, since its pose is
                        the latest one. Any other time gives the same cloud up to a rigid transform. The
                        derivation does not change if <InlineMath math="T(0)"/> is replaced.</li>
                    <li><strong>Numerical issues.</strong> For slow motion the rotation vector is close to zero, and the exponential
                        needs its series there (<PageLink slug="lie_groups"/>). The logarithm of <InlineMath math="M"/> is
                        unique only below half a turn per sweep.</li>
                    <li><strong>When it can be left out.</strong> Compare <InlineMath math="D\,|v + \omega \times p|"/> with the
                        range noise. At 0.1 m/s without rotation the distortion is 1 cm.</li>
                </ul>}
                ko={<ul>
                    <li><strong>비용.</strong> 한 column의 점은 pose 하나를 함께 쓴다. 점 <InlineMath math="n"/>개가 column <InlineMath math="C"/>개에 있으면 exponential{" "}
                        <InlineMath math="C"/>번과 rigid transform <InlineMath math="n"/>번이 필요해 <InlineMath math="O(n + C)"/>다. gyroscope를 쓰면 sample을 적분하는{" "}
                        <InlineMath math="O(K)"/>가 더해진다. 브라우저에서 점 2880개를 네 방법으로 보정하고 비교하는 데 모두 9 ms가 걸린다.</li>
                    <li><strong>기준 시각.</strong> online 시스템에는 sweep의 끝이 알맞다. 그 시각의 pose가 가장 최근의 pose이기 때문이다. 다른 시각을 기준으로 삼아도 rigid transform만큼만 다른 같은 point cloud를
                        얻으며, <InlineMath math="T(0)"/>만 바꾸면 유도는 그대로다.</li>
                    <li><strong>수치적인 주의점.</strong> 천천히 움직이면 rotation vector가 0에 가까우므로 exponential을 급수로 계산해야 한다(<PageLink slug="lie_groups"/>).{" "}
                        <InlineMath math="M"/>의 logarithm은 sweep 하나에 반 바퀴보다 적게 돌 때만 유일하다.</li>
                    <li><strong>보정을 생략할 수 있는 경우.</strong> <InlineMath math="D\,|v + \omega \times p|"/>를 range noise와 비교한다. 회전 없이 0.1 m/s로 움직이면 왜곡은 1 cm다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The input is a list of returns in firing order, each with its time offset. The motion enters only through a
                    function that returns the pose at an offset, so the constant velocity and the gyroscope share the loop over
                    the points.
                </p>}
                ko={<p>
                    입력은 쏜 순서로 늘어놓은 점이고 점마다 시각이 붙어 있다. 움직임은 어떤 시각의 pose를 돌려주는 함수로만 쓰이므로, 등속도와 gyroscope가 점을 도는 반복문을 함께 쓴다.
                </p>}
            />
            <Pseudocode code={PSEUDOCODE}/>
            <T
                en={<ol>
                    <li>Prepare the motion. The rotation of the gyroscope is integrated once for the whole sweep, from the last
                        sample backward. The first sample must not be later than the first column, so the last sample of
                        the previous sweep is included.</li>
                    <li>Evaluate the pose at the time of the column. It is expressed in the frame at the end of the sweep, and the
                        last column keeps its coordinates.</li>
                    <li>Move the points. They must be in the body frame first, because the motion is that of the body. If the
                        mounting transform is applied afterward, the lever arm between the body and the sensor is lost during a
                        turn.</li>
                </ol>}
                ko={<ol>
                    <li>움직임을 준비한다. gyroscope의 회전은 마지막 sample에서 시작해 뒤로, sweep 전체에 대해 한 번 적분한다. 첫 sample이 첫 column보다 늦으면 안 되므로 직전 sweep의 마지막 sample도 넣는다.</li>
                    <li>column의 시각에서 pose를 구한다. sweep이 끝난 시각의 frame에서 나타내므로 마지막 column의 좌표는 바뀌지 않는다.</li>
                    <li>점을 옮긴다. 움직임은 body의 것이므로 점을 먼저 body frame으로 옮겨야 한다. 센서가 달린 위치를 나중에 적용하면, 회전할 때 body와 센서 사이의 거리에서 생기는 움직임이 빠진다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    One sweep in the hall is drawn in the world, over the gray points of the sweep corrected by the true motion.
                    The first sweep shown is the fastest part of the turn, without a correction. The colors show
                    the time of the measurement within the sweep or the remaining error. The left chart plots the error over
                    the time within the sweep, and the right chart that of all sweeps. In the left chart the velocity
                    of the previous sweep has its largest error at the start, and the velocity of this sweep in the
                    middle.
                </p>}
                ko={<p>
                    홀에서 측정한 sweep 하나를, 실제 움직임으로 보정한 회색 점 위에 겹쳐 그린다. 처음에는 가장 빨리 회전하는 sweep을 보정하지 않은 상태로 보인다. 색은 sweep 안에서 측정한 시각이나 남은 오차를 나타낸다. 왼쪽 그래프는 sweep 안의 시각에
                    따른 오차, 오른쪽 그래프는 모든 sweep의 오차다. 왼쪽 그래프에서 직전 sweep의 속도를 쓰면 시작 부분의 오차가 가장 크고, 이번 sweep의 속도를 쓰면 가운데의 오차가 가장 크다.
                </p>}
            />
            <DistortionDemo/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The correction is in the core module deskew, since the LiDAR odometry of the next page uses it. The module
                    motion_distortion holds the comparison with the true motion and the first-order error.
                </p>}
                ko={<p>
                    보정은 다음 페이지의 LiDAR odometry에서도 쓰므로 core의 deskew에 있다. motion_distortion에는 실제 움직임과의 비교와 1차 오차 식이 있다.
                </p>}
            />
            <CodeTabs tabs={[
                {label: "python", lang: "python", files: [
                    file("python/slam/core/deskew.py", pyDeskew), file("python/slam/lidar_odometry/motion_distortion.py", pyImpl),
                    file("python/slam/core/lidar.py", pyLidar)]},
                {label: "c++", lang: "cpp", files: [
                    file("cpp/src/core/deskew.cpp", cppDeskew), file("cpp/include/slam/lidar_odometry/motion_distortion.hpp", cppHeader),
                    file("cpp/src/lidar_odometry/motion_distortion.cpp", cppImpl)]},
            ]}/>

            <h2>References</h2>
            <ol>
                <li>
                    J. Zhang, S. Singh,{" "}
                    <a href="https://doi.org/10.15607/RSS.2014.X.007" target="_blank" rel="noopener noreferrer"><em>LOAM: Lidar
                    Odometry and Mapping in Real-Time</em></a>, Robotics: Science and Systems X, 2014 — {t("the constant velocity within a sweep as part of the registration", "sweep 안의 등속도를 registration에 넣는 방법")}.
                </li>
                <li>
                    P. Dellenbach, J.-E. Deschaud, B. Jacquet, F. Goulette,{" "}
                    <a href="https://doi.org/10.1109/ICRA46639.2022.9811849" target="_blank" rel="noopener noreferrer"><em>CT-ICP:
                    Real-Time Elastic LiDAR Odometry with Loop Closure</em></a>, Proc. IEEE Int. Conf. on Robotics and
                    Automation (ICRA), 5580–5586, 2022 — {t("two poses per sweep", "sweep마다 pose 두 개를 추정하는 방법")}.
                </li>
                <li>
                    I. Vizzo, T. Guadagnino, B. Mersch, L. Wiesmann, J. Behley, C. Stachniss,{" "}
                    <a href="https://doi.org/10.1109/LRA.2023.3236571" target="_blank" rel="noopener noreferrer"><em>KISS-ICP: In
                    Defense of Point-to-Point ICP – Simple, Accurate, and Robust Registration If Done the Right Way</em></a>,
                    IEEE Robotics and Automation Letters 8(2):1029–1036, 2023 — {t("correction with the velocity of the previous sweep", "직전 sweep의 속도로 하는 보정")}.
                </li>
                <li>
                    D. Lee, M. Jung, W. Yang, A. Kim,{" "}
                    <a href="https://arxiv.org/abs/2312.17487" target="_blank" rel="noopener noreferrer"><em>LiDAR Odometry Survey:
                    Recent Advancements and Remaining Challenges</em></a>, arXiv:2312.17487, 2023 — {t("overview of the methods", "방법의 개관")}.
                </li>
            </ol>
        </>
    )
}

export default MotionDistortionPage
