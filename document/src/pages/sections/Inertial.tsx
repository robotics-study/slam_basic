import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";

// inertial 섹션 소개 — IMU를 적분하고, 다른 센서와 함께 써서 drift와 bias를 추정하는 방법.
const Inertial = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A camera or a LiDAR measures the surroundings five to thirty times per second, and it fails when the robot moves
                    fast or sees no structure. An inertial measurement unit (IMU) measures the motion of the robot itself at
                    several hundred hertz in any surroundings. Its integrated position drifts within seconds. The two kinds
                    of sensors complement each other, and this section derives how their measurements are combined.
                </p>}
                ko={<p>
                    카메라나 LiDAR는 주변을 1초에 5~30번 측정하며, 로봇이 빠르게 움직이거나 주변에 특징이 없으면 쓸 수 없다. IMU(inertial measurement unit)는 주변과 관계없이
                    로봇 자신의 움직임을 수백 Hz로 측정한다. 하지만 적분한 위치에는 몇 초 만에 큰 drift가 생긴다. 두 종류의 센서는 서로의 약점을 보완한다. 이 섹션에서는 두 측정을 함께
                    쓰는 방법을 유도한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The input is a sequence of IMU samples and, at a lower rate, measurements of a camera or a LiDAR. The
                    output is the state of the robot at every time:
                </p>}
                ko={<p>
                    입력은 IMU sample과, 이보다 느리게 들어오는 카메라나 LiDAR의 측정이다. 출력은 각 시각에서 로봇의 상태다.
                </p>}
            />
            <BlockMath math="x(t) = \bigl(R,\ p,\ v,\ b_g,\ b_a\bigr), \qquad \tilde\omega = \omega + b_g + n_g, \qquad \tilde a = R^\top(\dot v - g) + b_a + n_a"/>
            <Terms items={[
                ["R,\\ p,\\ v", t("orientation, position and velocity of the robot in the world", "world에서 본 로봇의 자세, 위치, 속도")],
                ["b_g,\\ b_a", t("slowly changing biases of the gyroscope and the accelerometer", "천천히 변하는 gyroscope와 accelerometer의 bias")],
                ["\\tilde\\omega,\\ \\tilde a", t("readings of the gyroscope and the accelerometer", "gyroscope와 accelerometer의 측정값")],
                ["\\omega,\\ \\dot v", t("true angular rate in body axes and true acceleration in world axes", "body 좌표의 실제 각속도와 world 좌표의 실제 가속도")],
                ["g", t("gravity in world axes", "world 좌표의 중력가속도")],
                ["n_g,\\ n_a", t("white noise", "white noise")],
            ]}/>
            <T
                en={<p>
                    The state is larger than the pose of the earlier sections. The accelerometer measures a change of
                    velocity, so the velocity belongs to the state. The biases change with temperature and time, so they are
                    estimated during operation.
                </p>}
                ko={<p>
                    상태는 앞의 섹션에서 다룬 pose보다 크다. accelerometer는 속도의 변화를 측정하므로 속도가 상태에 들어간다. bias는 온도와 시간에 따라 변하므로 동작하는 동안 함께 추정한다.
                </p>}
            />

            <h2>{t("What Each Sensor Determines", "센서마다 알 수 있는 것")}</h2>
            <T
                en={<>
                    <p>
                        Gravity gives an absolute reference for the vertical direction, so an IMU determines roll and pitch
                        without drift once its biases are known, provided that the accelerations of the robot average out. It gives no reference for the heading and the position.
                    </p>
                    <table>
                        <thead><tr><th>Quantity</th><th>IMU alone</th><th>IMU and one camera</th></tr></thead>
                        <tbody>
                            <tr><td>roll, pitch</td><td>from gravity</td><td>from gravity</td></tr>
                            <tr><td>scale of the motion</td><td>yes, with drift</td><td>yes, if the acceleration changes</td></tr>
                            <tr><td>biases</td><td>gyroscope bias at rest</td><td>during motion</td></tr>
                            <tr><td>heading and position in the world</td><td>no</td><td>only with a known map</td></tr>
                        </tbody>
                    </table>
                    <p>
                        One camera alone cannot determine the scale of its motion (<PageLink slug="epipolar_geometry"/>). The
                        accelerometer measures in meters per second squared and supplies it.
                    </p>
                </>}
                ko={<>
                    <p>
                        중력은 연직 방향의 절대적인 기준이 된다. 그래서 bias를 알고 로봇의 가속도가 평균하면 0에 가까울 때, IMU로 roll과 pitch를 drift 없이 구할 수 있다. heading과 위치에는 이런 기준이 없다.
                    </p>
                    <table>
                        <thead><tr><th>구하는 값</th><th>IMU만</th><th>IMU와 카메라 한 대</th></tr></thead>
                        <tbody>
                            <tr><td>roll, pitch</td><td>중력으로 구한다</td><td>중력으로 구한다</td></tr>
                            <tr><td>움직임의 scale</td><td>구하지만 drift가 있다</td><td>가속도가 변하면 구한다</td></tr>
                            <tr><td>bias</td><td>정지 상태에서 gyroscope bias</td><td>움직이는 동안 구한다</td></tr>
                            <tr><td>world에서의 heading과 위치</td><td>구할 수 없다</td><td>지도를 알 때만 구한다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        카메라 한 대만으로는 움직임의 scale을 알 수 없다(<PageLink slug="epipolar_geometry"/>). accelerometer는 m/s² 단위로 측정하므로 scale을 정해 준다.
                    </p>
                </>}
            />

            <h2>{t("Filtering and Smoothing", "Filtering과 smoothing")}</h2>
            <T
                en={<p>
                    Two methods combine the sensors. A <strong>filter</strong> keeps only the present state with its
                    covariance. Every IMU sample propagates it, and every camera or LiDAR measurement corrects it. A{" "}
                    <strong>smoother</strong> keeps a series of past states and solves a least-squares problem over them, with
                    one factor for the samples between two states. The smoother can linearize past measurements again, at a
                    higher cost. Both use the same integration and the same error state{" "}
                    <InlineMath math="(\delta\theta, \delta p, \delta v, \delta b_g, \delta b_a)"/>.
                </p>}
                ko={<p>
                    센서를 함께 쓰는 방법은 두 가지다. <strong>filter</strong>는 현재 상태와 covariance만 저장한다. IMU sample이 올 때마다 propagation하고, 카메라나 LiDAR의
                    측정이 오면 보정한다. <strong>smoother</strong>는 과거의 상태 여러 개를 남겨 두고 least-squares 문제를 풀며, 두 상태 사이의 sample을 factor 하나로 넣는다.
                    smoother는 계산이 더 많은 대신 지난 측정을 다시 linearize할 수 있다. 두 방법은 같은 적분과 같은 error state{" "}
                    <InlineMath math="(\delta\theta, \delta p, \delta v, \delta b_g, \delta b_a)"/>를 쓴다.
                </p>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="imu_model"/></strong>: the measurement model, the integration of the samples,
                        the growth of the position error with time, the Allan variance and the initialization at rest.</li>
                    <li><strong><PageLink slug="error_state_kf"/></strong>: a filter for this state, corrected by a camera that
                        sees known points, and its iterated update for poor predictions.</li>
                    <li><strong><PageLink slug="imu_preintegration"/></strong>: the factor that represents all samples between
                        two states of a smoother.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="imu_model"/></strong>: measurement model, sample의 적분, 시간에 따른 위치 오차의 증가, Allan variance, 정지 상태의
                        initialization.</li>
                    <li><strong><PageLink slug="error_state_kf"/></strong>: 이 상태를 추정하고, 위치를 아는 점을 보는 카메라로 보정하는 filter와, 예측이 크게 틀릴 때 쓰는 iterated
                        update.</li>
                    <li><strong><PageLink slug="imu_preintegration"/></strong>: smoother의 두 상태 사이에 있는 모든 sample을 나타내는 factor.</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. Solà,{" "}
                    <a href="https://arxiv.org/abs/1711.02508" target="_blank" rel="noopener noreferrer">&quot;Quaternion
                    kinematics for the error-state Kalman filter&quot;</a>, arXiv:1711.02508, 2017 — {t("IMU model and filter", "IMU 모델과 filter")}.
                </li>
                <li>
                    C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza,{" "}
                    <a href="https://doi.org/10.1109/TRO.2016.2597321" target="_blank" rel="noopener noreferrer">&quot;On-Manifold
                    Preintegration for Real-Time Visual-Inertial Odometry&quot;</a>, <em>IEEE Transactions on
                    Robotics</em> 33(1), 2017 — {t("the factor for a smoother", "smoother에 쓰는 factor")}.
                </li>
            </ol>
        </>
    )
}

export default Inertial
