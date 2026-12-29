import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";

// lidar_odometry 섹션 소개 — 3D LiDAR의 sweep으로 움직임을 추정하고 점으로 된 지도를 만드는 방법.
const LidarOdometry = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A spinning 3D LiDAR measures the distance to the surrounding surfaces several hundred thousand times per
                    second, in light or darkness. LiDAR odometry estimates the motion of the robot by aligning these
                    measurements with earlier ones. Together with a map that is built at the same time, it is the basis of
                    many outdoor and legged robots. This section applies the registration methods of the earlier section to
                    a continuous stream of 3D points.
                </p>}
                ko={<p>
                    회전하는 3D LiDAR는 밝기와 관계없이 주변 표면까지의 거리를 1초에 수십만 번 측정한다. LiDAR odometry는 이 측정을 앞선 측정에 정렬해 로봇의 움직임을 추정한다. 동시에 만드는 지도와 함께
                    실외 로봇과 보행 로봇에 널리 쓰인다. 이 섹션에서는 앞에서 다룬 registration을 끊임없이 들어오는 3D 점에 적용한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The input is a sequence of sweeps. A sweep is one turn of the sensor, and each of its points has its own
                    time of measurement. The output is the pose at the end of every sweep:
                </p>}
                ko={<p>
                    입력은 sweep의 열이다. sweep은 센서의 한 바퀴이고, 점마다 측정한 시각이 다르다. 출력은 sweep이 끝날 때마다의 pose다.
                </p>}
            />
            <BlockMath math="T_k^{*} = \arg\min_{T_k \in SE(3)} \sum_i \rho\Bigl( d\bigl( T_k\,E_k(d_i)\,p_i,\ \mathcal M_{k-1} \bigr) \Bigr)"/>
            <Terms items={[
                ["T_k", t("pose of the robot in the world at the end of sweep k: three translations and three rotations", "sweep k가 끝날 때 world에서 본 로봇의 pose. 병진 셋과 회전 셋으로 이루어진다")],
                ["p_i,\\ d_i", t("point i in the frame of the robot at the time of its measurement, and this time, counted from the end of the sweep", "측정한 시각의 로봇 frame에서 나타낸 점 i와, sweep의 끝에서 잰 그 시각")],
                ["E_k(d_i)", t("pose of the robot at the time of the point, seen from the end of the sweep", "sweep이 끝난 시각의 로봇에서 본, 점을 측정한 시각의 로봇 pose")],
                ["\\mathcal M_{k-1}", t("reference: the previous sweep or the map built up to it", "기준. 직전 sweep이나 그때까지 만든 지도다")],
                ["d(\\cdot, \\mathcal M),\\ \\rho", t("distance to a point, a line or a plane of the reference, and a robust loss", "기준의 점, 직선, 평면까지의 거리와 robust loss")],
            ]}/>

            <h2>{t("Differences from 2D Scan Matching", "2D scan matching과 다른 점")}</h2>
            <T
                en={<ul>
                    <li><strong>Six unknowns.</strong> A walking or flying robot tilts and changes its height. A direction that the
                        scene does not constrain, such as the axis of a corridor, must be found among six.</li>
                    <li><strong>Uneven spacing.</strong> With 16 to 128 rings the points are dense along a ring and sparse across
                        rings. Two sweeps rarely measure the same point, so distances to lines and planes replace distances to
                        points (<PageLink slug="gicp"/>).</li>
                    <li><strong>Motion during the measurement.</strong> A sweep takes about 0.1 s. The factor{" "}
                        <InlineMath math="E_k"/> in the problem corrects this distortion.</li>
                    <li><strong>Amount of data.</strong> Nearest neighbors are searched among many thousand points at every
                        iteration. A k-d tree or a voxel grid keeps this search fast.</li>
                </ul>}
                ko={<ul>
                    <li><strong>미지수 여섯 개.</strong> 걷거나 나는 로봇은 몸이 기울고 높이가 변한다. 복도의 축처럼 장면으로 정해지지 않는 방향도 여섯 차원에서 찾아야 한다.</li>
                    <li><strong>고르지 않은 점 간격.</strong> ring이 16~128개이므로 점이 ring을 따라서는 촘촘하고 ring 사이에서는 성기다. 두 sweep이 같은 점을 측정하는 일은 드물다. 그래서 점까지의 거리 대신
                        직선과 평면까지의 거리를 쓴다(<PageLink slug="gicp"/>).</li>
                    <li><strong>측정하는 동안의 움직임.</strong> sweep 하나에 약 0.1 s가 걸린다. 위 식의 <InlineMath math="E_k"/>가 이때 생기는 왜곡을 보정한다.</li>
                    <li><strong>데이터의 양.</strong> 반복마다 수천에서 수만 개의 점에서 nearest neighbor를 찾는다. k-d tree나 voxel grid를 써서 탐색 시간을 줄인다.</li>
                </ul>}
            />

            <h2>{t("Dense and Feature-Based Methods", "점 전체를 쓰는 방법과 feature를 쓰는 방법")}</h2>
            <T
                en={<>
                    <table>
                        <thead><tr><th></th><th>All points</th><th>Edge and plane features</th></tr></thead>
                        <tbody>
                            <tr><td>examples</td><td>GICP, KISS-ICP, CT-ICP, FAST-LIO2</td><td>LOAM, LeGO-LOAM, FAST-LIO</td></tr>
                            <tr><td>points per sweep in the alignment</td><td>thousands</td><td>hundreds</td></tr>
                            <tr><td>depends on the scan pattern</td><td>little</td><td>yes, features are found along a ring</td></tr>
                            <tr><td>scene without edges and planes</td><td>uses what is measured</td><td>few features</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Both kinds determine only what the visible surfaces constrain, and both drift in unknown terrain. An IMU
                        bridges fast motion and weak geometry for a short time. FAST-LIO combines the two sensors in an
                        iterated Kalman filter (<PageLink slug="error_state_kf"/>). <PageLink slug="fast_lio2"/> does the same without features.
                    </p>
                </>}
                ko={<>
                    <table>
                        <thead><tr><th></th><th>점 전체</th><th>edge feature와 plane feature</th></tr></thead>
                        <tbody>
                            <tr><td>예</td><td>GICP, KISS-ICP, CT-ICP, FAST-LIO2</td><td>LOAM, LeGO-LOAM, FAST-LIO</td></tr>
                            <tr><td>sweep마다 정렬에 쓰는 점</td><td>수천 개</td><td>수백 개</td></tr>
                            <tr><td>스캔 패턴의 영향</td><td>작다</td><td>ring을 따라 feature를 찾으므로 크다</td></tr>
                            <tr><td>edge와 평면이 없는 장면</td><td>측정한 점을 그대로 쓴다</td><td>feature가 적다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        어느 방법이든 보이는 표면이 구속하는 방향만 정할 수 있고, 처음 가는 곳에서는 drift가 생긴다. 빠르게 움직이거나 장면의 구조가 약할 때는 IMU가 짧은 시간 동안 도움이 된다. FAST-LIO는 두 센서를
                        iterated Kalman filter(<PageLink slug="error_state_kf"/>)로 융합한다. <PageLink slug="fast_lio2"/>는 같은 일을 feature 없이 한다.
                    </p>
                </>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="motion_distortion"/></strong>: the geometry of a sweep, its correction with a
                        constant velocity or a gyroscope, and the error that remains.</li>
                    <li><strong><PageLink slug="loam"/></strong>: a complete odometry and mapping system with edge and plane
                        features, and the ground segmentation of LeGO-LOAM.</li>
                    <li><strong><PageLink slug="fast_lio"/></strong>: tightly coupled fusion with an IMU in an iterated Kalman
                        filter, and the Kalman gain for a large number of points.</li>
                    <li><strong><PageLink slug="fast_lio2"/></strong>: the same filter with raw points, and a map in an incremental
                        k-d tree.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="motion_distortion"/></strong>: sweep의 기하, 등속도나 gyroscope로 하는 보정, 보정 뒤에 남는 오차.</li>
                    <li><strong><PageLink slug="loam"/></strong>: edge feature와 plane feature를 쓰는 odometry와 mapping, LeGO-LOAM의 ground
                        segmentation.</li>
                    <li><strong><PageLink slug="fast_lio"/></strong>: iterated Kalman filter로 IMU를 tightly coupled 방식으로 융합하는 방법과, 점이 많을 때의 Kalman
                        gain.</li>
                    <li><strong><PageLink slug="fast_lio2"/></strong>: 같은 filter에 raw point를 쓰는 방법과, 지도를 저장하는 incremental k-d tree.</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. Zhang, S. Singh,{" "}
                    <a href="https://doi.org/10.15607/RSS.2014.X.007" target="_blank" rel="noopener noreferrer"><em>LOAM: Lidar
                    Odometry and Mapping in Real-Time</em></a>, Robotics: Science and Systems X, 2014 — {t("feature-based odometry and mapping", "feature를 쓰는 odometry와 mapping")}.
                </li>
                <li>
                    W. Xu, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/LRA.2021.3064227" target="_blank" rel="noopener noreferrer"><em>FAST-LIO: A Fast,
                    Robust LiDAR-Inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter</em></a>, IEEE Robotics and
                    Automation Letters 6(2):3317–3324, 2021 — {t("fusion with an IMU", "IMU와의 융합")}.
                </li>
                <li>
                    D. Lee, M. Jung, W. Yang, A. Kim,{" "}
                    <a href="https://arxiv.org/abs/2312.17487" target="_blank" rel="noopener noreferrer"><em>LiDAR Odometry Survey:
                    Recent Advancements and Remaining Challenges</em></a>, arXiv:2312.17487, 2023 — {t("overview", "개관")}.
                </li>
            </ol>
        </>
    )
}

export default LidarOdometry
