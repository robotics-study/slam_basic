import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import CanvasFigure from "../../components/CanvasFigure";
import {useCanvasColors} from "../../libs/useTheme";

// filter_based 섹션 소개 — 추정기 안에 지도를 넣는다. 정적 피겨: 불확실한 pose(타원)와
// landmark들, 그리고 각 landmark로 뻗는 관측 선 — 증분 상태 SLAM의 그림 그대로.

const Figure = () => {
    const colors = useCanvasColors();
    const lang = useLang().lang;
    const t = (en: string, ko: string) => (lang === "ko" ? ko : en);
    return (
        <div className="flex flex-wrap items-start justify-center gap-6 my-5">
            <figure className="m-0">
                <Stage width={220} height={120} listening={false}>
                    <Layer>
                        {/* 관측 선: 추정 pose에서 landmark로 */}
                        <Shape listening={false} stroke={colors.muted} opacity={0.5} strokeWidth={1}
                               dash={[4, 3]} sceneFunc={(ctx, shape) => {
                               for (const [lx, ly] of [[60, 28], [170, 34], [150, 92]] as Array<[number, number]>) {
                                   ctx.beginPath();
                                   ctx.moveTo(96, 74);
                                   ctx.lineTo(lx, ly);
                                   ctx.fillStrokeShape(shape);
                               }
                           }}/>
                        {/* landmark × 마크 */}
                        <Shape listening={false} stroke="#ca8a04" strokeWidth={2} sceneFunc={(ctx, shape) => {
                            for (const [lx, ly] of [[60, 28], [170, 34], [150, 92]] as Array<[number, number]>) {
                                ctx.beginPath();
                                ctx.moveTo(lx - 4, ly - 4); ctx.lineTo(lx + 4, ly + 4);
                                ctx.moveTo(lx + 4, ly - 4); ctx.lineTo(lx - 4, ly + 4);
                                ctx.fillStrokeShape(shape);
                            }
                        }}/>
                        {/* 추정 pose: 점 + 오차 타원 (축 정렬) */}
                        <Shape listening={false} stroke={colors.accent} opacity={0.8} strokeWidth={1.2}
                               dash={[3, 3]} sceneFunc={(ctx, shape) => {
                               ctx.beginPath();
                               ctx.ellipse(96, 74, 22, 12, -0.4, 0, Math.PI * 2);
                               ctx.fillStrokeShape(shape);
                           }}/>
                        <Shape listening={false} fill={colors.accent} sceneFunc={(ctx, shape) => {
                            ctx.beginPath();
                            ctx.arc(96, 74, 5, 0, Math.PI * 2);
                            ctx.fillStrokeShape(shape);
                        }}/>
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("one pose estimate, its covariance, and the landmarks it observes",
                       "추정 pose와 covariance, 그 pose에서 관측한 landmark")}
                </figcaption>
            </figure>
        </div>
    );
};

// filter_based 섹션 소개 페이지.
const FilterBased = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The filtering section assumed that the map or the pose was known. This section puts the map{" "}
                    <em>inside</em> the filter and estimates both at once. SLAM becomes a joint posterior over the
                    pose and the landmarks, or over the pose trajectory and a grid. Estimating them jointly is
                    expensive, and each algorithm here uses the structure of the problem to reduce that cost.
                </p>}
                ko={<p>
                    filtering 섹션에서는 지도와 pose 중 하나를 안다고 가정했다. 이 섹션은 지도를 필터 <em>안</em>에
                    넣고 둘을 동시에 추정한다. SLAM은 pose와 landmark, 또는 pose trajectory와 grid map의 joint
                    posterior를 구하는 문제가 된다. 결합 추정은 비용이 크다. 이 섹션의 알고리즘들은 문제의 구조를
                    이용해 그 비용을 줄인다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The target is the joint posterior <InlineMath math="p(x_t, m \mid z_{1:t}, u_{1:t})"/>. With
                    landmarks in the state, EKF-SLAM carries the augmented vector and its covariance. One
                    observation changes the estimate of the observed landmark and, through the off-diagonal blocks
                    of the covariance, the pose and the other landmarks too. This correlation is what allows a
                    re-observed landmark to correct accumulated drift. It also means the full covariance has to be
                    stored, and it grows quadratically with the number of landmarks.
                </p>}
                ko={<p>
                    구하려는 것은 joint posterior <InlineMath math="p(x_t, m \mid z_{1:t}, u_{1:t})"/>다. landmark를
                    상태에 넣은 EKF-SLAM은 augmented state vector와 그 covariance를 유지한다. 관측 하나가 들어오면 관측한
                    landmark의 추정이 바뀌고, covariance의 off-diagonal 블록을 통해 pose와 다른 landmark의 추정도 함께
                    바뀐다. landmark를 다시 관측했을 때 누적된 drift를 보정할 수 있는 것은 이 상관 덕분이다.
                    대신 covariance 전체를 저장해야 하고, 그 크기는 landmark 수의 제곱으로 커진다.
                </p>}
            />

            <CanvasFigure label={t("Augmented state: pose belief and landmark beliefs share one covariance", "augmented state: pose와 landmark의 belief가 하나의 covariance를 공유한다")} tight>
                <Figure/>
            </CanvasFigure>

            <h2>{t("Rao-Blackwellization", "Rao-Blackwellization")}</h2>
            <T
                en={<p>
                    Given the pose trajectory, the landmarks are conditionally independent of each other. The joint
                    posterior therefore factors into a trajectory posterior and one small posterior per landmark.
                    Only the trajectory needs sampling. Each particle carries a trajectory hypothesis and one
                    low-dimensional EKF per landmark, and the particle weights represent the distribution over
                    trajectories. This is Rao-Blackwellization. FastSLAM 1.0 draws the new pose from the motion model
                    alone. FastSLAM 2.0 also conditions the proposal on the current measurement, so it needs far
                    fewer particles when the sensor is accurate relative to the motion noise.
                </p>}
                ko={<p>
                    pose trajectory가 주어지면 landmark들은 서로 conditionally independent하다. 따라서 joint posterior는 trajectory의
                    posterior와 landmark별 작은 posterior의 곱으로 분해된다. sample로 나타내야 하는 것은 trajectory뿐이다.
                    particle 하나는 trajectory 가설 하나와 landmark마다 저차원 EKF 하나를 가지며, particle weight가 trajectory의 분포를
                    나타낸다. 이를 Rao-Blackwellization이라고 한다. FastSLAM 1.0은 새 pose를 motion model에서만 뽑는다.
                    FastSLAM 2.0은 현재 관측까지 반영한 proposal distribution에서 뽑으므로, motion noise에 비해 센서가 정확할
                    때 훨씬 적은 particle로 충분하다.
                </p>}
            />

            <h2>{t("Grid Mapping with Rao-Blackwellized Particle Filters", "Grid Mapping with Rao-Blackwellized Particle Filters")}</h2>
            <T
                en={<p>
                    GMapping (Grisetti, Stachniss &amp; Burgard, 2007) replaces each particle's landmark list with an
                    occupancy grid. Every particle runs the known-pose mapping of the filtering section along its own
                    trajectory. Two techniques keep the number of particles small. The proposal distribution uses scan
                    matching, the subject of the registration section, to account for the latest scan. Resampling is
                    adaptive and happens only when the effective sample size drops below a threshold, which reduces
                    the risk of discarding good particles.
                </p>}
                ko={<p>
                    GMapping(Grisetti, Stachniss &amp; Burgard, 2007)은 particle마다 landmark 목록 대신 occupancy grid를 둔다.
                    각 particle은 자기 trajectory를 따라 filtering 섹션의 known-pose mapping을 수행한다. particle 수를 줄이기 위해
                    두 가지 기법을 쓴다. proposal distribution을 만들 때 registration 섹션에서 다루는 scan matching으로 최신 스캔을
                    반영한다. resampling은 effective sample size가 threshold 아래로 떨어질 때만 수행해 좋은 particle을 잃을 위험을
                    줄인다.
                </p>}
            />

            <h2>{t("Tightly-Coupled LiDAR-Inertial Odometry", "Tightly-Coupled LiDAR-Inertial Odometry")}</h2>
            <T
                en={<p>
                    FAST-LIO and FAST-LIO2 use an IMU and a LiDAR instead of wheel odometry. FAST-LIO (Xu &amp; Zhang,
                    RA-L 2021) propagates the state with IMU measurements and corrects it with an iterated extended
                    Kalman filter, whose residuals are the distances from LiDAR feature points to the map. Its Kalman
                    gain formula depends on the state dimension rather than the number of measurements, so thousands of
                    points can be fused in real time. FAST-LIO2 (Xu et al., T-RO 2022) drops feature extraction and
                    registers raw points directly to the map. The map is held in an ikd-Tree, a k-d tree that supports
                    incremental insertion and deletion. Matching a scan to the map is the same problem as in the
                    registration section, solved here inside the filter update.
                </p>}
                ko={<p>
                    FAST-LIO와 FAST-LIO2는 wheel odometry 대신 IMU와 LiDAR를 쓴다. FAST-LIO(Xu &amp; Zhang, RA-L
                    2021)는 IMU 측정으로 상태를 전파하고, iterated extended Kalman filter로 보정한다. 이때 residual은
                    LiDAR feature point와 지도 사이의 거리다. Kalman gain을 관측 수가 아니라 상태 차원에 의존하는 식으로
                    계산하므로 수많은 점을 실시간으로 융합할 수 있다. FAST-LIO2(Xu et al., T-RO 2022)는 feature extraction을
                    없애고 raw point를 지도에 직접 registration한다. 지도는 점을 증분으로 넣고 지울 수 있는 k-d tree인
                    ikd-Tree에 저장한다. 스캔을 지도에 맞추는 문제 자체는 registration 섹션과 같고, 여기서는 그것을
                    필터 갱신 안에서 푼다.
                </p>}
            />
        </>
    )
}

export default FilterBased
