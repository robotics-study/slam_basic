import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import CanvasFigure from "../../components/CanvasFigure";
import PageLink from "../../components/PageLink";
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

            <T
                en={<>
                    <p>
                        Two versions of the problem are distinguished. <strong>Online SLAM</strong> asks only for the
                        current pose and the map. <strong>Full SLAM</strong> asks for the whole trajectory:
                    </p>
                </>}
                ko={<>
                    <p>
                        문제는 두 가지로 나뉜다. <strong>online SLAM</strong>은 현재 pose와 지도만 구한다. <strong>full SLAM</strong>은
                        trajectory 전체를 구한다.
                    </p>
                </>}
            />
            <BlockMath math="p(x_t, m \mid z_{1:t}, u_{1:t}) = \int p(x_{1:t}, m \mid z_{1:t}, u_{1:t})\; dx_1\cdots dx_{t-1}"/>
            <Terms items={[
                ["x_t,\\ m", t("the current pose and the map (landmark positions or grid cells)", "현재 pose와 지도(landmark 위치 또는 grid의 셀)")],
                ["x_{1:t}", <T en={<>new term: the trajectory: all poses up to time <InlineMath math="t"/></>} ko={<>새로 추가된 항. trajectory. 시각 <InlineMath math="t"/>까지의 모든 pose다</>}/>],
                ["z_{1:t},\\ u_{1:t}", t("all observations and all odometry readings", "모든 관측과 모든 odometry")],
            ]}/>
            <T
                en={<>
                    <p>
                        A filter solves the online problem by carrying out this integral one step at a time. The
                        integration has a price. Two landmarks seen from the same past pose are independent once that
                        pose is known, but after the pose has been integrated out they depend on each other. This is
                        why the covariance of EKF-SLAM fills up. The methods below differ in how they avoid or limit
                        this effect. Of these, EKF-SLAM, FastSLAM 1.0 and GMapping are implemented on this site so far, and
                        the other parts of this page describe the theory.
                    </p>
                </>}
                ko={<>
                    <p>
                        필터는 이 적분을 한 스텝씩 수행해 online 문제를 푼다. 적분에는 대가가 따른다. 같은 과거 pose에서 본 두 landmark는 그 pose를 알면 독립이지만,
                        pose를 적분해 없애고 나면 서로 의존한다. EKF-SLAM의 covariance가 채워지는 이유다. 아래의 방법들은 이 효과를 피하거나 줄이는 방식이 서로 다르다.
                        이 가운데 지금 이 사이트에 구현되어 있는 것은 EKF-SLAM, FastSLAM 1.0, GMapping이고, 나머지는 이론을 설명한다.
                    </p>
                </>}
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

            <BlockMath math="p(x_{1:t}, m \mid z_{1:t}, u_{1:t}) = p(x_{1:t} \mid z_{1:t}, u_{1:t}) \prod_{k=1}^{N} p(m_k \mid x_{1:t}, z_{1:t})"/>
            <Terms items={[
                ["m_k", <T en={<>new term: position of landmark <InlineMath math="k"/>, one of <InlineMath math="N"/></>} ko={<>새로 추가된 항. landmark <InlineMath math="N"/>개 중 <InlineMath math="k"/>번째의 위치</>}/>],
                ["x_{1:t}", t("the trajectory, represented by samples", "trajectory. sample로 나타낸다")],
                ["p(m_k \\mid x_{1:t}, z_{1:t})", t("posterior of one landmark given the trajectory: two-dimensional, independent of the others", "trajectory가 주어졌을 때 landmark 하나의 posterior. 2차원이고 다른 landmark와 독립이다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The proof of the factorization, the weight of a particle and the tree that makes an update cost{" "}
                        <InlineMath math="O(\log N)"/> per particle are derived on the page of{" "}
                        <PageLink slug="fastslam_1">FastSLAM 1.0</PageLink>. It also measures the main weakness:
                        resampling removes particles together with their past, and after enough steps all particles
                        share the same early trajectory.
                    </p>
                    <p>
                        The benefit of a proposal that uses the measurement can be estimated in one dimension. With
                        motion noise variance 1 and a measurement of a well-known landmark with noise variance 0.01, the
                        useful region has standard deviation <InlineMath math="\sqrt{0.01/1.01} \approx 0.1"/>.
                        Samples from the motion model are ten times as widely spread, and most of them receive a
                        negligible weight.
                    </p>
                </>}
                ko={<>
                    <p>
                        분해의 증명, particle의 weight, 그리고 갱신 비용을 particle마다 <InlineMath math="O(\log N)"/>으로 줄이는 tree는{" "}
                        <PageLink slug="fastslam_1">FastSLAM 1.0</PageLink> 페이지에서 유도한다. 주된 약점도 그 페이지에서 측정한다. resampling은
                        particle을 그 과거와 함께 없애므로, 스텝이 충분히 지나면 모든 particle의 초반 trajectory가 같아진다.
                    </p>
                    <p>
                        관측을 쓰는 proposal의 이득은 1차원에서 어림할 수 있다. motion noise의 분산이 1이고, 위치를 잘 아는 landmark를 분산 0.01인
                        노이즈로 측정한다고 하자. 의미 있는 영역의 표준편차는 <InlineMath math="\sqrt{0.01/1.01} \approx 0.1"/>이다. motion
                        model에서 뽑은 sample은 이보다 열 배 넓게 퍼지므로 대부분 무시할 만한 weight를 받는다.
                    </p>
                </>}
            />

            <h2>{t("Grid Mapping with Rao-Blackwellized Particle Filters", "Grid Mapping with Rao-Blackwellized Particle Filters")}</h2>
            <T
                en={<p>
                    GMapping (Grisetti, Stachniss &amp; Burgard, 2007) replaces each particle's landmark list with an
                    occupancy grid. Every particle runs the known-pose mapping of the filtering section along its own
                    trajectory. Two techniques keep the number of particles small. The proposal distribution uses scan
                    matching, the subject of the registration section, to account for the latest scan. Resampling is
                    adaptive and happens only when the effective sample size drops below a threshold, which reduces
                    the risk of discarding good particles. The page <PageLink slug="gmapping"/> derives the proposal and
                    its weight and measures both techniques.
                </p>}
                ko={<p>
                    GMapping(Grisetti, Stachniss &amp; Burgard, 2007)은 particle마다 landmark 목록 대신 occupancy grid를 둔다.
                    각 particle은 자기 trajectory를 따라 filtering 섹션의 known-pose mapping을 수행한다. particle 수를 줄이기 위해
                    두 가지 기법을 쓴다. proposal distribution을 만들 때 registration 섹션에서 다루는 scan matching으로 최신 스캔을
                    반영한다. resampling은 effective sample size가 threshold 아래로 떨어질 때만 수행해 좋은 particle을 잃을 위험을
                    줄인다. proposal과 weight의 유도, 두 기법의 효과를 측정한 결과는 <PageLink slug="gmapping"/> 페이지에 있다.
                </p>}
            />

            <BlockMath math="N_{\text{eff}} = \frac{1}{\sum_{i=1}^{M} \bigl(\tilde w^{[i]}\bigr)^2}, \qquad 1 \le N_{\text{eff}} \le M"/>
            <Terms items={[
                ["N_{\\text{eff}}", <T en={<>new term: effective sample size: <InlineMath math="M"/> when all weights are equal, 1 when one particle holds all the weight. GMapping resamples when it falls below <InlineMath math="M/2"/></>} ko={<>새로 추가된 항. effective sample size. 모든 weight가 같으면 <InlineMath math="M"/>이고 particle 하나가 weight를 다 가지면 1이다. GMapping은 이 값이 <InlineMath math="M/2"/>보다 작아지면 resampling한다</>}/>],
                ["\\tilde w^{[i]}", <T en={<>new term: normalized weight of particle <InlineMath math="i"/></>} ko={<>새로 추가된 항. particle <InlineMath math="i"/>의 정규화한 weight</>}/>],
                ["M", t("new term: number of particles", "새로 추가된 항. particle 수")],
            ]}/>
            <T
                en={<>
                    <p>
                        With a grid the memory is <InlineMath math="M"/> maps, so the number of particles is the main
                        cost. A map of 200 × 200 m at 5 cm has 16 million cells. With one byte per cell, 30 particles
                        need 480 MB if every map is stored completely. This explains why the effort goes into a better
                        proposal rather than into more particles.
                    </p>
                </>}
                ko={<>
                    <p>
                        grid를 쓰면 지도 <InlineMath math="M"/>개를 저장해야 하므로 particle 수가 비용을 좌우한다. 200 × 200 m를 5 cm로 나눈 지도에는
                        셀이 1600만 개 있다. 셀마다 1바이트이고 모든 지도를 통째로 저장하면 particle 30개에 480 MB가 필요하다. particle을 늘리기보다
                        proposal을 개선하는 데 힘을 쏟는 이유다.
                    </p>
                </>}
            />

            <T
                en={<p>
                    A filter can also keep the map outside its state. FAST-LIO corrects one state with the distances of LiDAR
                    points to a map of points, and it computes the Kalman gain in a form whose cost depends on the size of the
                    state instead of the number of points. The form is derived in <PageLink slug="fast_lio"/>, in the section{" "}
                    <PageLink section="lidar_odometry"/>.
                </p>}
                ko={<p>
                    지도를 필터의 상태 밖에 둘 수도 있다. FAST-LIO는 LiDAR 점에서 점 지도까지의 거리로 상태 하나를 보정한다. 이때 Kalman gain을 점의 수가 아니라 상태의 크기에 따라 비용이 정해지는 식으로 계산한다. 이 식은{" "}
                    <PageLink section="lidar_odometry"/> 섹션의 <PageLink slug="fast_lio"/>에서 유도한다.
                </p>}
            />

            <h2>{t("Comparing the Approaches", "접근법 비교")}</h2>
            <table>
                <thead>
                <tr>
                    <th></th>
                    <th>{t("what is stored", "저장하는 것")}</th>
                    <th>{t("cost per observation", "관측당 비용")}</th>
                    <th>{t("main limitation", "주된 한계")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>EKF-SLAM</td>
                    <td>{t("one mean, one dense covariance", "평균 하나, dense covariance 하나")}</td>
                    <td><InlineMath math="O(N^2)"/></td>
                    <td>{t("linearization, one association hypothesis", "선형화, association 가설이 하나뿐")}</td>
                </tr>
                <tr>
                    <td>FastSLAM</td>
                    <td><T en={<><InlineMath math="M"/> trajectories, <InlineMath math="MN"/> small EKFs</>} ko={<>trajectory <InlineMath math="M"/>개, 작은 EKF <InlineMath math="MN"/>개</>}/></td>
                    <td><T en={<><InlineMath math="O(M)"/>, plus resampling</>} ko={<><InlineMath math="O(M)"/>, resampling 별도</>}/></td>
                    <td>{t("loss of particle diversity over long loops", "긴 loop에서 particle의 다양성 감소")}</td>
                </tr>
                <tr>
                    <td>GMapping</td>
                    <td><T en={<><InlineMath math="M"/> grids</>} ko={<>grid <InlineMath math="M"/>개</>}/></td>
                    <td><T en={<><InlineMath math="M"/> scan matches per scan</>} ko={<>스캔마다 scan matching <InlineMath math="M"/>번</>}/></td>
                    <td>{t("memory for the maps", "지도에 드는 메모리")}</td>
                </tr>
                </tbody>
            </table>

            <h2>References</h2>
            <ol>
                <li>
                    M. Montemerlo, S. Thrun, D. Koller, B. Wegbreit,{" "}
                    <a href="https://dblp.org/rec/conf/aaai/MontemerloTKW02" target="_blank" rel="noopener noreferrer">
                        <em>FastSLAM: A Factored Solution to the Simultaneous Localization and Mapping Problem</em>
                    </a>,
                    Proc. AAAI, 593–598, 2002 — the factorization and the tree of landmark filters.
                </li>
                <li>
                    M. Montemerlo, S. Thrun, D. Koller, B. Wegbreit,{" "}
                    <a href="https://ijcai.org/proceedings/2003/164" target="_blank" rel="noopener noreferrer">
                        <em>FastSLAM 2.0: An Improved Particle Filtering Algorithm for Simultaneous Localization and Mapping that Provably Converges</em>
                    </a>,
                    Proc. IJCAI, 2003 — the proposal that includes the current measurement.
                </li>
                <li>
                    G. Grisetti, C. Stachniss, W. Burgard,{" "}
                    <a href="https://doi.org/10.1109/TRO.2006.889486" target="_blank" rel="noopener noreferrer">
                        <em>Improved Techniques for Grid Mapping With Rao-Blackwellized Particle Filters</em>
                    </a>,
                    IEEE Transactions on Robotics 23(1):34–46, 2007 — GMapping.
                </li>
            </ol>

        </>
    )
}

export default FilterBased
