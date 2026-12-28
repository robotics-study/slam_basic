import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import Proof from "../../components/math/Proof";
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
                        this effect. Of these only EKF-SLAM is implemented on this site so far, and the other parts of
                        this page describe the theory.
                    </p>
                </>}
                ko={<>
                    <p>
                        필터는 이 적분을 한 스텝씩 수행해 online 문제를 푼다. 적분에는 대가가 따른다. 같은 과거 pose에서 본 두 landmark는 그 pose를 알면 독립이지만,
                        pose를 적분해 없애고 나면 서로 의존한다. EKF-SLAM의 covariance가 채워지는 이유다. 아래의 방법들은 이 효과를 피하거나 줄이는 방식이 서로 다르다.
                        이 가운데 지금 이 사이트에 구현되어 있는 것은 EKF-SLAM뿐이고, 나머지는 이론을 설명한다.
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
            <Proof title={t("Proof of the factorization", "분해의 증명")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> The landmarks are independent a priori, they do not move,
                            and each observation involves one landmark, whose identity <InlineMath math="k"/> is
                            known.
                        </p>
                        <p>
                            <strong>Induction.</strong> The first factor is the chain rule, so it remains to show that{" "}
                            <InlineMath math="p(m \mid x_{1:t}, z_{1:t})"/> is a product. At{" "}
                            <InlineMath math="t = 0"/> it is the product of the priors. Suppose it holds at{" "}
                            <InlineMath math="t-1"/> and that <InlineMath math="z_t"/> observes landmark{" "}
                            <InlineMath math="k"/>. Knowing the new pose <InlineMath math="x_t"/> without the
                            observation says nothing about the map, so by Bayes' theorem
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> landmark들은 사전에 서로 독립이고 움직이지 않으며, 관측 하나는 landmark 하나에 관한 것이고 그 번호{" "}
                            <InlineMath math="k"/>를 안다.
                        </p>
                        <p>
                            <strong>귀납법.</strong> 첫 인수는 확률의 연쇄 법칙이므로, <InlineMath math="p(m \mid x_{1:t}, z_{1:t})"/>가
                            곱으로 쓰이는 것만 보이면 된다. <InlineMath math="t = 0"/>에서는 prior의 곱이다. <InlineMath math="t-1"/>에서
                            성립하고 <InlineMath math="z_t"/>가 landmark <InlineMath math="k"/>의 관측이라고 하자. 관측 없이 새 pose{" "}
                            <InlineMath math="x_t"/>만 안다고 해서 지도에 대해 알게 되는 것은 없으므로, Bayes 정리에 따라 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} p(m \mid x_{1:t}, z_{1:t}) &\propto p(z_t \mid x_t, m_k)\prod_{j} p(m_j \mid x_{1:t-1}, z_{1:t-1}) \\[6pt] &= \underbrace{p(z_t \mid x_t, m_k)\,p(m_k \mid x_{1:t-1}, z_{1:t-1})}_{\text{depends on } m_k \text{ only}}\ \prod_{j \ne k} p(m_j \mid x_{1:t-1}, z_{1:t-1}) \end{aligned}"/>
                <Terms items={[
                    ["z_t", <T en={<>the new observation, which depends only on <InlineMath math="x_t"/> and <InlineMath math="m_k"/></>} ko={<>새 관측. <InlineMath math="x_t"/>와 <InlineMath math="m_k"/>에만 의존한다</>}/>],
                    ["m_j", <T en={<>position of landmark <InlineMath math="j"/></>} ko={<>landmark <InlineMath math="j"/>의 위치</>}/>],
                    ["x_{1:t}", t("the trajectory, a fixed condition here", "trajectory. 여기서는 고정된 조건이다")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The result is again a product with one factor per landmark, and only the factor of the
                            observed landmark has changed. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            Sampling only <InlineMath math="x_{1:t}"/> is also statistically better than sampling the
                            pair <InlineMath math="(x_{1:t}, m)"/>. For any function <InlineMath math="f"/> the law of
                            total variance gives{" "}
                            <InlineMath math="\operatorname{Var}[f] = \operatorname{Var}\bigl[E[f \mid x_{1:t}]\bigr] + E\bigl[\operatorname{Var}[f \mid x_{1:t}]\bigr]"/>.
                            Computing the inner expectation exactly leaves only the first term.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            결과는 다시 landmark마다 인수가 하나인 곱이고, 바뀐 것은 관측한 landmark의 인수뿐이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <InlineMath math="x_{1:t}"/>만 sampling하는 것은 <InlineMath math="(x_{1:t}, m)"/>을 함께
                            sampling하는 것보다 통계적으로도 낫다. 임의의 함수 <InlineMath math="f"/>에 대해 전체 분산의 법칙은{" "}
                            <InlineMath math="\operatorname{Var}[f] = \operatorname{Var}\bigl[E[f \mid x_{1:t}]\bigr] + E\bigl[\operatorname{Var}[f \mid x_{1:t}]\bigr]"/>이다.
                            안쪽 기댓값을 정확히 계산하면 첫 항만 남는다.
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        In FastSLAM 1.0 the weight of a particle is the likelihood of the observation under that
                        particle's own map. The landmark position is not known exactly, so it is integrated out, which
                        gives the innovation covariance of its small EKF:
                    </p>
                </>}
                ko={<>
                    <p>
                        FastSLAM 1.0에서 particle의 weight는 그 particle이 가진 지도에서 관측이 나올 likelihood다. landmark의 위치도 정확히
                        모르므로 적분해 없애며, 그 결과로 작은 EKF의 innovation covariance가 나온다.
                    </p>
                </>}
            />
            <BlockMath math="w^{[i]} \propto \int p(z_t \mid x_t^{[i]}, m_k)\,\mathcal N(m_k;\ \mu_k^{[i]}, \Sigma_k^{[i]})\,dm_k \approx \mathcal N\bigl(z_t;\ \hat z^{[i]},\ S^{[i]}\bigr), \qquad S^{[i]} = B\,\Sigma_k^{[i]} B^\top + R"/>
            <Terms items={[
                ["w^{[i]}", <T en={<>new term: weight of particle <InlineMath math="i"/></>} ko={<>새로 추가된 항. particle <InlineMath math="i"/>의 weight</>}/>],
                ["\\mu_k^{[i]},\\ \\Sigma_k^{[i]}", <T en={<>new term: mean and covariance of landmark <InlineMath math="k"/> in the map of particle <InlineMath math="i"/></>} ko={<>새로 추가된 항. particle <InlineMath math="i"/>의 지도에서 landmark <InlineMath math="k"/>의 평균과 covariance</>}/>],
                ["\\hat z^{[i]}", <T en={<>new term: the observation predicted from the pose and the map of particle <InlineMath math="i"/></>} ko={<>새로 추가된 항. particle <InlineMath math="i"/>의 pose와 지도로 예측한 관측</>}/>],
                ["B,\\ R", t("Jacobian of the measurement with respect to the landmark and the measurement noise covariance", "landmark에 대한 measurement Jacobian과 measurement noise covariance")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> On a line, two particles are at <InlineMath math="x = 1.0"/> and{" "}
                        <InlineMath math="x = 1.5"/>. Both have the landmark at{" "}
                        <InlineMath math="\mathcal N(4, 0.5)"/>, and the measured distance is{" "}
                        <InlineMath math="z = 2.6"/> with <InlineMath math="R = 0.5"/>. The predictions are 3.0 and
                        2.5, and <InlineMath math="S = 0.5 + 0.5 = 1"/>. The likelihoods are proportional to{" "}
                        <InlineMath math="e^{-0.4^2/2} = 0.923"/> and <InlineMath math="e^{-0.1^2/2} = 0.995"/>, and
                        normalized weights are 0.481 and 0.519. The gain is <InlineMath math="K = 0.5/1 = 0.5"/>, so
                        the landmark moves to <InlineMath math="4 - 0.5\cdot0.4 = 3.80"/> in the first map and to{" "}
                        <InlineMath math="4 + 0.5\cdot0.1 = 4.05"/> in the second, with variance 0.25 in both. Each
                        particle now has its own map, and correlations between pose and landmark are expressed by the
                        differences between particles.
                    </p>
                    <p>
                        One update changes one 2×2 block per particle, so its cost does not depend on the size of the
                        covariance of the whole map. Copying maps during resampling costs <InlineMath math="O(N)"/>{" "}
                        per particle, which Montemerlo et al. (2002) reduce to <InlineMath math="O(\log N)"/> by
                        storing the landmarks in a binary tree and sharing the unchanged branches. The weakness is the
                        sampling of trajectories. Resampling removes particles together with their past, and after
                        enough steps all particles share the same early trajectory. If a long loop is closed after
                        that point, no particle remains that represents an alternative.
                    </p>
                    <p>
                        The benefit of a proposal that uses the measurement can be estimated in one dimension. With
                        motion noise variance 1 and a measurement of a well-known landmark with{" "}
                        <InlineMath math="R = 0.01"/>, the useful region has standard deviation{" "}
                        <InlineMath math="\sqrt{0.01/1.01} \approx 0.1"/>. Samples from the motion model are ten times
                        as widely spread, and most of them receive a negligible weight.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 직선 위에서 particle 두 개가 <InlineMath math="x = 1.0"/>과{" "}
                        <InlineMath math="x = 1.5"/>에 있다. 두 지도에서 landmark는 모두{" "}
                        <InlineMath math="\mathcal N(4, 0.5)"/>이고, 측정한 거리는 <InlineMath math="z = 2.6"/>,{" "}
                        <InlineMath math="R = 0.5"/>다. 예측은 3.0과 2.5이고 <InlineMath math="S = 0.5 + 0.5 = 1"/>이다.
                        likelihood는 <InlineMath math="e^{-0.4^2/2} = 0.923"/>과{" "}
                        <InlineMath math="e^{-0.1^2/2} = 0.995"/>에 비례하므로 정규화한 weight는 0.481과 0.519다. gain이{" "}
                        <InlineMath math="K = 0.5/1 = 0.5"/>이므로 landmark는 첫째 지도에서{" "}
                        <InlineMath math="4 - 0.5\cdot0.4 = 3.80"/>으로, 둘째 지도에서{" "}
                        <InlineMath math="4 + 0.5\cdot0.1 = 4.05"/>로 옮겨 가고 분산은 둘 다 0.25가 된다. 이제 particle마다 지도가 다르다.
                        pose와 landmark의 상관은 particle 사이의 차이로 표현된다.
                    </p>
                    <p>
                        update 한 번은 particle마다 2×2 블록 하나를 바꾸므로, 지도 전체의 covariance 크기와 비용이 무관하다. resampling에서 지도를 복사하는
                        비용은 particle마다 <InlineMath math="O(N)"/>이다. Montemerlo et al.(2002)은 landmark를 이진 트리에 저장하고 바뀌지
                        않은 가지를 공유해 이를 <InlineMath math="O(\log N)"/>으로 줄였다. 약점은 trajectory를 sampling한다는 데 있다.
                        resampling은 particle을 그 과거와 함께 없애므로, 스텝이 충분히 지나면 모든 particle의 초반 trajectory가 같아진다. 그 뒤에 긴
                        loop가 닫히면 다른 가능성을 나타내는 particle이 남아 있지 않다.
                    </p>
                    <p>
                        관측을 쓰는 proposal의 이득은 1차원에서 어림할 수 있다. motion noise의 분산이 1이고, 위치를 잘 아는 landmark를{" "}
                        <InlineMath math="R = 0.01"/>로 측정한다고 하자. 의미 있는 영역의 표준편차는{" "}
                        <InlineMath math="\sqrt{0.01/1.01} \approx 0.1"/>이다. motion model에서 뽑은 sample은 이보다 열 배 넓게 퍼지므로
                        대부분 무시할 만한 weight를 받는다.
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
            <T
                en={<>
                    <p>
                        The gain formula rests on an identity between two ways of writing the Kalman gain:
                    </p>
                </>}
                ko={<>
                    <p>
                        이 gain 식은 Kalman gain을 쓰는 두 방법이 같다는 항등식에 근거한다.
                    </p>
                </>}
            />
            <BlockMath math="P H^\top\bigl(H P H^\top + R\bigr)^{-1} = \bigl(H^\top R^{-1} H + P^{-1}\bigr)^{-1} H^\top R^{-1}"/>
            <Terms items={[
                ["P", t("n×n covariance of the predicted state", "예측한 상태의 n×n covariance")],
                ["H", t("m×n Jacobian of the residuals with respect to the state", "residual을 상태로 미분한 m×n Jacobian")],
                ["R", t("m×m measurement noise covariance, diagonal when the points are independent", "m×m measurement noise covariance. 점들이 독립이면 diagonal이다")],
            ]}/>
            <Proof title={t("Proof and cost", "증명과 비용")}>
                <T
                    en={<>
                        <p>
                            Expand the product <InlineMath math="H^\top R^{-1}(HPH^\top + R)"/> in two ways:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            곱 <InlineMath math="H^\top R^{-1}(HPH^\top + R)"/>을 두 가지로 묶는다.
                        </p>
                    </>}
                />
                <BlockMath math="H^\top R^{-1}\bigl(HPH^\top + R\bigr) = H^\top R^{-1}HPH^\top + H^\top = \bigl(H^\top R^{-1}H + P^{-1}\bigr)PH^\top"/>
                <Terms items={[
                    ["P,\\ H,\\ R", t("the state covariance, the residual Jacobian and the measurement noise covariance", "상태 covariance, residual Jacobian, measurement noise covariance")],
                ]}/>
                <T
                    en={<>
                        <p>
                            Both <InlineMath math="HPH^\top + R"/> and <InlineMath math="H^\top R^{-1}H + P^{-1}"/>{" "}
                            are positive definite. Multiplying by the inverse of the first from the right and by the
                            inverse of the second from the left gives the identity. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            The left form inverts an m×m matrix, where <InlineMath math="m"/> is the number of
                            measurements. The right form inverts two n×n matrices, and building{" "}
                            <InlineMath math="H^\top R^{-1}H"/> costs <InlineMath math="O(mn^2)"/> for diagonal{" "}
                            <InlineMath math="R"/>. With <InlineMath math="n = 18"/> state dimensions and{" "}
                            <InlineMath math="m = 1000"/> points, the matrix to factorize shrinks from 1000 × 1000 to
                            18 × 18.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="HPH^\top + R"/>과 <InlineMath math="H^\top R^{-1}H + P^{-1}"/>은 모두
                            positive definite다. 오른쪽에서 앞 행렬의 역행렬을, 왼쪽에서 뒤 행렬의 역행렬을 곱하면 항등식이 나온다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            왼쪽 식에서는 측정 수 <InlineMath math="m"/>에 대해 m×m 행렬의 역행렬을 구한다. 오른쪽 식에서는 n×n 행렬 두 개의 역행렬을 구하며,{" "}
                            <InlineMath math="R"/>이 diagonal이면 <InlineMath math="H^\top R^{-1}H"/>를 만드는 비용이{" "}
                            <InlineMath math="O(mn^2)"/>이다. 상태가 <InlineMath math="n = 18"/>차원이고 점이{" "}
                            <InlineMath math="m = 1000"/>개이면, 분해할 행렬이 1000 × 1000에서 18 × 18로 줄어든다.
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The filter is <em>iterated</em> because the residual depends on the pose through the matched
                        points. A single EKF update linearizes at the predicted state. The iterated version repeats
                        the linearization, and here also the matching, at the corrected state until the change is
                        small. For a fixed matching this is Gauss-Newton on the sum of the prior term and the
                        measurement terms.
                    </p>
                </>}
                ko={<>
                    <p>
                        필터가 <em>iterated</em>인 것은 residual이 짝지은 점을 통해 pose에 의존하기 때문이다. 보통의 EKF update는 예측한 상태에서 한 번
                        선형화한다. iterated EKF는 보정한 상태에서 선형화를 되풀이하며, 여기서는 짝짓기도 다시 한다. 변화가 작아지면 멈춘다. 짝을 고정하면 이는 prior 항과
                        측정 항의 합에 대한 Gauss-Newton과 같다.
                    </p>
                </>}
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
                <tr>
                    <td>FAST-LIO, FAST-LIO2</td>
                    <td>{t("one state, one point map", "상태 하나, 점 지도 하나")}</td>
                    <td><T en={<><InlineMath math="O(mn^2)"/> for <InlineMath math="m"/> points</>} ko={<>점 <InlineMath math="m"/>개에 <InlineMath math="O(mn^2)"/></>}/></td>
                    <td>{t("no loop closure in the odometry itself", "odometry 자체에는 loop closure가 없음")}</td>
                </tr>
                </tbody>
            </table>

            <h2>{t("References", "References")}</h2>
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
                <li>
                    W. Xu, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/LRA.2021.3064227" target="_blank" rel="noopener noreferrer">
                        <em>FAST-LIO: A Fast, Robust LiDAR-Inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter</em>
                    </a>,
                    IEEE Robotics and Automation Letters 6(2):3317–3324, 2021.
                </li>
                <li>
                    W. Xu, Y. Cai, D. He, J. Lin, F. Zhang,{" "}
                    <a href="https://doi.org/10.1109/TRO.2022.3141876" target="_blank" rel="noopener noreferrer">
                        <em>FAST-LIO2: Fast Direct LiDAR-Inertial Odometry</em>
                    </a>,
                    IEEE Transactions on Robotics 38(4):2053–2073, 2022.
                </li>
            </ol>

        </>
    )
}

export default FilterBased
