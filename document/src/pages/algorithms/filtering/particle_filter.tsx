import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runParticleFilter} from "../../../libs/algorithms/particle-filter";
import pyImpl from "../../../../../python/slam/filtering/particle_filter.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/particle_filter.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/particle_filter.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const ParticleFilterPage = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The histogram filter could store one probability per state because free cells × heading bins can be
                    enumerated. A continuous pose <InlineMath math="(x, y, \theta)"/> cannot. The recursive Bayes filter
                    does not require a discrete state, though. It only needs some way to represent the belief, and the
                    particle filter uses <InlineMath math="N"/> weighted samples, each of them one pose hypothesis. The
                    rest is unchanged: predict moves every hypothesis through the motion model, and update multiplies in
                    the sensor likelihood, computed with the same beam model as the simulator but at each particle's own
                    pose. This page treats <strong>local</strong> localization. The prior is uniform over one declared
                    cell, and the heading is completely unknown. The number of particles is fixed. If it is too small,
                    there may be no particle near the true pose at all (particle deprivation). Choosing the number at every step is the subject
                    of the next page (MCL with KLD-sampling).
                </p>}
                ko={<p>
                    histogram filter가 상태마다 확률을 저장할 수 있었던 것은 free cell × heading bin을 모두 열거할 수 있었기
                    때문이다. 연속 pose <InlineMath math="(x, y, \theta)"/>는 열거할 수 없다. 하지만 recursive Bayes filter에
                    이산 상태가 꼭 필요한 것은 아니다. belief를 나타낼 방법만 있으면 된다. particle filter는 이를 weighted
                    sample <InlineMath math="N"/>개로 나타내고, sample 하나가 pose 가설 하나가 된다. 나머지는 같다. predict는
                    모든 가설을 motion model에 통과시키고, update는 센서 likelihood를 곱한다. likelihood는 시뮬레이터와 같은 빔 모델을
                    particle 각자의 pose에서 계산한 값이다. 이 페이지는 <strong>local</strong> localization을 다룬다.
                    prior는 선언된 셀 하나 안에서 균일하고 heading은 전혀 모른다. particle 수는 고정이며, 너무 적으면 true
                    pose 근처에 particle이 하나도 없을 수 있다(particle deprivation). particle 수를 스텝마다 정하는 방법은 다음 페이지(KLD-sampling을
                    쓰는 MCL)에서 다룬다.
                </p>}
            />

            <h2>{t("Representing the Belief with Samples", "Sample로 나타낸 belief")}</h2>
            <T
                en={<>
                    <p>
                        The histogram filter's belief was a table with one probability per free cell × heading bin. That
                        works because a lattice is <em>enumerable</em>. A pose has three continuous coordinates, and no
                        table covers all of them. The recursion needs a representation that can be (a) pushed through the
                        motion model and (b) multiplied by the likelihood. Weighted samples allow both:
                    </p>
                    <BlockMath math="\mathrm{bel}_t(x) \;\approx\; \sum_{i=1}^{N} w^i_t\, \delta(x - x^i_t)"/>
                    <p>
                        Prediction needs no discretization. Each sample is moved by the command plus its own noise draw.
                        Because the proposal distribution is the motion model itself, this version is called the{" "}
                        <strong>bootstrap</strong> filter. Expectations become weighted sums, as the pose estimate in the next section shows. The drawback is that finitely many samples cover the state space only by chance, and
                        a hypothesis survives only if its predicted scan resembles the observed one. The cost per step is{" "}
                        <InlineMath math="O(N \cdot K)"/> raycasts for <InlineMath math="K"/> beams. The number of raycasts
                        does not depend on the size of the map, unlike the state count of the histogram filter.
                    </p>
                </>}
                ko={<>
                    <p>
                        histogram filter의 belief는 free cell × heading bin마다 확률 하나를 담은 표였다. grid를{" "}
                        <em>열거할 수 있어서</em> 가능한 방법이다. pose는 연속 좌표 세 개로 이루어지므로 표로 전부 덮을 수
                        없다. 재귀에 필요한 것은 (a) motion model에 통과시킬 수 있고 (b) likelihood를 곱할 수 있는 표현이다. weighted
                        sample은 둘 다 가능하다.
                    </p>
                    <BlockMath math="\mathrm{bel}_t(x) \;\approx\; \sum_{i=1}^{N} w^i_t\, \delta(x - x^i_t)"/>
                    <p>
                        예측에는 이산화가 필요 없다. 각 sample을 명령과 자기 몫의 노이즈만큼 옮기면 된다. proposal distribution으로 motion
                        model을 그대로 쓰는 이 방식을 <strong>bootstrap</strong> filter라고 부른다. 기댓값은 가중합이 되며,
                        다음 절의 추정값 계산이 그 예다. 단점은 유한한 sample이 상태 공간을 우연에 의존해 덮는다는 것이다.
                        가설은 예측한 스캔이 관측과 비슷할 때만 살아남는다. 스텝당 비용은 빔이 <InlineMath math="K"/>개일
                        때 raycast <InlineMath math="O(N \cdot K)"/>번이다. histogram filter의 상태 수와 달리 raycast
                        횟수는 지도 크기와 무관하다.
                    </p>
                </>}
            />

            <h2>{t("The Bootstrap Filter", "Bootstrap Filter")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Predict.</strong> Every particle is moved by the command plus its own noise, three Gaussian
                        draws per particle:
                    </p>
                    <BlockMath math="x^i \leftarrow x^i \oplus (u + \varepsilon),\qquad \varepsilon \sim \mathcal{N}(0,\ \operatorname{diag}(\sigma_{xy}^2,\ \sigma_\theta^2))"/>
                    <p>
                        The odometry of this scenario is noiseless (<InlineMath math="\sigma_{xy}=\sigma_\theta=0"/> on the
                        simulator side). The motion noise exists only in the filter's model. It is still needed, because it
                        spreads the particles again after resampling has produced identical copies.
                    </p>
                    <p>
                        <strong>Update.</strong> The scan points are end points in the robot frame. Each is converted to
                        polar form, and every particle runs the simulator's raycast from its own pose:
                    </p>
                    <BlockMath math="r = \sqrt{z_x^2 + z_y^2},\qquad \beta = \operatorname{atan2}(z_y, z_x),\qquad ll^i = \sum_{\text{beams}} -\tfrac{1}{2}\left(\frac{r - e(x^i,\ \theta^i + \beta)}{\sigma_r}\right)^2"/>
                    <p>
                        If the ray cast from the particle hits nothing, the expected range is the sentinel{" "}
                        <InlineMath math="e = \text{range}_{\max} + \mathrm{res}"/>. A point was observed where this particle
                        expects open space, so it receives a large penalty. The weights are then multiplied by the shifted
                        likelihood and normalized:
                    </p>
                    <BlockMath math="w^i \leftarrow \frac{w^i \exp(ll^i - m)}{\sum_j w^j \exp(ll^j - m)},\qquad m = \max_j ll^j"/>
                    <p>
                        After subtracting <InlineMath math="m"/>, every factor is <InlineMath math="\le 1"/> and the factor
                        of the best particle is 1, so the exponentials cannot overflow. If the sum is nevertheless zero, it
                        cannot be normalized and the belief is left unchanged.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Predict.</strong> 모든 particle을 명령과 각자의 노이즈만큼 옮긴다. 노이즈는 particle마다 Gaussian에서
                        세 번 뽑는다.
                    </p>
                    <BlockMath math="x^i \leftarrow x^i \oplus (u + \varepsilon),\qquad \varepsilon \sim \mathcal{N}(0,\ \operatorname{diag}(\sigma_{xy}^2,\ \sigma_\theta^2))"/>
                    <p>
                        이 시나리오의 odometry에는 노이즈가 없다(시뮬레이터 쪽{" "}
                        <InlineMath math="\sigma_{xy}=\sigma_\theta=0"/>). motion noise는 필터의 모델에만 있다. 그래도 이
                        노이즈는 필요하다. resampling으로 똑같은 particle이 여러 개 생긴 뒤 이들을 다시 퍼뜨리는 역할을 한다.
                    </p>
                    <p>
                        <strong>Update.</strong> 스캔 점은 robot frame의 끝점이다. 각 점을 극좌표로 바꾸고, particle마다 자기
                        pose에서 시뮬레이터와 같은 raycast를 한다.
                    </p>
                    <BlockMath math="r = \sqrt{z_x^2 + z_y^2},\qquad \beta = \operatorname{atan2}(z_y, z_x),\qquad ll^i = \sum_{\text{beams}} -\tfrac{1}{2}\left(\frac{r - e(x^i,\ \theta^i + \beta)}{\sigma_r}\right)^2"/>
                    <p>
                        particle에서 쏜 광선이 아무것도 맞히지 못하면 예상 거리로 sentinel{" "}
                        <InlineMath math="e = \text{range}_{\max} + \mathrm{res}"/>를 쓴다. 이 particle이 free space로 예상한 곳에서
                        점이 관측된 것이므로 큰 penalty를 받는다. 이어서 최댓값을 뺀 likelihood를 weight에 곱하고 정규화한다.
                    </p>
                    <BlockMath math="w^i \leftarrow \frac{w^i \exp(ll^i - m)}{\sum_j w^j \exp(ll^j - m)},\qquad m = \max_j ll^j"/>
                    <p>
                        <InlineMath math="m"/>을 빼면 모든 인자가 <InlineMath math="\le 1"/>이고 가장 좋은 particle의 인자는 1이
                        되므로 지수 계산이 overflow하지 않는다. 그래도 합이 0이면 정규화할 수 없으므로 belief를 바꾸지 않고
                        그대로 둔다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        <strong>Pose estimate.</strong> Position is the weighted mean and heading is the circular mean. An
                        arithmetic mean of angles fails at the <InlineMath math="\pm\pi"/> boundary. For example, the mean of{" "}
                        <InlineMath math="3.1"/> and <InlineMath math="-3.1"/> is <InlineMath math="0"/>, which points east
                        although both hypotheses point west. The heading is therefore computed from the sums of sines and
                        cosines:
                    </p>
                    <BlockMath math="\hat x = \sum_i w^i x^i,\qquad \hat\theta = \operatorname{atan2}\Big(\sum_i w^i \sin\theta^i,\ \sum_i w^i \cos\theta^i\Big)"/>
                    <p>
                        The spread is the weighted standard deviation of <InlineMath math="x"/>, <InlineMath math="y"/> and{" "}
                        <InlineMath math="\theta"/>. Heading deviations go through{" "}
                        <InlineMath math="\operatorname{wrap}"/> first, so crossing the boundary does not inflate them. The
                        three values <InlineMath math="[\sigma_x,\ \sigma_y,\ \sigma_\theta]"/> are reported with the pose.
                        When the cloud is bimodal, a large <InlineMath math="\sigma_\theta"/> shows that the heading is still
                        undecided.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Pose estimate.</strong> 위치는 가중 평균, heading은 circular mean으로 구한다. 각도를 산술 평균하면{" "}
                        <InlineMath math="\pm\pi"/> 경계에서 잘못된 값이 나온다. 예를 들어 <InlineMath math="3.1"/>과{" "}
                        <InlineMath math="-3.1"/>은 둘 다 서쪽을 가리키지만 평균은 동쪽인 <InlineMath math="0"/>이다. 그래서
                        heading은 sin과 cos의 합으로 계산한다.
                    </p>
                    <BlockMath math="\hat x = \sum_i w^i x^i,\qquad \hat\theta = \operatorname{atan2}\Big(\sum_i w^i \sin\theta^i,\ \sum_i w^i \cos\theta^i\Big)"/>
                    <p>
                        퍼짐은 <InlineMath math="x"/>, <InlineMath math="y"/>, <InlineMath math="\theta"/>의 가중 표준편차로
                        나타낸다. heading의 편차는 먼저 <InlineMath math="\operatorname{wrap}"/>을 거치므로 경계를 넘어도
                        값이 부풀지 않는다. 이 세 값 <InlineMath math="[\sigma_x,\ \sigma_y,\ \sigma_\theta]"/>를 pose와 함께
                        출력한다. particle이 두 무리로 나뉘어 있으면 <InlineMath math="\sigma_\theta"/>가 커서 방향이 아직 정해지지
                        않았음을 알 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Systematic Resampling", "Systematic Resampling")}</h2>
            <T
                en={<>
                    <p>
                        Without resampling, weight degeneracy occurs: after a few steps nearly all the weight sits on one
                        particle and the others contribute nothing. The effective sample size measures how concentrated the
                        weights are, and the filter resamples only when it falls below half the number of particles:
                    </p>
                    <BlockMath math="\mathrm{ESS} = \frac{1}{\sum_i (w^i)^2},\qquad \text{resample when } \mathrm{ESS} < \frac{N}{2}"/>
                    <p>
                        The resampler is <em>systematic</em> rather than multinomial. A single uniform draw{" "}
                        <InlineMath math="u \in [0, 1/N)"/> fixes the evenly spaced thresholds{" "}
                        <InlineMath math="u + j/N"/>, and the ancestors are found by walking along the cumulative weights and
                        advancing while the threshold is <InlineMath math="\gt;"/> the running sum. One draw places a
                        threshold in every stratum of <InlineMath math="[0,1)"/>, which usually gives a smaller variance than
                        independent multinomial draws. Afterward every weight is <InlineMath math="1/N"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        resampling을 하지 않으면 weight degeneracy가 생긴다. 몇 스텝만 지나도 거의 모든 weight가 particle 하나에 몰리고
                        나머지는 추정에 기여하지 못한다. Weight가 몰린 정도는 effective sample size(ESS)로 잰다. 이
                        값이 particle 수의 절반 아래로 떨어질 때만 resampling한다.
                    </p>
                    <BlockMath math="\mathrm{ESS} = \frac{1}{\sum_i (w^i)^2},\qquad \text{resample when } \mathrm{ESS} < \frac{N}{2}"/>
                    <p>
                        resampling에는 multinomial 대신 <em>systematic</em> 방식을 쓴다. 균일 난수{" "}
                        <InlineMath math="u \in [0, 1/N)"/> 하나로 등간격 threshold <InlineMath math="u + j/N"/>이 모두 정해진다.
                        누적 weight를 따라가면서 threshold가 누적합보다 크면(<InlineMath math="\gt;"/>) 다음 particle로 넘어가는
                        식으로 ancestor를 고른다. 난수 하나로 <InlineMath math="[0,1)"/>의 모든 구간에 threshold가 하나씩 놓이므로,
                        대개 독립적으로 뽑는 multinomial 방식보다 분산이 작다. resampling이 끝나면 weight는 모두{" "}
                        <InlineMath math="1/N"/>이 된다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (ESS bounds)", "명제 (ESS의 범위)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> For weights summing to 1,{" "}
                            <InlineMath math="1 \le \mathrm{ESS} \le N"/>. The left equality holds iff one particle has all
                            the weight, and the right one iff all weights are equal.
                        </p>
                        <p>
                            <strong>Proof.</strong> Since <InlineMath math="w^i \le 1"/>, we have{" "}
                            <InlineMath math="(w^i)^2 \le w^i"/> and hence <InlineMath math="\sum (w^i)^2 \le 1"/>, which
                            gives <InlineMath math="\mathrm{ESS} \ge 1"/>. Applying Cauchy–Schwarz to{" "}
                            <InlineMath math="1 = \sum w^i \cdot 1"/> gives{" "}
                            <InlineMath math="1 \le N \sum (w^i)^2"/>, so <InlineMath math="\mathrm{ESS} \le N"/>. The
                            equality conditions of the claim are those of the two inequalities. In particular, a cloud with
                            uniform weights never satisfies <InlineMath math="\ \mathrm{ESS} < N/2"/> and is never
                            resampled. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 합이 1인 weight에 대해{" "}
                            <InlineMath math="1 \le \mathrm{ESS} \le N"/>이다. 왼쪽 등호는 particle 하나가 weight를 모두 가질
                            때, 오른쪽 등호는 모든 weight가 같을 때만 성립한다.
                        </p>
                        <p>
                            <strong>증명.</strong> <InlineMath math="w^i \le 1"/>이므로{" "}
                            <InlineMath math="(w^i)^2 \le w^i"/>이고, 따라서 <InlineMath math="\sum (w^i)^2 \le 1"/>에서{" "}
                            <InlineMath math="\mathrm{ESS} \ge 1"/>을 얻는다. <InlineMath math="1 = \sum w^i \cdot 1"/>에
                            Cauchy–Schwarz 부등식을 적용하면 <InlineMath math="1 \le N \sum (w^i)^2"/>이므로{" "}
                            <InlineMath math="\mathrm{ESS} \le N"/>이다. 등호 조건은 두 부등식의 등호 조건에서 나온다. 특히
                            weight가 균일하면 <InlineMath math="\ \mathrm{ESS} < N/2"/>를 만족할 수 없으므로 resampling이
                            일어나지 않는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Why σ Is Large Here", "σ를 크게 잡은 이유")}</h2>
            <T
                en={<>
                    <p>
                        This scenario uses <InlineMath math="\sigma_r = 0.3"/>, six times the beam noise of the histogram
                        filter and grid mapping pages. The large value is deliberate. When{" "}
                        <InlineMath math="\sigma_r"/> is small, a particle survives a scan only if its predicted ranges agree
                        with the observed ones to within a few centimeters on every beam. Samples drawn uniformly over
                        (cell × full heading) rarely land that close to the truth. The filter then follows whichever particle happened to be closest, and the result changes with the seed. With coarse sampling, one needs
                        a broad likelihood, more particles, or a better proposal distribution.
                    </p>
                    <p>
                        A broad likelihood has a cost. It gives similar scores to all particles near the truth, so the
                        position error does not go much below the order of{" "}
                        <InlineMath math="\sigma_r/\sqrt{k}"/> for <InlineMath math="k"/> informative beams (the demo's ATE is
                        about 0.057 m). Directions the forward fan does not constrain also stay spread out. At{" "}
                        <InlineMath math="t=0"/> the demo keeps particles facing both east and west (42 distinct particles after
                        resampling, heading std ≈ 1.36 rad). The first <em>eastward move</em> eliminates the west-facing ones.
                        Only one distinct particle is left after that resampling step, so the reported covariance drops to
                        rounding error. The motion noise <InlineMath math="\sigma_{xy}"/> and{" "}
                        <InlineMath math="\sigma_\theta"/> then spreads the particles again and tracking continues. Changing{" "}
                        <code>n_particles</code> hardly affects the metrics, because the likelihood limits the accuracy here
                        and not <InlineMath math="N"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 시나리오는 <InlineMath math="\sigma_r = 0.3"/>을 쓴다. histogram filter와 grid mapping 페이지의 빔
                        노이즈보다 여섯 배 크다. 일부러 크게 잡은 값이다. <InlineMath math="\sigma_r"/>이 작으면 모든 빔에서
                        예측 거리가 관측과 몇 cm 안으로 맞는 particle만 살아남는다. (셀 × 전체 heading)에서 균일하게 뽑은 sample이
                        참값에 그만큼 가까이 놓이는 일은 드물다. 그러면 필터는 우연히 가장 가까웠던 particle만 따라가고, 결과가
                        시드에 따라 달라진다. sample이 드물게 놓이면 likelihood를 넓게 잡거나, particle을 늘리거나, 더 좋은 proposal distribution을 써야 한다.
                    </p>
                    <p>
                        likelihood를 넓게 잡으면 손해도 있다. 참값 근처의 particle들이 모두 비슷한 점수를 받으므로, 유효한 빔이{" "}
                        <InlineMath math="k"/>개일 때 위치 오차는 대략 <InlineMath math="\sigma_r/\sqrt{k}"/> 수준보다 크게
                        줄지 않는다(demo의 ATE는 약 0.057 m). 전방 부채꼴 스캔으로 정해지지 않는 방향의 퍼짐도 남는다. demo의{" "}
                        <InlineMath math="t=0"/>에는 동쪽을 보는 particle과 서쪽을 보는 particle이 함께 남아 있다(resampling 후 서로
                        다른 particle 42개, heading 표준편차 ≈ 1.36 rad). 첫 <em>동쪽 이동</em>에서 서쪽을 보는 particle이 제거된다.
                        이때 resampling 후 남는 서로 다른 particle이 하나뿐이어서 covariance는 반올림 오차 수준으로 떨어진다. 그 뒤로는
                        motion noise <InlineMath math="\sigma_{xy}"/>, <InlineMath math="\sigma_\theta"/>가 particle을 다시
                        퍼뜨리며 tracking이 이어진다. <code>n_particles</code>를 바꿔도 지표는 거의 변하지 않는다. 여기서 정확도를
                        제한하는 것은 <InlineMath math="N"/>이 아니라 likelihood이기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each step runs predict, update, resampling if needed, and the pose estimate. Step 0 has no motion command and
                    starts from the update.
                </p>}
                ko={<p>
                    스텝마다 predict, update, 필요하면 resampling, pose 추정값 계산을 차례로 수행한다. 스텝 0에는 이동 명령이 없으므로
                    update부터 시작한다.
                </p>}
            />
            <Pseudocode code={`init: for i = 1..N:
      x^i ← ox + (col₀ + u₁)·res          # the declared start cell, uniform inside it
      y^i ← oy + (h − 1 − row₀ + u₂)·res
      θ^i ← u₃·2π − π                     # heading: everything from −π to π
      w^i ← 1/N

predict(u):                                            # move every particle by the command
    for i = 1..N: ε ~ N(0, diag(σ_xy², σ_θ²)); x^i ← x^i ⊕ (u + ε)

update(z₁ … z_K):                                      # t = 0 has no u: the scan alone sets the weights
    for each point z in scan order: r ← √(zx² + zy²); β ← atan2(zy, zx)
    for i = 1..N: ll^i ← Σ_beams −½·((r − raycast(x^i, y^i, θ^i + β)) / σ_r)²   # miss → sentinel
    m ← max over i of ll^i
    total ← Σ w^i · exp(ll^i − m); if total ≠ 0: w^i ← w^i · exp(ll^i − m) / total

resample_if_effective():                               # systematic (low-variance) resampling
    if 1/Σ(w^i)² < N/2:
        u ← uniform(0,1) · (1/N); c ← w¹; i ← 1
        for j = 1..N: while i < N and u > c: i ← i+1; c ← c + w^i
                      copy particle i into slot j; u ← u + 1/N
        every w^j ← 1/N

estimate: x̂ ← Σ w·x; ŷ ← Σ w·y; θ̂ ← atan2(Σ w·sin θ, Σ w·cos θ)
         spread = population std (θ deviations wrapped); emit pose+cov, then the cloud`}/>
            <T
                en={<ol>
                    <li><strong>Prior.</strong> Uniform over the declared start cell × full heading. The position is known
                        to within a cell and the heading not at all. Each particle takes three draws, and all weights are{" "}
                        <InlineMath math="1/N"/>.</li>
                    <li><strong>Likelihood.</strong> It uses the simulator's DDA raycast, run from the particle's pose along{" "}
                        <InlineMath math="\theta^i + \beta"/>. A ray that hits nothing uses the sentinel{" "}
                        <InlineMath math="\text{range}_{\max}+\mathrm{res}"/>.</li>
                    <li><strong>Resampling.</strong> It does not happen at every step, only when ESS drops below{" "}
                        <InlineMath math="N/2"/>. One uniform draw determines all the thresholds.</li>
                    <li><strong>Output.</strong> The pose with its standard deviations, followed by the particles{" "}
                        ([x, y, θ, w] each) of the same step.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Prior.</strong> 선언된 출발 셀 × 전체 heading에서 균일하다. 위치는 셀 하나 범위로 알고,
                        방향은 전혀 모른다. particle마다 난수를 세 번 뽑으며 weight는 모두 <InlineMath math="1/N"/>이다.</li>
                    <li><strong>Likelihood.</strong> 시뮬레이터와 같은 DDA raycast를 particle의 pose에서{" "}
                        <InlineMath math="\theta^i + \beta"/> 방향으로 수행한다. 아무것도 맞히지 못하면 sentinel{" "}
                        <InlineMath math="\text{range}_{\max}+\mathrm{res}"/>를 예상 거리로 쓴다.</li>
                    <li><strong>Resampling.</strong> 매 스텝 하지 않고 ESS가 <InlineMath math="N/2"/> 아래로 떨어질 때만 한다.
                        균일 난수 하나가 모든 threshold를 정한다.</li>
                    <li><strong>출력.</strong> pose와 표준편차를 먼저 내보내고, 같은 스텝의 particle 목록(particle마다{" "}
                        [x, y, θ, w])을 이어서 내보낸다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the estimator in your browser. Drag cells to draw or erase walls. The scans
                        change and the estimator runs again from step 0. The dots are particles, colored by{" "}
                        <InlineMath math="w \cdot N"/>: heavy ones are dark blue and light ones fade out. The teal line is
                        the estimated trajectory. The surroundings of the start cell are point-symmetric, so at{" "}
                        <InlineMath math="t=0"/> particles in both directions survive (42 distinct particles, heading std ≈
                        1.36 rad). The first eastward move eliminates the west-facing group, and the rest of the run is
                        tracking with <code>ate_rmse</code> ≈ 0.057. The large <code>rpe_rmse</code> (≈1.05) comes mostly from
                        the heading jump at the moment that group disappears, not from tracking error.
                    </p>
                    <p>
                        The chip changes <code>n_particles</code>. The metrics hardly differ between 150 and 500, for the
                        reason given in the section on σ.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 이 추정기를 브라우저에서 실행한다. 셀을 드래그해 벽을 그리거나 지우면 스캔이 바뀌고
                        추정이 스텝 0부터 다시 돈다. 점은 particle이고 색은 <InlineMath math="w \cdot N"/>을 나타낸다. Weight가
                        크면 진한 파랑이고 작으면 흐려진다. 청록색 선은 추정 trajectory다. 출발 셀 주변이 점대칭이라{" "}
                        <InlineMath math="t=0"/>에는 두 방향의 particle이 모두 살아남는다(서로 다른 particle 42개, heading 표준편차 ≈
                        1.36 rad). 첫 동쪽 이동에서 서쪽을 보는 무리가 제거되고, 이후로는 tracking이 이어진다(
                        <code>ate_rmse</code> ≈ 0.057). <code>rpe_rmse</code>가 큰 것(≈1.05)은 tracking 오차보다는 그 무리가
                        사라지는 순간 추정 heading이 크게 바뀌기 때문이다.
                    </p>
                    <p>
                        칩으로 <code>n_particles</code>를 바꿀 수 있다. σ를 다룬 절에서 설명한 이유로 150과 500의 지표는 거의
                        같다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "corridor03_drift"}]}
                run={runParticleFilter}
                params={{n_particles: 500, x0: 4.25, y0: 1.75, range_max: 2.5, sigma_range: 0.3, sigma_xy: 0.05, sigma_theta: 0.05, seed: 42}}
                chips={[{key: "n_particles", values: [150, 500]}]}
                label={t(
                    "Particle filter: dots are particles colored by w·N. The west-facing group disappears at the first move.",
                    "particle filter: 점은 particle, 색은 w·N을 나타낸다. 첫 이동에서 서쪽을 보는 무리가 사라진다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both draw random numbers in the same order from the
                    same generator, so the same seed gives the same particles. The sandbox above runs a TypeScript version of
                    the same algorithm. The seed comes from the scenario. The simulator and the filter use the same value but
                    separate random streams.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 난수 생성기에서 같은 순서로 난수를 뽑으므로, 시드가 같으면 particle도
                    같다. 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴 것이다. 시드는 시나리오에서 가져온다. 시뮬레이터와
                    필터는 시드 값만 공유하고 난수 스트림은 따로 쓴다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/slam/filtering/particle_filter.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/slam/filtering/particle_filter.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/slam/filtering/particle_filter.hpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/include/slam/filtering/particle_filter.hpp`,
                            },
                            {
                                name: "cpp/src/filtering/particle_filter.cpp",
                                code: cppSrc,
                                href: `${REPO}/blob/main/cpp/src/filtering/particle_filter.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Estimator sources from the repository. The demo driver and the trace format are in demos/ and core/.",
                    "저장소의 추정기 소스. 데모 드라이버와 trace 형식은 demos/와 core/에 있다.",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    N. J. Gordon, D. J. Salmond, A. F. M. Smith,{" "}
                    <a href="https://doi.org/10.1049/ip-f-2.1993.0015" target="_blank" rel="noopener noreferrer">
                        <em>Novel approach to nonlinear/non-Gaussian Bayesian state estimation</em>
                    </a>,
                    IEE Proceedings F 140(2):107–113, 1993 — the bootstrap filter: samples as the belief,
                    the motion model as the proposal.
                </li>
                <li>
                    F. Dellaert, D. Fox, W. Burgard, S. Thrun,{" "}
                    <a href="https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/dellaert_frank_1999_2/dellaert_frank_1999_2.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Monte Carlo Localization for Mobile Robots</em>
                    </a>,
                    Proc. IEEE Int. Conf. on Robotics and Automation (ICRA), 1322–1328, 1999 — the particle filter applied to
                    robot localization.
                </li>
                <li>
                    D. Fox, W. Burgard, F. Dellaert, S. Thrun,{" "}
                    <a href="https://aaai.org/papers/050-aaai99-050-monte-carlo-localization-efficient-position-estimation-for-mobile-robots/"
                       target="_blank" rel="noopener noreferrer">
                        <em>Monte Carlo Localization: Efficient Position Estimation for Mobile Robots</em>
                    </a>,
                    Proc. AAAI, 1999 — the same approach, with an evaluation of its efficiency.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 4: the particle filter and the low-variance (systematic) resampler.
                </li>
            </ol>
        </>
    )
}

export default ParticleFilterPage
