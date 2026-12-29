import {T, useTr} from "../../../libs/i18n";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Terms from "../../../components/math/Terms";
import Proof from "../../../components/math/Proof";
import Pseudocode from "../../../components/Pseudocode";
import CodeTabs from "../../../components/CodeTabs";
import PageLink from "../../../components/PageLink";
import {SandboxScene} from "../../../components/panels/Sandbox";
import {runParticleFilter} from "../../../libs/algorithms/particle-filter";
import pyImpl from "../../../../../python/slam/filtering/particle_filter.py?raw";
import cppImpl from "../../../../../cpp/include/slam/filtering/particle_filter.hpp?raw";
import cppSrc from "../../../../../cpp/src/filtering/particle_filter.cpp?raw";

const REPO = "https://github.com/robotics-study/slam_basic"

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

            <T
                en={<>
                    <p>
                        <strong>Given</strong> are a map, the odometry <InlineMath math="u_t"/> and the scans{" "}
                        <InlineMath math="z_t"/>. <strong>Sought</strong> is the posterior{" "}
                        <InlineMath math="p(x_t \mid z_{1:t}, u_{1:t})"/> over the continuous pose. The assumptions
                        are those of the recursive Bayes filter (Markov transitions, observations that depend only on
                        the current state), plus two practical ones: it must be possible to draw samples from the
                        motion model, and to evaluate the likelihood of a scan at any given pose. Neither model has to
                        be linear or Gaussian.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주어지는 것</strong>은 지도, odometry <InlineMath math="u_t"/>, 스캔 <InlineMath math="z_t"/>다.{" "}
                        <strong>구하는 것</strong>은 연속 pose에 대한 posterior{" "}
                        <InlineMath math="p(x_t \mid z_{1:t}, u_{1:t})"/>다. 가정은 recursive Bayes filter와 같다(Markov
                        transition, 현재 상태에만 의존하는 관측). 여기에 실용적인 조건 두 가지가 더해진다. motion model에서 sample을 뽑을 수 있어야 하고, 주어진
                        pose에서 스캔의 likelihood를 계산할 수 있어야 한다. 두 모델이 선형이거나 Gaussian일 필요는 없다.
                    </p>
                </>}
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
                    <Terms items={[
                        ["x^i_t,\\ w^i_t", <>new term: pose and weight of particle <InlineMath math="i"/>. The weights are nonnegative and sum to 1</>],
                        ["N", <>new term: number of particles, <code>n_particles</code></>],
                        ["\\delta", "new term: unit point mass (Dirac delta)"],
                    ]}/>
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
                    <Terms items={[
                        ["x^i_t,\\ w^i_t", <>새로 추가된 항. particle <InlineMath math="i"/>의 pose와 weight. weight는 음수가 아니고 합이 1이다</>],
                        ["N", <>새로 추가된 항. particle 수 <code>n_particles</code></>],
                        ["\\delta", "새로 추가된 항. 단위 point mass(Dirac delta)"],
                    ]}/>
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

            <h2>{t("Importance Sampling and the Weight Recursion", "Importance sampling과 weight의 재귀식")}</h2>
            <T
                en={<>
                    <p>
                        Drawing directly from the posterior is not possible. Its normalizer is unknown, and there is
                        no general method to sample from an arbitrary function. <strong>Importance sampling</strong>{" "}
                        draws from another distribution, the <em>proposal</em> <InlineMath math="q"/>, and corrects
                        for the difference with weights. For any function <InlineMath math="f"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        posterior에서 바로 sample을 뽑을 수는 없다. 정규화 상수를 모르고, 임의의 함수에서 sample을 뽑는 일반적인 방법도 없기 때문이다.{" "}
                        <strong>importance sampling</strong>에서는 다른 분포, 즉 <em>proposal</em> <InlineMath math="q"/>에서 뽑고
                        그 차이를 weight로 보정한다. 임의의 함수 <InlineMath math="f"/>에 대해 다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="E_p[f] = \int f(x)\,\frac{p(x)}{q(x)}\,q(x)\,dx \approx \frac{\sum_i \omega^i f(x^i)}{\sum_i \omega^i}, \qquad x^i \sim q, \quad \omega^i \propto \frac{p(x^i)}{q(x^i)}"/>
            <Terms items={[
                ["p", t("new term: target distribution, here the posterior. It is needed only up to a constant factor, which cancels in the quotient", "새로 추가된 항. target distribution. 여기서는 posterior다. 상수배를 모르더라도 비를 취할 때 약분되므로 상관없다")],
                ["q", <T en={<>new term: proposal distribution, from which the samples are drawn. It must be positive wherever <InlineMath math="p"/> is</>} ko={<>새로 추가된 항. sample을 뽑는 proposal distribution. <InlineMath math="p"/>가 양수인 곳에서는 <InlineMath math="q"/>도 양수여야 한다</>}/>],
                ["\\omega^i", <T en={<>new term: unnormalized weight of sample <InlineMath math="i"/></>} ko={<>새로 추가된 항. sample <InlineMath math="i"/>의 정규화하지 않은 weight</>}/>],
                ["f", t("the function whose expectation is wanted, for example the position", "기댓값을 구하려는 함수. 예를 들면 위치다")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Four particles at 0, 1, 2 and 3 represent a prior with equal
                        weights. A sensor with <InlineMath math="\sigma = 1"/> measures the position as{" "}
                        <InlineMath math="z = 1.2"/>. The weight of a particle is proportional to{" "}
                        <InlineMath math="e^{-(x^i - 1.2)^2/2}"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> 0, 1, 2, 3에 있는 particle 네 개가 같은 weight로 prior를 나타낸다.{" "}
                        <InlineMath math="\sigma = 1"/>인 센서가 위치를 <InlineMath math="z = 1.2"/>로 측정했다. particle의 weight는{" "}
                        <InlineMath math="e^{-(x^i - 1.2)^2/2}"/>에 비례한다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="x^i"/></th>
                    <th>0</th>
                    <th>1</th>
                    <th>2</th>
                    <th>3</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>likelihood</td>
                    <td>0.487</td>
                    <td>0.980</td>
                    <td>0.726</td>
                    <td>0.198</td>
                </tr>
                <tr>
                    <td>{t("normalized weight", "정규화한 weight")}</td>
                    <td>0.204</td>
                    <td>0.410</td>
                    <td>0.304</td>
                    <td>0.083</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The mean moves from 1.5 to <InlineMath math="0.410 + 2\cdot0.304 + 3\cdot0.083 = 1.27"/>. No
                        particle has moved. Only the weights carry the information of the measurement.
                    </p>
                    <p>
                        In a filter the target changes at every step, and the weights can be updated recursively:
                    </p>
                </>}
                ko={<>
                    <p>
                        평균은 1.5에서 <InlineMath math="0.410 + 2\cdot0.304 + 3\cdot0.083 = 1.27"/>로 바뀐다. particle은 움직이지
                        않았다. 측정의 정보는 weight에만 담긴다.
                    </p>
                    <p>
                        필터에서는 target이 스텝마다 바뀌고, weight는 재귀적으로 갱신할 수 있다.
                    </p>
                </>}
            />
            <BlockMath math="\omega_t^i = \omega_{t-1}^i\;\frac{p(z_t \mid x_t^i)\;p(x_t^i \mid x_{t-1}^i, u_t)}{q(x_t^i \mid x_{t-1}^i, u_t, z_t)} \qquad\xrightarrow{\ q\, =\, p(x_t \mid x_{t-1}, u_t)\ }\qquad \omega_t^i = \omega_{t-1}^i\;p(z_t \mid x_t^i)"/>
            <Terms items={[
                ["\\omega_t^i", <T en={<>unnormalized weight of particle <InlineMath math="i"/> at time <InlineMath math="t"/></>} ko={<>시각 <InlineMath math="t"/>에서 particle <InlineMath math="i"/>의 정규화하지 않은 weight</>}/>],
                ["p(z_t \\mid x_t^i)", t("likelihood of the scan at the pose of the particle", "particle의 pose에서 스캔의 likelihood")],
                ["p(x_t^i \\mid x_{t-1}^i, u_t)", t("motion model", "motion model")],
                ["q(x_t^i \\mid x_{t-1}^i, u_t, z_t)", t("proposal for one step. It may use the current observation", "한 스텝의 proposal. 현재 관측을 써도 된다")],
            ]}/>
            <Proof title={t("Derivation of the weight recursion", "Weight 재귀식의 유도")}>
                <T
                    en={<>
                        <p>
                            Take the whole trajectory as the target. By Bayes' theorem and the two Markov assumptions,
                            its posterior satisfies
                        </p>
                    </>}
                    ko={<>
                        <p>
                            trajectory 전체를 target으로 잡는다. Bayes 정리와 두 가지 Markov 가정에 따라 posterior는 다음을 만족한다.
                        </p>
                    </>}
                />
                <BlockMath math="p(x_{0:t} \mid z_{1:t}, u_{1:t}) \propto p(z_t \mid x_t)\;p(x_t \mid x_{t-1}, u_t)\;p(x_{0:t-1} \mid z_{1:t-1}, u_{1:t-1})"/>
                <Terms items={[
                    ["x_{0:t}", <T en={<>the trajectory of one particle, from the start to time <InlineMath math="t"/></>} ko={<>particle 하나의 처음에서 시각 <InlineMath math="t"/>까지의 trajectory</>}/>],
                    ["z_{1:t},\\ u_{1:t}", t("all observations and motion commands", "모든 관측과 이동 명령")],
                ]}/>
                <T
                    en={<>
                        <p>
                            Choose a proposal that extends the old trajectories without changing them,{" "}
                            <InlineMath math="q(x_{0:t}) = q(x_t \mid x_{t-1}, u_t, z_t)\,q(x_{0:t-1})"/>. Dividing
                            the target by the proposal, the ratio of the parts up to <InlineMath math="t-1"/> is the
                            previous weight, and what remains is the factor in the recursion. If the proposal is the
                            motion model, it cancels and the likelihood is left. The marginal of the trajectory
                            distribution at time <InlineMath math="t"/> is the filtering posterior, so ignoring the
                            earlier poses of the particles gives samples of{" "}
                            <InlineMath math="p(x_t \mid z_{1:t}, u_{1:t})"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            이전 trajectory는 바꾸지 않고 이어 붙이기만 하는 proposal{" "}
                            <InlineMath math="q(x_{0:t}) = q(x_t \mid x_{t-1}, u_t, z_t)\,q(x_{0:t-1})"/>을 고른다.
                            target을 proposal로 나누면 <InlineMath math="t-1"/>까지의 비가 직전 weight이고, 남는 것이 재귀식의 인수다.
                            proposal이 motion model이면 약분되어 likelihood만 남는다. trajectory 분포를 시각 <InlineMath math="t"/>에
                            대해 marginalize한 것이 filtering posterior이므로, particle의 이전 pose를 무시하면{" "}
                            <InlineMath math="p(x_t \mid z_{1:t}, u_{1:t})"/>의 sample이 된다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The motion model is a convenient proposal but not a good one when the sensor is accurate,
                        because it places particles without looking at <InlineMath math="z_t"/>. Among all proposals
                        of this form, <InlineMath math="q = p(x_t \mid x_{t-1}, u_t, z_t)"/> minimizes the variance of
                        the weights given the previous particles and the observation (Doucet et al., 2000). The weight
                        is then multiplied by <InlineMath math="p(z_t \mid x_{t-1}^i, u_t)"/>, which does not depend
                        on the drawn sample, so this variance is zero. FastSLAM 2.0 and GMapping use approximations of
                        this proposal.
                    </p>
                </>}
                ko={<>
                    <p>
                        motion model은 편리한 proposal이지만, <InlineMath math="z_t"/>를 보지 않고 particle을 놓으므로 센서가 정확할 때는 좋은
                        proposal이 아니다. 이런 형태의 proposal 가운데 <InlineMath math="q = p(x_t \mid x_{t-1}, u_t, z_t)"/>는 이전
                        particle과 관측이 주어졌을 때 weight의 분산을 최소로 한다(Doucet et al., 2000). 이때 weight에 곱하는 값{" "}
                        <InlineMath math="p(z_t \mid x_{t-1}^i, u_t)"/>는 새로 뽑은 sample에 의존하지 않으므로 그 분산은 0이다. FastSLAM
                        2.0과 GMapping은 이 proposal을 근사해서 쓴다.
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
                    <Terms items={[
                        ["u", "measured displacement in the robot frame"],
                        ["\\varepsilon", <>new term: noise drawn separately for every particle, in <InlineMath math="x"/>, <InlineMath math="y"/> and <InlineMath math="\theta"/></>],
                        ["\\sigma_{xy},\\ \\sigma_\\theta", "standard deviations of the motion noise in the filter's model"],
                        ["\\oplus", "pose composition"],
                    ]}/>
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
                    <Terms items={[
                        ["z_x,\\ z_y,\\ r,\\ \\beta", "end point in the robot frame, and the same point as range and bearing"],
                        ["ll^i", <>new term: log-likelihood of the scan for particle <InlineMath math="i"/>, without the constant</>],
                        ["e(x^i,\\ \\theta^i + \\beta)", "new term: range expected from the pose of the particle in the direction of the beam, from raycasting"],
                        ["\\sigma_r", "standard deviation of the range noise assumed by the filter"],
                    ]}/>
                    <p>
                        If the ray cast from the particle hits nothing, the expected range is the sentinel{" "}
                        <InlineMath math="e = \text{range}_{\max} + \mathrm{res}"/>. A point was observed where this particle
                        expects open space, so it receives a large penalty. The weights are then multiplied by the shifted
                        likelihood and normalized:
                    </p>
                    <BlockMath math="w^i \leftarrow \frac{w^i \exp(ll^i - m)}{\sum_j w^j \exp(ll^j - m)},\qquad m = \max_j ll^j"/>
                    <Terms items={[
                        ["m", "new term: largest log-likelihood among the particles. It cancels in the quotient"],
                        ["w^i,\\ ll^i", <>normalized weight and log-likelihood of particle <InlineMath math="i"/></>],
                    ]}/>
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
                    <Terms items={[
                        ["u", "robot frame에서 측정한 이동량"],
                        ["\\varepsilon", <>새로 추가된 항. particle마다 <InlineMath math="x"/>, <InlineMath math="y"/>, <InlineMath math="\theta"/>에 대해 따로 뽑는 노이즈</>],
                        ["\\sigma_{xy},\\ \\sigma_\\theta", "필터의 모델에서 motion noise의 표준편차"],
                        ["\\oplus", "pose의 합성"],
                    ]}/>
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
                    <Terms items={[
                        ["z_x,\\ z_y,\\ r,\\ \\beta", "robot frame의 끝점과, 이를 거리와 bearing으로 나타낸 값"],
                        ["ll^i", <>새로 추가된 항. particle <InlineMath math="i"/>에 대한 스캔의 log-likelihood. 상수는 뺐다</>],
                        ["e(x^i,\\ \\theta^i + \\beta)", "새로 추가된 항. particle의 pose에서 빔 방향으로 raycast해 얻은 예상 거리"],
                        ["\\sigma_r", "필터가 가정하는 거리 노이즈의 표준편차"],
                    ]}/>
                    <p>
                        particle에서 쏜 광선이 아무것도 맞히지 못하면 예상 거리로 sentinel{" "}
                        <InlineMath math="e = \text{range}_{\max} + \mathrm{res}"/>를 쓴다. 이 particle이 free space로 예상한 곳에서
                        점이 관측된 것이므로 큰 penalty를 받는다. 이어서 최댓값을 뺀 likelihood를 weight에 곱하고 정규화한다.
                    </p>
                    <BlockMath math="w^i \leftarrow \frac{w^i \exp(ll^i - m)}{\sum_j w^j \exp(ll^j - m)},\qquad m = \max_j ll^j"/>
                    <Terms items={[
                        ["m", "새로 추가된 항. particle들의 log-likelihood 중 최댓값. 비를 취할 때 약분된다"],
                        ["w^i,\\ ll^i", <>particle <InlineMath math="i"/>의 정규화한 weight와 log-likelihood</>],
                    ]}/>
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
                    <Terms items={[
                        ["\\hat x,\\ \\hat\\theta", <>new term: estimated position (<InlineMath math="y"/> likewise) and heading</>],
                        ["w^i", "normalized weights"],
                    ]}/>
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
                    <Terms items={[
                        ["\\hat x,\\ \\hat\\theta", <>새로 추가된 항. 추정한 위치(<InlineMath math="y"/>도 마찬가지)와 heading</>],
                        ["w^i", "정규화한 weight"],
                    ]}/>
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
                    <Terms items={[
                        ["\\mathrm{ESS}", "new term: effective sample size, derived below"],
                        ["w^i,\\ N", "normalized weights and number of particles"],
                    ]}/>
                    <p>
                        The resampler is <em>systematic</em> rather than multinomial. A single uniform draw{" "}
                        <InlineMath math="u \in [0, 1/N)"/> fixes the evenly spaced thresholds{" "}
                        <InlineMath math="u + j/N"/>, and the ancestors are found by walking along the cumulative weights and
                        advancing while the threshold is <InlineMath math=">"/> the running sum. One draw places a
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
                    <Terms items={[
                        ["\\mathrm{ESS}", "새로 추가된 항. effective sample size. 아래에서 유도한다"],
                        ["w^i,\\ N", "정규화한 weight와 particle 수"],
                    ]}/>
                    <p>
                        resampling에는 multinomial 대신 <em>systematic</em> 방식을 쓴다. 균일 난수{" "}
                        <InlineMath math="u \in [0, 1/N)"/> 하나로 등간격 threshold <InlineMath math="u + j/N"/>이 모두 정해진다.
                        누적 weight를 따라가면서 threshold가 누적합보다 크면(<InlineMath math=">"/>) 다음 particle로 넘어가는
                        식으로 ancestor를 고른다. 난수 하나로 <InlineMath math="[0,1)"/>의 모든 구간에 threshold가 하나씩 놓이므로,
                        대개 독립적으로 뽑는 multinomial 방식보다 분산이 작다. resampling이 끝나면 weight는 모두{" "}
                        <InlineMath math="1/N"/>이 된다.
                    </p>
                </>}
            />
            <Proof title={t("Derivation (why the formula measures a number of samples)", "유도 (이 식이 sample의 개수를 뜻하는 이유)")}>
                <T
                    en={<>
                        <p>
                            Suppose values <InlineMath math="f(x^i)"/> that are independent with common variance{" "}
                            <InlineMath math="s^2"/> are averaged with fixed normalized weights. Then{" "}
                            <InlineMath math="\operatorname{Var}[\sum_i w^if(x^i)] = s^2\sum_i(w^i)^2"/>. An ordinary
                            mean of <InlineMath math="n"/> independent values has the variance{" "}
                            <InlineMath math="s^2/n"/>. The two agree for <InlineMath math="n = 1/\sum_i(w^i)^2"/>, so
                            the weighted particles are worth that many equally weighted ones. The same number can be
                            written with the unnormalized weights <InlineMath math="\omega^i"/> as{" "}
                            <InlineMath math="N/(1 + cv^2)"/>, where <InlineMath math="cv"/> is their coefficient of
                            variation, since{" "}
                            <InlineMath math="\sum(w^i)^2 = \sum(\omega^i)^2/(\sum\omega^i)^2 = (1 + cv^2)/N"/>. This
                            is the form studied by Kong, Liu &amp; Wong (1994). The argument ignores that the weights
                            depend on the samples and that resampled particles are not independent, so ESS is a
                            diagnostic and not an exact variance. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            서로 독립이고 분산이 <InlineMath math="s^2"/>로 같은 값 <InlineMath math="f(x^i)"/>를, 고정된 정규화 weight로
                            평균한다고 하자. 그러면{" "}
                            <InlineMath math="\operatorname{Var}[\sum_i w^if(x^i)] = s^2\sum_i(w^i)^2"/>다. 독립인 값{" "}
                            <InlineMath math="n"/>개의 보통 평균은 분산이 <InlineMath math="s^2/n"/>이다. 둘은{" "}
                            <InlineMath math="n = 1/\sum_i(w^i)^2"/>일 때 같으므로, weighted particle들은 weight가 같은 particle
                            그만큼의 가치가 있다. 정규화하지 않은 weight <InlineMath math="\omega^i"/>로 쓰면 이 수는{" "}
                            <InlineMath math="N/(1 + cv^2)"/>이다. <InlineMath math="cv"/>는{" "}
                            <InlineMath math="\omega^i"/>의 coefficient of variation이고,{" "}
                            <InlineMath math="\sum(w^i)^2 = \sum(\omega^i)^2/(\sum\omega^i)^2 = (1 + cv^2)/N"/>이기
                            때문이다. Kong, Liu &amp; Wong(1994)이 다룬 형태가 이것이다. 이 논증은 weight가 sample에 의존한다는 점과 resampling한
                            particle이 독립이 아니라는 점을 무시하므로, ESS는 진단 지표이지 정확한 분산이 아니다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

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

            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Five particles have the weights 0.1, 0.4, 0.05, 0.3, 0.15, and the
                        draw is <InlineMath math="u = 0.07"/>. The thresholds are 0.07, 0.27, 0.47, 0.67 and 0.87. The
                        variances of the counts are those over the random draw:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> particle 다섯 개의 weight가 0.1, 0.4, 0.05, 0.3, 0.15이고 난수가{" "}
                        <InlineMath math="u = 0.07"/>이라고 하자. threshold는 0.07, 0.27, 0.47, 0.67, 0.87이다. 개수의 분산은 난수에 대한
                        것이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th>particle</th>
                    <th>1</th>
                    <th>2</th>
                    <th>3</th>
                    <th>4</th>
                    <th>5</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("cumulative weight", "누적 weight")}</td>
                    <td>0.10</td>
                    <td>0.50</td>
                    <td>0.55</td>
                    <td>0.85</td>
                    <td>1.00</td>
                </tr>
                <tr>
                    <td><T en={<>expected copies <InlineMath math="Nw^i"/></>} ko={<>기대 복사 수 <InlineMath math="Nw^i"/></>}/></td>
                    <td>0.5</td>
                    <td>2</td>
                    <td>0.25</td>
                    <td>1.5</td>
                    <td>0.75</td>
                </tr>
                <tr>
                    <td><T en={<>copies for <InlineMath math="u = 0.07"/></>} ko={<><InlineMath math="u = 0.07"/>일 때 복사 수</>}/></td>
                    <td>1</td>
                    <td>2</td>
                    <td>0</td>
                    <td>1</td>
                    <td>1</td>
                </tr>
                <tr>
                    <td>{t("variance, systematic", "분산, systematic")}</td>
                    <td>0.25</td>
                    <td>0</td>
                    <td>0.19</td>
                    <td>0.25</td>
                    <td>0.19</td>
                </tr>
                <tr>
                    <td>{t("variance, multinomial", "분산, multinomial")}</td>
                    <td>0.45</td>
                    <td>1.20</td>
                    <td>0.24</td>
                    <td>1.05</td>
                    <td>0.64</td>
                </tr>
                </tbody>
            </table>
            <Proof title={t("Proposition (systematic resampling is unbiased, with the smallest variance of each count)", "명제 (systematic resampling은 unbiased이고 각 개수의 분산이 가장 작다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="N^i"/> be the number of copies of particle{" "}
                            <InlineMath math="i"/>. Then <InlineMath math="E[N^i] = Nw^i"/> and{" "}
                            <InlineMath math="\operatorname{Var}[N^i] = f(1 - f)"/>, where <InlineMath math="f"/> is
                            the fractional part of <InlineMath math="Nw^i"/>. No scheme with the same expected counts
                            has a smaller variance of <InlineMath math="N^i"/>.
                        </p>
                        <p>
                            <strong>Proof.</strong> Particle <InlineMath math="i"/> owns an interval of length{" "}
                            <InlineMath math="w^i"/> of the cumulative weights. The thresholds form a grid of spacing{" "}
                            <InlineMath math="1/N"/> with a uniformly random offset, so each point of{" "}
                            <InlineMath math="[0,1)"/> is hit with density <InlineMath math="N"/>, and the expected
                            number of thresholds in the interval is <InlineMath math="Nw^i"/>. An interval of this
                            length contains either <InlineMath math="\lfloor Nw^i\rfloor"/> or{" "}
                            <InlineMath math="\lfloor Nw^i\rfloor + 1"/> points of such a grid. With the mean fixed,
                            the larger value has probability <InlineMath math="f"/>, which gives the variance{" "}
                            <InlineMath math="f(1 - f)"/>. For the last statement, let <InlineMath math="M"/> be any
                            integer random variable with mean <InlineMath math="a + f"/>, <InlineMath math="a"/> an
                            integer. For integers <InlineMath math="(M - a)(M - a - 1) \ge 0"/>. Taking expectations
                            gives <InlineMath math="E[(M-a)^2] \ge E[M - a] = f"/>, hence{" "}
                            <InlineMath math="\operatorname{Var}[M] = E[(M-a)^2] - f^2 \ge f - f^2"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            In particular the variance is not larger than the multinomial value{" "}
                            <InlineMath math="Nw^i(1 - w^i)"/>. This concerns each count by itself. The counts of
                            different particles are correlated in a way that depends on the order in which the
                            particles are stored, so a smaller error is not guaranteed for every estimate. Douc &amp;
                            Cappé (2005) compare the common schemes in this respect.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> particle <InlineMath math="i"/>의 복사본 수를 <InlineMath math="N^i"/>라고
                            하자. <InlineMath math="E[N^i] = Nw^i"/>이고{" "}
                            <InlineMath math="\operatorname{Var}[N^i] = f(1 - f)"/>이다. <InlineMath math="f"/>는{" "}
                            <InlineMath math="Nw^i"/>의 소수부다. 기대 개수가 같은 어떤 방식도 <InlineMath math="N^i"/>의 분산을 이보다 작게 할 수
                            없다.
                        </p>
                        <p>
                            <strong>증명.</strong> particle <InlineMath math="i"/>는 누적 weight에서 길이{" "}
                            <InlineMath math="w^i"/>인 구간을 차지한다. threshold는 간격이 <InlineMath math="1/N"/>이고 시작 위치가 균일하게
                            무작위인 격자이므로, <InlineMath math="[0,1)"/>의 각 점은 밀도 <InlineMath math="N"/>으로 선택되고 구간에 들어가는
                            threshold 수의 기댓값은 <InlineMath math="Nw^i"/>다. 이 길이의 구간에는 그런 격자점이{" "}
                            <InlineMath math="\lfloor Nw^i\rfloor"/>개 또는 <InlineMath math="\lfloor Nw^i\rfloor + 1"/>개
                            들어간다. 평균이 정해져 있으므로 큰 쪽의 확률은 <InlineMath math="f"/>이고, 분산은 <InlineMath math="f(1 - f)"/>다.
                            마지막 주장을 보이기 위해 평균이 <InlineMath math="a + f"/>(<InlineMath math="a"/>는 정수)인 정수 확률변수{" "}
                            <InlineMath math="M"/>을 잡는다. 정수에 대해서는 <InlineMath math="(M - a)(M - a - 1) \ge 0"/>이다.
                            기댓값을 취하면 <InlineMath math="E[(M-a)^2] \ge E[M - a] = f"/>이므로{" "}
                            <InlineMath math="\operatorname{Var}[M] = E[(M-a)^2] - f^2 \ge f - f^2"/>이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            따라서 이 분산은 multinomial의 <InlineMath math="Nw^i(1 - w^i)"/>보다 크지 않다. 다만 이는 개수를 하나씩 볼 때의
                            이야기다. 서로 다른 particle의 개수 사이에는 particle이 저장된 순서에 따라 달라지는 상관이 있으므로, 모든 추정에서 오차가 작아진다고 보장할 수는
                            없다. Douc &amp; Cappé(2005)는 흔히 쓰는 방식들을 이런 관점에서 비교했다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Weight Degeneracy and the Number of Particles", "Weight degeneracy와 particle 수")}</h2>
            <T
                en={<>
                    <p>
                        Degeneracy is not an accident of a bad run. Without resampling the relative variance of the
                        weights cannot decrease on average.
                    </p>
                </>}
                ko={<>
                    <p>
                        degeneracy는 운이 나빠서 생기는 일이 아니다. resampling을 하지 않으면 weight의 상대 분산은 평균적으로 줄어들 수 없다.
                    </p>
                </>}
            />
            <Proof title={t("Proposition (the variance of the weights does not decrease)", "명제 (weight의 분산은 줄지 않는다)")}>
                <T
                    en={<>
                        <p>
                            Let <InlineMath math="\omega_t"/> be the exact importance weight{" "}
                            <InlineMath math="p(x_{0:t} \mid z_{1:t})/q(x_{0:t})"/> for a fixed sequence of
                            observations (the <InlineMath math="u"/> are omitted). Its expectation under{" "}
                            <InlineMath math="q"/> is 1. Given the trajectory up to <InlineMath math="t-1"/>, the
                            expectation over the new pose is
                        </p>
                    </>}
                    ko={<>
                        <p>
                            관측의 열을 고정했을 때 정확한 importance weight를{" "}
                            <InlineMath math="\omega_t = p(x_{0:t} \mid z_{1:t})/q(x_{0:t})"/>라고
                            하자(<InlineMath math="u"/>는 생략한다). <InlineMath math="q"/>에 대한 기댓값은 1이다.{" "}
                            <InlineMath math="t-1"/>까지의 trajectory가 주어졌을 때 새 pose에 대한 기댓값은 다음과 같다.
                        </p>
                    </>}
                />
                <BlockMath math="E_q[\omega_t \mid x_{0:t-1}] = \frac{\int p(x_{0:t} \mid z_{1:t})\,dx_t}{q(x_{0:t-1})} = \frac{p(x_{0:t-1} \mid z_{1:t})}{q(x_{0:t-1})} =: \omega_{t-1}^{\,\prime}"/>
                <Terms items={[
                    ["\\omega_t", t("exact importance weight of a trajectory", "trajectory의 정확한 importance weight")],
                    ["q(x_{0:t-1})", <T en={<>proposal for the trajectory up to <InlineMath math="t - 1"/></>} ko={<><InlineMath math="t - 1"/>까지의 trajectory에 대한 proposal</>}/>],
                    ["\\omega_{t-1}^{\\,\\prime}", <T en={<>new term: weight of the old trajectory when judged with all observations up to <InlineMath math="t"/></>} ko={<>새로 추가된 항. <InlineMath math="t"/>까지의 관측을 모두 써서 평가한 이전 trajectory의 weight</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            By the law of total variance{" "}
                            <InlineMath math="\operatorname{Var}_q[\omega_t] = \operatorname{Var}_q[\omega'_{t-1}] + E\bigl[\operatorname{Var}_q[\omega_t \mid x_{0:t-1}]\bigr] \ge \operatorname{Var}_q[\omega'_{t-1}]"/>:
                            sampling one more pose can only add variance. If the observations are random as well,
                            drawn from the model, the weights form a martingale with{" "}
                            <InlineMath math="E[\omega_t \mid x_{0:t-1}, z_{1:t-1}] = \omega_{t-1}"/>, and the same
                            formula gives{" "}
                            <InlineMath math="\operatorname{Var}[\omega_t] \ge \operatorname{Var}[\omega_{t-1}]"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            전체 분산의 법칙에 따라{" "}
                            <InlineMath math="\operatorname{Var}_q[\omega_t] = \operatorname{Var}_q[\omega'_{t-1}] + E\bigl[\operatorname{Var}_q[\omega_t \mid x_{0:t-1}]\bigr] \ge \operatorname{Var}_q[\omega'_{t-1}]"/>이다.
                            pose를 하나 더 sampling하면 분산은 늘기만 한다. 관측도 모델에서 나온 확률변수로 보면 weight는{" "}
                            <InlineMath math="E[\omega_t \mid x_{0:t-1}, z_{1:t-1}] = \omega_{t-1}"/>인 martingale이고,
                            같은 식에서{" "}
                            <InlineMath math="\operatorname{Var}[\omega_t] \ge \operatorname{Var}[\omega_{t-1}]"/>을
                            얻는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The demo confirms this. With resampling switched off in a copy of the code, ESS is 29.0 of 2000
                        after the first scan and at most 1.2 from the next step on, and the ATE rises from 0.048 m to 0.368 m.
                        With resampling the threshold <InlineMath math="N/2"/> is undercut at every one of the 37
                        steps, because each scan is informative, so in this scenario the filter resamples every time.
                    </p>
                    <p>
                        Resampling removes the degeneracy but not its cause. It also creates copies, and only the
                        motion noise separates them again. With too little noise the cloud collapses onto a few
                        distinct poses (<em>sample impoverishment</em>). This is the reason for resampling only when
                        it is needed.
                    </p>
                    <p>
                        <strong>How many particles.</strong> The difficulty grows with the dimension. Let the prior be
                        a standard normal distribution in <InlineMath math="d"/> independent coordinates, and let the
                        likelihood in each coordinate be a Gaussian of width <InlineMath math="s"/> centered on the
                        prior mean. For large <InlineMath math="N"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        demo에서도 이를 확인할 수 있다. 코드의 사본에서 resampling을 끄면 ESS가 첫 스캔 뒤에 2000개 중 29.0이고 다음 스텝부터는 1.2를 넘지 않는다. ATE는
                        0.048 m에서 0.368 m로 커진다. resampling을 켜면 37 스텝 모두에서 ESS가 <InlineMath math="N/2"/> 아래로 떨어진다. 스캔마다
                        정보가 많기 때문이며, 이 시나리오에서 필터는 매번 resampling한다.
                    </p>
                    <p>
                        resampling은 degeneracy를 없애지만 원인까지 없애지는 않는다. 복사본을 만들고, 이 복사본들을 다시 떼어 놓는 것은 motion noise뿐이다.
                        노이즈가 너무 작으면 particle들이 서로 다른 pose 몇 개로 모인다(<em>sample impoverishment</em>). 필요할 때만
                        resampling하는 이유다.
                    </p>
                    <p>
                        <strong>Particle 수.</strong> 어려움은 차원에 따라 커진다. prior가 서로 독립인 좌표 <InlineMath math="d"/>개의
                        표준정규분포이고, likelihood는 좌표마다 prior 평균에 중심을 둔 폭 <InlineMath math="s"/>의 Gaussian이라고 하자.{" "}
                        <InlineMath math="N"/>이 크면 다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="\frac{\mathrm{ESS}}{N} \to \frac{(E[\ell])^2}{E[\ell^2]} = \left(\frac{s\sqrt{s^2 + 2}}{s^2 + 1}\right)^{d}, \qquad \ell(x) = e^{-\lVert x\rVert^2/(2s^2)}"/>
            <Terms items={[
                ["s", t("new term: width of the likelihood relative to the prior, per coordinate", "새로 추가된 항. 좌표별로 prior에 대한 likelihood의 상대적인 폭")],
                ["d", t("new term: number of coordinates", "새로 추가된 항. 좌표의 수")],
                ["\\ell", t("new term: likelihood, which is the unnormalized weight of a particle drawn from the prior", "새로 추가된 항. likelihood. prior에서 뽑은 particle의 정규화하지 않은 weight다")],
            ]}/>
            <Proof title={t("Derivation", "유도")}>
                <T
                    en={<>
                        <p>
                            By the law of large numbers{" "}
                            <InlineMath math="\mathrm{ESS}/N = (\frac1N\sum\ell)^2/(\frac1N\sum\ell^2)"/> tends to the
                            quotient of expectations. The coordinates are independent, so one factor suffices. For{" "}
                            <InlineMath math="x \sim \mathcal N(0, 1)"/>,{" "}
                            <InlineMath math="E[e^{-ax^2/2}] = (1 + a)^{-1/2}"/>. With <InlineMath math="a = 1/s^2"/>{" "}
                            this gives <InlineMath math="E[\ell]^2 = s^2/(s^2 + 1)"/>, and with{" "}
                            <InlineMath math="a = 2/s^2"/> it gives <InlineMath math="E[\ell^2] = s/\sqrt{s^2 + 2}"/>.
                            The quotient is <InlineMath math="s\sqrt{s^2+2}/(s^2+1)"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            큰 수의 법칙에 따라 <InlineMath math="\mathrm{ESS}/N = (\frac1N\sum\ell)^2/(\frac1N\sum\ell^2)"/>는
                            기댓값의 비로 수렴한다. 좌표들이 독립이므로 한 좌표만 계산하면 된다. <InlineMath math="x \sim \mathcal N(0, 1)"/>일 때{" "}
                            <InlineMath math="E[e^{-ax^2/2}] = (1 + a)^{-1/2}"/>이다. <InlineMath math="a = 1/s^2"/>이면{" "}
                            <InlineMath math="E[\ell]^2 = s^2/(s^2 + 1)"/>, <InlineMath math="a = 2/s^2"/>이면{" "}
                            <InlineMath math="E[\ell^2] = s/\sqrt{s^2 + 2}"/>이므로 비는{" "}
                            <InlineMath math="s\sqrt{s^2+2}/(s^2+1)"/>이다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        The table gives the number of particles needed for an ESS of 50 after one observation.
                    </p>
                </>}
                ko={<>
                    <p>
                        표는 관측 한 번 뒤에 ESS가 50이 되는 데 필요한 particle 수다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr>
                    <th><InlineMath math="s"/></th>
                    <th><InlineMath math="d = 1"/></th>
                    <th><InlineMath math="d = 3"/></th>
                    <th><InlineMath math="d = 6"/></th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>1.0</td>
                    <td>58</td>
                    <td>77</td>
                    <td>119</td>
                </tr>
                <tr>
                    <td>0.3</td>
                    <td>126</td>
                    <td>794</td>
                    <td>12,600</td>
                </tr>
                <tr>
                    <td>0.1</td>
                    <td>356</td>
                    <td>18,100</td>
                    <td>6,540,000</td>
                </tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        For an accurate sensor the number rises by a constant factor with every added dimension, here
                        about 7. A pose with three coordinates is feasible. A map in the state is not, which is why
                        <PageLink slug="fastslam_1">FastSLAM</PageLink> samples only the trajectory.
                    </p>
                </>}
                ko={<>
                    <p>
                        센서가 정확하면 차원이 하나 늘 때마다 필요한 수가 일정한 배수로 커진다. <InlineMath math="s = 0.1"/>에서는 약 7배다. 좌표가 세 개인
                        pose는 감당할 수 있지만 지도까지 상태에 넣을 수는 없다. <PageLink slug="fastslam_1">FastSLAM</PageLink>이 trajectory만 sampling하는 이유다.
                    </p>
                </>}
            />

            <h2>{t("Why σ Is Large Here", "σ를 크게 잡은 이유")}</h2>
            <T
                en={<>
                    <p>
                        The simulated ranges of this scenario have a noise of 0.3 m, six times the value of the histogram filter
                        and grid mapping pages, and the filter uses the same value, <InlineMath math="\sigma_r = 0.3"/>. The
                        large value is deliberate. When{" "}
                        <InlineMath math="\sigma_r"/> is small, a particle survives a scan only if its predicted ranges agree
                        with the observed ones to within a few centimeters on every beam. Samples drawn uniformly over
                        (cell × full heading) rarely land that close to the truth. The filter then follows whichever particle happened to be closest, and the result changes with the seed. With coarse sampling, one needs
                        a broad likelihood, more particles, or a better proposal distribution. Other measurement models
                        and their smoothness are compared on the page <PageLink slug="range_models"/>.
                    </p>
                    <p>
                        A broad likelihood has a cost. It gives similar scores to all particles near the truth, so the
                        position error does not go much below the order of{" "}
                        <InlineMath math="\sigma_r/\sqrt{k}"/> for <InlineMath math="k"/> informative beams (the demo's ATE is
                        about 0.048 m). Directions the forward fan does not constrain also stay spread out. At{" "}
                        <InlineMath math="t=0"/> the first scan fits headings near 0°, ±60°, ±120° and 180°, and particles of
                        all these groups remain (129 distinct particles after resampling, heading std ≈ 1.59 rad). After the
                        first <em>eastward move</em> only headings near 0° explain the scan. That resampling step leaves five
                        distinct particles. The motion noise <InlineMath math="\sigma_{xy}"/> and{" "}
                        <InlineMath math="\sigma_\theta"/> then spreads the particles again and tracking continues.
                    </p>
                    <p>
                        The number of particles decides whether the filter survives this first move. If no particle near
                        the true pose is left, the cluster follows a wrong heading and does not return. Over 500 seeds, the
                        ATE exceeded 0.5 m in 307 runs with 150 particles, 147 runs with 500, 59 runs with 1000 and 10 runs
                        with 2000. With 4000 particles it did not happen. In the runs that succeed,{" "}
                        <InlineMath math="N"/> matters little: the median ATE is 0.061 m with 500 particles and 0.052 m with
                        4000, because the likelihood limits the accuracy.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 시나리오는 거리 노이즈를 0.3 m로 두고, 필터도 같은 값 <InlineMath math="\sigma_r = 0.3"/>을 쓴다. histogram
                        filter와 grid mapping 페이지의 빔 노이즈보다 여섯 배 크다. 일부러 크게 잡은 값이다. <InlineMath math="\sigma_r"/>이 작으면 모든 빔에서
                        예측 거리가 관측과 몇 cm 안으로 맞는 particle만 살아남는다. (셀 × 전체 heading)에서 균일하게 뽑은 sample이
                        참값에 그만큼 가까이 놓이는 일은 드물다. 그러면 필터는 우연히 가장 가까웠던 particle만 따라가고, 결과가
                        시드에 따라 달라진다. sample이 드물게 놓이면 likelihood를 넓게 잡거나, particle을 늘리거나, 더 좋은 proposal distribution을 써야 한다. 다른 measurement
                        model과 그 매끄러움은 <PageLink slug="range_models"/> 페이지에서 비교한다.
                    </p>
                    <p>
                        likelihood를 넓게 잡으면 손해도 있다. 참값 근처의 particle들이 모두 비슷한 점수를 받으므로, 유효한 빔이{" "}
                        <InlineMath math="k"/>개일 때 위치 오차는 대략 <InlineMath math="\sigma_r/\sqrt{k}"/> 수준보다 크게
                        줄지 않는다(demo의 ATE는 약 0.048 m). 전방 부채꼴 스캔으로 정해지지 않는 방향의 퍼짐도 남는다. demo의{" "}
                        <InlineMath math="t=0"/>에서 첫 스캔은 0°, ±60°, ±120°, 180° 근처의 heading에 모두 들어맞고, 이 무리들의
                        particle이 함께 남는다(resampling 후 서로 다른 particle 129개, heading 표준편차 ≈ 1.59 rad). 첫{" "}
                        <em>동쪽 이동</em> 뒤의 스캔은 0° 근처의 heading으로만 설명된다. 이때 resampling 후 남는 서로 다른 particle은
                        다섯 개다. 그 뒤로는 motion noise <InlineMath math="\sigma_{xy}"/>,{" "}
                        <InlineMath math="\sigma_\theta"/>가 particle을 다시 퍼뜨리며 tracking이 이어진다.
                    </p>
                    <p>
                        이 첫 이동을 넘기는지는 particle 수가 정한다. true pose 근처에 남은 particle이 없으면 particle들이 틀린 heading을
                        따라가고 다시 돌아오지 못한다. 시드 500개로 실행했을 때 ATE가 0.5 m를 넘은 실행은 particle이 150개일 때 307번,
                        500개일 때 147번, 1000개일 때 59번, 2000개일 때 10번이었고, 4000개일 때는 없었다. 성공한 실행끼리는{" "}
                        <InlineMath math="N"/>에 따른 차이가 작다. ATE의 중앙값은 500개에서 0.061 m, 4000개에서 0.052 m다. 정확도를
                        제한하는 것이 likelihood이기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Cost.</strong> Per step, <InlineMath math="O(NK)"/> raycasts for the weights and{" "}
                            <InlineMath math="O(N)"/> for prediction, normalization and systematic resampling, where
                            the thresholds and the cumulative weights are traversed together once. Memory is{" "}
                            <InlineMath math="O(N)"/>.
                        </li>
                        <li>
                            <strong>Accuracy.</strong> Under standard regularity conditions the error of an estimate
                            decreases as <InlineMath math="1/\sqrt N"/>. The rate does not depend on the dimension,
                            but the constant does, as the table above shows.
                        </li>
                        <li>
                            <strong>Multimodal beliefs.</strong> Any shape can be represented. With a finite{" "}
                            <InlineMath math="N"/>, however, resampling eventually removes one of two equally likely
                            groups by chance, even when no observation distinguishes them.
                        </li>
                        <li>
                            <strong>Pose estimate.</strong> For a belief with two groups the weighted mean may lie
                            between them, where no particle is. The reported standard deviations reveal such cases.
                        </li>
                        <li>
                            <strong>Tracking failure.</strong> If no particle is near the true pose, all likelihoods
                            are small, but normalization hides this. The unnormalized mean likelihood should be
                            monitored. The MCL page describes a remedy.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>비용.</strong> 스텝마다 weight를 구하는 데 raycast <InlineMath math="O(NK)"/>번, prediction과
                            정규화, systematic resampling에 <InlineMath math="O(N)"/>이 든다. resampling에서는 threshold와 누적
                            weight를 함께 한 번만 훑는다. 메모리는 <InlineMath math="O(N)"/>이다.
                        </li>
                        <li>
                            <strong>정확도.</strong> 표준적인 정칙 조건 아래에서 추정 오차는 <InlineMath math="1/\sqrt N"/>로 줄어든다. 이 비율은
                            차원과 무관하지만, 위의 표에서 보듯 상수는 차원에 의존한다.
                        </li>
                        <li>
                            <strong>Multimodal belief.</strong> 어떤 모양도 나타낼 수 있다. 그러나 <InlineMath math="N"/>이 유한하면 똑같이
                            그럴듯한 두 무리 가운데 하나가 resampling에서 우연히 사라진다. 둘을 구분하는 관측이 없어도 그렇다.
                        </li>
                        <li>
                            <strong>Pose estimate.</strong> belief가 두 무리로 나뉘어 있으면 가중 평균이 particle이 없는 중간에 놓일 수 있다. 함께
                            출력하는 표준편차로 이런 경우를 알아볼 수 있다.
                        </li>
                        <li>
                            <strong>Tracking 실패.</strong> true pose 근처에 particle이 없으면 likelihood가 모두 작지만, 정규화하면 이 사실이
                            가려진다. 정규화하기 전의 평균 likelihood를 살펴야 한다. 대책은 MCL 페이지에서 다룬다.
                        </li>
                    </ul>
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
                    <li><strong>Resampling.</strong> It happens only when ESS drops below <InlineMath math="N/2"/>, which in the demo
                        is the case at every step. One uniform draw determines all the thresholds.</li>
                    <li><strong>Output.</strong> The pose with its standard deviations, followed by the particles{" "}
                        ([x, y, θ, w] each) of the same step.</li>
                </ol>}
                ko={<ol>
                    <li><strong>Prior.</strong> 선언된 출발 셀 × 전체 heading에서 균일하다. 위치는 셀 하나 범위로 알고,
                        방향은 전혀 모른다. particle마다 난수를 세 번 뽑으며 weight는 모두 <InlineMath math="1/N"/>이다.</li>
                    <li><strong>Likelihood.</strong> 시뮬레이터와 같은 DDA raycast를 particle의 pose에서{" "}
                        <InlineMath math="\theta^i + \beta"/> 방향으로 수행한다. 아무것도 맞히지 못하면 sentinel{" "}
                        <InlineMath math="\text{range}_{\max}+\mathrm{res}"/>를 예상 거리로 쓴다.</li>
                    <li><strong>Resampling.</strong> ESS가 <InlineMath math="N/2"/> 아래로 떨어질 때만 한다. demo에서는 모든 스텝이 여기에 해당한다.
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
                        the estimated trajectory. The first scan does not determine the heading, so at{" "}
                        <InlineMath math="t=0"/> particles of several heading groups survive (129 distinct particles, heading
                        std ≈ 1.59 rad). The first eastward move eliminates all groups but the one near 0°, and the rest of
                        the run is tracking with <code>ate_rmse</code> ≈ 0.048. The <code>rpe_rmse</code> is ≈ 0.090.
                        Its largest rotation error, 0.35 rad, occurs in the first step, because the mean over the groups at{" "}
                        <InlineMath math="t=0"/> differs from the true heading by 0.35 rad.
                    </p>
                    <p>
                        The chip changes <code>n_particles</code>. With 500 particles this seed fails: after the first move all
                        particles have a heading near 180°, and the estimate moves away from the robot. With 150 the filter
                        keeps the correct group here, which is chance, as the counts in the section on σ show.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 이 추정기를 브라우저에서 실행한다. 셀을 드래그해 벽을 그리거나 지우면 스캔이 바뀌고
                        추정이 스텝 0부터 다시 돈다. 점은 particle이고 색은 <InlineMath math="w \cdot N"/>을 나타낸다. Weight가
                        크면 진한 파랑이고 작으면 흐려진다. 청록색 선은 추정 trajectory다. 첫 스캔만으로는 heading이 정해지지 않아{" "}
                        <InlineMath math="t=0"/>에는 heading이 다른 여러 무리의 particle이 살아남는다(서로 다른 particle 129개, heading
                        표준편차 ≈ 1.59 rad). 첫 동쪽 이동에서 0° 근처를 뺀 무리가 모두 제거되고, 이후로는 tracking이 이어진다(
                        <code>ate_rmse</code> ≈ 0.048). <code>rpe_rmse</code>는 약 0.090이다. 회전 오차는 첫 스텝에서
                        0.35 rad로 가장 크다. <InlineMath math="t=0"/>에는 여러 무리를 함께 평균한 heading이 실제와 0.35 rad만큼 다르기 때문이다.
                    </p>
                    <p>
                        칩으로 <code>n_particles</code>를 바꿀 수 있다. 이 시드에서는 500개일 때 실패한다. 첫 이동 뒤에 모든 particle의
                        heading이 180° 근처가 되고, 추정이 로봇에서 멀어진다. 150개일 때는 올바른 무리가 남지만, σ를 다룬 절의 횟수가
                        보여 주듯 우연이다.
                    </p>
                </>}
            />
            <SandboxScene
                presets={[{name: "corridor03_drift"}]}
                run={runParticleFilter}
                params={{n_particles: 2000, x0: 4.25, y0: 1.75, range_max: 2.5, sigma_range: 0.3, sigma_xy: 0.05, sigma_theta: 0.05, seed: 42}}
                chips={[{key: "n_particles", values: [150, 500, 2000]}]}
                label={t(
                    "Particle filter: dots are particles colored by w·N. Only the heading group near 0° remains after the first move.",
                    "particle filter: 점은 particle, 색은 w·N을 나타낸다. 첫 이동 뒤에는 heading이 0° 근처인 무리만 남는다.",
                )}
            />

            <h2>Implementation</h2>
            <T
                en={<p>
                    These are the repository's Python and C++ sources. Both draw random numbers in the same order from the
                    same generator, so the same seed gives the same particles. The sandbox above runs a TypeScript version of
                    the same algorithm. The seed comes from the scenario. The filter draws from a substream of it
                    that is independent of the simulated noise.
                </p>}
                ko={<p>
                    저장소의 Python·C++ 소스다. 두 구현은 같은 난수 생성기에서 같은 순서로 난수를 뽑으므로, 시드가 같으면 particle도
                    같다. 위 sandbox는 같은 알고리즘을 TypeScript로 옮긴 것이다. 시드는 시나리오에서 가져온다. 필터는 그 시드의
                    부분 스트림을 쓰며, 이 스트림은 시뮬레이션의 노이즈와 독립이다.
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
                <li>
                    A. Kong, J. S. Liu, W. H. Wong,{" "}
                    <a href="https://doi.org/10.1080/01621459.1994.10476469" target="_blank" rel="noopener noreferrer">
                        <em>Sequential Imputations and Bayesian Missing Data Problems</em>
                    </a>,
                    Journal of the American Statistical Association 89(425):278–288, 1994 — the effective sample size
                    in terms of the variation of the weights.
                </li>
                <li>
                    A. Doucet, S. Godsill, C. Andrieu,{" "}
                    <a href="https://doi.org/10.1023/A:1008935410038" target="_blank" rel="noopener noreferrer">
                        <em>On sequential Monte Carlo sampling methods for Bayesian filtering</em>
                    </a>,
                    Statistics and Computing 10(3):197–208, 2000 — the weight recursion, the growth of the weight
                    variance and the optimal proposal.
                </li>
                <li>
                    G. Kitagawa,{" "}
                    <a href="https://doi.org/10.1080/10618600.1996.10474692" target="_blank" rel="noopener noreferrer">
                        <em>Monte Carlo Filter and Smoother for Non-Gaussian Nonlinear State Space Models</em>
                    </a>,
                    Journal of Computational and Graphical Statistics 5(1):1–25, 1996 — resampling with evenly spaced
                    thresholds.
                </li>
                <li>
                    R. Douc, O. Cappé,{" "}
                    <a href="https://doi.org/10.1109/ISPA.2005.195385" target="_blank" rel="noopener noreferrer">
                        <em>Comparison of resampling schemes for particle filtering</em>
                    </a>,
                    Proc. 4th Int. Symposium on Image and Signal Processing and Analysis (ISPA), 64–69, 2005.
                </li>
            </ol>
        </>
    )
}

export default ParticleFilterPage
