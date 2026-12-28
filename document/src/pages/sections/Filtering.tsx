import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import Proof from "../../components/math/Proof";
import CanvasFigure from "../../components/CanvasFigure";
import {mixHex, PALETTES, withAlpha} from "../../libs/trace/timeline";
import {useTheme} from "../../libs/useTheme";

// filtering 섹션 소개 — localization 과 mapping 을 따로 다룬다. 정적 피겨 하나:
// 같은 벽 앞에서 왼쪽은 알려진 지도, 가운데는 pose의 이산 belief(histogram),
// 오른쪽은 같은 문제에 대한 sample 표현(particle).

// 고정 픽셀 grid (# = 점유) — corridor01 과 같은 구조: 균일한 한 셀 두께의 경계와
// 중앙 행에 문이 난 기둥. 세 패널이 같은 맵을 공유해야 "같은 문제, 다른 belief 표현"이
// 눈에 들어온다 — 그래서 belief 는 MAP 에서 파생한다 (따로 쓰지 않아 어긋날 수 없다).
// 좌표 계약: 셀은 [row, col] (row 0 = 최상단), particle은 [col, row] — 같은 읽기 순서.
const MAP: string[] = [
    "#############",
    "#...#...#...#",
    "#...#...#...#",
    "#...........#",
    "#...#...#...#",
    "#...#...#...#",
    "#############",
];

// pose 가설이 몰려 있는 핫스팟 free cell ([row, col]) — belief 열과 particle 무더기가 같은
// 곳을 가리킨다. 벽을 핫스팟에 두면 안 된다: pose는 벽에 있을 수 없다.
const HOT_CELLS: Array<[number, number]> = [[2, 10], [3, 10], [4, 10]];

// histogram 패널의 셀 확률: 핫스팟 0.9, 나머지 free cell은 옅게 (0.05) — MAP 에서 파생.
const beliefAt = (r: number, c: number): number =>
    HOT_CELLS.some(([hr, hc]) => hr === r && hc === c) ? 0.9 : 0.05;

// particle 패널: 같은 핫스팟 주위의 sample — [col, row], MAP 과 같은 읽기 순서 (row 0 = 위).
const PARTICLES: Array<[number, number]> = [
    [9.7, 2.8], [10.4, 3.6], [10.1, 4.3], [10.8, 2.5], [9.4, 3.4], [10.2, 2.9],
];

const BeliefVsParticles = () => {
    const palette = PALETTES[useTheme()];
    // 피겨 안의 캡션도 언어 전환을 따른다.
    const lang = useLang().lang;
    const t = (en: string, ko: string) => (lang === "ko" ? ko : en);
    const cell = 16;
    const w = MAP[0].length * cell;
    const h = MAP.length * cell;

    const gridLayer = (belief: boolean) => (
        <Layer>
            <Shape listening={false} sceneFunc={(ctx) => {
                for (let r = 0; r < MAP.length; r++) {
                    for (let c = 0; c < MAP[0].length; c++) {
                        const occ = MAP[r][c] === "#";
                        if (!belief && !occ) continue;
                        // histogram 패널: 벽은 세 패널 공통의 지도 색, free cell에만 확률 열을
                        // 얹는다 — 라이브 재생의 belief 히트맵과 같은 색 (low → particle).
                        ctx.fillStyle = occ
                            ? palette.wall
                            : withAlpha(mixHex(palette.low, palette.particle, beliefAt(r, c)), 0.55);
                        ctx.beginPath();
                        ctx.rect(c * cell, r * cell, cell, cell);
                        ctx.fill();
                    }
                }
            }}/>
        </Layer>
    );

    return (
        <div className="flex flex-wrap items-start justify-center gap-6 my-5">
            <figure className="m-0">
                <Stage width={w} height={h} listening={false}>
                    {gridLayer(false)}
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("the map (known here)", "지도 (여기서는 알려짐)")}
                </figcaption>
            </figure>
            <figure className="m-0">
                <Stage width={w} height={h} listening={false}>
                    {gridLayer(true)}
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("belief over pose: one cell per hypothesis", "pose belief: 가설 하나당 셀")}
                </figcaption>
            </figure>
            <figure className="m-0">
                <Stage width={w} height={h} listening={false}>
                    {gridLayer(false)}
                    <Layer>
                        <Shape listening={false} fill={palette.particle} opacity={0.9} sceneFunc={(ctx, shape) => {
                            // particle은 [col, row]: x 가 열 (col), y 가 행 (row, 위가 0) — grid와 같은 축.
                            for (const [x, y] of PARTICLES) {
                                ctx.beginPath();
                                ctx.arc(x * cell, y * cell, 3.4, 0, Math.PI * 2);
                                ctx.fillStrokeShape(shape);
                            }
                        }}/>
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("belief over pose: samples", "pose belief: sample")}
                </figcaption>
            </figure>
        </div>
    );
};

// filtering 섹션 소개 페이지 — 알고리즘 각론 전에 "이 섹션이 무엇인가"를 가르친다.
const FilteringEstimation = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    SLAM estimates the pose and the map together. This section treats the two separately: localization on a known map, and mapping from known poses. The two problems differ in <em>which quantity is unknown</em>. The recursion
                    that solves them is the same, so we apply it to the pose first and to the map second.
                </p>}
                ko={<p>
                    SLAM은 pose와 지도를 함께 추정한다. 이 섹션에서는 알려진 지도에서 pose를 추정하는 localization과, 알려진 pose에서 지도를 추정하는 mapping을 따로 다룬다. 두 문제는{" "}
                    <em>무엇을 미지수로 두는가</em>가 다를 뿐 같은 재귀로 풀린다. 먼저 pose에 적용하고,
                    그다음 지도에 적용한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The state is the pose <InlineMath math="x_t = (x, y, \theta)"/> in world coordinates.
                    At every step the robot receives a noisy motion command{" "}
                    <InlineMath math="u_t = (\Delta x, \Delta y, \Delta\theta)"/> in its own frame and a
                    sensor reading. The reading is either a beam scan (laser hit points in the robot frame)
                    or a set of landmark observations <InlineMath math="(id, \beta, r)"/>. Under the Markov
                    assumption, everything the past says about the next state is contained in{" "}
                    <InlineMath math="x_{t-1}"/>, and the observation depends only on the current state:
                </p>}
                ko={<p>
                    상태는 world 좌표의 pose <InlineMath math="x_t = (x, y, \theta)"/>다. 로봇은 스텝마다
                    자기 프레임에서 표현된 노이즈 섞인 이동 명령{" "}
                    <InlineMath math="u_t = (\Delta x, \Delta y, \Delta\theta)"/>와 센서 관측을 받는다.
                    관측은 빔 스캔(레이저가 맞은 점들, robot frame)이거나 landmark 관측{" "}
                    <InlineMath math="(id, \beta, r)"/>이다. Markov 가정에 따르면 다음 상태를 예측하는 데
                    필요한 과거 정보는 모두 <InlineMath math="x_{t-1}"/>에 들어 있고, 관측은 현재 상태에만
                    의존한다.
                </p>}
            />
            <BlockMath math="p(x_t \mid x_{0:t-1}, z_{1:t-1}, u_{1:t}) = p(x_t \mid x_{t-1}, u_t), \qquad p(z_t \mid x_{0:t}, z_{1:t-1}, u_{1:t}) = p(z_t \mid x_t)"/>
            <Terms items={[
                ["x_t", t("the pose (x, y, θ), unknown.", "pose (x, y, θ). 미지수다.")],
                ["z_t", t("the observation (a beam scan or a landmark list).", "관측 (빔 스캔 또는 landmark 목록).")],
                ["u_t", t("the odometry command: the true motion plus noise.", "odometry 명령. 실제 이동에 노이즈가 더해진 값이다.")],
            ]}/>

            <T
                en={<>
                    <p>
                        The assumptions are used in the derivation below, and each of them can fail. The transition
                        model excludes a slip that persists over several steps, since the previous pose does not
                        reveal it. The observation model excludes people walking through the scene, because then two
                        scans from the same pose are still dependent through something that is not in the state. The
                        remedy in both cases is to add the missing quantity to the state, at the price of a larger
                        state, or to widen the noise model so that it covers the effect.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 가정들은 아래 유도에서 그대로 쓰이며, 각각 깨질 수 있다. 여러 스텝 동안 계속되는 미끄러짐은 transition model의 가정에 어긋난다. 직전
                        pose만으로는 미끄러지는 중인지 알 수 없기 때문이다. 사람이 지나다니는 장면은 observation model의 가정에 어긋난다. 같은 pose에서 얻은 두 스캔이
                        상태에 없는 무언가를 통해 여전히 의존하기 때문이다. 두 경우 모두 빠진 양을 상태에 넣거나, 그 영향까지 포함하도록 노이즈 모델을 넓혀서 대처한다. 앞의 방법을 쓰면
                        상태가 커진다.
                    </p>
                </>}
            />

            <h2>{t("The Recursive Bayes Filter", "Recursive Bayes Filter")}</h2>
            <T
                en={<p>
                    The belief <InlineMath math="bel(x_t)"/> is updated in two stages. Prediction pushes the
                    belief through the motion model. The update multiplies in the sensor likelihood and
                    renormalizes:
                </p>}
                ko={<p>
                    belief <InlineMath math="bel(x_t)"/>는 두 단계로 갱신된다. prediction 단계에서는 belief를 motion
                    model에 통과시키고, update 단계에서는 센서 likelihood를 곱한 뒤 정규화한다.
                </p>}
            />
            <BlockMath math="bel(x_t)=\eta\;p(z_t\mid x_t)\!\int p(x_t\mid x_{t-1},u_t)\,bel(x_{t-1})\,dx_{t-1}"/>
            <Terms items={[
                ["bel(x_t)", t("the current belief. The algorithms differ in how they represent it (histogram or samples).",
                    "현재 belief. 알고리즘마다 표현 방식이 다르다 (histogram 또는 sample).")],
                ["p(z_t\\mid x_t)", t("the sensor model: range noise for beams, bearing/range noise for landmarks.",
                    "센서 모델. 빔에는 거리 노이즈, landmark에는 bearing/range 노이즈가 있다.")],
                ["\\eta", t("the normalizing constant.", "정규화 상수.")],
            ]}/>
            <T
                en={<>
                    <p>
                        The recursion is not an additional modeling choice. It follows from Bayes' theorem and the two
                        assumptions above. Define the belief as the posterior given all data so far,{" "}
                        <InlineMath math="bel(x_t) = p(x_t \mid z_{1:t}, u_{1:t})"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 재귀는 따로 고른 모델이 아니다. Bayes 정리와 위의 두 가정에서 나온다. belief를 지금까지의 모든 데이터가 주어졌을 때의 posterior{" "}
                        <InlineMath math="bel(x_t) = p(x_t \mid z_{1:t}, u_{1:t})"/>로 정의한다.
                    </p>
                </>}
            />
            <Proof title={t("Derivation of the recursion", "재귀식의 유도")}>
                <T
                    en={<>
                        <p>
                            <strong>Step 1.</strong> Apply Bayes' theorem to the newest observation, with everything
                            else as the condition:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>1단계.</strong> 나머지를 모두 조건으로 두고 가장 새로운 관측에 Bayes 정리를 적용한다.
                        </p>
                    </>}
                />
                <BlockMath math="p(x_t \mid z_{1:t}, u_{1:t}) = \frac{p(z_t \mid x_t, z_{1:t-1}, u_{1:t})\; p(x_t \mid z_{1:t-1}, u_{1:t})}{p(z_t \mid z_{1:t-1}, u_{1:t})} = \eta\; p(z_t \mid x_t)\; \overline{bel}(x_t)"/>
                <Terms items={[
                    ["\\overline{bel}(x_t)", <T en={<>new term: the prediction <InlineMath math="p(x_t \mid z_{1:t-1}, u_{1:t})"/>, the belief before <InlineMath math="z_t"/> is used</>} ko={<>새로 추가된 항. prediction <InlineMath math="p(x_t \mid z_{1:t-1}, u_{1:t})"/>. <InlineMath math="z_t"/>를 쓰기 전의 belief다</>}/>],
                    ["\\eta", <T en={<>the inverse of the denominator. It does not depend on <InlineMath math="x_t"/>, so it is found by requiring the result to sum to 1</>} ko={<>분모의 역수. <InlineMath math="x_t"/>에 의존하지 않으므로 결과의 합이 1이라는 조건으로 구한다</>}/>],
                    ["p(z_t \\mid x_t)", <T en={<>the sensor model. The observation assumption removed <InlineMath math="z_{1:t-1}"/> and <InlineMath math="u_{1:t}"/> from the condition</>} ko={<>센서 모델. 관측에 대한 가정 덕분에 조건에서 <InlineMath math="z_{1:t-1}"/>과 <InlineMath math="u_{1:t}"/>가 없어졌다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            <strong>Step 2.</strong> Introduce the previous state with the law of total probability:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>2단계.</strong> 전체 확률의 법칙으로 직전 상태를 끌어들인다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} \overline{bel}(x_t) &= \int p(x_t \mid x_{t-1}, z_{1:t-1}, u_{1:t})\; p(x_{t-1} \mid z_{1:t-1}, u_{1:t})\, dx_{t-1} \\[6pt] &= \int p(x_t \mid x_{t-1}, u_t)\; bel(x_{t-1})\, dx_{t-1} \end{aligned}"/>
                <Terms items={[
                    ["x_{t-1}", t("the previous pose, integrated out", "직전 pose. 적분해 없앤다")],
                    ["p(x_t \\mid x_{t-1}, u_t)", t("the motion model. The Markov assumption removed the older data", "motion model. Markov 가정 덕분에 더 오래된 데이터가 없어졌다")],
                    ["bel(x_{t-1})", <T en={<>the belief of the previous step. The command <InlineMath math="u_t"/> is dropped from its condition because a later command says nothing about an earlier pose</>} ko={<>직전 스텝의 belief. 나중 명령은 이전 pose에 대해 아무것도 말해 주지 않으므로 조건에서 <InlineMath math="u_t"/>를 뺐다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            Substituting step 2 into step 1 gives the recursion. The data{" "}
                            <InlineMath math="z_{1:t-1}"/> and <InlineMath math="u_{1:t-1}"/> appear only through{" "}
                            <InlineMath math="bel(x_{t-1})"/>, so they do not have to be stored.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            2단계를 1단계에 대입하면 재귀식이 된다. <InlineMath math="z_{1:t-1}"/>과 <InlineMath math="u_{1:t-1}"/>은{" "}
                            <InlineMath math="bel(x_{t-1})"/>을 통해서만 나타나므로 저장할 필요가 없다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        Prediction spreads the belief, since it averages over the motion noise, and the update narrows
                        it on average. The recursion is exact, but it cannot in general be evaluated: the belief is a
                        function on a three-dimensional space, and the integral has to be computed for every value of{" "}
                        <InlineMath math="x_t"/>. Each algorithm therefore restricts the belief to a family that a
                        computer can store.
                    </p>
                </>}
                ko={<>
                    <p>
                        prediction은 motion noise에 대해 평균을 내므로 belief를 넓히고, update는 평균적으로 belief를 좁힌다. 재귀식은 정확하지만 일반적으로
                        그대로 계산할 수는 없다. belief가 3차원 공간 위의 함수이고, 모든 <InlineMath math="x_t"/> 값마다 적분을 해야 하기 때문이다. 그래서
                        알고리즘마다 컴퓨터에 저장할 수 있는 형태로 belief를 제한한다.
                    </p>
                </>}
            />

            <h2>{t("The Kalman Filter as the Gaussian Case", "Gaussian인 경우의 Kalman Filter")}</h2>
            <T
                en={<>
                    <p>
                        There is one important case in which the integral has a closed form. If both models are linear
                        with Gaussian noise and the initial belief is Gaussian, every later belief is Gaussian as
                        well, and only a mean and a variance have to be stored. This is the Kalman filter (Kalman,
                        1960). The scalar version shows the whole mechanism:
                    </p>
                </>}
                ko={<>
                    <p>
                        적분이 closed form으로 풀리는 중요한 경우가 하나 있다. 두 모델이 선형이고 노이즈가 Gaussian이며 처음 belief도 Gaussian이면, 이후의
                        belief도 모두 Gaussian이다. 평균과 분산만 저장하면 된다. 이것이 Kalman filter다(Kalman, 1960). 스칼라 경우만 보아도 원리가 다
                        드러난다.
                    </p>
                </>}
            />
            <BlockMath math="\bar\mu = \mu + u, \quad \bar\sigma^2 = \sigma^2 + Q, \qquad K = \frac{\bar\sigma^2}{\bar\sigma^2 + R}, \quad \mu' = \bar\mu + K(z - \bar\mu), \quad \sigma'^2 = (1 - K)\,\bar\sigma^2"/>
            <Terms items={[
                ["\\mu,\\ \\sigma^2", t("new term: mean and variance of the previous belief", "새로 추가된 항. 직전 belief의 평균과 분산")],
                ["\\bar\\mu,\\ \\bar\\sigma^2", <T en={<>new term: mean and variance after prediction with <InlineMath math="x_t = x_{t-1} + u + w"/>, <InlineMath math="w \sim \mathcal N(0, Q)"/></>} ko={<>새로 추가된 항. <InlineMath math="x_t = x_{t-1} + u + w"/>, <InlineMath math="w \sim \mathcal N(0, Q)"/>로 prediction한 뒤의 평균과 분산</>}/>],
                ["K", <T en={<>new term: the Kalman gain, between 0 and 1: the share of the innovation <InlineMath math="z - \bar\mu"/> that is accepted</>} ko={<>새로 추가된 항. Kalman gain. 0과 1 사이의 값으로, innovation <InlineMath math="z - \bar\mu"/> 가운데 받아들이는 비율이다</>}/>],
                ["\\mu',\\ \\sigma'^2", <T en={<>new term: mean and variance after the update with <InlineMath math="z = x_t + v"/>, <InlineMath math="v \sim \mathcal N(0, R)"/></>} ko={<>새로 추가된 항. <InlineMath math="z = x_t + v"/>, <InlineMath math="v \sim \mathcal N(0, R)"/>로 update한 뒤의 평균과 분산</>}/>],
                ["Q,\\ R", t("new term: variances of the motion noise and of the measurement noise", "새로 추가된 항. motion noise와 measurement noise의 분산")],
            ]}/>
            <Proof title={t("Derivation in one dimension", "1차원에서의 유도")}>
                <T
                    en={<>
                        <p>
                            <strong>Prediction.</strong> <InlineMath math="x_t"/> is a sum of two independent
                            Gaussians and a constant, so it is Gaussian, the means add and the variances add.
                        </p>
                        <p>
                            <strong>Update.</strong> The posterior is proportional to the product of the two
                            exponentials. Collect the exponent as a quadratic in <InlineMath math="x"/>:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>Prediction.</strong> <InlineMath math="x_t"/>는 독립인 Gaussian 두 개와 상수의 합이므로
                            Gaussian이다. 평균은 평균끼리, 분산은 분산끼리 더한다.
                        </p>
                        <p>
                            <strong>Update.</strong> posterior는 두 지수함수의 곱에 비례한다. 지수를 <InlineMath math="x"/>의 이차식으로
                            정리한다.
                        </p>
                    </>}
                />
                <BlockMath math="\frac{(x - \bar\mu)^2}{\bar\sigma^2} + \frac{(z - x)^2}{R} = \left(\frac1{\bar\sigma^2} + \frac1R\right)\left(x - \mu'\right)^2 + \text{const}, \qquad \mu' = \frac{R\,\bar\mu + \bar\sigma^2 z}{\bar\sigma^2 + R}"/>
                <Terms items={[
                    ["x", <T en={<>the state at time <InlineMath math="t"/></>} ko={<>시각 <InlineMath math="t"/>의 상태</>}/>],
                    ["z", t("the measurement", "측정값")],
                    ["\\bar\\mu,\\ \\bar\\sigma^2,\\ R", t("predicted mean and variance, and the measurement noise variance", "예측한 평균과 분산, measurement noise의 분산")],
                    ["\\mu'", t("the value at which the quadratic is smallest, hence the mean of the posterior", "이차식이 가장 작아지는 값. 따라서 posterior의 평균이다")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The exponent is quadratic, so the posterior is Gaussian. Its inverse variance is{" "}
                            <InlineMath math="1/\bar\sigma^2 + 1/R"/>, which gives{" "}
                            <InlineMath math="\sigma'^2 = \bar\sigma^2R/(\bar\sigma^2+R) = (1-K)\bar\sigma^2"/>, and{" "}
                            <InlineMath math="\mu' = \bar\mu + \frac{\bar\sigma^2}{\bar\sigma^2+R}(z - \bar\mu)"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            지수가 이차식이므로 posterior는 Gaussian이다. 분산의 역수가 <InlineMath math="1/\bar\sigma^2 + 1/R"/>이므로{" "}
                            <InlineMath math="\sigma'^2 = \bar\sigma^2R/(\bar\sigma^2+R) = (1-K)\bar\sigma^2"/>이고,{" "}
                            <InlineMath math="\mu' = \bar\mu + \frac{\bar\sigma^2}{\bar\sigma^2+R}(z - \bar\mu)"/>이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Example.</strong> Start with <InlineMath math="\mathcal N(0, 1)"/>, move by{" "}
                        <InlineMath math="u = 2"/> with <InlineMath math="Q = 1"/>: the prediction is{" "}
                        <InlineMath math="\mathcal N(2, 2)"/>. A measurement <InlineMath math="z = 3"/> with{" "}
                        <InlineMath math="R = 2"/> gives <InlineMath math="K = 2/(2+2) = 0.5"/>, the mean{" "}
                        <InlineMath math="2 + 0.5\cdot 1 = 2.5"/> and the variance{" "}
                        <InlineMath math="0.5\cdot 2 = 1"/>. The measurement and the prediction are equally uncertain,
                        so the result lies halfway between them, with half the variance of either.
                    </p>
                    <p>
                        Robot pose estimation does not fit these conditions. The motion model contains{" "}
                        <InlineMath math="\cos\theta"/> and <InlineMath math="\sin\theta"/>, and a range scan compared
                        with a map gives a likelihood with several maxima. The extended Kalman filter handles the
                        first difficulty by linearizing around the mean, as in EKF-SLAM. It does not handle the
                        second: a robot that may be in either of two similar rooms cannot be described by one mean.
                        The algorithms of this section keep beliefs of arbitrary shape for that reason.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>예제.</strong> <InlineMath math="\mathcal N(0, 1)"/>에서 시작해 <InlineMath math="u = 2"/>만큼
                        이동하고 <InlineMath math="Q = 1"/>이라고 하자. prediction은 <InlineMath math="\mathcal N(2, 2)"/>다.{" "}
                        <InlineMath math="R = 2"/>인 측정값 <InlineMath math="z = 3"/>을 얻으면{" "}
                        <InlineMath math="K = 2/(2+2) = 0.5"/>이고, 평균은 <InlineMath math="2 + 0.5\cdot 1 = 2.5"/>, 분산은{" "}
                        <InlineMath math="0.5\cdot 2 = 1"/>이다. 측정과 예측의 불확실성이 같으므로 결과는 둘의 한가운데에 놓이고, 분산은 각각의 절반이다.
                    </p>
                    <p>
                        로봇의 pose 추정은 이 조건에 맞지 않는다. motion model에는 <InlineMath math="\cos\theta"/>,{" "}
                        <InlineMath math="\sin\theta"/>가 들어 있고, range 스캔을 지도와 비교해 얻는 likelihood는 최댓값이 여러 곳에 있다.
                        extended Kalman filter는 평균 주위에서 선형화해 첫째 문제를 다루며, EKF-SLAM이 그 예다. 둘째 문제는 해결하지 못한다. 비슷한 방 두 개 중
                        어디에 있는지 모르는 로봇을 평균 하나로 나타낼 수 없기 때문이다. 이 섹션의 알고리즘들이 임의의 모양을 가진 belief를 유지하는 이유다.
                    </p>
                </>}
            />

            <h2>{t("Representing the Belief", "Belief를 나타내는 방법")}</h2>

            <T
                en={<p>
                    The algorithms differ in how they handle the integral. If the pose is discretized into
                    cells, the integral becomes a finite sum and can be computed directly. That is the
                    histogram filter. If the pose stays continuous, the belief is carried by samples: draw{" "}
                    <InlineMath math="M"/> poses from the motion model, weight each by how well its predicted
                    reading matches <InlineMath math="z_t"/>, and resample when the weights concentrate on a
                    few samples. That is the particle filter. Applied to a pose on a known map, it is called
                    Monte Carlo Localization.
                </p>}
                ko={<p>
                    알고리즘은 이 적분을 처리하는 방법에서 갈린다. pose를 셀로 이산화하면 적분이 유한 합이 되어
                    그대로 계산할 수 있다. 이것이 histogram filter다. pose를 연속으로 두면 belief를 sample로
                    나타낸다. motion model에서 pose <InlineMath math="M"/>개를 뽑고, 예측한 관측이{" "}
                    <InlineMath math="z_t"/>와 얼마나 맞는지에 따라 weight를 매기고, weight가 소수의 sample에
                    몰리면 resampling한다. 이것이 particle filter다. 알려진 지도 위의 localization에 쓰면 Monte Carlo
                    Localization이라고 부른다.
                </p>}
            />

            <CanvasFigure label={t("Belief over a pose: cells vs samples", "pose belief의 두 표현: 셀과 sample")} tight>
                <BeliefVsParticles/>
            </CanvasFigure>

            <table>
                <thead>
                <tr>
                    <th></th>
                    <th>{t("belief stored as", "belief의 형태")}</th>
                    <th>{t("approximation", "근사")}</th>
                    <th>{t("cost grows with", "비용을 정하는 것")}</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>Kalman filter, EKF</td>
                    <td>{t("mean and covariance", "평균과 covariance")}</td>
                    <td>{t("unimodal, linearized", "unimodal, 선형화")}</td>
                    <td>{t("state dimension (polynomial)", "상태 차원 (다항식)")}</td>
                </tr>
                <tr>
                    <td>Histogram filter</td>
                    <td>{t("one probability per cell", "셀마다 확률 하나")}</td>
                    <td>{t("cell size", "셀 크기")}</td>
                    <td>{t("number of cells (exponential in the dimension)", "셀 수 (차원에 대해 지수적)")}</td>
                </tr>
                <tr>
                    <td>Particle filter, MCL</td>
                    <td>{t("weighted samples", "weighted sample")}</td>
                    <td>{t("sampling error", "sampling error")}</td>
                    <td>{t("number of samples", "sample 수")}</td>
                </tr>
                <tr>
                    <td>Grid mapping</td>
                    <td>{t("one log-odds value per cell of the map", "지도의 셀마다 log-odds 하나")}</td>
                    <td>{t("cells independent", "셀끼리 독립")}</td>
                    <td>{t("cells touched by the beams", "빔이 지나는 셀 수")}</td>
                </tr>
                </tbody>
            </table>

            <h2>{t("Localization and Mapping", "Localization과 Mapping")}</h2>
            <T
                en={<p>
                    Running the same recursion with the map as the unknown gives mapping. Each cell keeps an
                    independent belief stored as log-odds, which turns the update into an addition: an inverse
                    sensor model supplies one number per cell the beam touches. When the map has to be built{" "}
                    <em>from</em> the robot's own estimated poses, the two problems must be solved together.
                    The filter_based and graph_based sections do that. Here the two are kept separate so
                    that each can be studied by itself.
                </p>}
                ko={<p>
                    지도를 미지수로 두고 같은 재귀를 돌리면 mapping이 된다. 셀마다 독립된 belief를 log-odds로
                    저장하면 갱신이 덧셈으로 바뀐다. 더할 값은 inverse sensor model이 빔이 지나거나 맞은 셀마다
                    하나씩 준다. 지도를 로봇이 <em>추정한</em> pose로 만들어야 할 때는 두 문제를 함께 풀어야
                    하며, 이는 filter_based와 graph_based 섹션에서 다룬다. 여기서는 각각을 따로 이해할 수 있도록
                    둘을 분리해 둔다.
                </p>}
            />

            <T
                en={<>
                    <p>
                        The gain from the independence assumption can be seen by counting. A map of{" "}
                        <InlineMath math="C"/> cells has <InlineMath math="2^C"/> possible states, so a belief over
                        whole maps cannot be stored even for a small room. With independent cells{" "}
                        <InlineMath math="C"/> numbers are enough. The map also differs from the pose in that it does
                        not move: there is no prediction step, and only the update remains.
                    </p>
                </>}
                ko={<>
                    <p>
                        독립 가정으로 얻는 것은 개수를 세어 보면 알 수 있다. 셀이 <InlineMath math="C"/>개인 지도의 가능한 상태는{" "}
                        <InlineMath math="2^C"/>개이므로, 작은 방이라도 지도 전체에 대한 belief는 저장할 수 없다. 셀이 서로 독립이면 숫자{" "}
                        <InlineMath math="C"/>개로 충분하다. 지도는 움직이지 않는다는 점에서도 pose와 다르다. prediction 단계가 없고 update만 남는다.
                    </p>
                </>}
            />

            <h2>{t("Algorithms in This Section", "이 섹션의 알고리즘")}</h2>
            <T
                en={<ul>
                    <li><strong>Histogram Filter</strong>: the recursion on a discrete pose space. It enumerates
                        every state, so it has no approximation beyond the discretization, but its cost grows
                        exponentially with the state dimension.</li>
                    <li><strong>Log-Odds Grid Mapping</strong>: the pose is known and the map is unknown. Each cell
                        holds an independent log-odds value (Moravec and Elfes, in the form used by Thrun's
                        textbook).</li>
                    <li><strong>Particle Filter</strong>: the bootstrap filter: the pose belief is a set of weighted
                        samples, updated by importance sampling and resampling.</li>
                    <li><strong>MCL</strong>: particle-filter localization on a known map, with KLD-sampling (Fox)
                        choosing the number of samples at every step.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Histogram Filter</strong>: 이산 pose 공간에서 돌리는 재귀. 모든 상태를 열거하므로
                        이산화 외의 근사가 없지만, 비용이 상태 차원에 대해 지수적으로 커진다.</li>
                    <li><strong>Log-Odds Grid Mapping</strong>: pose를 알고 지도를 모르는 경우. 셀마다 독립된 log-odds
                        값을 둔다(Moravec·Elfes의 방법을 Thrun 교과서의 형식으로 쓴 것).</li>
                    <li><strong>Particle Filter</strong>: bootstrap filter. pose belief를 weighted sample로 나타내고
                        importance sampling과 resampling으로 갱신한다.</li>
                    <li><strong>MCL</strong>: 알려진 지도에서 particle filter로 pose를 추정하고, KLD-sampling(Fox)으로
                        sample 수를 스텝마다 정한다.</li>
                </ul>}
            />

            <h2>{t("References", "References")}</h2>
            <ol>
                <li>
                    R. E. Kalman,{" "}
                    <a href="https://doi.org/10.1115/1.3662552" target="_blank" rel="noopener noreferrer">
                        <em>A New Approach to Linear Filtering and Prediction Problems</em>
                    </a>,
                    Journal of Basic Engineering 82(1):35–45, 1960.
                </li>
                <li>
                    S. Thrun, W. Burgard, D. Fox,{" "}
                    <a href="https://mitpress.mit.edu/9780262201629/probabilistic-robotics/" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Robotics</em>
                    </a>,
                    MIT Press, 2005 — Ch. 2: the Bayes filter. Ch. 3: Gaussian filters. Ch. 4: histogram and particle
                    filters.
                </li>
            </ol>
        </>
    )
}

export default FilteringEstimation
