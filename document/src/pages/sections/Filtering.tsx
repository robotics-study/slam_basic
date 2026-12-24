import {Layer, Shape, Stage} from "react-konva";
import {T, useLang, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import CanvasFigure from "../../components/CanvasFigure";
import {HEAT_LOW, PARTICLE_COLOR, mixHex, withAlpha} from "../../libs/trace/timeline";
import {useCanvasColors} from "../../libs/useTheme";

// filtering 갈래 소개 — SLAM 의 두 절반을 분리해 가르치는 뿌리 갈래. 정적 피겨 하나:
// 같은 미지의 벽 앞에서 왼쪽은 알려진 지도, 가운데는 자세의 이산 belief(히스토그램),
// 오른쪽은 같은 문제에 대한 표본 표현(입자).

// 고정 픽셀 격자 (# = 점유) — corridor01 과 같은 구조: 균일한 한 셀 두께의 경계와
// 중앙 행에 문이 난 기둥. 세 패널이 같은 맵을 공유해야 "같은 문제, 다른 belief 표현"이
// 눈에 들어온다 — 그래서 belief 는 MAP 에서 파생한다 (따로 쓰지 않아 어긋날 수 없다).
// 좌표 계약: 셀은 [row, col] (row 0 = 최상단), 입자는 [col, row] — 같은 읽기 순서.
const MAP: string[] = [
    "#############",
    "#...#...#...#",
    "#...#...#...#",
    "#...........#",
    "#...#...#...#",
    "#...#...#...#",
    "#############",
];

// 자세 가설이 몰려 있는 핫스팟 자유 셀 ([row, col]) — belief 열과 입자 무더기가 같은
// 곳을 가리킨다. 벽을 핫스팟에 두면 안 된다: 자세는 벽에 있을 수 없다.
const HOT_CELLS: Array<[number, number]> = [[2, 10], [3, 10], [4, 10]];

// 히스토그램 패널의 셀 확률: 핫스팟 0.9, 나머지 자유 셀은 옅게 (0.05) — MAP 에서 파생.
const beliefAt = (r: number, c: number): number =>
    HOT_CELLS.some(([hr, hc]) => hr === r && hc === c) ? 0.9 : 0.05;

// 입자 패널: 같은 핫스팟 주위의 표본 — [col, row], MAP 과 같은 읽기 순서 (row 0 = 위).
const PARTICLES: Array<[number, number]> = [
    [9.7, 2.8], [10.4, 3.6], [10.1, 4.3], [10.8, 2.5], [9.4, 3.4], [10.2, 2.9],
];

const BeliefVsParticles = () => {
    const colors = useCanvasColors();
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
                        // 히스토그램 패널: 벽은 세 패널 공통의 지도 색, 자유 셀에만 확률 열을
                        // 얹는다 — 라이브 재생의 belief 히트맵과 같은 색 (HEAT_LOW → PARTICLE).
                        ctx.fillStyle = occ
                            ? withAlpha(colors.text, 0.78)
                            : withAlpha(mixHex(HEAT_LOW, PARTICLE_COLOR, beliefAt(r, c)), 0.55);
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
                    {t("belief over pose: one cell per hypothesis", "자세 belief: 가설 하나당 셀")}
                </figcaption>
            </figure>
            <figure className="m-0">
                <Stage width={w} height={h} listening={false}>
                    {gridLayer(false)}
                    <Layer>
                        <Shape listening={false} fill={PARTICLE_COLOR} opacity={0.9} sceneFunc={(ctx, shape) => {
                            // 입자는 [col, row]: x 가 열 (col), y 가 행 (row, 위가 0) — 격자와 같은 축.
                            for (const [x, y] of PARTICLES) {
                                ctx.beginPath();
                                ctx.arc(x * cell, y * cell, 3.4, 0, Math.PI * 2);
                                ctx.fillStrokeShape(shape);
                            }
                        }}/>
                    </Layer>
                </Stage>
                <figcaption className="text-xs text-muted text-center mt-1 block">
                    {t("belief over pose: samples", "자세 belief: 표본")}
                </figcaption>
            </figure>
        </div>
    );
};

// filtering 갈래 소개 페이지 — 알고리즘 각론 전에 "이 갈래가 무엇인가"를 가르친다.
const FilteringEstimation = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Knowing where the robot is already solves half of SLAM. This branch covers that half,
                    estimating the pose on a known map, and the opposite half, estimating the map from a
                    known pose. The two problems differ in <em>which quantity is unknown</em>. The recursion
                    that solves them is the same, so we apply it to the pose first and to the map second.
                </p>}
                ko={<p>
                    로봇의 위치를 알면 SLAM의 절반은 풀린 셈이다. 이 갈래는 알려진 지도에서 자세를 추정하는
                    문제와, 알려진 자세에서 지도를 추정하는 문제를 따로 다룬다. localization과 mapping은{" "}
                    <em>무엇을 미지수로 두는가</em>가 다를 뿐 같은 재귀로 풀린다. 먼저 자세에 적용하고,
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
                    상태는 world 좌표의 자세 <InlineMath math="x_t = (x, y, \theta)"/>다. 로봇은 스텝마다
                    자기 프레임에서 표현된 노이즈 섞인 이동 명령{" "}
                    <InlineMath math="u_t = (\Delta x, \Delta y, \Delta\theta)"/>와 센서 관측을 받는다.
                    관측은 빔 스캔(레이저가 맞은 점들, 로봇 프레임)이거나 랜드마크 관측{" "}
                    <InlineMath math="(id, \beta, r)"/>이다. Markov 가정에 따르면 다음 상태를 예측하는 데
                    필요한 과거 정보는 모두 <InlineMath math="x_{t-1}"/>에 들어 있고, 관측은 현재 상태에만
                    의존한다.
                </p>}
            />
            <BlockMath math="p(x_t \mid x_{0:t-1}, z_{1:t-1}, u_{1:t}) = p(x_t \mid x_{t-1}, u_t), \qquad p(z_t \mid x_{0:t}, z_{1:t-1}, u_{1:t}) = p(z_t \mid x_t)"/>
            <Terms items={[
                ["x_t", t("the pose (x, y, θ), unknown.", "자세 (x, y, θ). 미지수다.")],
                ["z_t", t("the observation (a beam scan or a landmark list).", "관측 (빔 스캔 또는 랜드마크 목록).")],
                ["u_t", t("the odometry command: the true motion plus noise.", "오도메트리 명령. 실제 이동에 노이즈가 더해진 값이다.")],
            ]}/>

            <h2>{t("The Recursive Bayes Filter", "재귀 Bayes 필터")}</h2>
            <T
                en={<p>
                    The belief <InlineMath math="bel(x_t)"/> is updated in two stages. Prediction pushes the
                    belief through the motion model. The update multiplies in the sensor likelihood and
                    renormalizes:
                </p>}
                ko={<p>
                    belief <InlineMath math="bel(x_t)"/>는 두 단계로 갱신된다. 예측 단계에서는 belief를 운동
                    모델에 통과시키고, 갱신 단계에서는 센서 우도를 곱한 뒤 정규화한다.
                </p>}
            />
            <BlockMath math="bel(x_t)=\eta\;p(z_t\mid x_t)\!\int p(x_t\mid x_{t-1},u_t)\,bel(x_{t-1})\,dx_{t-1}"/>
            <Terms items={[
                ["bel(x_t)", t("the current belief. The algorithms differ in how they represent it (histogram or samples).",
                    "현재 belief. 알고리즘마다 표현 방식이 다르다 (히스토그램 또는 표본).")],
                ["p(z_t\\mid x_t)", t("the sensor model: range noise for beams, bearing/range noise for landmarks.",
                    "센서 모델. 빔에는 거리 노이즈, 랜드마크에는 bearing/range 노이즈가 있다.")],
                ["\\eta", t("the normalizing constant.", "정규화 상수.")],
            ]}/>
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
                    알고리즘은 이 적분을 처리하는 방법에서 갈린다. 자세를 셀로 이산화하면 적분이 유한 합이 되어
                    그대로 계산할 수 있다. 이것이 histogram filter다. 자세를 연속으로 두면 belief를 표본으로
                    나타낸다. 운동 모델에서 자세 <InlineMath math="M"/>개를 뽑고, 예측한 관측이{" "}
                    <InlineMath math="z_t"/>와 얼마나 맞는지에 따라 가중치를 매기고, 가중치가 소수의 표본에
                    몰리면 리샘플링한다. 이것이 particle filter다. 알려진 지도 위의 자세 추정에 쓰면 Monte Carlo
                    Localization이라고 부른다.
                </p>}
            />

            <CanvasFigure label={t("Belief over a pose: cells vs samples", "자세 belief의 두 표현: 셀과 표본")} tight>
                <BeliefVsParticles/>
            </CanvasFigure>

            <h2>{t("Two Halves of SLAM", "SLAM의 두 절반")}</h2>
            <T
                en={<p>
                    Running the same recursion with the map as the unknown gives mapping. Each cell keeps an
                    independent belief stored as log-odds, which turns the update into an addition: an inverse
                    sensor model supplies one number per cell the beam touches. When the map has to be built{" "}
                    <em>from</em> the robot's own estimated poses, the two problems must be solved together.
                    The filter_based and graph_based branches do that. Here the two halves are kept separate so
                    that each can be studied by itself.
                </p>}
                ko={<p>
                    지도를 미지수로 두고 같은 재귀를 돌리면 mapping이 된다. 셀마다 독립된 belief를 log-odds로
                    저장하면 갱신이 덧셈으로 바뀐다. 더할 값은 inverse sensor model이 빔이 지나거나 맞은 셀마다
                    하나씩 준다. 지도를 로봇이 <em>추정한</em> 자세로 만들어야 할 때는 두 문제를 함께 풀어야
                    하며, 이는 filter_based와 graph_based 갈래에서 다룬다. 여기서는 각각을 따로 이해할 수 있도록
                    둘을 분리해 둔다.
                </p>}
            />

            <h2>{t("Algorithms in This Branch", "이 갈래의 알고리즘")}</h2>
            <T
                en={<ul>
                    <li><strong>Histogram Filter</strong> — the recursion on a discrete pose space. It enumerates
                        every state, so it has no approximation beyond the discretization, but its cost grows
                        exponentially with the state dimension.</li>
                    <li><strong>Log-Odds Grid Mapping</strong> — the pose is known and the map is unknown. Each cell
                        holds an independent log-odds value (Moravec and Elfes, in the form used by Thrun's
                        textbook).</li>
                    <li><strong>Particle Filter</strong> — the bootstrap filter: the pose belief is a set of weighted
                        samples, updated by importance sampling and resampling.</li>
                    <li><strong>MCL</strong> — particle-filter localization on a known map, with KLD-sampling (Fox)
                        choosing the number of samples at every step.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Histogram Filter</strong> — 이산 자세 공간에서 돌리는 재귀. 모든 상태를 열거하므로
                        이산화 외의 근사가 없지만, 비용이 상태 차원에 대해 지수적으로 커진다.</li>
                    <li><strong>Log-Odds Grid Mapping</strong> — 자세를 알고 지도를 모르는 경우. 셀마다 독립된 log-odds
                        값을 둔다(Moravec·Elfes의 방법을 Thrun 교과서의 형식으로 쓴 것).</li>
                    <li><strong>Particle Filter</strong> — bootstrap filter. 자세 belief를 가중 표본으로 나타내고
                        importance sampling과 리샘플링으로 갱신한다.</li>
                    <li><strong>MCL</strong> — 알려진 지도에서 particle filter로 자세를 추정하고, KLD-sampling(Fox)으로
                        표본 수를 스텝마다 정한다.</li>
                </ul>}
            />
        </>
    )
}

export default FilteringEstimation
