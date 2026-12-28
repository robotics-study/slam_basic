import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
import PageLink from "../../components/PageLink";

// place_recognition 섹션 소개 — 전에 본 장소를 센서 데이터만으로 알아보고 loop closure로 확인하는 방법.
const PlaceRecognition = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The earlier sections estimate a pose close to a known one, or they take loop closures as given. This section
                    describes where loop closures come from. The robot has to recognize a place that it has seen before, although
                    its pose estimate may be too inaccurate to say where to look.
                </p>}
                ko={<p>
                    앞의 섹션에서는 알고 있는 pose 근처에서 pose를 추정하거나, loop closure가 주어졌다고 보았다. 이 섹션에서는 loop closure를 찾는 방법을 다룬다. pose 추정이 부정확해서
                    어디를 찾아야 할지 모를 때도 로봇은 전에 본 장소를 알아보아야 한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    The robot stores one observation per place, for example an image or a LiDAR scan. For the current observation it
                    looks for a stored one that was taken at the same place, or decides that the place is new:
                </p>}
                ko={<p>
                    로봇은 장소마다 영상이나 LiDAR 스캔 같은 관측을 하나씩 저장한다. 현재 관측이 들어오면, 저장한 것 가운데 같은 장소에서 얻은 관측을 찾거나 새로운 장소라고 판단한다.
                </p>}
            />
            <BlockMath math="j^\ast = \arg\max_{j \le t - E} s(Z_t, Z_j), \qquad \text{accept } (t, j^\ast) \text{ if } s(Z_t, Z_{j^\ast}) \ge s_{\min}"/>
            <Terms items={[
                ["Z_t", t("current observation", "현재 관측")],
                ["Z_j", t("stored observation of place j", "저장한 장소 j의 관측")],
                ["s", t("similarity of two observations", "두 관측의 similarity")],
                ["E", t("number of images by which a candidate must be older, since neighboring images always look alike", "후보가 현재보다 앞서야 하는 영상의 수. 이웃한 영상은 언제나 비슷해 보이기 때문에 둔다")],
                ["s_{\\min}", t("threshold of acceptance", "받아들이는 threshold")],
            ]}/>
            <T
                en={<p>
                    The similarity has to tolerate a different viewpoint and noise, and it still has to separate different places.
                    It must also be cheap, because every new observation is compared with the whole map.
                </p>}
                ko={<p>
                    similarity는 시점의 차이와 noise의 영향을 적게 받으면서 서로 다른 장소를 구별해야 한다. 새 관측을 지도 전체와 비교하므로 계산도 빨라야 한다.
                </p>}
            />

            <h2>{t("Steps of a Loop Closure", "Loop closure의 단계")}</h2>
            <T
                en={<>
                    <ol>
                        <li><strong>Retrieval.</strong> Each observation is summarized by a compact descriptor, and an index returns
                            the most similar stored places.</li>
                        <li><strong>Verification.</strong> The few remaining candidates are checked with the full measurements. For
                            images, the matches must agree with one relative pose, as on the page{" "}
                            <PageLink slug="epipolar_geometry"/>. For scans, a registration must reach a small error.</li>
                        <li><strong>Optimization.</strong> The relative pose of an accepted pair becomes an edge of the pose graph on
                            the page <PageLink slug="spa"/>, which distributes the accumulated error over the trajectory.</li>
                    </ol>
                    <p>
                        A false loop closure can deform the whole map, whereas a missed one leaves the drift as it is. The first two
                        steps are therefore set so that nearly all accepted pairs are correct. The methods on the page{" "}
                        <PageLink slug="robust_backend"/> limit the damage of the remaining errors.
                    </p>
                </>}
                ko={<>
                    <ol>
                        <li><strong>Retrieval.</strong> 관측마다 짧은 descriptor로 요약하고, index에서 가장 비슷한 장소를 찾는다.</li>
                        <li><strong>Verification.</strong> 남은 후보 몇 개를 원래 측정으로 확인한다. 영상이라면 <PageLink slug="epipolar_geometry"/> 페이지에서처럼 match들이 relative
                            pose 하나에 맞아야 한다. 스캔이라면 registration의 오차가 작아야 한다.</li>
                        <li><strong>Optimization.</strong> 받아들인 쌍의 relative pose는 <PageLink slug="spa"/> 페이지의 pose graph에 edge로 들어가고, 최적화가 누적된 오차를 trajectory
                            전체에 나눈다.</li>
                    </ol>
                    <p>
                        틀린 loop closure는 지도 전체를 변형할 수 있지만, 놓친 loop closure는 drift를 그대로 남길 뿐이다. 그래서 앞의 두 단계는 받아들인 쌍이 거의 모두 옳도록 설정한다.
                        남은 오류의 피해는 <PageLink slug="robust_backend"/> 페이지의 방법으로 줄인다.
                    </p>
                </>}
            />

            <h2>{t("Measuring a Detector", "Detector의 평가")}</h2>
            <T
                en={<p>
                    Let <InlineMath math="A"/> be the set of accepted pairs, <InlineMath math="C \subseteq A"/> the correct ones and{" "}
                    <InlineMath math="Q"/> the images for which a correct pair exists. Raising the threshold{" "}
                    <InlineMath math="s_{\min}"/> removes pairs and moves the detector along its precision-recall curve:
                </p>}
                ko={<p>
                    받아들인 쌍의 집합을 <InlineMath math="A"/>, 그 가운데 옳은 것을 <InlineMath math="C \subseteq A"/>, 옳은 쌍이 존재하는 영상의 집합을{" "}
                    <InlineMath math="Q"/>라고 하자. threshold <InlineMath math="s_{\min}"/>을 높이면 받아들이는 쌍이 줄고, detector는 precision-recall curve를 따라 움직인다.
                </p>}
            />
            <BlockMath math="\text{precision} = \frac{|C|}{|A|}, \qquad \text{recall} = \frac{|C|}{|Q|}"/>
            <Terms items={[
                ["A", t("accepted pairs", "받아들인 쌍")],
                ["C", t("accepted pairs that are correct", "받아들인 쌍 가운데 옳은 것")],
                ["Q", t("images for which a correct pair exists", "옳은 쌍이 존재하는 영상")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> For 38 of 90 images a correct earlier image exists. A detector that accepts 30 pairs, of
                    which 27 are correct, has the precision 27 / 30 = 0.90 and the recall 27 / 38 = 0.71. For loop closure the largest
                    recall at a precision of 100% is usually reported, because of the cost of a false pair.
                </p>}
                ko={<p>
                    <strong>예제.</strong> 영상 90장 가운데 38장에 옳은 이전 영상이 있다. detector가 쌍 30개를 받아들이고 그 가운데 27개가 옳다면 precision은 27 / 30 = 0.90, recall은
                    27 / 38 = 0.71이다. loop closure에서는 틀린 쌍의 비용이 크므로 보통 precision이 100%일 때의 가장 큰 recall을 보고한다.
                </p>}
            />

            <h2>{t("Pages in This Section", "이 섹션의 페이지")}</h2>
            <T
                en={<ul>
                    <li><strong><PageLink slug="appearance_based"/></strong>: comparison of images by visual words, the inverted
                        index, temporal and geometric verification, FAB-MAP, and the limits set by places that look alike.</li>
                </ul>}
                ko={<ul>
                    <li><strong><PageLink slug="appearance_based"/></strong>: visual word를 쓰는 영상의 비교, inverted index, temporal consistency와 geometric verification,
                        FAB-MAP, 비슷하게 생긴 장소에서 생기는 한계.</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Lowry et al.,{" "}
                    <a href="https://doi.org/10.1109/TRO.2015.2496823" target="_blank" rel="noopener noreferrer">&quot;Visual Place
                    Recognition: A Survey&quot;</a>, <em>IEEE Transactions on Robotics</em> 32(1), 2016 — {t("overview of the field", "분야 전체의 개관")}.
                </li>
            </ol>
        </>
    )
}

export default PlaceRecognition
