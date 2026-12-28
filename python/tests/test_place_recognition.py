"""place_recognition: the probability model against sums over all cases, and the detector on
simulated drives."""

import itertools
import math

import pytest

from slam.core.bag_of_words import bow_vector, idf, train_vocabulary
from slam.core.rng import Rng
from slam.core.types import Pose
from slam.place_recognition import appearance_based as ab
from slam.place_recognition.fab_map import (
    DependenceTree,
    Detector,
    FabMap,
    chow_liu,
    independent_words,
    mutual_information,
    strongest_neighborhood,
    word_likelihood,
)

# --- the model of co-occurrence ---


def test_mutual_information() -> None:
    assert mutual_information(10, 10, 10, 10) == 0.0
    assert mutual_information(20, 0, 0, 20) == pytest.approx(math.log(2.0))


def samples(rng: Rng, n: int) -> list[list[int]]:
    """Words 0 -> 1 -> 2 form a chain in which each copies the previous one in 90 % of the
    images; word 3 is independent."""
    out: list[list[int]] = []
    for _ in range(n):
        z = [rng.bernoulli(0.5)]
        for _ in range(2):
            z.append(z[-1] if rng.bernoulli(0.9) else not z[-1])
        z.append(rng.bernoulli(0.3))
        out.append([q for q in range(4) if z[q]])
    return out


def joint(tree: DependenceTree, z: tuple[int, ...]) -> float:
    p = 1.0
    for q, parent in enumerate(tree.parent):
        yes = tree.marginal[q] if parent < 0 else tree.given[q][z[parent]]
        p *= yes if z[q] else 1.0 - yes
    return p


def test_chow_liu_finds_the_chain() -> None:
    images = samples(Rng(2), 600)
    tree = chow_liu(images, 4)
    assert tree.parent[:3] == (-1, 0, 1)
    assert tree.given[1][1] == pytest.approx(0.9, abs=0.04)
    assert tree.given[1][0] == pytest.approx(0.1, abs=0.04)


def test_chow_liu_has_the_largest_likelihood_of_all_trees() -> None:
    images = samples(Rng(4), 300)
    sets = [set(words) for words in images]
    n = len(images)

    def information(a: int, b: int) -> float:
        n11 = sum(1 for s in sets if a in s and b in s)
        na, nb = sum(a in s for s in sets), sum(b in s for s in sets)
        return mutual_information(n11, na - n11, nb - n11, n - na - nb + n11)

    def connected(edges: tuple[tuple[int, int], ...]) -> bool:
        reached = {0}
        for _ in range(3):
            reached |= {x for e in edges for x in e if reached & set(e)}
        return len(reached) == 4

    pairs = list(itertools.combinations(range(4), 2))
    trees = [t for t in itertools.combinations(pairs, 3) if connected(t)]
    assert len(trees) == 16  # Cayley: 4^2 labeled trees
    best = max(sum(information(a, b) for a, b in t) for t in trees)
    tree = chow_liu(images, 4)
    found = sum(information(q, p) for q, p in enumerate(tree.parent) if p >= 0)
    assert found == pytest.approx(best)


def test_the_tree_is_a_distribution() -> None:
    tree = chow_liu(samples(Rng(6), 50), 4)
    assert sum(joint(tree, z) for z in itertools.product((0, 1), repeat=4)) == pytest.approx(1.0)


def test_word_likelihood() -> None:
    detector = Detector(0.8, 0.1)
    given = (0.2, 0.7)
    for z_parent, z_place in itertools.product((0, 1), repeat=2):
        total = sum(word_likelihood(z, z_parent, z_place, 0.4, given, detector) for z in (0, 1))
        assert total == pytest.approx(1.0)
    # Without a dependence only the place matters: p(z | place) = sum p(z | e) p(e | place).
    prior = (0.4 - 0.1) / (0.8 - 0.1)
    here = 0.8 * prior / (0.8 * prior + 0.1 * (1.0 - prior))
    free = word_likelihood(1, 0, 1, 0.4, (0.4, 0.4), detector)
    assert free == pytest.approx(0.8 * here + 0.1 * (1.0 - here))
    seen, unseen = (word_likelihood(1, 1, i, 0.4, given, detector) for i in (1, 0))
    assert seen > unseen


def test_posterior() -> None:
    training = samples(Rng(8), 200)
    model = FabMap(chow_liu(training, 4), training, Detector(0.9, 0.05), p_new=0.5)
    assert model.posterior([0, 1], 0) == ([], 1.0)
    for words in ([0, 1, 2], [3], []):
        model.add(words)
    places, new = model.posterior([3], 3)
    assert sum(places) + new == pytest.approx(1.0)
    assert max(range(3), key=lambda i: places[i]) == 1
    assert len(model.posterior([3], 2)[0]) == 2


def test_dependent_words_are_weaker_evidence() -> None:
    training = samples(Rng(8), 400)
    detector = Detector(0.9, 0.05)
    out = []
    for tree in (independent_words(training, 4), chow_liu(training, 4)):
        model = FabMap(tree, training, detector, p_new=0.5)
        model.add([0, 1, 2])
        out.append(model.posterior([0, 1, 2], 1)[0][0])
    assert out[0] > out[1] > 0.5


# --- the simulated drive ---


def test_ring_is_closed_and_the_robot_looks_ahead() -> None:
    lap = 8.0 * ab.CENTER_LINE
    assert ab.ring_point(lap + 3.0, 0.0) == pytest.approx(ab.ring_point(3.0, 0.0))
    assert ab.ring_pose(3.0, 0.0).theta == 0.0
    assert ab.ring_point(3.0, 0.3)[1] == pytest.approx(-ab.CENTER_LINE - 0.3)


def test_buildings() -> None:
    style = ab.draw_style(20, 2, Rng(1))
    plain = ab.build(style, 0.5, False, Rng(2))
    assert len(plain.points) == len(plain.descriptors) == 4 * (16 + 10) * 8
    assert all(max(abs(x), abs(y)) < ab.OUTER for x, y, _ in plain.points)
    twin = ab.build(style, 0.5, True, Rng(2))
    side = len(twin.points) // 4
    assert twin.descriptors[:side] == twin.descriptors[2 * side : 3 * side]
    x, y, z = twin.points[0]
    assert twin.points[2 * side] == pytest.approx((-x, -y, z))


def test_same_place() -> None:
    here = Pose(0.0, 0.0, 0.0)
    assert ab.same_place(here, Pose(1.0, 1.0, 0.3))
    assert not ab.same_place(here, Pose(5.0, 0.0, 0.0))
    assert not ab.same_place(here, Pose(0.0, 0.0, 3.0))


def test_loop_closures_of_two_laps() -> None:
    rng = Rng(3)
    style = ab.draw_style(150, 6, rng)
    training = ab.drive(ab.build(style, 0.0, False, rng), ab.CAMERA, 52, 1.0, 0.0, 30)
    views = ab.drive(ab.build(style, 0.0, False, rng), ab.CAMERA, 72, 1.0, 0.3, 31)
    vocabulary = train_vocabulary([d for v in training for d in v.descriptors], 6, 3, rng)
    weights = idf([vocabulary.words(v.descriptors) for v in training], vocabulary.size)
    vectors = [bow_vector(vocabulary.words(v.descriptors), weights) for v in views]
    found = ab.candidates(vectors, vocabulary.size)
    assert all(c.image == -1 for c in found[:15])
    second = range(53, 72)  # images of the second lap
    assert all(ab.same_place(views[t].pose, views[found[t].image].pose) for t in second)
    assert max(found[t].streak for t in second) >= 10
    assert min(found[t].score for t in second) > max(c.score for c in found[:48])
    inliers = ab.geometric_inliers(views[60].features, views[8].features, ab.CAMERA, Rng(1))
    assert inliers >= 15
    assert ab.geometric_inliers(views[60].features, views[34].features, ab.CAMERA, Rng(1)) == 0


def test_candidates_skip_empty_images() -> None:
    a = ((0, 1.0),)
    found = ab.candidates([a, a, (), a, a], 1, exclude=1, near=1)
    assert [c.image for c in found] == [-1, 0, -1, 0, 0]
    assert [c.streak for c in found] == [0, 1, 0, 1, 2]
    assert found[3].normalized == pytest.approx(20.0)


def test_streaks() -> None:
    assert ab.streaks([-1, 4, 5, 9, -1, 9, 7], near=3) == [0, 1, 2, 1, 0, 1, 2]


def test_strongest_neighborhood() -> None:
    assert strongest_neighborhood([0.1, 0.2, 0.3, 0.05, 0.0, 0.2], 1) == pytest.approx((2, 0.55))
    assert strongest_neighborhood([0.5, 0.2], 3) == pytest.approx((0, 0.7))
    assert strongest_neighborhood([]) == (-1, 0.0)


def test_precision_recall() -> None:
    curve = ab.precision_recall([0.9, 0.5, 0.7, 0.5], [True, True, False, False], 4)
    assert [p.threshold for p in curve] == [0.9, 0.7, 0.5]
    assert [p.precision for p in curve] == [1.0, 0.5, 0.5]
    assert [p.recall for p in curve] == [0.25, 0.25, 0.5]
    assert ab.recall_at_full_precision(curve) == 0.25
    assert ab.recall_at_full_precision([]) == 0.0
    assert ab.precision_recall([1.0], [False], 0)[0].recall == 0.0
