"""core.matching and core.bag_of_words."""

import math

import pytest

from slam.core.bag_of_words import (
    InvertedIndex,
    bow_vector,
    idf,
    similarity,
    train_vocabulary,
)
from slam.core.camera import flip_bits
from slam.core.matching import NO_NEIGHBOR, match, nearest
from slam.core.points import draw_descriptor, hamming
from slam.core.rng import Rng


def ones(n: int) -> tuple[int, ...]:
    """A descriptor whose first n bits are 1."""
    value = (1 << n) - 1
    return tuple((value >> (32 * k)) & 0xFFFFFFFF for k in range(8))


def test_nearest_and_second() -> None:
    found = nearest([ones(10)], [ones(40), ones(12), ones(15), ones(12)])
    assert (found[0].train, found[0].distance, found[0].second) == (1, 2, 2)
    assert nearest([ones(3)], []) == []
    assert nearest([ones(3)], [ones(5)])[0].second == NO_NEIGHBOR


def test_the_three_tests() -> None:
    train = [ones(0), ones(100)]
    assert [m.train for m in match([ones(10), ones(98)], train)] == [0, 1]
    assert match([ones(50)], train, max_distance=64) == []  # equally far from both
    assert len(match([ones(50)], train, max_distance=64, ratio=2.0, mutual=False)) == 1
    assert match([ones(20)], train, max_distance=19) == []
    # Both queries prefer train 0, which prefers the nearer one.
    both = [ones(10), ones(4)]
    assert [m.query for m in match(both, train)] == [1]
    assert [m.query for m in match(both, train, mutual=False)] == [0, 1]


def test_vocabulary_separates_well_separated_clusters() -> None:
    rng = Rng(5)
    prototypes = [draw_descriptor(rng) for _ in range(9)]
    samples = [flip_bits(rng, p, 0.05) for p in prototypes for _ in range(12)]
    tree = train_vocabulary(samples, 3, 2, rng)
    assert 3 <= tree.size <= 9
    for p in prototypes:
        assert len({tree.word(flip_bits(rng, p, 0.02)) for _ in range(5)}) == 1
    path = tree.path(samples[0])
    assert tree.nodes[path[-1]].word == tree.words([samples[0]])[0]
    assert len(path) <= 2
    assert sorted(n.word for n in tree.nodes if n.word >= 0) == list(range(tree.size))


def test_the_center_is_the_majority_of_the_bits() -> None:
    rng = Rng(9)
    p = draw_descriptor(rng)
    far = tuple(w ^ 0xFFFFFFFF for w in p)
    samples = [flip_bits(rng, x, 0.1) for x in (p, far) for _ in range(41)]
    tree = train_vocabulary(samples, 2, 1, rng)
    centers = [tree.nodes[c].center for c in tree.nodes[0].children]
    assert sorted(min(hamming(c, p), hamming(c, far)) for c in centers) == [0, 0]


def test_degenerate_training_sets() -> None:
    same = [ones(7)] * 5
    tree = train_vocabulary(same, 4, 3, Rng(1))
    assert tree.size == 1 and tree.path(ones(9)) == [] and tree.word(ones(9)) == 0
    two = train_vocabulary([ones(0), ones(90)] * 3, 5, 3, Rng(1))
    assert two.size == 2
    for branching, depth, data in ((1, 2, same), (2, 0, same), (2, 2, [])):
        with pytest.raises(ValueError):
            train_vocabulary(data, branching, depth, Rng(1))


def test_idf_and_tf_idf() -> None:
    weights = idf([[0, 0, 1], [0, 2], [0]], 4)
    assert weights == [0.0, math.log(3.0), math.log(3.0), 0.0]
    vector = bow_vector([1, 0, 2, 1, 3], weights)
    assert [w for w, _ in vector] == [1, 2]
    assert [x for _, x in vector] == pytest.approx([2.0 / 3.0, 1.0 / 3.0])
    assert bow_vector([0, 3], weights) == ()


def test_similarity_is_one_minus_half_the_l1_distance() -> None:
    rng = Rng(3)
    weights = [0.5 + rng.uniform01() for _ in range(12)]
    a = bow_vector([rng.below(12) for _ in range(9)], weights)
    b = bow_vector([rng.below(12) for _ in range(9)], weights)
    da, db = dict(a), dict(b)
    distance = sum(abs(da.get(w, 0.0) - db.get(w, 0.0)) for w in range(12))
    assert similarity(a, b) == pytest.approx(1.0 - 0.5 * distance)
    assert similarity(a, a) == pytest.approx(1.0)
    assert similarity(a, ()) == 0.0


def test_inverted_index_gives_the_same_scores() -> None:
    rng = Rng(11)
    weights = [1.0 + rng.uniform01() for _ in range(30)]
    images = [bow_vector([rng.below(30) for _ in range(6)], weights) for _ in range(20)]
    index = InvertedIndex(30)
    assert [index.add(v) for v in images] == list(range(20)) and index.images == 20
    query = bow_vector([3, 4, 5], weights)
    assert index.scores(query) == [similarity(query, v) for v in images]
    touched = sum(1 for v in images for w, _ in v if w in (3, 4, 5))
    assert index.visited(query) == touched < 20 * 3
