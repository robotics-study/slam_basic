"""The numbers that python/ and cpp/ must share for rendered images, features, bags of words
and place recognition. cpp/tests/test_image_matching.cpp repeats the computation.
"""

from slam.core.bag_of_words import bow_vector, idf, similarity, train_vocabulary
from slam.core.image import Image
from slam.core.matching import match
from slam.core.render import Light, corresponding_pixel, render
from slam.core.rng import Rng
from slam.core.se3 import IDENTITY, from_rpy
from slam.core.types import CameraConfig, Pose3
from slam.place_recognition import appearance_based as ab
from slam.place_recognition.fab_map import Detector, FabMap, chow_liu
from slam.visual_geometry import corner_detection as cd
from slam.visual_geometry import orb
from slam.visual_geometry.feature_matching import judge, room_corner

CAMERA = CameraConfig(
    width=120, height=90, fx=100.0, fy=100.0, cx=60.0, cy=45.0, depth_min=0.1, depth_max=20.0,
    sigma_pixel=0.0,
)  # fmt: skip


def checksum(image: Image) -> int:
    """Depends on the value and the place of every byte."""
    out = 0
    for value in image.ravel().tolist():
        out = (out * 31 + int(value)) % 1000003
    return out


def digest(words: list[int]) -> int:
    out = 0
    for w in words:
        out = (out * 31 + w) % 1000003
    return out


def features() -> list[object]:
    rng = Rng(3)
    scene = room_corner(rng, False)
    first = Pose3(IDENTITY, (0.0, 0.0, 0.0))
    second = Pose3(from_rpy(0.0, -0.12, 0.05), (0.4, 0.0, 0.1))
    images = [
        render(scene, CAMERA, first, Light(), rng),
        render(scene, CAMERA, second, Light(0.8, 12.0, 3.0), rng),
    ]
    tensor = cd.structure_tensor(images[1], 1.5)
    a, b = (orb.extract(image, orb.OrbOptions(count=120, levels=3)) for image in images)
    pairs = match([f.descriptor for f in a], [f.descriptor for f in b])
    truth = judge(scene, CAMERA, first, second, a, b, pairs)
    pixel = corresponding_pixel(scene, CAMERA, first, second, (70.0, 40.0))
    assert pixel is not None
    return [
        checksum(images[0]),
        checksum(images[1]),
        float(cd.harris_response(tensor)[40, 50]).hex(),
        float(cd.eigenvalues(tensor)[0][40, 50]).hex(),
        cd.scale_response(images[0], 40, 50, [2.0])[0].hex(),
        pixel[0].hex(),
        [len(a), len(b)],
        a[7].angle.hex(),
        b[9].u.hex(),
        digest([w for f in a + b for w in f.descriptor]),
        [len(pairs), sum(truth.correct), truth.possible, truth.visible],
    ]


def places() -> list[object]:
    rng = Rng(3)
    style = ab.draw_style(40, 3, rng)
    training = ab.drive(ab.build(style, 0.4, False, rng), ab.CAMERA, 26, 2.0, 0.0, 30)
    views = ab.drive(ab.build(style, 0.4, True, rng), ab.CAMERA, 40, 2.0, 0.3, 31)
    vocabulary = train_vocabulary([d for v in training for d in v.descriptors], 4, 3, rng)
    training_words = [vocabulary.words(v.descriptors) for v in training]
    weights = idf(training_words, vocabulary.size)
    words = [vocabulary.words(v.descriptors) for v in views]
    vectors = [bow_vector(w, weights) for w in words]
    found = ab.candidates(vectors, vocabulary.size, 8, 2)
    model = FabMap(chow_liu(training_words, vocabulary.size), training_words, Detector())
    for w in words[:30]:
        model.add(w)
    probabilities, new = model.posterior(words[35], 27)
    inliers = ab.geometric_inliers(views[35].features, views[9].features, ab.CAMERA, Rng(1))
    correct = [
        c.image >= 0 and ab.same_place(views[t].pose, views[c.image].pose)
        for t, c in enumerate(found)
    ]
    curve = ab.precision_recall([c.score for c in found], correct, 12)
    return [
        vocabulary.size,
        digest([w for image in words for w in image]),
        similarity(vectors[35], vectors[9]).hex(),
        found[35].normalized.hex(),
        digest([c.image + 1 for c in found]),
        [c.streak for c in found[30:]],
        inliers,
        digest([p + 1 for p in chow_liu(training_words, vocabulary.size).parent]),
        max(probabilities).hex(),
        new.hex(),
        curve[10].precision.hex(),
        ab.recall_at_full_precision(curve).hex(),
    ]


FEATURES: list[object] = [
    492859,
    773991,
    "0x1.edefb2b220dedp+10",
    "0x1.93e1f198f1a50p+4",
    "0x1.ebddaa5e7a6e0p+4",
    "0x1.1f3122c0b942ap+6",
    [120, 120],
    "-0x1.85e579bb489afp+1",
    "0x1.cc00000000000p+5",
    127644,
    [40, 40, 109, 117],
]
PLACES: list[object] = [
    64,
    7686,
    "0x1.273d4e955a29ap-1",
    "0x1.1d9cc774c7d85p+0",
    368698,
    [3, 1, 1, 2, 1, 2, 3, 4, 1, 1],
    34,
    7719,
    "0x1.be13df7b9ebd8p-2",
    "0x1.864549525525cp-2",
    "0x1.d1745d1745d17p-2",
    "0x1.5555555555555p-3",
]


def test_features() -> None:
    assert features() == FEATURES


def test_places() -> None:
    assert places() == PLACES
