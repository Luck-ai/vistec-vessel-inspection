"""End-to-end checks of the sensor-driven reference implementation."""

import csv
from math import pi
import os
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from inspection_simulation.localization import Estimate
from inspection_simulation.motion import Motion
from inspection_simulation.navigation import distance, Driver, LONG, PERIOD, plan, RING
from inspection_simulation.optics import Camera, lidar
from inspection_simulation.survey import Survey
from inspection_simulation.vision import welds
import numpy as np
import pytest


def camera():
    root = Path(get_package_share_directory('inspection_description'))
    return Camera(root/'meshes/cracks.stl')


def test_init_overhead():
    rng = np.random.default_rng(3)
    e = Estimate()
    e.imu((0., 0., -9.81), (0., 0., 0.), .02)
    e.scan(lidar(Motion(4.65, pi), rng, True), 3.)
    assert e.ready and e.x == pytest.approx(4.65, abs=.01)
    assert e.u == pytest.approx(PERIOD/2)
    assert len(e.points()) > 100


def test_manifold_route():
    with pytest.raises(ValueError):
        plan((1.3, 0.), (2., PERIOD/4))
    path = plan((1.3, 0.), (2.65, 3.12))
    assert min(distance(pt, (2., PERIOD/4)) for pt in path) > .6
    wrap = plan((3., 3.7), (3., -3.7))
    assert wrap[-1][1] == pytest.approx(PERIOD-3.7)
    assert len(wrap) < 25


def test_stop():
    driver = Driver()
    pos = (1.3, 0.)
    driver.start(pos, 0., 'Point', (3., 0.))
    assert driver.update(pos, .1, {}, False) == (0., 0.)
    assert not driver.mode
    driver.start(pos, 0., 'Point', (3., 0.))
    driver.update(pos, 3.5, {})
    assert 'progress' in driver.status
    driver.start((.32, 0.), 0., LONG)
    driver.update((.32, 0.), .1, {})
    driver.update((.32, 0.), 1., {})
    assert 'lost' in driver.status


def test_weld_direction():
    cam = camera()
    rng = np.random.default_rng(5)
    _, depth = cam.render(Motion(3.4, .01), rng, True)
    assert welds(depth)[RING] == pytest.approx(-.01, abs=.002)
    assert welds(depth)[LONG] == pytest.approx(-.012, abs=.002)


def test_inspector(tmp_path):
    os.environ['QT_QPA_PLATFORM'] = 'offscreen'
    from inspection_simulation.window import application, Console
    app = application()
    survey = Survey(tmp_path)
    rgb, depth = camera().render(Motion(.77), np.random.default_rng(2), True)
    for i in range(2):
        survey.observe(rgb, depth, (.77, 0.), i)
    assert len(survey.records) == 1
    rec = survey.records[0]
    assert rec['length_mm'] == pytest.approx(67., abs=6.)
    driver = Driver()
    requests = []
    node = SimpleNamespace(survey=survey, e=Estimate(), driver=driver,
                           stop=lambda reason='Stopped': driver.stop(reason),
                           go=lambda *args: requests.append(args))
    ui = Console(node)
    ui.show()
    app.processEvents()
    ui.pick(ui.list.item(0))
    ui.decide('rejected')
    assert len(survey.export().read_text().splitlines()) == 1
    ui.decide('accepted')
    ui.edit(False)
    assert node.driver.status == 'Paused for tracing'
    ui.line = [(20, 50), (40, 60), (42, 90)]
    ui.commit()
    assert rec['status'] == 'corrected'
    assert node.driver.status == 'Ready'
    ui.revisit()
    assert requests[-1][0] == 'Revisit'
    ui.edit(True)
    assert node.driver.status == 'Paused for tracing'
    ui.live()
    assert node.driver.status == 'Ready'
    ui.edit(True)
    ui.line = [(15, 50), (41, 70)]
    ui.commit()
    assert node.driver.status == 'Ready'
    ui.close()
    again = Survey(tmp_path)
    assert np.array_equal(again.get_frame(again.records[0])[0], rgb)
    with again.export().open() as stream:
        assert [row['status'] for row in csv.DictReader(stream)] == ['corrected', 'added']


def test_tilted_weld():
    from inspection_simulation.ridge import detect
    y, x = np.indices((480, 640))
    tilted = (680 + y*.25 + x*.04).astype('uint16')
    assert detect(tilted) is None
    tilted[np.abs(x-(350+.12*(y-240))) < 23] -= 23
    tilted[:, :95] = 0
    tilted[100:170, 310:410] = 0
    for z in [tilted, tilted.astype('f')*.0001]:
        assert detect(z).centre == pytest.approx(350, abs=4)
        assert detect(z.T).axis == 'horizontal'
        assert detect(z).slope == pytest.approx(.12, abs=.02)
    tilted[130:410] = 0
    assert detect(tilted) is None


def test_tape_distinct_from_thin_cracks():
    from inspection_simulation.ridge import marker
    image = np.full((480, 640, 3), 130, dtype=np.uint8)
    image[180:183, 180:360] = 10
    assert marker(image) is None
    image[185:265, 200:410] = 30
    assert marker(image) is not None


def test_marker_persistence():
    from inspection_simulation.ridge import repeated
    box = (200, 80, 170, 76)
    assert not repeated(None, box)
    assert not repeated(box, (70, 330, 120, 68))
    assert repeated(box, (195, 114, 180, 73))


def test_rejected_suppression_radius():
    survey = Survey()
    rgb, depth = camera().render(Motion(.77), np.random.default_rng(2), True)
    survey.observe(rgb, depth, (.77, 0.), 0.)
    assert len(survey.records) == 1
    survey.review(survey.records[0], 'rejected')
    # Same position and within 15 mm remain suppressed.
    survey.observe(rgb, depth, (.77, 0.), 1.)
    survey.observe(rgb, depth, (.78, 0.), 2.)
    assert len(survey.records) == 1
    # A distinct detection 30 mm away is still recorded.
    survey.observe(rgb, depth, (.80, 0.), 3.)
    assert len(survey.records) == 2
    assert survey.records[1]['status'] == 'pending'
    # Active records still deduplicate within 50 mm.
    survey.observe(rgb, depth, (.82, 0.), 4.)
    assert len(survey.records) == 2
