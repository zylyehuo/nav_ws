"""Compare the Gazebo collision and visual geometry with the SCAN Mockamap draws."""

from itertools import product
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[1]


def random_draws():
    # libstdc++ default_random_engine (minstd_rand0) and generate_canonical<double>.
    seed = 127
    base = 2147483646
    while True:
        seed = 16807 * seed % (base + 1)
        low = seed - 1
        seed = 16807 * seed % (base + 1)
        yield (low + (seed - 1) * float(base)) / (float(base) * base)


@pytest.mark.parametrize('count', [100, 300, 500])
def test_pillars(count):
    world = ET.parse(ROOT / 'worlds' / f'{count}.world')
    model = world.find(".//model[@name='obstacles_environment']")
    link = model.find("link[@name='obstacles']")
    visual = link.find("visual[@name='environment']")
    assert all(node.find('pose') is None for node in (model, link, visual))
    mesh = visual.find('geometry/mesh')
    assert mesh.findtext('uri') == f'model://obstacles_world/meshes/{count}.dae'
    assert mesh.find('scale') is None
    dae = ET.parse(ROOT / 'meshes' / f'{count}.dae')
    values = dae.find(".//{*}float_array[@id='positions-array']").text
    coords = list(map(float, values.split()))
    collisions = link.findall('collision')
    assert len(collisions) == count and len(coords) == 24 * count

    draws = random_draws()
    for index, box in enumerate(collisions):
        x, y = 40 * next(draws) - 20, 20 * next(draws) - 10
        width = 0.2 + (0.5 - 0.2) * next(draws)
        next(draws)  # Mockamap also draws a height when min == max == 2 m.
        assert box.get('name') == f'pillar_{index}_collision'
        assert list(map(float, box.findtext('pose').split())) == [x, y, 1, 0, 0, 0]
        size = box.findtext('geometry/box/size')
        assert list(map(float, size.split())) == [width, width, 2]
        corners = product([x - width / 2, x + width / 2],
                          [y - width / 2, y + width / 2], [0, 2])
        offset = 24 * index
        assert sorted(tuple(coords[i:i + 3]) for i in range(offset, offset + 24, 3)) == list(corners)
