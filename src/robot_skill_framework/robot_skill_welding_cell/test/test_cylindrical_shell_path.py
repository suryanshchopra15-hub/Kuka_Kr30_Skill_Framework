import math
import pytest

from robot_skill_welding_cell.cylindrical_shell_path import (
    CylindricalShellPath,
)


def test_layer_count():
    path = CylindricalShellPath()
    layers = path.generate()

    assert len(layers) == 10
    assert all(len(layer) == 37 for layer in layers)


def test_geometry():
    path = CylindricalShellPath()

    for i, layer in enumerate(path.generate()):
        for x, y, z in layer:
            assert math.hypot(x, y) == pytest.approx(0.20)
            assert z == pytest.approx(0.105 + i * 0.003)


def test_closed_layers():
    for layer in CylindricalShellPath().generate():
        assert layer[0] == pytest.approx(layer[-1])


def test_duration_and_orientation():
    path = CylindricalShellPath()

    assert path.layer_duration == pytest.approx(
        2 * math.pi * 0.20 / 0.020
    )

    assert path.nominal_build_height == pytest.approx(0.030)
    assert path.orientation_xyzw == (1.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("parameters", [
    {"radius": 0},
    {"layer_height": -0.003},
    {"num_layers": 0},
    {"points_per_layer": 2},
    {"deposition_speed": 0},
    {"radius": float("nan")},
])
def test_invalid_parameters(parameters):
    with pytest.raises(ValueError):
        CylindricalShellPath(**parameters)
