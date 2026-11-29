from robot_skill_primitives.welding.stop_welding import StopWelding
from robot_skill_welding_cell.welding_process import WeldingProcess


class FakePlanner:
    pass


def test_stop_welding_stops_process():
    process = WeldingProcess()
    assert process.welding_on() is True

    primitive = StopWelding(
        FakePlanner(),
        process,
    )

    assert primitive.execute() is True
    assert process.state.value == "OFF"
