from robot_skill_primitives.welding.start_welding import StartWelding
from robot_skill_welding_cell.welding_process import WeldingProcess


class FakePlanner:
    pass


def test_start_welding_starts_process():
    process = WeldingProcess()
    primitive = StartWelding(
        FakePlanner(),
        process,
    )

    assert primitive.execute() is True
    assert process.state.value == "ON"
