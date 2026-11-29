from robot_skill_welding_cell.welding_process import (
    WeldingProcess,
    WeldingState,
)


def test_initial_state_is_off():
    process = WeldingProcess()

    assert process.state == WeldingState.OFF


def test_welding_on_transitions_to_on():
    process = WeldingProcess()

    assert process.welding_on() is True
    assert process.state == WeldingState.ON


def test_welding_off_transitions_to_off():
    process = WeldingProcess()

    process.welding_on()

    assert process.welding_off() is True
    assert process.state == WeldingState.OFF


def test_cannot_start_when_already_on():
    process = WeldingProcess()

    process.welding_on()

    assert process.welding_on() is False
    assert process.state == WeldingState.ON


def test_cannot_stop_when_already_off():
    process = WeldingProcess()

    assert process.welding_off() is False
    assert process.state == WeldingState.OFF


def test_fault_transition():
    process = WeldingProcess()

    process.fault()

    assert process.state == WeldingState.FAULT


def test_fault_can_be_reset():
    process = WeldingProcess()

    process.fault()

    assert process.reset() is True
    assert process.state == WeldingState.OFF


def test_reset_only_valid_from_fault():
    process = WeldingProcess()

    assert process.reset() is False
    assert process.state == WeldingState.OFF


def test_fault_blocks_welding_on():
    process = WeldingProcess()

    process.fault()

    assert process.state == WeldingState.FAULT
    assert process.welding_on() is False
    assert process.state == WeldingState.FAULT


def test_fault_blocks_welding_off():
    process = WeldingProcess()

    process.welding_on()
    process.fault()

    assert process.state == WeldingState.FAULT
    assert process.welding_off() is False
    assert process.state == WeldingState.FAULT


def test_reset_after_fault_allows_welding_again():
    process = WeldingProcess()

    process.fault()

    assert process.reset() is True
    assert process.state == WeldingState.OFF

    assert process.welding_on() is True
    assert process.state == WeldingState.ON
