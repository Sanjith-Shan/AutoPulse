"""Properties of the DBC parser.

These assert that the parser reads the authoritative file exactly as written,
attaches comments and value tables to the right places, and fails loudly with a
line number when a message body is malformed.
"""

from __future__ import annotations

import pytest

from decoder import ByteOrder, DBCParseError, parse_dbc

# Expected per message signal counts taken from the authoritative DBC.
_EXPECTED_SIGNAL_COUNTS = {
    "MotorStatus": 6,
    "MotorPower": 4,
    "BatteryPackState": 4,
    "BatteryCellVoltage": 4,
    "BatteryCellTemp": 4,
    "BatteryStatus": 8,
    "VehicleDynamics": 4,
    "VehicleState": 4,
    "BrakeStatus": 6,
    "WheelSpeeds": 4,
    "ThermalStatus": 5,
    "CabinClimate": 4,
    "SteerByWireStatus": 5,
    "SteerByWireActuator": 6,
}


def test_parser_reads_exactly_fourteen_messages(dbc):
    assert len(dbc.messages) == 14


def test_parser_reads_exactly_sixty_eight_signals(dbc):
    total = sum(len(m.signals) for m in dbc.messages)
    assert total == 68


def test_each_message_carries_its_declared_signal_count(dbc):
    counts = {m.name: len(m.signals) for m in dbc.messages}
    assert counts == _EXPECTED_SIGNAL_COUNTS


def test_cell_temp_signals_are_big_endian(dbc):
    cell_temp = dbc.message_by_name("BatteryCellTemp")
    assert cell_temp is not None
    for sig in cell_temp.signals:
        assert sig.byte_order is ByteOrder.BIG_ENDIAN


def test_every_signal_outside_cell_temp_is_little_endian(dbc):
    for message in dbc.messages:
        if message.name == "BatteryCellTemp":
            continue
        for sig in message.signals:
            assert sig.byte_order is ByteOrder.LITTLE_ENDIAN, f"{message.name}.{sig.name}"


def test_motor_torque_is_signed_and_motor_rpm_is_not(dbc):
    motor = dbc.message_by_name("MotorStatus")
    assert motor.signal_by_name("MotorTorque").is_signed is True
    assert motor.signal_by_name("MotorRPM").is_signed is False


def test_factor_and_offset_parse_for_a_signal_with_a_nonzero_offset(dbc):
    cell_temp_min = dbc.message_by_name("BatteryCellTemp").signal_by_name("CellTempMin")
    assert cell_temp_min.factor == pytest.approx(0.1)
    assert cell_temp_min.offset == pytest.approx(-40.0)


def test_value_tables_parse_into_enumeration_labels(dbc):
    gear = dbc.message_by_name("VehicleState").signal_by_name("GearPosition")
    assert gear.values[0] == "Park"
    assert gear.values[3] == "Drive"
    motor_state = dbc.message_by_name("MotorStatus").signal_by_name("MotorState")
    assert motor_state.values[4] == "Fault"


def test_message_comment_attaches_to_the_right_message(dbc):
    motor = dbc.message_by_name("MotorStatus")
    assert motor.comment.startswith("Primary motor controller status")


def test_signal_comment_attaches_to_the_right_signal(dbc):
    torque = dbc.message_by_name("MotorStatus").signal_by_name("MotorTorque")
    assert torque.comment.startswith("Positive under drive")
    # The comment must land on MotorTorque and not leak onto its neighbour.
    rpm = dbc.message_by_name("MotorStatus").signal_by_name("MotorRPM")
    assert rpm.comment.startswith("Rotor speed")


def test_malformed_signal_line_raises_with_its_line_number(tmp_path):
    # Build a tiny DBC whose second signal line is structurally broken. The bad
    # line sits at line 4 of the file.
    content = (
        'BO_ 256 MotorStatus: 8 MotorController\n'
        ' SG_ MotorRPM : 0|16@1+ (0.5,0) [0|18000] "rpm" Dashboard\n'
        ' SG_ Broken : this is not a valid signal body\n'
    )
    path = tmp_path / "broken.dbc"
    path.write_text(content, encoding="utf-8")
    with pytest.raises(DBCParseError) as excinfo:
        parse_dbc(path)
    assert excinfo.value.line_number == 3


def test_unknown_constructs_do_not_crash_the_parser(tmp_path):
    # NS_, BA_DEF_, and BS_ are all constructs the parser does not model. It must
    # skip them and still read the one real message.
    content = (
        'VERSION "x"\n'
        "NS_ :\n\tCM_\n\tBA_DEF_\n\n"
        "BS_:\n\n"
        "BA_DEF_ BO_ \"GenMsgCycleTime\" INT 0 10000;\n"
        "BU_: MotorController\n\n"
        'BO_ 256 MotorStatus: 8 MotorController\n'
        ' SG_ MotorRPM : 0|16@1+ (0.5,0) [0|18000] "rpm" Dashboard\n'
    )
    path = tmp_path / "unknown.dbc"
    path.write_text(content, encoding="utf-8")
    parsed = parse_dbc(path)
    assert len(parsed.messages) == 1
    assert parsed.messages[0].name == "MotorStatus"
