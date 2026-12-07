"""Bus transport regression tests using a fake SDK and an in-memory bus."""

import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from xl330 import (
    CommunicationError,
    ConfigurationError,
    ConnectionError,
    DynamixelBus,
    SimulatedBus,
)


@pytest.fixture
def sdk(monkeypatch):
    port = Mock()
    port.openPort.return_value = True
    port.setBaudRate.return_value = True
    packet = Mock()
    packet.getTxRxResult.return_value = "transport failed"
    read = Mock()
    read.addParam.return_value = True
    read.txRxPacket.return_value = 0
    read.isAvailable.return_value = True
    write = Mock()
    write.addParam.return_value = True
    write.txPacket.return_value = 0
    sdk = SimpleNamespace(
        COMM_SUCCESS=0,
        PortHandler=Mock(return_value=port),
        PacketHandler=Mock(return_value=packet),
        GroupSyncRead=Mock(return_value=read),
        GroupSyncWrite=Mock(return_value=write),
    )
    monkeypatch.setitem(sys.modules, "dynamixel_sdk", sdk)
    return sdk


def test_closed_bus_rejects_access():
    with pytest.raises(ConnectionError, match="not open"):
        DynamixelBus().read(2, 132, 4)


def test_baud_failure_closes_serial_port(sdk):
    port = sdk.PortHandler.return_value
    port.setBaudRate.return_value = False
    bus = DynamixelBus()
    with pytest.raises(ConnectionError, match="Cannot set"):
        bus.open()
    port.closePort.assert_called_once()
    assert not bus.is_open


@pytest.mark.parametrize(
    "motor,address,size", [(-1, 132, 4), (253, 132, 4), (2, -1, 4), (2, 132, 3)]
)
def test_invalid_register_requests_never_reach_transport(sdk, motor, address, size):
    with DynamixelBus() as bus:
        with pytest.raises(ConfigurationError):
            bus.read(motor, address, size)
    assert not sdk.PacketHandler.return_value.read4ByteTxRx.called


def test_sync_write_encodes_unsigned_little_endian(sdk):
    group = sdk.GroupSyncWrite.return_value
    with DynamixelBus() as bus:
        bus.sync_write({2: 0x1234, 3: 0xFFFE}, 102, 2)
    assert group.addParam.call_args_list == [call(2, [0x34, 0x12]), call(3, [0xFE, 0xFF])]
    group.clearParam.assert_called_once()
    sdk.PortHandler.return_value.closePort.assert_called_once()


def test_sync_write_reports_transport_failure(sdk):
    sdk.GroupSyncWrite.return_value.txPacket.return_value = -1
    with DynamixelBus() as bus:
        with pytest.raises(CommunicationError, match="transport failed"):
            bus.sync_write({2: 2048}, 116, 4)


def test_sync_read_reports_missing_motor_data(sdk):
    group = sdk.GroupSyncRead.return_value
    group.isAvailable.side_effect = lambda motor, address, size: motor != 3
    group.getData.return_value = 2048
    with DynamixelBus() as bus:
        with pytest.raises(CommunicationError, match="Motor 3.*no data"):
            bus.sync_read([2, 3], 132, 4)


def test_sync_read_block_preserves_register_widths_and_motor_ids(sdk):
    group = sdk.GroupSyncRead.return_value
    values = {(2, 126): 65535, (2, 128): 123456, (3, 126): 12, (3, 128): 42}
    group.getData.side_effect = lambda motor, address, size: values[motor, address]
    with DynamixelBus() as bus:
        result = bus.sync_read_block([2, 3], 126, 6, {126: 2, 128: 4})
    assert result == {2: {126: 65535, 128: 123456}, 3: {126: 12, 128: 42}}
    assert group.getData.call_args_list == [
        call(2, 126, 2),
        call(2, 128, 4),
        call(3, 126, 2),
        call(3, 128, 4),
    ]


def test_simulated_bus_lifecycle_and_multi_motor_state():
    bus = SimulatedBus([2, 3])
    bus.open()
    assert bus.ping(2) == 1200
    bus.sync_write({2: 1900, 3: 2200}, 116, 4)
    assert bus.sync_read([2, 3], 132, 4) == {2: 1900, 3: 2200}
    with pytest.raises(CommunicationError, match="no response"):
        bus.ping(4)
    bus.close()
    with pytest.raises(ConnectionError, match="not open"):
        bus.read(2, 132, 4)


def test_failed_group_receive_always_clears_sdk_parameters(sdk):
    group = sdk.GroupSyncRead.return_value
    group.txRxPacket.return_value = -1
    with DynamixelBus() as bus:
        with pytest.raises(CommunicationError):
            bus.sync_read([2, 3], 132, 4)
    group.clearParam.assert_called_once()


def test_simulated_invalid_batch_does_not_partially_write():
    bus = SimulatedBus([2, 3])
    bus.open()
    with pytest.raises(ConfigurationError):
        bus.sync_write({2: 1900, 3: 65536}, 116, 2)
    assert bus.writes == []


def test_bus_close_failure_does_not_hide_primary_exception(sdk):
    sdk.PortHandler.return_value.closePort.side_effect = OSError("close failed")
    bus = DynamixelBus()
    with pytest.raises(CommunicationError, match="primary") as caught:
        with bus:
            raise CommunicationError("primary")
    assert "Bus close failed" in caught.value.__notes__[0]
    assert not bus.is_open
