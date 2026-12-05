import pytest
from agent import MotorService
from simulator import FakeBridge


@pytest.fixture
def service():
    result = MotorService(FakeBridge)
    result.scan(1)
    return result


def test_id_migration_rechecks_new_and_old_addresses(service):
    result = service.configure('id', 1, 1, True, 2)
    assert result['verified']
    assert (1, 2) in service.nodes and (1, 1) not in service.nodes
    assert service.nodes[(1, 2)]['pending_save']
    assert service.bridges[1].writes == [b'\x03\x03\x04\x02']


def test_id_collision_does_not_write(service):
    service.bridges[1].motors[2] = dict(model='3532_0', offset=0)
    with pytest.raises(RuntimeError, match='目标 ID'):
        service.configure('id', 1, 1, True, 2)
    assert service.bridges[1].writes == []


def test_no_isolation_confirmation_no_write(service):
    with pytest.raises(ValueError, match='只连接'):
        service.configure('zero', 1, 1, False)
    assert service.bridges[1].writes == []


def test_motion_or_bad_bus_blocks_writes(service):
    original = service.bridges[1].query
    def moving(*args, **kwargs):
        replies = original(*args, **kwargs)
        for r in replies:
            if r.get('state'):
                r['velocity_rpm'] = 1
        return replies
    service.bridges[1].query = moving
    with pytest.raises(RuntimeError, match='未静止'):
        service.configure('zero', 1, 1, True)
    assert not service.bridges[1].writes
    service.bridges[1].query = original
    service.bridges[1].bus['rx_errors'] = 10
    with pytest.raises(RuntimeError, match='总线有错误'):
        service.configure('zero', 1, 1, True)
    assert not service.bridges[1].writes


def test_zero_and_save_are_separate_operations(service):
    result = service.configure('zero', 1, 1, True)
    assert result['after_deg'] == 0
    assert service.nodes[(1, 1)]['pending_save']
    assert service.bridges[1].writes == [b'\x03\x03\x03']
    service.configure('save', 1, 1, True)
    assert not service.nodes[(1, 1)]['pending_save']
    assert service.bridges[1].writes[-1] == b'\x03\x03\x02'


def test_no_save_ack_never_claims_success(service):
    original = service.bridges[1].query
    def no_ack(motor_id, data, wait=.015):
        return [] if data == b'\x03\x03\x02' else original(motor_id, data, wait)
    service.bridges[1].query = no_ack
    with pytest.raises(RuntimeError, match='没有收到明确'):
        service.configure('save', 1, 1, True)
    assert service.nodes[(1, 1)]['config_status'] == 'unknown'
    assert service.nodes[(1, 1)]['pending_save']


def test_id_write_unknown_outcome_does_not_claim_success(service):
    original = service.bridges[1].query
    def ignore_id(motor_id, data, wait=.015):
        return [] if data[:3] == b'\x03\x03\x04' else original(motor_id, data, wait)
    service.bridges[1].query = ignore_id
    with pytest.raises(RuntimeError, match='回读未完整确认'):
        service.configure('id', 1, 1, True, 2)


def test_same_id_on_different_ports_keeps_devices_separate(service):
    service.scan(2)
    assert (1, 1) in service.nodes and (2, 1) in service.nodes
    service.configure('id', 1, 1, True, 2)
    assert (2, 1) in service.nodes


def test_old_telemetry_is_marked_offline(service):
    service.nodes[(1, 1)]['last_seen'] -= 10
    assert service.snapshot()['nodes'][0]['online'] is False


def test_already_zero_position_without_ack_does_not_prove_zero_write(service):
    service.bridges[1].motors[1]['offset'] = 28.3
    original = service.bridges[1].query
    service.bridges[1].query = lambda motor_id, data, wait=.015: (
        [] if data == b'\x03\x03\x03' else original(motor_id, data, wait))
    with pytest.raises(RuntimeError, match='未同时获得'):
        service.configure('zero', 1, 1, True)
    assert service.nodes[(1, 1)]['config_status'] == 'unknown'


def test_failed_save_ack_overrides_success_ack(service):
    original = service.bridges[1].query
    service.bridges[1].query = lambda motor_id, data, wait=.015: (
        [dict(id=1, ack=0), dict(id=1, ack=1)] if data == b'\x03\x03\x02'
        else original(motor_id, data, wait))
    with pytest.raises(RuntimeError, match='没有收到明确'):
        service.configure('save', 1, 1, True)
    assert service.nodes[(1, 1)]['config_status'] == 'unknown'


def test_discovery_does_not_claim_flash_verified(service):
    assert service.nodes[(1, 1)]['config_status'] == 'unverified'
