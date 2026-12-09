from fzsd_sentry_hardware.stream_check import StreamContinuity


def test_real_field_gap_latches_despite_resumed_fresh_timestamps():
    c=StreamContinuity(.25)
    for t in [1796763710.478,1796763710.483,1796763710.4886246]:assert c.observe('imu',t)
    assert not c.observe('imu',1796763716.1687288)
    assert c.fault=='imu_source_gap'
    assert not c.observe('imu',1796763716.1737288)
    assert not c.observe('lidar',1796763716.17)


def test_lidar_and_imu_use_separate_clocks_and_interleaved_delivery():
    c=StreamContinuity()
    for k in range(1,101):
        assert c.observe('imu',1.+k*.005)
        if k%4==0:assert c.observe('lidar',1.+k*.005-.019)
    assert c.fault is None


def test_duplicate_is_dropped_without_replacing_latest_timestamp():
    c=StreamContinuity();assert c.observe('imu',1.)
    assert not c.observe('imu',1.) and c.fault is None
    assert c.observe('imu',1.005)
    assert not c.observe('imu',.9) and c.fault=='imu_clock_regression'
