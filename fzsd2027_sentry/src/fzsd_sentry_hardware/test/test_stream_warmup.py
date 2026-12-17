import pytest
from fzsd_sentry_hardware.stream_warmup import StreamWarmup


def feed(check, start, duration, kinds=('imu','lidar')):
    for i in range(round(duration/.02)+1):
        stamp=start+i*.02
        for kind in kinds:check.observe(kind,stamp,stamp,stamp)
    return start+duration


def test_driver_startup_gap_restarts_warmup_instead_of_starting_lio_on_broken_stream():
    check=StreamWarmup()
    feed(check,1.,.1)
    end=feed(check,2.,1.)
    assert not check.ready(end,end)
    end=feed(check,3.02,1.)
    assert check.ready(end,end)


def test_both_streams_must_be_continuous_and_fresh():
    check=StreamWarmup()
    end=feed(check,1.,3.,kinds=('imu',))
    assert not check.ready(end,end)
    end=feed(check,5.,2.)
    assert check.ready(end,end)
    assert not check.ready(end+.3,end+.3)


@pytest.mark.parametrize('stamp,now',[(float('nan'),4.),(0.,4.),(3.,4.),(5.,4.)])
def test_stale_future_or_invalid_samples_never_prove_startup_readiness(stamp,now):
    check=StreamWarmup();feed(check,1.,2.)
    check.observe('imu',stamp,now,now)
    assert not check.ready(now,now)


def test_replayed_old_messages_do_not_count_as_continuous_live_data():
    check=StreamWarmup();feed(check,1.,2.)
    check.observe('imu',2.,3.,3.)
    assert not check.ready(3.,3.)
