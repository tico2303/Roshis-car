"""When the bridge should, and should not, reopen the serial port."""
from daro_ndjson_bridge.link_watch import LinkWatch


def feed(watch, start, seconds, rate, good_every=None):
    """Feed bytes at 10 Hz; return the times at which a reopening was asked for."""
    asked = []
    for i in range(1, int(seconds * 10) + 1):
        now = start + i / 10
        watch.received(rate // 10)
        if good_every and i % good_every == 0:
            watch.good(now)
        if watch.should_reopen(now):
            asked.append(now)
            watch.opened(now)
    return asked


def test_garbage_is_reopened_after_three_seconds():
    watch = LinkWatch()
    watch.opened(100.0)
    assert feed(watch, 100.0, 3.5, 5000) == [103.0]


def test_normal_data_is_left_alone():
    watch = LinkWatch()
    watch.opened(0.0)
    assert feed(watch, 0.0, 600, 2900, good_every=1) == []


def test_some_garbage_between_good_messages_is_left_alone():
    watch = LinkWatch()
    watch.opened(0.0)
    assert feed(watch, 0.0, 600, 20000, good_every=10) == []


def test_silence_is_left_alone():
    watch = LinkWatch()
    watch.opened(0.0)
    assert feed(watch, 0.0, 600, 0) == []
    assert feed(watch, 600.0, 600, 100) == []


def test_keeps_trying_but_slows_down():
    watch = LinkWatch()
    watch.opened(0.0)
    asked = feed(watch, 0.0, 120, 5000)
    assert asked[9] <= 31
    assert all(b - a >= 14.9 for a, b in zip(asked[9:], asked[10:]))
    assert len(asked) >= 15


def test_success_resets_the_count():
    watch = LinkWatch()
    watch.opened(0.0)
    feed(watch, 0.0, 6.5, 5000)
    assert watch.good(7.0) == 2
    assert watch.good(7.1) == 0
    assert feed(watch, 7.1, 3.5, 5000)[0] < 10.3
