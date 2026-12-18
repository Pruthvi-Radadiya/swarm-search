"""Unit tests for explore_swarm.core.memory and explore_swarm.core.pins."""

from explore_swarm.core import memory
from explore_swarm.core.pins import ArrivalTimer, PinBook


def test_blacklist_radius_and_expiry():
    bl = memory.Blacklist(radius_m=0.6)
    bl.add(1.0, 1.0, expires_at=10.0)
    assert bl.contains(1.4, 1.0, now=5.0)
    assert not bl.contains(1.7, 1.0, now=5.0)
    assert not bl.contains(1.0, 1.0, now=10.0)  # expired
    assert len(bl) == 0  # expired entries are dropped


def test_visit_counter_groups_nearby_arrivals():
    vc = memory.VisitCounter(match_m=0.8)
    assert vc.record(1.0, 1.0) == 1
    assert vc.record(1.5, 1.0) == 2  # same frontier
    assert vc.record(3.0, 1.0) == 1  # different frontier


def test_holds():
    assert memory.arrival_hold_s(1) == memory.HOLD_FIRST_VISIT_S
    assert memory.arrival_hold_s(2) == memory.HOLD_SHADOW_S
    assert memory.failure_hold_s(memory.STATUS_ABORTED) == memory.HOLD_ABORTED_S
    assert memory.failure_hold_s(memory.STATUS_CANCELED) == memory.HOLD_CANCELLED_S


def test_pins_are_deduplicated_and_rounded():
    book = PinBook()
    assert book.add(1.004, 2.0, 'enemy') == (1.0, 2.0, 'enemy')
    assert book.add(1.5, 2.5, 'medical') is None  # within 1.5 m of the first
    assert book.add(4.0, 2.0, 'medical') == (4.0, 2.0, 'medical')
    assert len(book.detected) == 2


def test_claims_and_unclaimed():
    book = PinBook()
    a = book.add(1.0, 1.0, 'enemy')
    b = book.add(5.0, 1.0, 'medical')
    book.claims['TB3_1'] = a
    assert book.unclaimed() == [b]


def test_clear_removes_pin_and_claim_and_blocks_redetection():
    book = PinBook()
    a = book.add(1.0, 1.0, 'enemy')
    book.claims['TB3_1'] = a
    assert book.clear_near(1.3, 1.2) == a
    assert book.detected == [] and book.claims == {}
    assert book.add(1.0, 1.0, 'enemy') is None  # same spot, already cleared


def test_clear_without_queued_pin_uses_default_class():
    book = PinBook()
    assert book.clear_near(2.004, 3.0) == (2.0, 3.0, 'enemy')
    assert (2.0, 3.0) in book.cleared


def test_arrival_timer_waits_while_near_same_pin():
    timer = ArrivalTimer(near_m=0.8)
    pin = (1.0, 1.0, 'enemy')
    assert timer.waited('TB3_1', pin, 2.0, now=0.0) == 0.0  # not near yet
    assert timer.waited('TB3_1', pin, 0.5, now=10.0) == 0.0  # arrives
    assert timer.waited('TB3_1', pin, 0.6, now=22.0) == 12.0
    other = (5.0, 5.0, 'enemy')
    assert timer.waited('TB3_1', other, 0.5, now=23.0) == 0.0  # new pin restarts
    assert timer.waited('TB3_1', other, 1.0, now=30.0) == 0.0  # left: reset
    assert timer.waited('TB3_1', other, 0.5, now=31.0) == 0.0
    assert timer.waited('TB3_1', None, 0.0, now=40.0) == 0.0  # no claim
