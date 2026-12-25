from va_manager.va_api import Detection
from va_manager.watcher import Watcher


def det(kind='fire', at=1.0):
    return Detection(kind, 0.9, at, '')


def kinds(found):
    return [d.kind for d in found]


def on(*detect):
    w = Watcher(clear_sec=10.0)
    w.switch(True, detect or ('fire', 'intrusion'))
    return w


def test_published_once_while_it_lasts():
    w = on()
    assert kinds(w.seen([det()], 0.0)) == ['fire']
    assert w.seen([det(at=3.0)], 2.0) == [] and w.seen([det(), det()], 50.0) == []
    assert kinds(w.seen([det(), det('intrusion')], 52.0)) == ['intrusion']


def test_two_of_a_kind_at_once_are_one():
    assert kinds(on().seen([det(), det()], 0.0)) == ['fire']


def test_again_after_it_was_gone_long_enough():
    w = on()
    w.seen([det()], 0.0)
    w.seen([], 2.0)
    w.seen([], 10.0)
    assert w.seen([det()], 11.0) == []         # back too soon: the same one
    w.seen([], 12.0)
    w.seen([], 22.0)
    assert kinds(w.seen([det()], 24.0)) == ['fire']


def test_no_answer_is_not_gone():
    w = on()
    w.seen([det()], 0.0)
    w.seen([], 2.0)
    for t in range(4, 60, 2):
        assert w.seen(None, float(t)) == []
    w.seen([], 60.0)
    assert w.seen([det()], 62.0) == []


def test_other_kinds_ignored():
    assert on('intrusion').seen([det(), det('smoke')], 0.0) == []


def test_off_sees_nothing_and_on_again_starts_fresh():
    w = on()
    w.seen([det()], 0.0)
    w.switch(False, ())
    assert not w.on and w.seen([det()], 2.0) == []
    w.switch(True, ('fire',))
    assert kinds(w.seen([det()], 4.0)) == ['fire']


def test_on_while_on_keeps_what_was_told():
    w = on('fire')
    w.seen([det()], 0.0)
    w.switch(True, ('fire', 'intrusion'))
    assert kinds(w.seen([det(), det('intrusion')], 2.0)) == ['intrusion']
