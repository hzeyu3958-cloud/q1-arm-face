import threading
import time
from types import SimpleNamespace

import pytest
import arm_look as app
from test_phase1_fix import REST, PULL_L, PULL_R


@pytest.mark.parametrize("compat", [False, True])
def test_main_dispatches_both_sides(monkeypatch, compat):
    class EndOfFrames(BaseException):
        pass

    calls, errors, workers = [], [], []
    frame = -1
    session_type = app.Session

    def clock():
        return frame / 10.0

    def capture_session(*args, **kwargs):
        nonlocal session
        session = session_type(*args, clock=clock, **kwargs)
        return session

    def make_thread(*args, **kwargs):
        worker = threading.Thread(*args, **kwargs)
        workers.append(worker)
        return worker

    def advance(_seconds):
        while workers:
            worker = workers.pop()
            worker.join(timeout=2)
            assert not worker.is_alive()

    def fetch(_url):
        nonlocal frame
        frame += 1
        if frame >= 120:
            raise EndOfFrames()
        if frame == 50:
            session.handhold.release("left", clock(), seq=frame)
        if 30 <= frame < 50 or frame >= 100:
            side = "left" if frame < 50 else "right"
            session.handhold.update(side, clock(), seq=frame)
            pose = PULL_L if side == "left" else PULL_R
        else:
            pose = REST
        return pose, 0.05, frame + 1

    session = None
    monkeypatch.setattr(app, "Session", capture_session)
    monkeypatch.setattr(app, "fetch_joints", fetch)
    monkeypatch.setattr(app, "run_look", lambda side, *a, **k: calls.append(side) or True)
    monkeypatch.setattr(app, "threading", SimpleNamespace(Thread=make_thread))
    monkeypatch.setattr(threading, "excepthook", lambda e: errors.append(repr(e.exc_value)))
    monkeypatch.setattr(app, "time", SimpleNamespace(
        monotonic=clock, sleep=advance, strftime=time.strftime))
    monkeypatch.setattr(app.signal, "signal", lambda *a: None)
    flags = ["--dry-run", "--no-speech-gate"]
    with pytest.raises(EndOfFrames):
        app.main(flags + (["--compat-angle"] if compat else []))
    assert session.det.stats["triggers"] == {"left": 1, "right": 1}
    assert (errors, calls, session.busy, session.suppressed) == (
        [], ["left", "right"], False, [])
