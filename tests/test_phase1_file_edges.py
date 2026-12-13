import json
import time
from types import SimpleNamespace

import pytest
import arm_look as app
import collect
import replay
from test_phase1_fix import REST, PULL_L, PULL_R, Rig, make_watcher, append_jsonl, WALL0


@pytest.mark.parametrize("side,pose", [("left", PULL_L), ("right", PULL_R)])
@pytest.mark.parametrize("case,count", [
    ("no_hold", 0), ("valid_release", 2), ("holding_zero", 0),
    ("invalid_with_false", 1), ("release_without_t", 2),
])
def test_hold_file_cases(tmp_path, side, pose, case, count):
    r = Rig()
    w = make_watcher(tmp_path, r)
    (tmp_path / "hold.jsonl").touch()
    r.run(REST, 30, watcher=w)
    for i in range(20):
        event = {"side": side, "seq": i + 1}
        if case == "holding_zero":
            event["holding"] = 0
        r.step(pose, watcher=w, append=[] if case == "no_hold" else [event])
    if case not in ("holding_zero", "no_hold"):
        assert r.sides == [side]
        r.det.notify_done(r.t)
        event = {"side": side, "seq": 21, "event": "release"}
        if case == "invalid_with_false":
            event = {"side": side, "seq": 21, "valid": False, "holding": False}
        append_jsonl(w.path, event, r.wall, stamp=case != "release_without_t")
        r.run(REST, 50, watcher=w)
        for i in range(20):
            r.step(pose, watcher=w, append=[{"side": side, "seq": 22+i}])
    assert r.sides == [side] * count, (case, r.triggers, r.hold.counts)


def test_delayed_file_roundtrip(tmp_path, monkeypatch):
    class EndOfFrames(BaseException):
        pass

    src = tmp_path / "hold.jsonl"
    out = tmp_path / "record.jsonl"
    src.touch()
    frame = -1
    watchers, sessions, records, calls = [], [], [], []
    original_session = app.Session
    original_recorder = collect.Recorder

    def clock():
        return frame / 10.0

    def new_session(*args, **kwargs):
        sessions.append(original_session(*args, clock=clock, **kwargs))
        return sessions[-1]

    def new_recorder(*args, **kwargs):
        records.append(original_recorder(*args, **kwargs))
        return records[-1]

    def fetch(_url):
        nonlocal frame
        frame += 1
        if frame >= 60:
            raise EndOfFrames()
        wall = WALL0 + clock()
        if 36 <= frame <= 38:
            append_jsonl(str(src), {"side": "left", "seq": frame}, wall - 0.5)
        watchers[0].poll_once(now=clock(), wall=wall)
        return (PULL_L if 30 <= frame <= 35 else REST), 0.05, frame + 1

    fake_time = SimpleNamespace(monotonic=clock, time=lambda: WALL0+clock(),
                                sleep=lambda _: None, strftime=time.strftime)
    monkeypatch.setattr(app, "time", fake_time)
    monkeypatch.setattr(collect, "time", fake_time)
    monkeypatch.setattr(app, "Session", new_session)
    monkeypatch.setattr(collect, "Recorder", new_recorder)
    monkeypatch.setattr(app.HoldFileWatcher, "start", lambda w: watchers.append(w))
    monkeypatch.setattr(app, "fetch_joints", fetch)
    monkeypatch.setattr(app, "run_look", lambda side, *a, **kw: calls.append(side) or True)
    monkeypatch.setattr(app.signal, "signal", lambda *args: None)
    with pytest.raises(EndOfFrames):
        app.main(["--dry-run", "--no-speech-gate", "--hold-file", str(src),
                  "--record", str(out)])
    records[0].close()
    assert watchers[0].stats["applied"] == 3
    assert sessions[0].looks == [] and calls == []
    rows = [json.loads(line) for line in out.read_text(encoding="utf-8").splitlines()]
    arrivals = [r["t_mono"] for r in rows if r["kind"] == "hold"]
    totals = replay.replay(str(out))[1]
    assert (arrivals, totals["triggers"]) == ([3.6, 3.7, 3.8], 0)
