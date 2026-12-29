import asyncio
import json
import time
from dataclasses import replace

import pytest

from rollio_harness.core.rollio_paths import ROOT
from rollio_harness.dashboard.sources import episode, joints, review_state, startup_log
from rollio_harness.dashboard.voice import Speech


def test_urdf():
    chain = joints(ROOT)
    assert len(chain) == 6
    assert all(row["axis"] == [0, 0, 1] for row in chain)
    assert chain[2]["xyz"] == [0.28503, 0, 0]
    assert chain[1]["rpy"] == [1.5708, -0.1359, -3.1416]


@pytest.mark.parametrize("flat", [True, False])
def test_recording(tmp_path, flat):
    pq = pytest.importorskip("pyarrow.parquet")
    pa = pytest.importorskip("pyarrow")
    (tmp_path / "meta").mkdir()
    (tmp_path / "meta/info.json").write_text(
        json.dumps(dict(fps=30, chunks_size=1000, total_episodes=1))
    )
    folder = tmp_path / "data/chunk-000"
    folder.mkdir(parents=True)
    state = [0.0] * 6 + [0.099] + [0.8] * 6 + [0.097]
    rows = [state, [*state[:6], 0.06, *state[7:]]]
    cols = dict(frame_index=[0, 1], episode_index=[0, 0])
    if flat:
        cols["observation.state"] = rows
    else:
        for i, arm in enumerate(("left", "right")):
            key = "observation.state.piper_" + arm + "__"
            cols[key + "arm.joint_position"] = [r[7 * i : 7 * i + 6] for r in rows]
            cols[key + "gripper.parallel_position"] = [r[7 * i + 6 : 7 * i + 7] for r in rows]
    path = folder / "episode_000000.parquet"
    pq.write_table(pa.table(cols), path)
    rec, video = episode(tmp_path, 0, tmp_path)
    assert rec["states"] == rows
    assert rec["edges"] == {1: ["left_close"]}
    assert video == [None] * 3
    with pytest.raises(ValueError):
        episode(tmp_path, -1, tmp_path)
    pq.write_table(pa.table({**cols, "frame_index": [1, 0]}), path)
    with pytest.raises(ValueError):
        episode(tmp_path, 0, tmp_path)


@pytest.mark.parametrize(
    "q,expected", [([0.01, 0.05], True), ([0.01, 0.04], False), ([0.06, 0.03], None)]
)
def test_startup(tmp_path, q, expected):
    path = tmp_path / "record.jsonl"

    def tick(i):
        state = [q[i]] + [0] * 5 + [0.1] + [0] * 6 + [0.099]
        return dict(event="tick", ts=15 + i, state=state, cmd=state)

    path.write_text("\n".join(json.dumps(x) for x in [dict(event="chunk"), tick(0), tick(1)]))
    r = startup_log(path)
    if expected is None:
        assert r is None
    else:
        assert r["exited"] is expected
        assert r["elapsed"] == 1 and r["chunks"] == 1
        assert r["minimum"] == [100, 99]


def test_audit_read_only(tmp_path):
    assert not review_state(tmp_path)["marker"]
    assert not list(tmp_path.iterdir())
    (tmp_path / "scene.running").touch()
    path = tmp_path / "scene.json"
    path.write_text('{"barrier":{"reason":"manual","fault":"CanFault"}}')
    (tmp_path / "shadow").mkdir()
    log = tmp_path / "shadow/evaluation-api-requests.jsonl"
    log.write_text(
        json.dumps(
            dict(ts=2, phase="PRE_CHECK", verdict="in_progress", reason="ok", other="private")
        )
    )
    r = review_state(tmp_path)
    assert r["marker"] and r["barrier"] == "CanFault"
    assert "private" not in str(r)
    log.write_text("partial")
    assert review_state(tmp_path)["unreadable"]
    assert (tmp_path / "scene.running").is_file()


def test_local_server(cfg, tmp_path):
    from_server = pytest.importorskip("aiohttp.test_utils")
    from rollio_harness.dashboard.server import create_app, public_config

    async def check():
        data = public_config(cfg)
        assert "http" not in str(data) and not data["pour"]
        sample = tmp_path / "sample.mp4"
        sample.write_bytes(bytes(range(100)))
        app = create_app(data, [sample, None, None], Speech(tmp_path), run_dir=tmp_path)
        async with from_server.TestClient(from_server.TestServer(app)) as c:
            assert await (await c.get("/api/data")).json() == data
            assert (await c.get("/api/snapshot")).status == 404
            assert (await c.get("/api/data", headers={"Host": "other.example"})).status == 403
            assert (
                await c.get("/api/data", headers={"Sec-Fetch-Site": "cross-site"})
            ).status == 403
            assert (await c.get("/video/1")).status == 404
            assert (await c.get("/video/3")).status == 404
            assert (await c.post("/api/speak", data="test")).status == 403
            headers = {"Origin": str(c.make_url("/")).rstrip("/")}
            assert (await c.post("/api/listen", headers=headers, data=b"x")).status == 503
            assert (await c.post("/api/execute", headers=headers)).status == 404
            response = await c.get("/video/0", headers={"Range": "bytes=10-19"})
            assert response.status == 206 and await response.read() == bytes(range(10, 20))

    asyncio.run(check())


def test_observe_only(tmp_path, obs, monkeypatch):
    aio = pytest.importorskip("aiohttp.test_utils")
    from rollio_harness.dashboard import server

    class MockObserver:
        fault = None
        age = 0.0

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def read(self):
            return replace(obs, ts=time.time() - self.age)

    observer = MockObserver()
    monkeypatch.setattr(server, "RollioObserver", lambda url: observer)

    async def check():
        app = server.create_app({}, [None] * 3, Speech(tmp_path), "ws://example.invalid")
        async with aio.TestClient(aio.TestServer(app)) as client:
            packet = await (await client.get("/api/snapshot")).json()
            assert len(packet["images"]) == 3 and packet["state"] == list(obs.state)
            observer.age = 0.4
            assert (await client.get("/api/snapshot")).status == 503
            observer.age = 0
            observer.fault = True
            assert (await client.get("/api/snapshot")).status == 503

    asyncio.run(check())


def test_voice_command_bounds(tmp_path):
    pytest.importorskip("vosk")
    voice = Speech(tmp_path)
    voice.load()
    assert voice.asr is None and voice.tts is None
    for pcm in (b"", bytes(3201), bytes(192002)):
        with pytest.raises(ValueError):
            voice.recognize(pcm)
    for text in ("", "测" * 161):
        with pytest.raises(ValueError):
            voice.synthesize(text)
