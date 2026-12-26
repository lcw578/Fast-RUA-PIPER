import io

import numpy as np
import pytest


def test_private_subprocess_and_replay():
    from rua_harness.real.piper.client import ObserverClient
    from rua_harness.real.piper.transport import read_frame, write_frame

    with ObserverClient(demo=True) as client:
        meta, arrays = client.fetch()
        assert client.fetch()[0]["frame_id"] != meta["frame_id"]
    assert meta["mode"] == "demo"
    assert set(arrays) == {"head", "left_wrist", "right_wrist"}
    rgb, depth = arrays["head"]
    assert rgb.dtype == np.uint8 and depth.dtype == np.float32
    assert not rgb.flags.writeable and not depth.flags.writeable
    buf = io.BytesIO()
    write_frame(buf, meta, arrays)
    data = buf.getvalue()
    other, images = read_frame(io.BytesIO(data))
    assert meta == other
    np.testing.assert_array_equal(depth, images["head"][1])
    for damaged in (data[:-1], b"bad!" + data[4:], b"RUA1" + b"\xff" * 4):
        with pytest.raises(ValueError):
            read_frame(io.BytesIO(damaged))


def test_config_failure_is_reported(tmp_path):
    from rua_harness.real.piper.client import ObserverClient

    with pytest.raises(RuntimeError, match="missing.json"):
        with ObserverClient(config=tmp_path / "missing.json") as client:
            client.fetch()


def test_disconnect_prevents_the_next_waypoint():
    import socket
    from rua_harness.real.piper.server import _send_if_connected

    sent = []
    parent, child = socket.socketpair()
    with parent, child:
        _send_if_connected(child, sent.append, 1)
        parent.close()
        with pytest.raises(RuntimeError, match="disconnected"):
            _send_if_connected(child, sent.append, 2)
    assert sent == [1]


