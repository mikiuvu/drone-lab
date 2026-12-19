import json
import os
import math
import socket
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication, QMessageBox
from PySide6.QtTest import QTest
from app.data import (
    demonstration,
    validate_record,
    Recorder,
    load_recording,
)
from app.workers import FCWorker


@pytest.fixture(scope="session")
def qt():
    return QApplication.instance() or QApplication([])


def test_record_and_replay(tmp_path):
    path = tmp_path / "data.jsonl"
    rec = Recorder(path)
    for item in demonstration(1):
        rec.write(item)
    rec.write({"schema": 1, "type": "heartbeat", "system_id": 1})
    rec.close()
    rows = load_recording(path)
    assert len(rows) == 2 and rows[0][0] == 0
    assert [record["type"] for _, record in rows] == ["attitude", "heartbeat"]
    assert rows[0][1]["source"] == "DEMO"
    with pytest.raises(FileExistsError):
        Recorder(path)


@pytest.mark.parametrize(
    "changes",
    [
        {"roll_deg": float("nan")},
        {"pitch_deg": None},
        {"yaw_deg": "90"},
        {"schema": 2},
        {"type": "unknown"},
    ],
)
def test_reject_invalid_attitude_records(changes):
    with pytest.raises(ValueError):
        validate_record(demonstration(0)[0] | changes)


def test_validate_heartbeat():
    record = {"schema": 1, "type": "heartbeat", "system_id": 1, "armed": False}
    assert validate_record(record) is record


def test_invalid_replay_time(tmp_path):
    path = tmp_path / "bad.jsonl"
    item = demonstration(0)[0]
    item["record_time_s"] = -1
    path.write_text(json.dumps(item), encoding="utf-8")
    with pytest.raises(ValueError, match="第 1 行"):
        load_recording(path)


def test_live_mavlink_parse_and_stop(qt):
    from pymavlink import mavutil

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    worker = FCWorker(f"udpin:127.0.0.1:{port}", 115200)
    received = []
    errors = []
    worker.record.connect(received.append)
    worker.failure.connect(errors.append)
    worker.start()
    sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1)
    try:
        for _ in range(20):
            sender.mav.heartbeat_send(2, 12, 0, 0, 3)
            sender.mav.attitude_send(1234, 0.1, 0.2, 0.3, 0, 0, 0)
            QTest.qWait(50)
            if {r["type"] for r in received} == {"attitude", "heartbeat"}:
                break
        assert not errors
        heartbeat = next(r for r in received if r["type"] == "heartbeat")
        assert heartbeat["system_id"] == 1 and not heartbeat["armed"]
        a = next(r for r in received if r["type"] == "attitude")
        assert (
            a["source_time_us"] == 1234000
            and abs(a["roll_deg"] - math.degrees(0.1)) < 0.001
        )
    finally:
        worker.stop()
        assert worker.wait(3000)
        sender.close()


def test_gui_demo_record_replay(qt, tmp_path, monkeypatch):
    import app.main as main

    for name in ("logs", "config", "docs"):
        (tmp_path / name).mkdir()
    monkeypatch.setattr(main, "ROOT", tmp_path)
    errors = []
    monkeypatch.setattr(QMessageBox, "warning", lambda *args: errors.append(args[-1]))
    window = main.LabWindow()
    window.show()
    try:
        window.demo_button.click()
        QTest.qWait(350)
        assert window.mode == "demo" and window.attitude.angles is not None
        assert window.angle_tiles["pitch"].value.text() != "—"
        window.record_button.click()
        QTest.qWait(350)
        window.record_button.click()
        path = next((tmp_path / "logs").glob("DEMO*.jsonl"))
        records = load_recording(path)
        assert len(records) >= 2
        assert {record["type"] for _, record in records} == {"attitude"}
        window.stop_sources()
        window.open_replay(path)
        window.play_pause()
        QTest.qWait(500)
        assert window.attitude.angles is not None and not errors
        assert window.attitude_status.text() == "来源：DEMO"
        window.slider.setValue(500)
        window.seek()
        assert window.replay_time >= 0 and window.attitude.angles is not None
        window.save_settings(silent=True)
        value = json.loads((tmp_path / "config" / "local.json").read_text(encoding="utf-8"))
        assert set(value) == {"ssh", "vehicle", "dark"}
        assert set(value["ssh"]) == {"host", "port", "user"}
    finally:
        window.stop_sources()
        window.close()
