"""Nano SSH device inspection and Wi-Fi configuration."""

import io

from app import workers
from app.nano_wifi import parse_board_wifi_status


class Client:
    def __init__(self):
        self.commands = []
        self.closed = False

    def exec_command(self, command, **kwargs):
        self.commands.append(command)
        info = b"riscv64\nNAME=Buildroot\n/dev/i2c-1\n/dev/ttyS1\n/dev/ttyACM0\n"
        return None, io.BytesIO(info), io.BytesIO()

    def close(self):
        self.closed = True


def test_nano_inspect_reports_devices_and_wifi(tmp_path, monkeypatch):
    client = Client()
    wifi = parse_board_wifi_status("") | {
        "mode": "sta",
        "ssid": "lab",
        "wlan_ip": "192.168.1.42",
    }
    monkeypatch.setattr(workers, "connect_nano_ssh", lambda *args, **kwargs: client)
    monkeypatch.setattr(workers, "get_client_server_fingerprint", lambda _: (None, "fp"))
    monkeypatch.setattr(workers, "is_paired_fingerprint", lambda *_: True)
    monkeypatch.setattr(workers, "query_wifi_status", lambda ssh: wifi if ssh is client else {})
    worker = workers.NanoWorker(
        tmp_path, {"host": "test", "port": 22, "user": "root"}, "secret", "inspect"
    )
    inspections, messages, errors = [], [], []
    worker.inspected.connect(inspections.append)
    worker.message.connect(messages.append)
    worker.failure.connect(errors.append)

    worker.run()

    assert not errors
    assert inspections == [
        {
            "arch": "riscv64",
            "devices": ["/dev/i2c-1", "/dev/ttyS1", "/dev/ttyACM0"],
            "wifi": wifi,
            "paired": True,
            "fingerprint": "fp",
        }
    ]
    assert "uname -m" in client.commands[0]
    assert any("/dev/ttyACM0" in message for message in messages)
    assert any("192.168.1.42" in message for message in messages)
    assert client.closed and worker.password == ""


def test_nano_wifi_config_reports_new_address(tmp_path, monkeypatch):
    client = Client()
    applied = []
    wifi = parse_board_wifi_status("") | {
        "mode": "ap",
        "ssid": "lab",
        "wlan_ip": "192.168.42.1",
    }
    monkeypatch.setattr(workers, "connect_nano_ssh", lambda *args, **kwargs: client)
    monkeypatch.setattr(workers, "get_client_server_fingerprint", lambda _: (None, "fp"))
    monkeypatch.setattr(workers, "is_paired_fingerprint", lambda *_: False)
    monkeypatch.setattr(workers, "query_wifi_status", lambda _: {"mode": "disabled"})

    def apply_wifi(ssh, mode, ssid, password, *, ipv4_prefix):
        applied.append((ssh, mode, ssid, password, ipv4_prefix))
        return wifi

    monkeypatch.setattr(workers, "apply_wifi_config", apply_wifi)
    worker = workers.NanoWorker(
        tmp_path,
        {"host": "test", "port": 22, "user": "root"},
        "secret",
        "wifi_config",
        {"wifi_mode": "ap", "wifi_ssid": "lab", "wifi_psk": "testing123"},
    )
    inspections, errors = [], []
    worker.inspected.connect(inspections.append)
    worker.failure.connect(errors.append)

    worker.run()

    assert not errors
    assert applied == [(client, "ap", "lab", "testing123", "192.168.42")]
    assert inspections[0]["wifi"] == wifi
    assert worker.config["wifi_psk"] == ""
    assert client.closed
