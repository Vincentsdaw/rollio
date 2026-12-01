from buildlib import apt


def test_main_mirror_defaults_to_official_ubuntu(monkeypatch):
    monkeypatch.delenv("ROLLIO_UBUNTU_MIRROR", raising=False)

    assert apt.main_mirror() == "https://archive.ubuntu.com/ubuntu"


def test_ports_mirror_defaults_to_official_ubuntu(monkeypatch):
    monkeypatch.delenv("ROLLIO_UBUNTU_PORTS_MIRROR", raising=False)

    assert apt.ports_mirror() == "https://ports.ubuntu.com/ubuntu-ports"


def test_apt_mirror_overrides_are_preserved(monkeypatch):
    monkeypatch.setenv("ROLLIO_UBUNTU_MIRROR", "https://apt.example.test/ubuntu")
    monkeypatch.setenv("ROLLIO_UBUNTU_PORTS_MIRROR", "https://ports.example.test/ubuntu-ports")

    assert apt.main_mirror() == "https://apt.example.test/ubuntu"
    assert apt.ports_mirror() == "https://ports.example.test/ubuntu-ports"
