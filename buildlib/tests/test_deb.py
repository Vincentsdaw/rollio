from buildlib.deb import CORE_BINS


def test_core_package_contains_airbot_replay_driver() -> None:
    assert "rollio-device-airbot-replay" in CORE_BINS


def test_core_package_contains_paxini_high_speed_driver() -> None:
    assert "rollio-device-paxini-high-speed" in CORE_BINS
