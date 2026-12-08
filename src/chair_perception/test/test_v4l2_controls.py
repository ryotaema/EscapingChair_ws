from chair_perception.v4l2_controls import apply, device_path, parse


def test_parse_accepts_commas_and_spaces():
    assert parse("auto_exposure=1,exposure_time_absolute=100 gain=30") == [
        ("auto_exposure", 1), ("exposure_time_absolute", 100), ("gain", 30)]
    assert parse("") == []


def test_device_path_only_for_webcams():
    assert device_path("0") == "/dev/video0"
    assert device_path("/dev/video2") == "/dev/video2"
    assert device_path("/dev/v4l/by-id/x-index0") == "/dev/v4l/by-id/x-index0"
    assert device_path("clip.mp4") is None
    assert device_path("sim") is None


def test_apply_with_nothing_to_set_does_not_open_device():
    assert apply("/dev/does_not_exist", "") == []
