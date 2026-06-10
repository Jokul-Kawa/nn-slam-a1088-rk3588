from pathlib import Path


def test_guided_capture_publishes_normal_images_as_final_output():
    script = Path("scripts/a1088_room_capture.sh").read_text()

    assert '--output-dir "$capture_dir"' in script
    assert 'UNDISTORT_FOCAL_SCALE="${A1088_UNDISTORT_FOCAL_SCALE:-2.0}"' in script
    assert "最终正常照片左目: $capture_dir/images_left" in script
    assert "最终正常照片右目: $capture_dir/images_right" in script
    assert "normal_${IMAGE_FPS}fps" not in script
