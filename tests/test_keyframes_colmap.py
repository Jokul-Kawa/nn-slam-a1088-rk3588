from pathlib import Path

import numpy as np
from PIL import Image

from a1088_room_mapping.colmap_tools.commands import build_colmap_commands
from a1088_room_mapping.colmap_tools.model import read_cameras_txt, read_images_txt
from a1088_room_mapping.colmap_tools.scale_model import scale_ply_vertices, scale_text_model
from a1088_room_mapping.colmap_tools.workspace import create_colmap_workspace
from a1088_room_mapping.dataset.schema import CaptureManifest
from a1088_room_mapping.dataset.writer import CaptureDatasetWriter
from a1088_room_mapping.image.keyframes import select_keyframes


def make_capture(root: Path) -> None:
    writer = CaptureDatasetWriter(root, CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False))
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    sharp = (np.indices((16, 16)).sum(axis=0) * 8).astype(np.uint8)
    flat = np.full((16, 16), 127, dtype=np.uint8)
    writer.write_frame("left", 1.0, 1.0, 1.0, sharp)
    writer.write_frame("right", 1.0, 1.0, 1.0, sharp)
    writer.write_frame("left", 1.1, 1.1, 1.1, flat)
    writer.write_frame("left", 1.4, 1.4, 1.4, sharp)
    writer.close(True)


def test_keyframes_and_workspace(tmp_path: Path):
    capture = tmp_path / "capture"
    workspace = tmp_path / "workspace"
    make_capture(capture)
    selected = select_keyframes(capture, min_interval_seconds=0.2, min_focus_score=1.0)
    assert [frame.frame_id for frame in selected] == [1, 4]
    create_colmap_workspace(capture, workspace, selected)
    images = sorted((workspace / "images").glob("*.png"))
    assert len(images) == 2
    assert Image.open(images[0]).mode == "L"
    assert (workspace / "selected_keyframes.json").exists()


def test_colmap_commands_are_ordered():
    commands = build_colmap_commands(Path("/ws"), use_gpu=False)
    assert commands[0][1] == "feature_extractor"
    assert commands[1][1] == "sequential_matcher"
    assert commands[2][1] == "mapper"
    assert commands[-1][1] == "stereo_fusion"


def test_colmap_model_parse_and_scale(tmp_path: Path):
    model_in = tmp_path / "in"
    model_out = tmp_path / "out"
    model_in.mkdir()
    (model_in / "cameras.txt").write_text("1 PINHOLE 640 480 100 120 320 240\n")
    (model_in / "images.txt").write_text("1 1 0 0 0 2 3 4 1 image.png\n0 0 -1\n")
    (model_in / "points3D.txt").write_text("7 1 2 3 255 255 255 0.5 1 0\n")
    cameras = read_cameras_txt(model_in / "cameras.txt")
    images = read_images_txt(model_in / "images.txt")
    assert cameras[1].params == (100.0, 120.0, 320.0, 240.0)
    assert images[1].name == "image.png"
    scale_text_model(model_in, model_out, 0.5)
    assert "7 0.5 1 1.5" in (model_out / "points3D.txt").read_text()


def test_scale_ply_vertices(tmp_path: Path):
    source = tmp_path / "source.ply"
    target = tmp_path / "target.ply"
    source.write_text(
        "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n1 2 3\n"
    )
    scale_ply_vertices(source, target, 0.5)
    assert target.read_text().endswith("0.5 1 1.5\n")
