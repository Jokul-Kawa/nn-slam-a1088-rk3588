from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, List, Optional

import yaml

from a1088_room_mapping.image.pgm import read_pgm


@dataclass(frozen=True)
class ValidationResult:
    ok: bool
    errors: List[str]
    warnings: List[str]


def validate_dataset(root: Path) -> ValidationResult:
    root = Path(root)
    errors: List[str] = []
    warnings: List[str] = []

    manifest_path = root / "manifest.yaml"
    frames_path = root / "metadata/frames.csv"
    required_paths = [
        manifest_path,
        frames_path,
        root / "metadata/poses.csv",
        root / "metadata/imu.csv",
        root / "metadata/vsync.csv",
        root / "metadata/events.csv",
        root / "metadata/write_health.csv",
        root / "features/orb_lk.jsonl",
        root / "calibration/a1088_cam_param_raw.yaml",
        root / "calibration/sdk_versions.txt",
    ]
    for path in required_paths:
        if not path.exists():
            errors.append(f"missing {path.relative_to(root)}")
    if not manifest_path.exists() or not frames_path.exists():
        return ValidationResult(ok=False, errors=errors, warnings=warnings)

    manifest = yaml.safe_load(manifest_path.read_text()) or {}
    if manifest.get("tag_family") != "tag36h11":
        errors.append("manifest tag_family must be tag36h11")
    if float(manifest.get("tag_outer_black_edge_m", 0.0)) != 0.45:
        errors.append("manifest tag_outer_black_edge_m must be 0.45")
    complete = bool(manifest.get("complete", False))

    streams = set()
    with frames_path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        expected_fields = {
            "frame_id",
            "stream",
            "sdk_timestamp",
            "host_receive_time",
            "host_write_time",
            "width",
            "height",
            "relative_path",
            "status",
        }
        missing_fields = expected_fields - set(reader.fieldnames or [])
        if missing_fields:
            errors.append(f"metadata/frames.csv missing columns: {', '.join(sorted(missing_fields))}")
        for row_number, row in enumerate(reader, start=2):
            stream = row.get("stream", "")
            streams.add(stream)
            relative_path = row.get("relative_path", "")
            image_path = _safe_dataset_path(root, relative_path, f"metadata/frames.csv row {row_number}", errors)
            if not image_path.exists():
                errors.append(f"missing referenced image: {relative_path}")
            elif image_path.is_file():
                _validate_frame_image(row, image_path, errors)
            if stream not in {"left", "right"}:
                errors.append(f"unsupported frame stream: {stream}")
            if row.get("status") != "written":
                errors.append(f"metadata/frames.csv row {row_number} status must be written")
    if not streams:
        warnings.append("metadata/frames.csv contains no frames")
    if complete:
        if "left" not in streams:
            errors.append("complete capture must contain at least one left frame")
        if "right" not in streams:
            errors.append("complete capture must contain at least one right frame")

    _validate_fixed_width_csv(root / "metadata/poses.csv", 33, "float", errors)
    _validate_fixed_width_csv(root / "metadata/imu.csv", 7, "float", errors)
    _validate_fixed_width_csv(root / "metadata/vsync.csv", 1, "float", errors)
    _validate_fixed_width_csv(root / "metadata/events.csv", 2, "event", errors)
    _validate_write_health(root / "metadata/write_health.csv", errors)
    _validate_json_lines(root / "features/orb_lk.jsonl", errors)

    return ValidationResult(ok=not errors, errors=errors, warnings=warnings)


def _safe_dataset_path(root: Path, relative_path: str, source: str, errors: List[str]) -> Path:
    relative = Path(relative_path)
    if relative.is_absolute() or ".." in relative.parts:
        errors.append(f"{source} references path outside capture dataset: {relative_path}")
        return root / "__invalid_path__"
    return root / relative


def _parse_int(value: Optional[str], label: str, errors: List[str]) -> Optional[int]:
    try:
        return int(value or "")
    except ValueError:
        errors.append(f"{label} must be an integer")
        return None


def _validate_frame_image(row: dict, image_path: Path, errors: List[str]) -> None:
    frame_id = row.get("frame_id", "?")
    expected_width = _parse_int(row.get("width"), f"frame {frame_id} width", errors)
    expected_height = _parse_int(row.get("height"), f"frame {frame_id} height", errors)
    try:
        image = read_pgm(image_path)
    except ValueError as exc:
        errors.append(f"{row.get('relative_path', image_path.name)} invalid PGM: {exc}")
        return
    actual_height, actual_width = image.shape
    if expected_width is not None and expected_height is not None:
        if actual_width != expected_width or actual_height != expected_height:
            errors.append(
                f"frame {frame_id} dimension mismatch: "
                f"frames.csv={expected_width}x{expected_height} pgm={actual_width}x{actual_height}"
            )


def _validate_fixed_width_csv(path: Path, expected_columns: int, value_kind: str, errors: List[str]) -> None:
    if not path.exists():
        return
    with path.open(newline="") as handle:
        reader = csv.reader(handle)
        next(reader, None)
        for row_number, row in enumerate(reader, start=2):
            if len(row) != expected_columns:
                errors.append(f"{path.relative_to(path.parents[1])} row {row_number} must contain {expected_columns} columns, got {len(row)}")
                continue
            _validate_csv_values(path, row_number, row, value_kind, errors)


def _validate_csv_values(path: Path, row_number: int, row: List[str], value_kind: str, errors: List[str]) -> None:
    if value_kind == "event":
        validators: List[Callable[[str], object]] = [float, int]
    else:
        validators = [float] * len(row)
    for column_index, (value, validator) in enumerate(zip(row, validators), start=1):
        try:
            validator(value)
        except ValueError:
            errors.append(f"{path.relative_to(path.parents[1])} row {row_number} column {column_index} is not a valid {value_kind}")


def _validate_write_health(path: Path, errors: List[str]) -> None:
    if not path.exists():
        return
    with path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        for row_number, row in enumerate(reader, start=2):
            for field in ["queue_depth", "dropped_items", "write_failures"]:
                value = _parse_int(row.get(field), f"metadata/write_health.csv row {row_number} {field}", errors)
                if value is None:
                    continue
                if value < 0:
                    errors.append(f"metadata/write_health.csv row {row_number} {field} must be non-negative")
                if field in {"dropped_items", "write_failures"} and value > 0:
                    errors.append(f"metadata/write_health.csv row {row_number} reports {field}={value}")


def _validate_json_lines(path: Path, errors: List[str]) -> None:
    if not path.exists():
        return
    with path.open() as handle:
        for line_number, line in enumerate(handle, start=1):
            text = line.strip()
            if not text:
                continue
            try:
                json.loads(text)
            except json.JSONDecodeError as exc:
                errors.append(f"features/orb_lk.jsonl line {line_number} is invalid JSON: {exc.msg}")
