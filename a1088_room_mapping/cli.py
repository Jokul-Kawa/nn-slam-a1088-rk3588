from __future__ import annotations

import argparse
from pathlib import Path
from typing import Optional, Sequence


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="a1088-room-mapping")
    subparsers = parser.add_subparsers(dest="command", required=True)

    validate_parser = subparsers.add_parser("validate")
    validate_parser.add_argument("capture_dir", type=Path)

    undistort_parser = subparsers.add_parser("undistort-images")
    undistort_parser.add_argument("capture_dir", type=Path)
    undistort_parser.add_argument("--fps", type=float, default=1.0)
    undistort_parser.add_argument("--output-dir", type=Path)
    undistort_parser.add_argument("--focal-scale", type=float, default=1.0)

    keyframes_parser = subparsers.add_parser("select-keyframes")
    keyframes_parser.add_argument("capture_dir", type=Path)
    keyframes_parser.add_argument("--min-interval-seconds", type=float, default=0.5)
    keyframes_parser.add_argument("--min-focus-score", type=float, default=10.0)

    workspace_parser = subparsers.add_parser("make-colmap-workspace")
    workspace_parser.add_argument("capture_dir", type=Path)
    workspace_parser.add_argument("workspace_dir", type=Path)
    workspace_parser.add_argument("--min-interval-seconds", type=float, default=0.5)
    workspace_parser.add_argument("--min-focus-score", type=float, default=10.0)

    commands_parser = subparsers.add_parser("colmap-commands")
    commands_parser.add_argument("workspace_dir", type=Path)
    commands_parser.add_argument("--use-gpu", action="store_true")

    estimate_parser = subparsers.add_parser("estimate-scale")
    estimate_parser.add_argument("workspace_dir", type=Path)
    estimate_parser.add_argument("--tag-edge-m", type=float, default=0.45)

    apply_parser = subparsers.add_parser("apply-scale")
    apply_parser.add_argument("input_model_dir", type=Path)
    apply_parser.add_argument("output_model_dir", type=Path)
    apply_parser.add_argument("--scale", type=float, required=True)
    apply_parser.add_argument("--ply-in", type=Path)
    apply_parser.add_argument("--ply-out", type=Path)

    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "validate":
        from a1088_room_mapping.dataset.validator import validate_dataset

        result = validate_dataset(args.capture_dir)
        for warning in result.warnings:
            print(f"WARNING: {warning}")
        for error in result.errors:
            print(f"ERROR: {error}")
        print("PASS" if result.ok else "FAIL")
        return 0 if result.ok else 2

    if args.command == "undistort-images":
        from a1088_room_mapping.image.undistort import export_undistorted_capture

        result = export_undistorted_capture(
            args.capture_dir,
            fps=args.fps,
            output_root=args.output_dir,
            focal_scale=args.focal_scale,
        )
        print(f"wrote {result.written_count} undistorted images to {result.output_root}")
        return 0

    if args.command == "select-keyframes":
        from a1088_room_mapping.image.keyframes import select_keyframes

        selected = select_keyframes(args.capture_dir, args.min_interval_seconds, args.min_focus_score)
        for frame in selected:
            print(f"{frame.frame_id},{frame.sdk_timestamp:.6f},{frame.relative_path},{frame.focus_score:.3f}")
        return 0

    if args.command == "make-colmap-workspace":
        from a1088_room_mapping.colmap_tools.workspace import create_colmap_workspace
        from a1088_room_mapping.image.keyframes import select_keyframes

        selected = select_keyframes(args.capture_dir, args.min_interval_seconds, args.min_focus_score)
        create_colmap_workspace(args.capture_dir, args.workspace_dir, selected)
        print(f"created {args.workspace_dir} with {len(selected)} images")
        return 0

    if args.command == "colmap-commands":
        from a1088_room_mapping.colmap_tools.commands import build_colmap_commands

        for command in build_colmap_commands(args.workspace_dir, args.use_gpu):
            print(" ".join(command))
        return 0

    if args.command == "estimate-scale":
        from a1088_room_mapping.colmap_tools.model import read_cameras_txt, read_images_txt
        from a1088_room_mapping.tags.detector import detect_tag36h11_corners
        from a1088_room_mapping.tags.report import write_scale_report
        from a1088_room_mapping.tags.scale import estimate_scale_from_tag_observations

        sparse_dir = args.workspace_dir / "dense" / "sparse"
        image_dir = args.workspace_dir / "dense" / "images"
        cameras = read_cameras_txt(sparse_dir / "cameras.txt")
        images = read_images_txt(sparse_dir / "images.txt")
        observations = detect_tag36h11_corners(sorted(image_dir.glob("*.png")))
        estimate = estimate_scale_from_tag_observations(observations, images, cameras, args.tag_edge_m)
        report_path = args.workspace_dir / "scale" / "apriltag_scale_report.json"
        write_scale_report(
            report_path,
            scale=estimate.scale,
            used_edge_count=estimate.used_edge_count,
            tag_outer_black_edge_m=args.tag_edge_m,
            residuals=estimate.residuals,
        )
        print(f"scale report written to {report_path}")
        return 0

    if args.command == "apply-scale":
        from a1088_room_mapping.colmap_tools.scale_model import scale_ply_vertices, scale_text_model

        scale_text_model(args.input_model_dir, args.output_model_dir, args.scale)
        if args.ply_in and args.ply_out:
            scale_ply_vertices(args.ply_in, args.ply_out, args.scale)
        print(f"scaled model written to {args.output_model_dir}")
        return 0

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
