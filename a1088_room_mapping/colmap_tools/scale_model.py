from __future__ import annotations

from pathlib import Path


def _format_float(value: float) -> str:
    return f"{value:.12g}"


def scale_text_model(input_dir: Path, output_dir: Path, scale: float) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "cameras.txt").write_text((input_dir / "cameras.txt").read_text())

    image_output = []
    lines = (input_dir / "images.txt").read_text().splitlines()
    index = 0
    while index < len(lines):
        line = lines[index]
        if not line.strip() or line.startswith("#"):
            image_output.append(line)
            index += 1
            continue
        tokens = line.split()
        tokens[5] = _format_float(float(tokens[5]) * scale)
        tokens[6] = _format_float(float(tokens[6]) * scale)
        tokens[7] = _format_float(float(tokens[7]) * scale)
        image_output.append(" ".join(tokens))
        if index + 1 < len(lines):
            image_output.append(lines[index + 1])
        index += 2
    (output_dir / "images.txt").write_text("\n".join(image_output) + "\n")

    point_output = []
    for line in (input_dir / "points3D.txt").read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            point_output.append(line)
            continue
        tokens = line.split()
        tokens[1] = _format_float(float(tokens[1]) * scale)
        tokens[2] = _format_float(float(tokens[2]) * scale)
        tokens[3] = _format_float(float(tokens[3]) * scale)
        point_output.append(" ".join(tokens))
    (output_dir / "points3D.txt").write_text("\n".join(point_output) + "\n")


def scale_ply_vertices(source: Path, target: Path, scale: float) -> None:
    lines = source.read_text().splitlines()
    vertex_count = None
    header_end = None
    for index, line in enumerate(lines):
        if line.startswith("element vertex "):
            vertex_count = int(line.split()[2])
        if line == "end_header":
            header_end = index
            break
    if vertex_count is None or header_end is None:
        raise ValueError("ASCII PLY must contain vertex count and end_header")

    output = list(lines[: header_end + 1])
    vertex_start = header_end + 1
    for offset in range(vertex_count):
        tokens = lines[vertex_start + offset].split()
        tokens[0] = _format_float(float(tokens[0]) * scale)
        tokens[1] = _format_float(float(tokens[1]) * scale)
        tokens[2] = _format_float(float(tokens[2]) * scale)
        output.append(" ".join(tokens))
    output.extend(lines[vertex_start + vertex_count :])
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text("\n".join(output) + "\n")
