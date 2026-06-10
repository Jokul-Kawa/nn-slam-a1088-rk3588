from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Dict


@dataclass(frozen=True)
class CaptureManifest:
    dataset_id: str
    sdk_path: str
    tag_family: str
    tag_outer_black_edge_m: float
    primary_left_stream: str
    complete: bool

    def to_dict(self) -> Dict[str, object]:
        return asdict(self)


@dataclass(frozen=True)
class FrameRecord:
    frame_id: int
    stream: str
    sdk_timestamp: float
    host_receive_time: float
    host_write_time: float
    width: int
    height: int
    relative_path: str
    status: str

    def to_csv_row(self) -> Dict[str, str]:
        return {
            "frame_id": str(self.frame_id),
            "stream": self.stream,
            "sdk_timestamp": f"{self.sdk_timestamp:.6f}",
            "host_receive_time": f"{self.host_receive_time:.6f}",
            "host_write_time": f"{self.host_write_time:.6f}",
            "width": str(self.width),
            "height": str(self.height),
            "relative_path": self.relative_path,
            "status": self.status,
        }
