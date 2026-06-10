from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class CaptureHealth:
    max_queue_depth: int
    min_disk_free_bytes: int
    frames_left: int = 0
    frames_right: int = 0
    queue_overflows: int = 0
    disk_low_events: int = 0
    write_failures: int = 0
    dropped_items: int = 0
    write_failure_messages: List[str] = field(default_factory=list)

    def record_frame(self, stream: str, sdk_timestamp: float, queue_depth: int, disk_free_bytes: int) -> None:
        del sdk_timestamp
        if stream == "left":
            self.frames_left += 1
        elif stream == "right":
            self.frames_right += 1
        else:
            raise ValueError(f"Unsupported stream: {stream}")
        if queue_depth > self.max_queue_depth:
            self.queue_overflows += 1
            self.dropped_items += 1
        if disk_free_bytes < self.min_disk_free_bytes:
            self.disk_low_events += 1

    def record_write_failure(self, message: str) -> None:
        self.write_failures += 1
        self.write_failure_messages.append(message)

    def snapshot(self) -> Dict[str, object]:
        return {
            "frames_left": self.frames_left,
            "frames_right": self.frames_right,
            "queue_overflows": self.queue_overflows,
            "disk_low_events": self.disk_low_events,
            "write_failures": self.write_failures,
            "dropped_items": self.dropped_items,
            "queue_depth": 0,
            "should_abort": self.queue_overflows > 0 or self.disk_low_events > 0 or self.write_failures > 0,
        }
