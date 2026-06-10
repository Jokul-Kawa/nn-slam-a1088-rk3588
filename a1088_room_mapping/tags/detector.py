from __future__ import annotations

from pathlib import Path
from typing import List

import numpy as np
from PIL import Image

from a1088_room_mapping.tags.observations import TagCornerObservation


def detect_tag36h11_corners(image_paths: List[Path]) -> List[TagCornerObservation]:
    from pupil_apriltags import Detector

    detector = Detector(families="tag36h11")
    observations: List[TagCornerObservation] = []
    for image_path in image_paths:
        image = np.asarray(Image.open(image_path).convert("L"))
        for detection in detector.detect(image):
            for corner_index, (x, y) in enumerate(detection.corners):
                observations.append(
                    TagCornerObservation(
                        image_name=image_path.name,
                        tag_id=int(detection.tag_id),
                        corner_index=corner_index,
                        x=float(x),
                        y=float(y),
                    )
                )
    return observations
