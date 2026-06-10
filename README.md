# A1088 RoomTrace

This branch contains the A1088 room capture and realtime AprilTag/VIO localization display project code.

Start here:

- `docs/runbooks/a1088-project-current-overview.md`
- `docs/runbooks/a1088-capture-only.md`
- `docs/runbooks/a1088-realtime-apriltag-vio-localization.md`
- `docs/runbooks/a1088-stage3-linux-offline-map.md`

Large runtime assets are intentionally not committed:

- A1088 SDK binaries and vendor packages
- dense point clouds such as `.ply` files
- COLMAP databases, sparse/dense workspaces, and reconstruction outputs
- raw or undistorted image datasets
- live preview output directories and logs

The current runtime scripts expect those assets to exist locally at the paths documented in the runbooks.
