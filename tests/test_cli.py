from a1088_room_mapping.cli import build_parser


def test_cli_has_first_phase_subcommands():
    parser = build_parser()
    action = next(item for item in parser._actions if getattr(item, "choices", None))
    assert set(action.choices) == {
        "validate",
        "undistort-images",
        "select-keyframes",
        "make-colmap-workspace",
        "colmap-commands",
        "estimate-scale",
        "apply-scale",
    }
