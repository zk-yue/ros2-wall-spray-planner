"""Compatibility entry point for the original step-by-step planner."""

if __name__ == "__main__":
    if __package__ in (None, ""):
        import sys
        from pathlib import Path

        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

    from wall_point_cloud.cli import legacy

    legacy("plan")
