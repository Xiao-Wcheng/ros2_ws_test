"""Format generated coverage paths for terminal inspection."""

from typing import List

from rebar_coverage.path_generator import (
    MotionStep,
    generate_serpentine_path,
)


def format_motion_steps(steps: List[MotionStep]) -> str:
    """Return motion steps formatted as readable terminal lines."""
    lines = []

    for index, step in enumerate(steps, start=1):
        lines.append(
            f"STEP {index} | "
            f"dir={step.direction} | "
            f"distance={step.distance_m:.3f} m | "
            f"speed={step.speed_m_s:.3f} m/s | "
            f"target=({step.target_x_m:.3f}, "
            f"{step.target_y_m:.3f}) m | "
            f"rebars={step.rebar_count:g}"
        )

    return "\n".join(lines)


def main() -> None:
    """Generate and print the fixed small-area serpentine path."""
    steps = generate_serpentine_path(
        width_m=0.90,
        length_m=0.60,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    print(format_motion_steps(steps))


if __name__ == "__main__":
    main()
