def test_format_motion_steps_for_terminal():
    """Format the basic serpentine path as readable terminal text."""
    from rebar_coverage.path_generator import generate_serpentine_path
    from rebar_coverage.print_path import format_motion_steps

    steps = generate_serpentine_path(
        width_m=0.90,
        length_m=0.60,
        rebar_pitch_m=0.15,
        lateral_step_rebars=3,
        longitudinal_speed_m_s=0.15,
        lateral_speed_m_s=0.10,
        start_longitudinal_direction="+Y",
    )

    output = format_motion_steps(steps)

    assert output.splitlines() == [
        (
            "STEP 1 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.000, 0.600) m | rebars=0"
        ),
        (
            "STEP 2 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.450, 0.600) m | rebars=3"
        ),
        (
            "STEP 3 | dir=-Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.450, 0.000) m | rebars=0"
        ),
        (
            "STEP 4 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.900, 0.000) m | rebars=3"
        ),
        (
            "STEP 5 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.900, 0.600) m | rebars=0"
        ),
    ]


def test_main_prints_basic_serpentine_path(capsys):
    """Print the fixed small-area serpentine path."""
    from rebar_coverage.print_path import main

    main()

    captured = capsys.readouterr()

    assert captured.out.splitlines() == [
        (
            "STEP 1 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.000, 0.600) m | rebars=0"
        ),
        (
            "STEP 2 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.450, 0.600) m | rebars=3"
        ),
        (
            "STEP 3 | dir=-Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.450, 0.000) m | rebars=0"
        ),
        (
            "STEP 4 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.900, 0.000) m | rebars=3"
        ),
        (
            "STEP 5 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.900, 0.600) m | rebars=0"
        ),
    ]


def test_print_path_module_runs_from_terminal():
    """Run the path printer with python -m."""
    import subprocess
    import sys

    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "rebar_coverage.print_path",
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    assert result.stdout.splitlines() == [
        (
            "STEP 1 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.000, 0.600) m | rebars=0"
        ),
        (
            "STEP 2 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.450, 0.600) m | rebars=3"
        ),
        (
            "STEP 3 | dir=-Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.450, 0.000) m | rebars=0"
        ),
        (
            "STEP 4 | dir=+X | distance=0.450 m | "
            "speed=0.100 m/s | target=(0.900, 0.000) m | rebars=3"
        ),
        (
            "STEP 5 | dir=+Y | distance=0.600 m | "
            "speed=0.150 m/s | target=(0.900, 0.600) m | rebars=0"
        ),
    ]
