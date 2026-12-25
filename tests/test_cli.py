from brakelab.cli import main


def test_compare_writes_figures(tmp_path, capsys):
    main(["compare", "--speed", "60", "--out", str(tmp_path)])
    names = {p.name for p in tmp_path.iterdir()}
    assert {"tyre_curves.png", "stopping_distance.png", "stop_dry.png"} <= names
    assert "| dry asphalt |" in capsys.readouterr().out


def test_balance_and_thermal_commands(tmp_path):
    main(["balance", "--out", str(tmp_path)])
    main(["thermal", "--laps", "1", "--out", str(tmp_path)])
    names = {p.name for p in tmp_path.iterdir()}
    assert {"balance_sweep.png", "axle_loads.png", "race_brake_temps.png"} <= names
    assert "road_brake_fade.png" in names


def test_corner_command(tmp_path):
    main(["corner", "--out", str(tmp_path)])
    names = {p.name for p in tmp_path.iterdir()}
    assert {"swerve_paths.png", "trail_brake_map.png", "balance_migration.png"} <= names


def test_drivetrain_command(tmp_path):
    main(["drivetrain", "--out", str(tmp_path)])
    names = {p.name for p in tmp_path.iterdir()}
    assert {"race_acceleration.png", "shift_shock.png", "shift_strategy.png"} <= names
    assert "split_grip_launch.png" in names


def test_lap_command(tmp_path):
    main(["lap", "--out", str(tmp_path)])
    main(["bathurst", "--out", str(tmp_path)])
    main(["bbw", "--out", str(tmp_path)])
    for name in ("bbw_zone.png", "bbw_transient.png", "rear_disc.png"):
        assert (tmp_path / name).exists()
    assert (tmp_path / "bathurst.png").exists()
    names = {p.name for p in tmp_path.iterdir()}
    assert {"lap_overview.png", "braking_zone.png", "gearing.png"} <= names


def test_health_command(tmp_path):
    main(["health", "--out", str(tmp_path)])
    for name in (
        "health_detection.png",
        "health_classifier.png",
        "health_run_to_failure.png",
        "health_signatures.png",
    ):
        assert (tmp_path / name).exists()


def test_hil_command(tmp_path):
    main(["hil", "--out", str(tmp_path)])
    assert (tmp_path / "hil_back_to_back.png").exists()
    assert (tmp_path / "hil_faults.png").exists()


def test_gearbox_command(tmp_path):
    main(["gearbox", "--out", str(tmp_path)])
    assert (tmp_path / "gearbox_layout.png").exists()
    assert (tmp_path / "gearbox_profiles.dxf").exists()
