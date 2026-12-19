from brakelab.cli import main


def test_compare_writes_figures(tmp_path, capsys):
    main(["compare", "--speed", "60", "--out", str(tmp_path)])
    names = {p.name for p in tmp_path.iterdir()}
    assert {"tyre_curves.png", "stopping_distance.png", "stop_dry.png"} <= names
    assert "| dry asphalt |" in capsys.readouterr().out
