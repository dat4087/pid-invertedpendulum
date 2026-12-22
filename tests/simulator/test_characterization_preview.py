"""Simulation-only candidate motor-characterization preview tests."""

import pathlib

from pidpendulum.characterization_preview import preview_characterization_recipe


def test_first_connected_candidate_is_bounded_and_not_authorized(tmp_path):
    """Protect the reviewed low-energy waveform and explicit safety boundary."""
    repository = pathlib.Path(__file__).parents[2]
    preview = preview_characterization_recipe(
        repository / "config/motor_characterization/m1_first_connected_candidate.yaml",
        repository / "config/plant/initial_estimate.yaml",
        tmp_path / "preview",
    )
    assert preview["drive_sample_count"] == 10
    assert preview["modeled_peak_abs_current_a"] < 0.1
    assert preview["modeled_peak_abs_arm_velocity_rad_s"] < 1.0
    assert not preview["hardware_authorized"]
    assert (tmp_path / "preview/bundle/manifest.json").is_file()
    assert (tmp_path / "preview/report/event.png").is_file()
