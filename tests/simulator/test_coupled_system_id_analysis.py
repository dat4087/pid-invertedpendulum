"""Unit tests for coupled experiment ADC evidence-quality decisions."""

from pidpendulum.coupled_system_id_analysis import (
    circular_count_delta,
    has_adc_artifact,
)


def test_circular_delta_treats_clean_12_bit_wrap_as_continuous():
    """Crossing 4095 to zero is a small step, not a full-turn excursion."""
    assert circular_count_delta(2, 4093) == 5
    assert circular_count_delta(4093, 2) == -5


def test_dead_zone_random_jump_is_flagged_without_repair():
    """Reject arbitrary gap samples while retaining ordinary ADC noise."""
    assert not has_adc_artifact([3940, 3943, 3941, 3947])
    assert not has_adc_artifact([4088, 4094, 2, 8])
    assert has_adc_artifact([4079, 3596, 3471, 0])
