"""The WG instantiation of the shared part-local launch catalogue."""
from . import model as m
from ._route_part_fan import PartChoice, choices as part_choices, transformed


def choices(inputs: m.Inputs) -> tuple[PartChoice, ...]:
    return part_choices(inputs,'wg')
