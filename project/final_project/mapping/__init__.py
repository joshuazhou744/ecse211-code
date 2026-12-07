"""Street-mapping subsystem for the ECSE 211 snow-removal robot."""

from __future__ import annotations

from final_project.mapping.backend import MappingBackend, SenseReading
from final_project.mapping.explorer import StreetExplorer
from final_project.mapping.grid import (
    BOUNDS,
    MAX_X,
    MAX_Y,
    MIN_X,
    MIN_Y,
    SIDES,
    Exit,
    Pose,
    StreetGrid,
    Tile,
    Wall,
)
from final_project.mapping.results import (
    RESULT_PATH,
    clear_result,
    load_result,
    save_result,
)
from final_project.mapping.sensing import SensorCalibration, interpret_sensors
from final_project.mapping.simulation import (
    SCENARIO_NAMES,
    SimulatedBackend,
    SimulatedScenario,
    get_scenario,
)

__all__ = [
    "BOUNDS",
    "MAX_X",
    "MAX_Y",
    "MIN_X",
    "MIN_Y",
    "RESULT_PATH",
    "SCENARIO_NAMES",
    "SIDES",
    "Exit",
    "MappingBackend",
    "Pose",
    "SenseReading",
    "SensorCalibration",
    "SimulatedBackend",
    "SimulatedScenario",
    "StreetExplorer",
    "StreetGrid",
    "Tile",
    "Wall",
    "clear_result",
    "get_scenario",
    "interpret_sensors",
    "load_result",
    "save_result",
]
