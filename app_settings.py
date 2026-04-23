import copy
import json
from pathlib import Path


SETTINGS_PATH = Path(__file__).with_name("settings.json")


DEFAULT_SETTINGS = {
    "camera": {
        "index": 0,
        "rotate_180": True,
    },
    "belt": {
        "speed_mm_s": 21.0,
        "motor_steps_s": 5000,
        "speed_start_ratio": 0.25,
        "speed_finish_ratio": 0.85,
    },
    "vision": {
        "pixel_corners": [[387, 409], [126, 403], [140, 112], [391, 111]],
        "physical_corners_mm": [[0.0, 0.0], [130.0, 0.0], [130.0, 130.0], [0.0, 130.0]],
        "exit_threshold_ratio": 0.85,
        "missing_tolerance_frames": 2,
        "model_path": "model/best.pt",
    },
    "robot": {
        "serial_port": "COM3",
        "baud": 115200,
        "offset_to_robot_mm": 160.0,
        "max_y_reach_mm": 100.0,
        "safe_z_mm": -10.0,
        "pick_z_mm": -100.0,
        "lead_time_s": 0.4,
        "motor_speed": 5000,
    },
}


def _merge_defaults(data, defaults):
    merged = copy.deepcopy(defaults)
    for key, value in data.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _merge_defaults(value, merged[key])
        else:
            merged[key] = value
    return merged


def load_settings():
    if SETTINGS_PATH.exists():
        with SETTINGS_PATH.open("r", encoding="utf-8") as f:
            loaded = json.load(f)
        return _merge_defaults(loaded, DEFAULT_SETTINGS)
    settings = copy.deepcopy(DEFAULT_SETTINGS)
    save_settings(settings)
    return settings


def save_settings(settings):
    with SETTINGS_PATH.open("w", encoding="utf-8") as f:
        json.dump(settings, f, indent=2)


def get_default_pixel_corners():
    return copy.deepcopy(DEFAULT_SETTINGS["vision"]["pixel_corners"])


def get_box_size_mm(settings):
    corners = settings["vision"]["physical_corners_mm"]
    width = float(corners[1][0]) - float(corners[0][0])
    height = float(corners[2][1]) - float(corners[1][1])
    return {"width": abs(width), "height": abs(height)}
