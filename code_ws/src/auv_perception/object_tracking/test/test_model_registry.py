"""Model registry, multi-model bank and mission-side helpers (pure Python, no ROS, no torch)."""

import os

import pytest
import yaml

from auv_perception.model_registry import load_registry, parse_registry
from auv_perception.yolo import ModelBank, boxes_to_detections

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "vehicle_data", "models", "registry.example.yaml")


def _write(tmp_path, data):
    path = tmp_path / "registry.yaml"
    path.write_text(yaml.safe_dump(data))
    return str(path)


def _entry(**over):
    base = {"file": "gate/model.engine", "classes": {"gate": 1}}
    base.update(over)
    return base


def test_example_registry_parses_and_resolves_paths():
    reg = load_registry(os.path.abspath(EXAMPLE))
    assert sorted(reg.models) == ["buoy", "gate"]
    gate = reg.get("gate")
    assert gate.file == os.path.join(reg.models_dir, "gate", "model.engine")
    assert gate.class_id("gate") == 1 and reg.get("buoy").class_id("buoy") == 2
    assert gate.imgsz == 640 and gate.conf_threshold == 0.35


def test_class_lookup_errors_name_the_alternatives(tmp_path):
    reg = load_registry(_write(tmp_path, {"models": {"gate": _entry()}}))
    with pytest.raises(KeyError, match="has no class 'buoy'"):
        reg.get("gate").class_id("buoy")
    with pytest.raises(KeyError, match="registered: \\['gate'\\]"):
        reg.get("nope")


def test_absolute_file_path_is_kept(tmp_path):
    reg = parse_registry(
        {"models": {"gate": _entry(file="/opt/weights/g.engine")}}, path=str(tmp_path / "r.yaml")
    )
    assert reg.get("gate").file == "/opt/weights/g.engine"


def test_all_problems_are_reported_at_once(tmp_path):
    bad = {
        "models": {
            "Bad Name": _entry(),
            "gate": {"classes": {"gate": 1, "buoy": 1}, "conf_threshold": 1.5, "colour": "red"},
            "buoy": {"file": "b.engine", "classes": {"buoy": -1}, "imgsz": 0},
        }
    }
    with pytest.raises(ValueError) as err:
        parse_registry(bad, path=str(tmp_path / "r.yaml"))
    msg = str(err.value)
    for fragment in [
        "name must match",
        "unknown keys ['colour']",
        "gate.file: required",
        "class_ids must be unique",
        "conf_threshold",
        "buoy.classes.buoy: class_id must be an integer >= 0",
        "buoy.imgsz",
    ]:
        assert fragment in msg, fragment


def test_class_id_must_be_int_not_bool_or_string(tmp_path):
    with pytest.raises(ValueError, match="class_id must be an integer"):
        parse_registry({"models": {"gate": _entry(classes={"gate": True})}}, path=str(tmp_path / "r.yaml"))
    with pytest.raises(ValueError, match="class_id must be an integer"):
        parse_registry({"models": {"gate": _entry(classes={"gate": "1"})}}, path=str(tmp_path / "r.yaml"))


def test_missing_and_empty_registries_fail_clearly(tmp_path):
    with pytest.raises(FileNotFoundError, match="copy vehicle_data/models/registry.example.yaml"):
        load_registry(str(tmp_path / "absent.yaml"))
    with pytest.raises(ValueError, match="no models registered"):
        parse_registry({"models": {}}, path=str(tmp_path / "r.yaml"))
    with pytest.raises(ValueError, match="top level must have a 'models' mapping"):
        parse_registry([1, 2], path=str(tmp_path / "r.yaml"))


class _Stub:
    def __init__(self, spec):
        self.names = {0: next(iter(spec.classes))}


def _bank(tmp_path, failing=()):
    reg = parse_registry(
        {"models": {"gate": _entry(), "buoy": {"file": "buoy.engine", "classes": {"buoy": 2}}}},
        path=str(tmp_path / "r.yaml"),
    )

    def factory(spec):
        if spec.name in failing:
            raise FileNotFoundError(f"no file {spec.file}")
        return _Stub(spec)

    bank = ModelBank(reg, factory)
    bank.load_all()
    return bank


def test_bank_loads_all_and_runs_exactly_one(tmp_path):
    bank = _bank(tmp_path)
    assert bank.loaded == ["buoy", "gate"] and bank.active == "" and bank.current() is None
    bank.activate("gate")
    spec, det = bank.current()
    assert spec.name == "gate" and det.names == {0: "gate"}
    bank.activate("buoy")
    assert bank.current()[0].name == "buoy"  # switching is just a new active name
    bank.activate("")
    assert bank.active == "" and bank.current() is None


def test_bank_refuses_unknown_and_failed_models_and_keeps_previous(tmp_path):
    bank = _bank(tmp_path, failing=("buoy",))
    assert "buoy" in bank.errors and bank.loaded == ["gate"]
    bank.activate("gate")
    with pytest.raises(RuntimeError, match="buoy' failed to load"):
        bank.activate("buoy")
    with pytest.raises(KeyError, match="not loaded"):
        bank.activate("tower")
    assert bank.active == "gate"  # a rejected switch never changes the running model


def test_boxes_use_the_active_models_class_map():
    names = {0: "gate", 1: "bus"}
    xyxy = [[10, 10, 50, 50], [60, 60, 90, 90]]
    dets = boxes_to_detections(xyxy, [0.9, 0.9], [0, 1], names, {"gate": 1}, 0.0, 640, 480, 0.1)
    assert [d.class_id for d in dets] == [1]  # 'bus' is not in this model's map, so dropped
