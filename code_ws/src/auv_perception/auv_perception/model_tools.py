"""`auv_models`: check and export the YOLO models listed in the registry.

    auv_models check                 # load + warm up every model, pass/fail table (run before a mission)
    auv_models check gate            # only some models
    auv_models export gate           # build vehicle_data/models/gate/model.engine from the entry's `source` weights

`check` exits 1 if any model fails, so it can gate a launch script. `export` must run ON the
Jetson (TensorRT engines are tied to the GPU and TensorRT version).
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import time
from typing import List, Optional

from .model_registry import Registry, load_registry

DEFAULT_REGISTRY = "/workspaces/mavlab/vehicle_data/models/registry.yaml"


def _registry_path(arg: Optional[str]) -> str:
    return arg or os.environ.get("AUV_MODELS_REGISTRY", DEFAULT_REGISTRY)


def _select(registry: Registry, names: List[str]) -> List[str]:
    if not names:
        return sorted(registry.models)
    for name in names:
        registry.get(name)  # KeyError with the registered names
    return names


def cmd_check(registry: Registry, names: List[str], device: str, half: bool) -> int:
    from .yolo import load_detector

    selected = _select(registry, names)
    failed = 0
    for name in selected:
        spec = registry.get(name)
        t0 = time.monotonic()
        try:
            load_detector(spec, device=device, half=half)
            status = "OK"
        except Exception as exc:  # report every model, not just the first failure
            status = f"FAIL: {exc}"
            failed += 1
        print(f"{name:<16} {status}  [{time.monotonic() - t0:.1f}s]  {spec.file}")
    print(f"\n{len(selected) - failed}/{len(selected)} model(s) OK  (registry {registry.path})")
    return 1 if failed else 0


def cmd_export(registry: Registry, name: str, device: str) -> int:
    spec = registry.get(name)
    if not spec.source:
        print(f"'{name}' has no `source` weights in the registry; nothing to export", file=sys.stderr)
        return 2
    source = spec.source if os.path.isabs(spec.source) else os.path.join(registry.models_dir, spec.source)
    if not os.path.isfile(source):
        print(f"source weights not found: {source}", file=sys.stderr)
        return 2
    os.environ.setdefault("YOLO_AUTOINSTALL", "false")
    os.environ.setdefault("YOLO_OFFLINE", "1")
    from ultralytics import YOLO

    # ultralytics writes <source stem>.engine next to the weights; move it to the registry path.
    exported = YOLO(source, task="detect").export(
        format="engine", imgsz=spec.imgsz, quantize=16, device=device
    )
    os.makedirs(os.path.dirname(spec.file), exist_ok=True)
    shutil.move(str(exported), spec.file)
    print(f"exported {name}: {spec.file} (check with: auv_models check {name})")
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="auv_models", description=__doc__.split("\n")[0])
    parser.add_argument(
        "--registry", help=f"registry file (default $AUV_MODELS_REGISTRY or {DEFAULT_REGISTRY})"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_check = sub.add_parser("check", help="load and warm up models, report pass/fail")
    p_check.add_argument("names", nargs="*")
    p_check.add_argument("--device", default="0", help="CUDA index or cpu (default 0)")
    p_check.add_argument("--no-half", action="store_true", help="disable FP16 (cpu always is)")

    p_export = sub.add_parser("export", help="build the TensorRT engine from a model's source weights")
    p_export.add_argument("name")
    p_export.add_argument("--device", default="0")

    args = parser.parse_args(argv)
    try:
        registry = load_registry(_registry_path(args.registry))
        if args.command == "check":
            return cmd_check(registry, args.names, args.device, half=not args.no_half)
        return cmd_export(registry, args.name, args.device)
    except (FileNotFoundError, ValueError, KeyError) as exc:
        print(f"auv_models: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
