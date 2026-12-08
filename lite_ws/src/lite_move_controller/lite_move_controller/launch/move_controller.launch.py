#!/usr/bin/python3
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

_spec = spec_from_file_location("_lite_move_launch", Path(__file__).with_name("_lite_move_launch.so"))
_module = module_from_spec(_spec)
_spec.loader.exec_module(_module)
generate_launch_description = _module.generate_launch_description
