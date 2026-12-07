#!/usr/bin/python3
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

_spec = spec_from_file_location("_lite_move_circle_square", Path(__file__).with_name("_lite_move_circle_square.so"))
_module = module_from_spec(_spec)
_spec.loader.exec_module(_module)
main = _module.main

if __name__ == "__main__":
    raise SystemExit(main())
