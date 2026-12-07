#!/usr/bin/env python3
"""从模板生成一份契约测试文件骨架。

    python3 testkit/scripts/new_conformance_test.py --kind policy --name act --out tests/
    python3 testkit/scripts/new_conformance_test.py --kind source --name teleop_leader

生成的文件名：``<out>/test_<kind>_<name>.py``；模板里的 ``Dummy`` / ``dummy``
会替换成由 ``--name`` 推出的类名（``MyArm``）与蛇形名（``my_arm``）。
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

TEMPLATES = {
    "policy": "policy_template.py",
    "source": "source_template.py",
    "sink": "sink_template.py",
    "pipeline": "pipeline_template.py",
    "deployment": "deployment_template.py",
    "registry": "registry_coverage_template.py",
}

HEADER = '''"""契约测试：{kind} / {name}

由 testkit/scripts/new_conformance_test.py 从模板生成。
TODO：
  1. 把 MyImpl* 类替换/接到你们的真实实现；
  2. 按需补"实现特有"断言，删掉不适用的；
  3. 本地 `pytest -m contract` 绿之后提交。
"""

'''


def pascal(name: str) -> str:
    parts = [p for p in re.split(r"[^0-9a-zA-Z]+", name) if p]
    if not parts:
        raise ValueError(f"无法从 {name!r} 推出类名")
    return "".join(p[:1].upper() + p[1:] for p in parts)


def snake(name: str) -> str:
    candidate = pascal(name)
    return re.sub(r"(?<!^)(?=[A-Z])", "_", candidate).lower()


def render(kind: str, name: str) -> str:
    if kind not in TEMPLATES:
        raise ValueError(f"未知 kind={kind!r}，可选：{sorted(TEMPLATES)}")
    path = Path(__file__).resolve().parents[1] / "templates" / TEMPLATES[kind]
    text = path.read_text(encoding="utf-8")
    cls, short = pascal(name), snake(name)
    text = text.replace("Dummy", cls).replace("dummy", short)
    body = text.split('"""', 2)[-1]  # 丢掉模板自带的说明性 docstring
    return HEADER.format(kind=kind, name=short) + body.lstrip("\n")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", required=True, choices=sorted(TEMPLATES))
    parser.add_argument("--name", required=True, help="实现名（如 act / teleop_leader / lite_sink）")
    parser.add_argument("--out", default="tests", help="输出目录（默认 tests/）")
    parser.add_argument("--force", action="store_true", help="覆盖已存在的文件")
    args = parser.parse_args(argv)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    target = out / f"test_{args.kind}_{snake(args.name)}.py"
    if target.exists() and not args.force:
        print(f"已存在，未覆盖：{target}（用 --force 覆盖）", file=sys.stderr)
        return 1
    target.write_text(render(args.kind, args.name), encoding="utf-8")
    print(f"已生成 {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
