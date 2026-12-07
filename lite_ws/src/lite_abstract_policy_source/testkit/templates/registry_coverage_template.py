"""注册表覆盖元测试模板：**每个实现都必须有一份契约测试**。

没有这条，团队里迟早会出现"注册了但没人测"的实现。把它放进你们的测试目录，
在 ``IMPLEMENTATIONS`` 里每加一个实现就加一行。
"""

from __future__ import annotations

from pathlib import Path

import pytest

from dcpolicy.policy import available_policies

pytestmark = pytest.mark.contract

# TODO: 名字 → 契约测试文件（路径相对仓库根目录，CI 在仓库根跑 pytest）
IMPLEMENTATIONS: dict[str, str] = {
    "loopback": "testkit/templates/policy_template.py",
}


def test_every_registered_policy_has_a_contract_test() -> None:
    missing = [name for name in available_policies() if name not in IMPLEMENTATIONS]
    assert not missing, (
        "以下策略已注册但没有契约测试，先在 IMPLEMENTATIONS 里登记：\n"
        + "\n".join(f"  - {name}" for name in missing)
    )


def test_declared_contract_files_exist() -> None:
    missing = [path for path in IMPLEMENTATIONS.values() if not Path(path).is_file()]
    assert not missing, f"登记的契约测试文件不存在：{missing}"


def test_registry_targets_are_importable() -> None:
    """名字必须真的能解析到类，避免拼写错误让覆盖检查形同虚设。"""
    from dcpolicy.policy import get_policy_class

    for name in IMPLEMENTATIONS:
        assert get_policy_class(name) is not None
