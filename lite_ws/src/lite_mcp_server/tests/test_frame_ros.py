"""传输层提示文案：缺包 vs 包太旧要分清（不需要 ROS）。

Tom 在 PR #33 评论里就踩到过：包装着、只是版本旧，报错却说 "not found"，
照着改会去装一个已经装了的包。
"""

from __future__ import annotations

from service_as_policy.frame_ros import (
    MISSING_INTERFACES_HINT,
    STALE_INTERFACES_HINT,
    import_hint,
)


def test_missing_package_says_not_installed() -> None:
    exc = ModuleNotFoundError("No module named 'lite_vision_interfaces'")
    exc.name = "lite_vision_interfaces"
    assert import_hint(exc) == MISSING_INTERFACES_HINT
    assert "not installed" in import_hint(exc)


def test_installed_but_old_package_says_stale() -> None:
    """真机遇到的形态：``cannot import name 'CaptureFrame'``。"""
    exc = ImportError("cannot import name 'CaptureFrame' from 'lite_vision_interfaces.srv'")
    exc.name = "lite_vision_interfaces.srv"
    hint = import_hint(exc)
    assert hint == STALE_INTERFACES_HINT
    assert "too old" in hint and "rebuild" in hint


def test_package_without_built_srv_is_stale_not_missing() -> None:
    """装了包但 srv 没编译（name 指向子模块）→ 也是"该更新/重编"，不是"没装"。"""
    exc = ModuleNotFoundError("No module named 'lite_vision_interfaces.srv'")
    exc.name = "lite_vision_interfaces.srv"
    assert import_hint(exc) == STALE_INTERFACES_HINT


def test_name_less_module_error_defaults_to_missing() -> None:
    exc = ModuleNotFoundError("No module named 'lite_vision_interfaces'")
    assert import_hint(exc) == MISSING_INTERFACES_HINT


def test_hints_suggest_an_action() -> None:
    for hint in (MISSING_INTERFACES_HINT, STALE_INTERFACES_HINT):
        assert "camera_enabled" in hint, "失败时也要告诉用户怎么关掉这条链路"
