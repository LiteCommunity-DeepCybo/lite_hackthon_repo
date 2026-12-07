"""服务字段与节点实现必须对齐（纯 AST，不需要编译消息包）。

加了字段却忘了在节点里填，是最容易漏的错：这里把 ``.srv`` 的响应字段与
``depth_node.py`` 里所有 ``response.<name> = ...`` 的赋值做交叉检查。
"""

from __future__ import annotations

import ast
import pathlib

SRC = pathlib.Path(__file__).resolve().parents[2]  # …/src
SRV_DIR = SRC / "lite_vision_interfaces" / "srv"
NODE = pathlib.Path(__file__).resolve().parents[1] / "lite_realsense" / "depth_node.py"


def response_fields(srv_path: pathlib.Path) -> set[str]:
    text = srv_path.read_text()
    _, _, response = text.partition("---")
    fields = set()
    for line in response.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) >= 2:
            fields.add(parts[1])
    return fields


def assigned(attr: str, node_source: str) -> set[str]:
    tree = ast.parse(node_source)
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store):
            if isinstance(node.value, ast.Name) and node.value.id == attr:
                out.add(node.attr)
    return out


def test_every_response_field_is_set_at_least_once() -> None:
    node_source = NODE.read_text()
    for srv in ("CaptureDepth.srv", "CapturePoints.srv", "PixelToPoint.srv"):
        attr = "response"
        fields = response_fields(SRV_DIR / srv)
        assert fields, f"{srv} 没解析出响应字段"
        missing = sorted(fields - assigned(attr, node_source))
        assert not missing, f"{srv} 的响应字段这些没在节点里赋值：{missing}"


def test_no_unknown_response_attribute_is_assigned() -> None:
    node_source = NODE.read_text()
    known: set[str] = set()
    for srv in ("CaptureDepth.srv", "CapturePoints.srv", "PixelToPoint.srv"):
        known |= response_fields(SRV_DIR / srv)
    used = assigned("response", node_source)
    unknown = sorted(used - known)
    assert not unknown, f"节点给 response 赋了未定义的字段：{unknown}（两边拼写不一致？）"


def test_request_fields_exist_for_what_the_node_reads() -> None:
    node_source = NODE.read_text()
    used = assigned("request", node_source)
    # 请求字段在 --- 之前
    def request_fields(path: pathlib.Path) -> set[str]:
        text = path.read_text().partition("---")[0]
        return {
            line.split("#", 1)[0].split()[1]
            for line in text.splitlines()
            if line.split("#", 1)[0].strip() and len(line.split("#", 1)[0].split()) >= 2
        }

    known = set()
    for srv in ("CaptureDepth.srv", "CapturePoints.srv", "PixelToPoint.srv"):
        known |= request_fields(SRV_DIR / srv)
    unknown = sorted(used - known)
    assert not unknown, f"节点读了未定义的请求字段：{unknown}"
    _ = response_fields
