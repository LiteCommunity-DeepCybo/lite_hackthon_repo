"""Guard: the usage doc stays in sync with what is actually registered.

文档漂移是最容易积累的技术债：加了工具却忘了写文档，调用方（agent）就只能猜。
这里用 AST 取注册的函数名，逐个断言在 ``docs/mcp_usage.md`` 里出现过。
"""

from __future__ import annotations

import ast
import pathlib
import re

DOC = pathlib.Path("docs/mcp_usage.md")
GUIDE = pathlib.Path("docs/hackathon_guide.md")
GUIDE_EN = pathlib.Path("docs/hackathon_guide.en.md")
GUIDE = pathlib.Path("docs/hackathon_guide.md")
GUIDE_EN = pathlib.Path("docs/hackathon_guide.en.md")
README = pathlib.Path("README.md")
SERVER = pathlib.Path("service_as_policy/mcp_server.py")


def _registered_tools() -> set[str]:
    """build_server 与 _register_policy_tools 里用 @app.tool() 注册的函数。"""
    tree = ast.parse(SERVER.read_text())
    names: set[str] = set()
    for node in tree.body:
        if not isinstance(node, ast.FunctionDef):
            continue
        for inner in node.body:
            if not isinstance(inner, ast.FunctionDef):
                continue
            decorated = any(
                isinstance(d, ast.Call) and getattr(d.func, "attr", "") == "tool"
                for d in inner.decorator_list
            )
            if decorated:
                names.add(inner.name)
    return names


def test_usage_doc_exists_and_covers_every_registered_tool() -> None:
    assert DOC.is_file(), "docs/mcp_usage.md 缺失"
    text = DOC.read_text()
    tools = _registered_tools()
    assert len(tools) >= 19, f"注册工具数异常：{sorted(tools)}"
    missing = sorted(name for name in tools if f"`{name}`" not in text)
    assert not missing, f"docs/mcp_usage.md 未覆盖这些已注册工具：{missing}"


def test_usage_doc_documents_connection_and_confirm_semantics() -> None:
    text = DOC.read_text()
    assert "/mcp" in text, "缺少 Streamable HTTP 端点说明"
    assert "Authorization" in text, "缺少 Bearer 鉴权说明"
    for name in ("arm", "launch_policy", "set_active_policy"):
        block = text.split(f"`{name}", 1)[-1][:400]
        assert "confirm" in block or "confirm" in text, f"{name} 的 confirm 语义未说明"


def test_readme_points_at_the_usage_doc() -> None:
    readme = README.read_text()
    assert "docs/mcp_usage.md" in readme, "README 必须指到使用文档"


def test_usage_doc_has_no_tabs_or_crlf() -> None:
    raw = DOC.read_bytes()
    assert b"\r\n" not in raw, "统一 LF"
    assert b"\t" not in raw, "不要用制表符（Markdown 表格/代码块会对不齐）"


def test_usage_doc_documents_the_camera_tool() -> None:
    text = DOC.read_text()
    assert "get_camera_image" in text
    for key in ("max_width", "quality", "wait_s", "rotate_deg", "save_path"):
        assert f"`{key}`" in text, f"相机工具参数 {key} 未写入文档"
    assert "age_s" in text, "相机工具必须说明 age_s 语义"


def test_hackathon_guide_covers_every_registered_tool() -> None:
    """入门指南的工具总表必须与实现同步：漏一个，参赛者就不知道它存在。"""
    assert GUIDE.is_file(), "docs/hackathon_guide.md 缺失"
    text = GUIDE.read_text()
    missing = sorted(name for name in _registered_tools() if f"`{name}`" not in text)
    assert not missing, f"hackathon_guide.md 未覆盖这些工具：{missing}"
    assert "mcp_usage.md" in text, "入门指南必须链到参考手册"
    # 给非专业读者的文档必须讲清三件最容易误解的事
    for keyword in ("arm(confirm=true)", "16 维", "四元数", "world_root"):
        assert keyword in text, f"入门指南缺少关键说明：{keyword}"


def test_hackathon_guide_has_no_tabs_or_crlf() -> None:
    raw = GUIDE.read_bytes()
    assert b"\r\n" not in raw
    assert b"\t" not in raw


def test_hackathon_guide_teaches_mcp_before_touching_prime_lite() -> None:
    """§0 必须是"纯教学"：先讲 MCP 与 Agent 的通识，再落到 Prime Lite。

    约束两条：
    1. §0 排在架构速览之前；
    2. §0 里第一次出现 "Prime Lite" 之前，必须已经把 tools/resources/prompts 与 client/server 讲完。
    """
    text = GUIDE.read_text()
    start = text.index("## 0.")
    arch = text.index("## 1. Prime Lite 是什么")
    assert start < arch, "§0 必须排在架构速览之前"

    section = text[start:arch]
    for concept in ("tools", "resources", "prompts", "Client", "Server", "JSON-RPC"):
        assert concept.lower() in section.lower(), f"§0 缺少关键概念：{concept}"

    # 0.10 是"落到 Prime Lite 上"的过渡小节；它之前都必须是纯通识
    bridge = section.index("### 0.10")
    intro = section[:bridge]
    assert "Prime Lite" in section[bridge:], "§0 结尾应当把话题引到 Prime Lite"
    for concept in ("tools", "resources", "prompts", "Client", "Server"):
        assert concept.lower() in intro.lower(), (
            f"§0 里 \"{concept}\" 只出现在提到 Prime Lite 之后，教学部分不完整"
        )
    assert "motion_server" not in intro, "§0 前半段不应引入 Lite 专有名词"


def test_hackathon_guide_covers_every_registered_tool() -> None:
    """入门指南的工具总表必须与实现同步：漏一个，参赛者就不知道它存在。"""
    assert GUIDE.is_file(), "docs/hackathon_guide.md 缺失"
    text = GUIDE.read_text()
    missing = sorted(name for name in _registered_tools() if f"`{name}`" not in text)
    assert not missing, f"hackathon_guide.md 未覆盖这些工具：{missing}"
    assert "mcp_usage.md" in text, "入门指南必须链到参考手册"
    for keyword in ("arm(confirm=true)", "16 维", "四元数", "world_root"):
        assert keyword in text, f"入门指南缺少关键说明：{keyword}"


def test_hackathon_guide_teaches_mcp_before_touching_prime_lite() -> None:
    """§0 必须是"纯教学"：先讲 MCP 与 Agent 的通识，最后才落到这台机器人。

    约束：
    1. §0 排在架构速览之前；
    2. 过渡小节（说说这台机器人）之前，通识概念必须讲全，且不出现 Lite 专有名词。
    """
    text = GUIDE.read_text()
    start = text.index("## 0. MCP 与 Agent")
    arch = text.index("## 1. 系统结构")
    assert start < arch, "§0 必须排在架构速览之前"

    section = text[start:arch]
    bridge = section.index("### 0.9")
    intro = section[:bridge]
    for concept in ("tools", "resources", "prompts", "客户端", "服务端", "JSON-RPC"):
        assert concept.lower() in intro.lower(), f"§0 教学部分缺少概念：{concept}"
    assert "motion_server" not in intro, "过渡之前不应出现 Lite 专有名词"
    assert "Prime Lite" in section[bridge:], "§0 结尾应把话题引到这台机器人"


def test_hackathon_guide_has_no_tabs_or_crlf() -> None:
    raw = GUIDE.read_bytes()
    assert b"\r\n" not in raw
    assert b"\t" not in raw


def test_hackathon_guide_describes_lerobot_correctly() -> None:
    """LeRobot 是开源工具链与数据格式标准，不是某个策略模型。

    这是外部读者最容易误解、也最容易写错的一处事实，专门守一道。
    """
    text = GUIDE.read_text()
    assert "LeRobot（多种模型）" not in text, "LeRobot 不能写成策略模型的一种"

    # 只看正文（跳过 ASCII 架构图这类代码块），图下有一段专门说明它的定位
    in_fence = False
    for line in text.splitlines():
        if line.startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence or "LeRobot" not in line:
            continue
        assert ("格式" in line) or ("工具链" in line), (
            f"LeRobot 出现处没有说明它是工具链/格式：{line!r}"
        )
    # 策略模型应当按模型列举，DP 与 ACT 要出现（用户指定的口径）
    assert "Diffusion Policy" in text
    assert "ACT" in text


def test_english_guide_mirrors_the_chinese_one() -> None:
    """中英文版必须同构：章节数量、工具名、关键约束都不能少。"""
    assert GUIDE_EN.is_file(), "docs/hackathon_guide.en.md 缺失"
    zh = GUIDE.read_text()
    en = GUIDE_EN.read_text()

    assert len(re.findall(r"^## ", zh, re.M)) == len(re.findall(r"^## ", en, re.M)), "中英文章节数不一致"
    missing = sorted(name for name in _registered_tools() if f"`{name}`" not in en)
    assert not missing, f"英文版未覆盖这些工具：{missing}"
    for keyword in ("arm(confirm=true)", "16", "quaternion", "world_root", "mcp_usage.md"):
        assert keyword.lower() in en.lower(), f"英文版缺少关键说明：{keyword}"
    assert "ROS_DOMAIN_ID" in en, "英文版必须保留多机隔离的说明"
    assert "LeRobot" in en and "toolchain" in en, "英文版同样要说明 LeRobot 是工具链而非策略模型"


def test_guides_do_not_claim_the_wrong_host_computer() -> None:
    """MCP server 跑在个人 PC 上，不是地瓜 RDK X5。

    这一条是外部纠正过的事实性错误，写成守卫避免回退。
    """
    for path in (GUIDE, GUIDE_EN):
        text = path.read_text()
        for banned in ("X5", "RDK", "地瓜"):
            assert banned not in text, f"{path.name} 仍出现 {banned!r}；应为个人 PC / personal PC"
    assert ("个人 PC" in GUIDE.read_text())
    assert ("personal PC" in GUIDE_EN.read_text())

def test_usage_doc_documents_the_depth_tool() -> None:
    text = DOC.read_text()
    assert "get_depth_image" in text
    for key in ("include_points", "voxel_m", "timeout_s", "inline_preview"):
        assert f"`{key}`" in text, f"深度工具参数 {key} 未写入文档"
    assert "not a RealSense" in text, "必须写清非 RealSense 时的报错行为"
    assert "lite_realsense" in text, "必须指出深度服务的来源（视觉仓库的包）"


# --- 数值/语义漂移守卫（Tom 在 PR #33 评论里指出的烂账）----------------------
# 相机默认口径与等待语义改过两轮（默认 640 → 720p；"超时退缓存" → "超时即失败"），
# 文档只查工具名是拦不住的，所以把关键数值也钉住。
def test_camera_docs_do_not_claim_old_defaults() -> None:
    stale = (
        '"max_width": 640',          # 默认口径已改为 1280
        '"wait_s": 0.5',             # 默认改为 None（跟随 camera_wait_s=2.0）
        "退回缓存",
        "falls back to the cache",
        "缩到 640 宽",
        "downsizes to 640",
    )
    for path in (DOC, GUIDE, GUIDE_EN, README):
        text = path.read_text()
        for pattern in stale:
            assert pattern not in text, f"{path.name} 仍有过期口径：{pattern!r}"


def test_camera_docs_document_the_three_time_fields() -> None:
    """``latency_ms`` / ``age_s`` / ``waited_s`` 口径不同，三个都要写清楚。"""
    text = DOC.read_text()
    for key in ("latency_ms", "age_s", "waited_s"):
        assert f"`{key}`" in text, f"相机返回字段 {key} 未写入文档"
    # 服务端会缓存最新一帧；文档不能再说"没有缓存"
    assert "最新一帧" in text, "必须说明服务端只缓存最新一帧"
