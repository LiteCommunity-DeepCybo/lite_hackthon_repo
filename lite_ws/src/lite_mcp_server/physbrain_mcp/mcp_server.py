"""MCP 应用工厂：只注册两个工具，实现全在 ``tools``。

工具面刻意保持窄：一个**问"这服务能干什么"**，一个**指出对象在哪**。
docstring 就是模型能看到的描述，英文 ASCII，三段式 Purpose / Limitations / Use when；
``tests/test_descriptions.py`` 用 AST 守这条约定。
"""

from __future__ import annotations

from typing import Any

from . import tools
from .ollama_client import ModelClient


def build_server(client: ModelClient):
    """Build the MCP app bound to ``client`` (transport is started by the caller)."""
    from .mcp_compat import build_app

    app = build_app("physbrain")

    @app.tool()
    def pb_capabilities() -> Any:
        """Report what this service does, which model serves it, and what it does not offer.

        Purpose:
            Scope discovery before calling anything else: the single capability provided
            (locating one named object in an image), the model behind it and whether it is
            reachable, the concurrency ceiling, and where images may be read from.

        Limitations:
            "reachable" is one cheap probe, not a load test. The model name and limits are
            fixed at startup from the config file and change only on restart. Everything
            listed under not_offered is a deliberate scope decision, not a temporary error.

        Use when:
            First call of a session; and again after any rejection, to see the real scope
            instead of guessing what else might be available.
        """
        return tools.capabilities(client)

    @app.tool()
    def pb_locate(
        target: str,
        image_base64: str = "",
        image_path: str = "",
    ) -> Any:
        """Point at ONE named object in an image; return its coordinate and an annotated image.

        Purpose:
            Grounding: turn one object description ("the red headphones") into a single
            point on the image. Both normalised (0-1000) and pixel coordinates are returned
            so the caller never has to guess or convert, and the annotated image shows where
            the model actually looked - check it before acting.

        Arguments:
            target: one concrete object, ideally with a distinguishing attribute such as
                colour or material ("the black mug" rather than "the thing").
            image_base64: the image as raw base64 or a data:image/...;base64, URI.
            image_path: alternatively a path inside the configured image_allow_dir; this is
                how frames saved by lite_mcp_server's get_camera_image reach this service.

        Limitations:
            - One object per call. Call again for a second object; do not expect a list.
            - A vague target gives a vague point; name something visible and specific.
            - Returns a point, not an extent: it does not give size, orientation or a mask.
            - When the answer carries no parseable numbers the call fails with the raw text
              so the caller can rephrase rather than silently act on a wrong point.
            - A single GPU serves this; a busy server returns ok=false with retry_after_s.
            - Absence reporting is best effort: the model usually answers "not found" for an
              object that is not there, but it can also return a confident-looking point, so
              check the annotated image before you move.

        Use when:
            Before moving to a pixel target, before checking whether an object is actually
            where you assume, or whenever "where is X" needs a number rather than prose.
        """
        return tools.locate(
            client,
            target=target,
            image_base64=image_base64,
            image_path=image_path,
        )


    # ------------------------------------------------------------------
    # 预研能力（默认不注册）：描述 / 多目标框选 / 步骤规划
    # ------------------------------------------------------------------
    if client.cfg.prestudy:
        from . import tools_extra

        @app.tool()
        def pb_describe(
            image_base64: str = "",
            image_path: str = "",
            question: str = "",
            tier: str | None = None,
        ) -> Any:
            """PRESTUDY: answer a free-form question about an image.

            Purpose:
                Scene understanding and visual Q&A: objects, colours, rough positions.

            Limitations:
                - Registered only when prestudy is enabled; not part of the shipped surface.
                - Answers on the small model drift: hallucinations on absent objects and
                  wrong counts are common. Treat output as a hint, never as ground truth.
                - Not verifiable by the caller the way a coordinate plus annotated image is.

            Use when:
                Exploring what the model knows about a scene, or in offline analysis -
                not for decisions that move hardware.
            """
            return tools_extra.describe(
                client, image_base64=image_base64, image_path=image_path,
                question=question, tier=tier,
            )

        @app.tool()
        def pb_boxes(
            targets: str,
            image_base64: str = "",
            image_path: str = "",
            tier: str | None = None,
        ) -> Any:
            """PRESTUDY: draw bounding boxes for up to three named objects.

            Purpose:
                Locate objects with extent instead of a single point.

            Limitations:
                - Registered only when prestudy is enabled.
                - One model call per target; on a single GPU three targets cost three times.
                - Boxes are axis-aligned rectangles around the described object, not masks;
                  extent accuracy is measurably worse than point accuracy (see docs).
                - Partial results come back with ok=false; check boxes and failures both.

            Use when:
                You need an area rather than a point, and can tolerate approximate extent.
            """
            return tools_extra.boxes(
                client, targets=targets, image_base64=image_base64,
                image_path=image_path, tier=tier,
            )

        @app.tool()
        def pb_plan(
            instruction: str,
            image_base64: str = "",
            image_path: str = "",
            tier: str | None = None,
        ) -> Any:
            """PRESTUDY: ask for a short step-by-step plan for an embodied instruction.

            Purpose:
                Turn a goal into ordered steps grounded in the image.

            Limitations:
                - Registered only when prestudy is enabled.
                - Steps are prose only: no joint targets, no trajectories, no action chunks.
                - Contradictory sequences appear in practice (open then immediately close the
                  same object); run the plan through your own consistency check.
                - Uses the large tier by default, so the first call is slower.

            Use when:
                You want a draft plan to critique or to seed your own planner - not to execute
                blindly.
            """
            return tools_extra.plan(
                client, instruction=instruction, image_base64=image_base64,
                image_path=image_path, tier=tier,
            )

    return app
