"""Agent-facing depth tool（与其它工具同样的约定：JSON、不抛异常、英文 docstring）。

返回 ``[文本 JSON, 预览图?]``：深度图的原始数值对模型没意义，所以给
"统计 + 彩色化预览图 + 落盘路径"，点云给"点数/包围盒/质心 + PCD 路径"。
"""

from __future__ import annotations

import json
from typing import Any

from .depth import (
    RELIABLE_MIN_M,
    DepthTransport,
    DepthUnavailable,
    depth_payload,
    pixel_point_payload,
    points_payload,
)


def _text(payload: dict[str, Any]) -> str:
    return json.dumps(payload, ensure_ascii=False, default=str)


def _fail(reason: str, **extra: Any) -> list[Any]:
    payload = {"ok": False, "reason": reason}
    payload.update(extra)
    return [_text(payload)]


def _not_realsense(transport: Any) -> list[Any]:
    """头部不是 RealSense：这是配置问题，报错要能直接照着改。"""
    config = getattr(transport, "config", None)
    head = getattr(config, "head_camera", "unknown")
    return _fail(
        f"head camera is '{head}', not a RealSense: depth is only available when the head "
        "camera is an Intel RealSense D435i. Depth image and point cloud come from the "
        "head-mounted depth sensor; USB webcams have no depth channel.",
        head_camera=head,
        hint=(
            "To use depth: mount the D435i as the head camera, launch "
            "`ros2 launch lite_realsense realsense_head.launch.py`, and start this node with "
            "-p head_camera:=realsense. Without that hardware, use get_camera_image instead."
        ),
    )


def get_depth_image(
    transport: Any,
    *,
    include_points: bool = False,
    voxel_m: float = 0.0,
    timeout_s: float = 0.0,
    inline_preview: bool = True,
) -> list[Any]:
    """Grab one depth frame (and optionally one point cloud) from the head RealSense.

    Purpose:
        Answer geometric questions the RGB cameras cannot: how far is that surface, where
        is the object in 3D, is the path in front of the fingers clear. The depth sensor
        is triggered on demand, so nothing streams while the robot is idle.
    Arguments:
        include_points: also trigger a point cloud in the same call (adds a PCD on disk
            plus bounding box and centroid). Off by default because it is the expensive
            part (a full cloud is several MB on the wire).
        voxel_m: voxel size for point-cloud downsampling in metres (0 = node default,
            typically 0.01). Larger is faster and coarser.
        timeout_s: per-service timeout; 0 = node default.
        inline_preview: attach the colourised depth preview as an image block.
    Returns:
        Text block {ok, camera, driver, depth{width,height,encoding,frame_id,stamp_s,
        min_m,max_m,mean_m,median_m,valid_ratio,png_path,preview_path}, points{...}?,
        note} followed by the preview image when available.
    Limitations:
        - Only valid when the head camera is a RealSense D435i; otherwise this tool returns
          an error text explaining what to change (USB webcams have no depth channel).
        - Range is limited by the sensor and by the node's min/max range: black pixels in
          the preview mean "no valid depth", not "0 m".
        - Depth and colour are aligned to the same view, but the frame above is a single
          snapshot: a moving scene can differ from get_camera_image taken a moment earlier.
        - PCD files are written on the robot host; the path is only useful to tools that
          can read that filesystem.
    Use this when:
        - Before a grasp: how far is the object, is it within reach, which side is nearer.
        - When RGB alone is ambiguous (white object on white table, transparent parts).
    """
    config = getattr(transport, "config", None)
    if not isinstance(transport, DepthTransport) or config is None:
        return _fail(
            "Depth tool is not wired on this node: no depth transport configured.",
            hint="Start the node with -p head_camera:=realsense and launch lite_realsense.",
        )
    if not config.is_realsense:
        return _not_realsense(transport)

    try:
        voxel = float(voxel_m) if float(voxel_m) > 0 else 0.0
    except (TypeError, ValueError):
        return _fail(f"voxel_m must be a number, got {voxel_m!r}")
    try:
        timeout = float(timeout_s) if float(timeout_s) > 0 else config.timeout_s
    except (TypeError, ValueError):
        return _fail(f"timeout_s must be a number, got {timeout_s!r}")

    try:
        depth = transport.capture_depth(
            timeout_s=timeout, save_png=config.save_png, save_preview=config.save_preview
        )
    except DepthUnavailable as exc:
        return _fail(str(exc), depth_service=config.depth_service)
    except Exception as exc:  # noqa: BLE001 - 传输层异常也要变成可读文本
        return _fail(f"depth capture failed: {type(exc).__name__}: {exc}")

    if not depth.get("ok"):
        return _fail(
            f"depth capture rejected: {depth.get('message') or 'no detail'}",
            depth_service=config.depth_service,
            hint=(
                "Check the RealSense driver is running and the depth service is up: "
                "`ros2 launch lite_realsense realsense_head.launch.py`, then "
                f"`ros2 service list | grep {config.depth_service}`."
            ),
        )

    payload: dict[str, Any] = {
        "ok": True,
        "camera": "head",
        "driver": "realsense",
        "depth": depth_payload(depth),
    }

    if include_points:
        try:
            cloud = transport.capture_points(timeout_s=timeout, voxel_m=voxel, max_points=0)
        except DepthUnavailable as exc:
            payload["points_error"] = str(exc)
        except Exception as exc:  # noqa: BLE001
            payload["points_error"] = f"{type(exc).__name__}: {exc}"
        else:
            if cloud.get("ok"):
                payload["points"] = points_payload(cloud)
            else:
                payload["points_error"] = cloud.get("message") or "point cloud capture rejected"

    payload["note"] = (
        "Depth is in metres; invalid pixels (no return, too close, too far) are excluded "
        "from the statistics and drawn dark in the preview. This is a single triggered "
        "snapshot, not a live stream."
    )

    preview_path = str(depth.get("preview_path") or "")
    image = b""
    if inline_preview and preview_path:
        try:
            image = transport.read_image(preview_path)
        except Exception as exc:  # noqa: BLE001 - 预览读不到不该让整次调用失败
            payload["preview_error"] = f"{type(exc).__name__}: {exc}"
            image = b""

    blocks: list[Any] = [_text(payload)]
    if image:
        from .mcp_compat import image_content

        blocks.append(image_content(image, fmt="png"))
    return blocks


def get_point_at_pixel(
    transport: Any,
    *,
    u: int,
    v: int,
    window_px: int = 1,
    search_radius_px: int = 0,
    timeout_s: float = 0.0,
    inline_preview: bool = True,
) -> list[Any]:
    """Measure the 3D position of one RGB pixel with the head RealSense depth sensor.

    Purpose:
        Turn "that thing in the image" into a number: give a pixel, get the point in
        the camera optical frame (metres), which is what you need to plan a grasp or a
        move towards it.
    Arguments:
        u, v: pixel column/row in the colour image (top-left origin, 0-based). Depth is
            aligned to colour, so colour and depth pixels are interchangeable.
        window_px: odd window side around the pixel; the median depth of the window is
            used, which suppresses speckle. 1 = that single pixel.
        search_radius_px: if the pixel itself has no valid depth (holes at object edges,
            transparent/black/shiny surfaces), search this radius for the nearest valid
            pixel; 0 disables the search. The used pixel is reported back.
        timeout_s: per-service timeout; 0 = node default.
        inline_preview: attach the colourised depth frame with a crosshair at the pixel.
    Returns:
        Text block {ok, camera, driver, point{u,v,used_u,used_v,depth_m,x,y,z,frame_id,
        stamp_s,valid_pixels,spread_m,marker_path}, note} plus the marked preview image.
        x is right, y is down, z is forward along the optical axis, all in metres.
    Limitations:
        - Only valid when the head camera is a RealSense D435i; otherwise an error text
          explains what to change.
        - The D435i is active IR stereo: it needs texture and a return. Transparent,
          mirror-like or very dark surfaces and direct sunlight return no depth, so a
          pixel can legitimately be empty; widen window_px / search_radius_px or pick
          another pixel.
        - Reliable range is roughly 0.3-3 m; readings below ~0.3 m are flagged as
          suspect because the stereo baseline cannot resolve them.
        - One pixel is one measurement: near depth discontinuities the window may mix two
          surfaces, which is what spread_m is for (large spread = mixed surface).
    Use this when:
        - You located an object in get_camera_image and now need its position in 3D.
        - You need a distance along the optical axis rather than a full point cloud.
    """
    config = getattr(transport, "config", None)
    if not isinstance(transport, DepthTransport) or config is None:
        return _fail(
            "Depth tool is not wired on this node: no depth transport configured.",
            hint="Start the node with -p head_camera:=realsense and launch lite_realsense.",
        )
    if not config.is_realsense:
        return _fail(
            f"head camera is '{config.head_camera}', not a RealSense: single-pixel depth "
            "needs the D435i depth sensor. Use get_ee_state/get_gripper_state for geometry, "
            "or get_camera_image to look.",
            head_camera=config.head_camera,
            hint=(
                "Mount the D435i as the head camera, launch "
                "`ros2 launch lite_realsense realsense_head.launch.py`, and start this node "
                "with -p head_camera:=realsense."
            ),
        )
    try:
        u, v = int(u), int(v)
        window = max(1, int(window_px))
        radius = max(0, int(search_radius_px))
        timeout = float(timeout_s) if float(timeout_s) > 0 else config.timeout_s
    except (TypeError, ValueError):
        return _fail(f"u/v/window_px/search_radius_px/timeout_s must be numbers, got {u!r},{v!r}")

    try:
        response = transport.capture_pixel(
            u=u,
            v=v,
            window_px=window,
            search_radius_px=radius,
            timeout_s=timeout,
            save_marker=bool(config.save_preview),
        )
    except DepthUnavailable as exc:
        return _fail(str(exc), pixel_service=config.pixel_service)
    except Exception as exc:  # noqa: BLE001
        return _fail(f"pixel measurement failed: {type(exc).__name__}: {exc}")

    if not response.get("ok"):
        return _fail(
            f"pixel ({u}, {v}) rejected: {response.get('message') or 'no detail'}",
            pixel_service=config.pixel_service,
            hint=(
                "Pick another pixel, raise window_px (e.g. 5) to smooth speckle, or set "
                "search_radius_px (e.g. 8) to snap to the nearest valid depth."
            ),
        )

    point = pixel_point_payload(response)
    depth = float(point.get("depth_m") or 0.0)
    notes = [
        "Coordinates are in the camera optical frame of frame_id: x right, y down, "
        "z forward (metres).",
        "The D435i uses active IR stereo, so glass/mirrors/black surfaces return no depth.",
    ]
    if 0.0 < depth < RELIABLE_MIN_M:
        notes.append(
            f"depth {depth:.3f}m is below the D435i reliable minimum (~{RELIABLE_MIN_M}m): "
            "treat this measurement as suspect."
        )
    if point.get("used_u", u) != u or point.get("used_v", v) != v:
        notes.append(
            f"the requested pixel had no return; the nearest valid pixel "
            f"({point.get('used_u')}, {point.get('used_v')}) was used instead."
        )
    if float(point.get("spread_m") or 0.0) > 0.02:
        notes.append(
            f"depth spread {float(point['spread_m']):.3f}m inside the window: the pixel may "
            "sit on an edge between two surfaces."
        )

    payload: dict[str, Any] = {
        "ok": True,
        "camera": "head",
        "driver": "realsense",
        "point": point,
        "note": " ".join(notes),
    }

    marker_path = str(point.get("marker_path") or "")
    image = b""
    if inline_preview and marker_path:
        try:
            image = transport.read_image(marker_path)
        except Exception as exc:  # noqa: BLE001 - 预览失败不影响数值
            payload["preview_error"] = f"{type(exc).__name__}: {exc}"

    blocks: list[Any] = [_text(payload)]
    if image:
        from .mcp_compat import image_content

        blocks.append(image_content(image, fmt="png"))
    return blocks
