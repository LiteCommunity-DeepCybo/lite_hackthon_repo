#!/usr/bin/python3
"""`place_block` 的实测 offset 推导（纯函数，不碰 ROS / 不动臂）。

SKILL §1 表 ⑧'：`place_block` 是正式投放原语，offset = height − (z_top − tip_z)，
其中 `tip_z` / `z_top` **必须是本轮实测**（禁止用旧常量 64 mm 顶替）。

两条抓取路线写进 `last_grasp.json` 的实测字段不同：

  - 顶抓（`pipeline.grasp`）  → `grasp_check`   = {"tip_z":…, "z_top":…}
  - 侧抓（`side_grasp.py`）    → `descend_check` = {"tip":[x,y,z], "z_top":…}

冲突点：`grab_flow.py` 只读 `grasp_check`，而 `side_grasp.py` 写的是 `descend_check`，
侧抓成功后 `place_block` 会判“缺少实测 offset”。现行约定：两者收敛到**同一条公式**，
字段缺失只做 fallback，不做常量顶替（INC-16）。

`offset` 的物理含义：指尖（tip）到方块**底面**的距离。位置不变式：
    block_bottom_z = tip_z − offset
投放时 `place_on_block` 把 tip 放到 `z_base + offset + gap`，即把方块底面放到
`z_base + gap`。
"""
from __future__ import annotations

# 允许的 offset 物理区间（米）：小于夹爪指长下限、或大到装不下一个方块，都不合法。
# 注意 offset 的参考点是**指尖参考点**（tip），它允许比物体顶面高几毫米
# （实测 tip_z=0.5083 而 z_top=0.5076 → offset 会比 height 大 0.7 mm，不能判越界）。
OFFSET_MIN_M = 0.005
OFFSET_OVER_HEIGHT_M = 0.020      # tip 可高出顶面的容差
OFFSET_MAX_M = 0.120              # 绝对上限：没有 12 cm 以上的方块
OFFSET_EPS_M = 1e-6


def _num(v):
    try:
        if v is None:
            return None
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x else None          # 排除 NaN


def place_offset(st, grasp_report):
    """返回 {"ok", "offset_m", "source", "height_m", "tip_z", "z_top", "reason"}。

    `st`：`.grab_state.json`（用 `target.height_m`）；
    `grasp_report`：`last_grasp.json` 的内容（本轮实测）。
    """
    rep = grasp_report or {}
    st = st or {}
    height = _num((st.get("target") or {}).get("height_m"))
    out = {"ok": False, "source": None, "height_m": height,
           "tip_z": None, "z_top": None, "offset_m": None, "reason": None}

    # ① 顶抓优先：grasp_check 的 tip_z / z_top 是一对实测值
    gc = rep.get("grasp_check") or {}
    src = "grasp_check"
    tip_z = _num(gc.get("tip_z"))
    z_top = _num(gc.get("z_top"))
    # ② 侧抓 fallback：descend_check.tip 是下探到位后的实测指尖位置
    if tip_z is None or z_top is None:
        dc = rep.get("descend_check") or {}
        tip = dc.get("tip")
        src = "descend_check"
        tip_z = _num(tip[2]) if isinstance(tip, (list, tuple)) and len(tip) >= 3 else None
        z_top = _num(dc.get("z_top"))

    out.update({"source": src, "tip_z": tip_z, "z_top": z_top})
    if height is None or height <= 0:
        out["reason"] = "target.height_m 缺失（不要用旧常量顶替）"
        return out
    if tip_z is None or z_top is None:
        out["reason"] = ("last_grasp.json 无实测 tip_z/z_top（grasp_check 与 "
                         "descend_check 都没有；不要用旧常量顶替）")
        return out
    if abs(z_top - tip_z) <= OFFSET_EPS_M:
        out["reason"] = f"tip_z 与 z_top 相等（{tip_z}），不构成实测 offset"
        return out
    offset = height - (z_top - tip_z)
    out["offset_m"] = offset
    if not (OFFSET_MIN_M < offset <= height + OFFSET_OVER_HEIGHT_M
            and offset <= OFFSET_MAX_M):
        out["reason"] = (f"offset 越界（{offset * 1000:.1f} mm，height={height * 1000:.1f} mm，"
                         f"tip_z={tip_z:.4f}，z_top={z_top:.4f}）")
        return out
    out["ok"] = True
    return out
