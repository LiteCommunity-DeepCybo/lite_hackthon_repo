# 弱能力边界（预研）

> 本文件由 `bench/physbrain_bench.py` 自动生成，对**运行中的服务**实测。
> 弱能力不进入主线工具面；这里是它们的接口与可量化边界。

## 0. 结论先说

- **点（pb_locate）**：命中真值框 16/16；误差 0.3–7.7 px（中位 1.2）。
  - 误差最大的一档是 140 px（2/2 命中），最小档 24 px 为 2/2 → **点定位没有随尺寸单调退化**；这是高对比合成图，真实场景另说。
- **框（pb_boxes）**：平均 IoU 0.924；24 px 为 0.857、140 px 为 0.957 → **随目标变小而下降**
- **描述（pb_describe）**：规则打分通过 8/8（全对，但样本仅 8 题，不足以证明泛化）
- **规划（pb_plan）**：lint 通过 1/3；失败原因分布：桌面 UI 动作×1、步数越界×1、重复步骤×1

## 1. 数据集与方法

合成图 640×480，真值来自绘制坐标（非人工标注）：
- 尺度系列 16 例：单个红方块，边长 [24, 32, 40, 56, 72, 96, 120, 140] px，每档 2 个位置；画面另有 3 个干扰物
- 描述场景 2 个，共 8 问答（count / colour / side / absence）
- 规划场景 3 条指令

**打分口径**：点=预测点是否落在真值框内；误差=到框中心距离；框=IoU；描述=关键词规则；规划=规则 lint（步数/提及对象/开关心颠倒/关节数值）。**描述与规划是规则打分，不等于人工评审。**

## 2. 点定位：误差 vs 目标尺寸

| 目标边长(px) | 命中 | 平均误差(px) | 最大误差(px) |
|---|---|---|---|
| 24 | 2/2 | 0.6 | 0.9 |
| 32 | 2/2 | 0.7 | 1.0 |
| 40 | 2/2 | 1.1 | 1.4 |
| 56 | 2/2 | 1.2 | 1.5 |
| 72 | 2/2 | 3.6 | 6.1 |
| 96 | 2/2 | 1.4 | 1.6 |
| 120 | 2/2 | 1.5 | 2.4 |
| 140 | 2/2 | 6.3 | 7.7 |

## 3. 框选：IoU vs 目标尺寸

| 目标边长(px) | 平均 IoU | 最小 IoU |
|---|---|---|
| 24 | 0.857 | 0.851 |
| 32 | 0.885 | 0.872 |
| 40 | 0.915 | 0.911 |
| 56 | 0.956 | 0.945 |
| 72 | 0.935 | 0.918 |
| 96 | 0.932 | 0.913 |
| 120 | 0.954 | 0.943 |
| 140 | 0.957 | 0.951 |

## 4. 描述问答明细

| 场景 | 类型 | 期望 | 判定 | 模型回答（截断） |
|---|---|---|---|---|
| case_desc_1.png | count | 3 | ✅ | 3 |
| case_desc_1.png | colour | red | ✅ | red |
| case_desc_1.png | side | right | ✅ | right |
| case_desc_1.png | absence | no | ✅ | No |
| case_desc_2.png | colour | green | ✅ | green |
| case_desc_2.png | count | 1 | ✅ | 1 |
| case_desc_2.png | side | left | ✅ | left |
| case_desc_2.png | absence | no | ✅ | no |

## 5. 规划 lint 明细

### ❌ `pick up the red square and place it on top of the blue circle`（6 步）
1. Move the mouse to the red square.
2. Click on the red square to select it.
3. Drag the red square upwards.
4. Move the red square to the right.
5. Place the red square on top of the blue circle.
6. Release the mouse button.

**问题**：疑似桌面 UI 动作（click, drag, mouse）：不是机器人可执行的计划

### ❌ `move the blue circle to the left side of the table`（10 步）
1. Pick up the blue circle from the table.
2. Move the blue circle to the left side of the table.
3. Place the blue circle on the left side of the table.
4. Release the blue circle.
5. Move the blue circle to the left side of the table.
6. Place the blue circle on the left side of the table.
7. Release the blue circle.
8. Move the blue circle to the left side of the table.
9. Place the blue circle on the left side of the table.
10. Release the blue circle.

**问题**：step_count=10 不在 2..8；重复步骤 3 处（如 'move the blue circle to the left side of'）

### ✅ `stack the blue circle on the red square`（7 步）
1. Pick up the blue circle from the top right of the image.
2. Move the blue circle towards the red square.
3. Position the blue circle directly above the red square.
4. Carefully place the blue circle on top of the red square.
5. Ensure the blue circle is centered on the red square.
6. Release the blue circle to complete the stacking.
7. Verify that the blue circle is securely on top of the red square.

## 6. 误差最大的点定位样例

| 尺寸 | 是否命中 | 误差 | 模型原话 / 原因 |
|---|---|---|---|
| 140 | ✅ | 8 | (295, 380] |
| 72 | ✅ | 6 | (680, 375) |
| 140 | ✅ | 5 | (730, 450] |
| 120 | ✅ | 2 | (281, 370] |
| 96 | ✅ | 2 | (260, 350] |
| 56 | ✅ | 1 | (668, 368] |
| 40 | ✅ | 1 | (217, 290] |
| 72 | ✅ | 1 | (242, 324) |

## 7. 复现

```bash
python bench/physbrain_make_synthetic.py
PHYSBRAIN_PRESTUDY=1 PHYSBRAIN_MCP_TOKEN=devtoken \
  python -m physbrain_mcp -c config/physbrain.yaml &
python bench/physbrain_bench.py --token devtoken --out docs/physbrain_boundaries.md
```
