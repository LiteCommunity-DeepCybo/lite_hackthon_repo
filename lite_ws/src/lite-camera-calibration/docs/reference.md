# 参考：公式与坐标约定（只放数学，不重复流程）

流程、铁律、命令、判据、排查、产物目录都在 [SKILL.md](SKILL.md)；本文件只解释
公式和坐标系，避免两处重复。具体机器人的标定数值不写在这里（见当次
`dsh_calib_x/` 与部署文件）。

## 1. 坐标系与记法

- `world_root`：机器人基座（URDF 根）。
- `*_wrist_pitch_link`：腕部法兰；手眼外参 `X` 定义在这条 link 上。
- `*_wrist_camera_link`、`head_camera_link`：相机光学系（x 右 / y 下 / z 前）。
- `T_a_b`：把 b 系表达变换到 a 系的 4×4 齐次矩阵。
- `X`：`T_wrist→cam`，即 URDF 里 `*_wrist_camera_joint` 的 origin。

## 2. 板模型的数学

`board.json` 给出 `marker_mm`、`pitch_mm`（或 `square_mm`）、`ydown`、`layout`
（marker id → 格点坐标，单位 = pitch），`kind` 只决定角点偏移：

- 普通 ArUco / ChArUco：角点在 marker 中心 ±`marker/2` 的方形四角；ChArUco 的
  白格行间会交错一格，`layout` 必须按实际板生成，不能按“矩形满填”假设。
- `diamond_grid`：marker 相对格点转 45°，角点沿格矢方向、半径 `corner_radius_mm`，
  方向由 `corner_quad` 给出。

角点顺序与 `cv2.aruco` 一致（TL,TR,BR,BL）；`ydown` 决定板坐标的 y 轴朝上还是
朝下。物点与像素点一一对应后才能用 PnP：

```
obj_i = [center_i + quad_j, 0]      img_i = 检测到的角点
```

平面板 PnP 用 `SOLVEPNP_IPPE`；正对相机时存在双解，两个解重投影都很小但深度
可能差很多，必须用外部一致性（例如腕链反算的板位置）挑解或让板倾斜。

## 3. 内参模型

`K = [[fx,0,cx],[0,fy,cy],[0,0,1]]`，畸变 5 参数 `(k1,k2,p1,p2,k3)`。

两种口径：

1. 焦距自由：`calibrateCamera` 同时解 `fx,fy,cx,cy,k1,k2,p1,p2`（`CALIB_FIX_K3`）。
2. 固定主点 + 扫 `fx`：`CALIB_USE_INTRINSIC_GUESS | CALIB_FIX_FOCAL_LENGTH |
   CALIB_FIX_PRINCIPAL_POINT`。

选口径的判据是**内参 RMS 与板位置散布同时合理**，不是只看 RMS；主点是否接近
图像中心要先看自由拟合的结果，不能默认。

## 4. 手眼方程（eye-in-hand）

`cv2.calibrateHandEye` 返回 `X = T_gripper→cam`：

```
T_world_board = T_world_wrist @ X @ T_cam_board      # 不要加 inv
```

每个视角：`T_world_wrist` 由 FK 得，`T_cam_board` 由板 PnP 得。板位姿聚合后，
板在世界中的位置散布反映手眼自洽性。

独立验证（不经过腕相机自己的 PnP）：

```
p_pixel = project( (T_world_wrist @ X)^-1 @ P_world )
```

`P_world` 由头相机（头 PnP + URDF 头外参）给。这个投影误差**只用于验证**，不要
拿它做最小二乘去“精修”`X`——那会把头相机误差吸进手眼。

## 5. world 方程（头相机 + 腕相机）

同一块板同时被头相机和腕相机看到。对每个板位姿 i：

```
T_world_head_i = T_world_wrist @ X_wrist @ T_wrist_board_i @ inv(T_head_board_i)
```

板的世界位姿被消掉，因此板不需要已知世界坐标；不同位姿给多个样本。旋转平均用
SVD 正交化，平移用算术平均；散布 = 逐样本对平均值的平移/旋转标准差。

左右臂各算一遍，两臂给出的 `T_world_head` 应一致；三链（头/左腕/右腕）各自反算
的板世界位置也应一致。不一致时先怀疑板 PnP 双解/遮挡，而不是直接改外参。

## 6. 尺度与深度

- 板尺寸的单位直接决定手眼平移的尺度；板模型必须用**深度闭合**验证，不能只看
  重投影（平面 PnP 对尺度不敏感）。
- RealSense 深度可能有系统性偏差（历史实测约 1.7%），跨传感器比距离前先确认。
- 腕相机没有深度，射线与水平面求交时用的 `z` 来自外部（抓取层），标定本身只
  负责 `X` 与内参。
