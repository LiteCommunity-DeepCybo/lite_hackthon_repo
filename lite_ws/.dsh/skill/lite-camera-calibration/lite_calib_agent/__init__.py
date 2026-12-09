"""lite_calib_agent —— 腕相机内参 + 手眼外参标定（MCP 服务）。

复用 `lite_grasp_agent` 的板模型（`calib.Board`）、运动学（`perception.Kin`）、
运动服务客户端（`pipeline.call`）与头相机外参，只把"标定"这一条链补上：

    calib_env_check  只读自检（相机/板模型/URDF/现用外参/栈状态）
    calib_capture    控臂 16 个姿态 → 采腕相机图 → 解内参（+ 顺带 5 算法手眼）
    calib_solve      离线重解（换算法 / 扫 fx），不动机械臂
    calib_verify     头相机当基准做投影验证（会回到已采姿态，微动）
    calib_apply      写回 URDF 与 wrist_camera_handeye.json（默认 dry-run）

⚠️ 与电机侧的关节标定（`lite_calibration/config/calibration.yaml`）无关。
"""
__version__ = "1.0.0"
