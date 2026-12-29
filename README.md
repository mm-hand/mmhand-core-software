# MM-Hand 上位机（v1.6）

在仓库根目录启动。首次使用可在 Python 虚拟环境中执行 `python -m pip install -r desktop/requirements.txt`。

```powershell
python run.py --no-ros2
```

需要 ROS2 输入桥时去掉 `--no-ros2`。左右手使用同一个上位机，不需要启动参数或第二个进程。

## 切换左手 / 右手

1. 在顶部连接栏、P4 端口左侧的 **Hand** 下拉框选择 **Left**（启动默认）或 **Right**。
2. 检查手别后，再选择对应的 P4、S3 端口并连接。切换本身不连接设备、不使能电机。
3. 要换另一只手，先保存需要的编辑，结束标定、导入、回放和录制，分别点击已连接设备的 **Disconnect**。拔线后仍可能自动重连，必须显式断开。等 **Hand** 可选后再切换。

所有标签页共用当前手别，切换后会在原网址刷新，未保存的编辑、目标和端口选择不会带到另一只手。右手模式镜像 Hand、Contact 和 Visual 页面的三维显示及模型上的触觉标记；相机图像、关节和电机编号、控制方向及 v1.6 的负载与行程标定逻辑不变。

## 数据位置

| 内容 | Left（原位置） | Right |
| --- | --- | --- |
| 标定包与多圈锚点、控制参数 | `desktop/resources/config/` | `desktop/resources/config/right/` |
| 日志、录制与导入暂存 | `logs/` | `logs/right/` |

设置 `MMHAND_DATA_DIR` 可改变标定包根目录，`MMHAND_LOG_DIR` 可改变日志根目录；右手仍使用相应根目录下的 `right/`。控制参数从共用出厂默认值分别初始化。

不会自动复制另一只手或旧工作区的标定。如果已有对应设备的标定包，请先选对手别并连接该设备，等待控制参数同步，在 **Calibration → Joint Calibration → Load Joint & Motor Calibration** 中选择标定包，检查设备身份与预览后再确认 **Load to P4**。校验不通过时请勿强行套用。
