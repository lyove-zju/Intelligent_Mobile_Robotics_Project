# 智能移动机器人路径与轨迹规划工程

这是一个用于飞行环境中三维路径规划与轨迹生成的小型教学/实验项目。项目包含随机生成的圆柱体障碍物、基于格网的 A* 路径规划，以及对路径点进行三次样条时间参数化生成光滑轨迹并可视化。

## 目录结构

- `main.py`：程序入口，负责创建环境、调用路径规划与轨迹生成并可视化结果。
- `flight_environment.py`：环境定义与辅助函数，包括随机生成圆柱障碍、碰撞检测与可视化函数 `plot_cylinders()`。
- `path_planner.py`：实现了基于 A* 的 3D 网格路径规划器 `PathPlanner`，以及 `plan_path()` 便捷函数。
- `trajectory_generator.py`：使用三次样条 (`CubicSpline`) 将离散路径时间参数化为连续轨迹，并绘制位置/速度/加速度曲线。
- `README.md`：本说明文件。

## 功能简介

- 随机生成 N 个不重叠的圆柱形障碍（柱心 `(cx,cy)`、高度 `h`、半径 `r`）。
- 使用 A* 在离散化网格上搜索从起点到终点的碰撞自由路径。网格分辨率由 `resolution` 参数控制（单位：米/格）。
- 对离散路径使用捷径平滑（shortcut smoothing）去除不必要的中间点。
- 使用三次样条对 `x(t)`, `y(t)`, `z(t)` 进行拟合，按固定时间步长 `dt` 采样得到连续轨迹，支持绘制位置/速度/加速度曲线。

## 依赖

- Python 3.8+
- numpy
- matplotlib
- scipy（用于 `CubicSpline`；如果无法安装，我可以把代码改成不依赖 `scipy` 的版本）

在 conda 环境中安装（推荐）：

```powershell
conda create -n robot_proj python=3.10 -y
conda activate robot_proj
conda install numpy matplotlib scipy -y
```

或使用 pip（若无法通过 pip 安装 scipy，请优先使用 conda）：

```powershell
pip install numpy matplotlib scipy
```

> 注意：如果你的网络访问 PyPI 有问题（例如公司/校园网络），请使用国内镜像或使用 Anaconda 来安装 `scipy`，因为 `scipy` 二进制较大，conda 更稳定。

## 快速运行

1. 打开 PowerShell，切换到项目目录：

```powershell
cd "你的项目保存路径\Intelligent_Mobile_Robotics_Project"
```

2. 运行主程序：

```powershell
python main.py
```

程序会：
- 随机生成障碍并显示三维环境视图（柱体为蓝色），
- 在三维视图中绘制规划得到的路径（红色），起点为绿色，目标为红色，
- 弹出轨迹随时间的 x/y/z 曲线图，并在右上角显示小型空间轨迹视图。

## 可配置参数

- 在 `main.py` 中可修改：
  - 起点 `start`、终点 `goal`；
  - 环境障碍数量（`FlightEnvironment(obs_num)`）；
  - A* 网格分辨率 `resolution`（在 `plan_path` 中传入）；
  - 样条速度 `velocity` 与采样时间步长 `dt`（在 `generate_trajectory` 中传入）。

示例（修改随机种子以复现实验）：

```python
import numpy as np
np.random.seed(1234)
env = FlightEnvironment(50)
```

或在 `main.py` 运行前手动设置：

```powershell
python -c "import numpy as np; np.random.seed(1234); import main"
```

（推荐在 `main.py` 顶部直接加入 `np.random.seed(1234)` 以便可复现）

## 常见问题 & 解决方法

- 程序报错 `ModuleNotFoundError: No module named 'scipy'`：
  - 优先使用 `conda install scipy` 安装；若必须使用 pip，请确保网络可用或使用镜像源。
- 可视化报错 `IndexError: invalid index to scalar variable.`：
  - 这是旧版本中对 `plot_surface` 的 `facecolors` 传参问题，我已修复，请更新到当前代码。
- A* 没找到路径（`Error: No path found!`）：
  - 检查起点/终点是否在障碍内或越界，可用 `env.is_collide(start)` / `env.is_outside(start)` 做诊断；
  - 调整 `resolution`（更细分辨率可能找到更狭窄的通道，但计算量更大）；
  - 减少障碍数量或降低半径范围以简化场景。

