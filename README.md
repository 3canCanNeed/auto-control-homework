# 自动控制原理大作业：直流伺服电机位置控制

## 内容

- 建立直流伺服电机位置控制系统模型：由电枢回路和机械运动方程得到三阶开环传递函数。
- 设计并对比三种控制器：
  - P 控制器：`Kp = 6`
  - PIDF 控制器：`Kp = 12`、`Ki = 0.03`、`Kd = 4`、滤波系数 `N = 10`
  - 超前校正：目标穿越频率 `2.5 rad/s`、目标相角裕度 `62°`，由脚本自动计算校正参数
- MATLAB 仿真与结果分析：闭环阶跃响应对比及局部放大、平滑位置指令下的控制电压、开环 Bode 图与稳定裕度、闭环零极点、根轨迹、负载扰动响应，以及 `stepinfo` 性能指标表和结论。

## 文件

- [`DCServo_Control_Simulation.m`](DCServo_Control_Simulation.m)：完整的 MATLAB 仿真脚本（含中文注释），按报告附录中的代码原样提取。运行后会生成多个图窗，并在命令行打印性能指标表与结论。

## 运行

在 MATLAB 中切换到本目录后执行：

```matlab
DCServo_Control_Simulation
```

脚本依赖 Control System Toolbox（`tf`、`feedback`、`lsim`、`bode`、`margin`、`stepinfo` 等）。脚本不会自动保存图片或结果文件；如需附图，请在运行时手动保存图窗。
