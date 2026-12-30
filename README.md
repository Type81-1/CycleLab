# CycleLab · 两轮车控制与协同仿真

基于 ROS 2 Humble 和 Gazebo 11 的自行车控制课程项目。通过同一套仿真场景比较 LQR + PID、PPO 和双跟车 MAPPO，从单车自平衡扩展到三车编队、动态让行和通信中断。

**[下载离线演示](https://github.com/Type81-1/CycleLab/releases/download/v1.0.0/CycleLab-offline.html)** · **[完整项目包](https://github.com/Type81-1/CycleLab/releases/download/v1.0.0/CycleLab-project.zip)** · [课堂演示说明](docs/统一演示平台/课堂演示与使用说明.md)

下载 HTML 后用新版 Edge 或 Chrome 打开。点击“课堂演示”选择片段，按 N 切换，空格暂停，F 全屏。离线回放不依赖 ROS。

![CycleLab 工作台](docs/统一演示平台/平台预览.png)

## 项目结构

- [源码与权重](modules/)按原实验阶段独立存放，各目录保留本阶段工作空间的相对路径。
- [实验说明与图表](docs/)包含单车控制、避障、队形切换、网络扰动和训练结果。
- [完整发布包](https://github.com/Type81-1/CycleLab/releases/tag/v1.0.0)保留原始记录、统计表、各阶段源码快照和 Windows 启动脚本。

## 实验范围

共 223 次正式仿真和 16 次补充演示。单车试验中传统控制的侧推峰值横滚更小，PPO 在四条测试路线上的跟踪误差更低。网络扰动实验中，MAPPO 由两辆跟车联合学习调速，领车按规则让行。连续断联时仍出现约 1 m 的瞬时车位偏差。

## 运行环境

重新仿真依赖 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11 和已配置的 bicycle_ws。Windows 启动脚本按原机 WSL 环境编写。请先阅读各模块说明并准备依赖、编译插件。仅克隆本仓库不包含全部原始数据。

完整包 SHA-256：a1e876a217b21b9d08a1da381e5936d9a6483b6deaf152db4af58810acbd17e2
