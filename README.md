<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/hi-lab-dark.png">
  <img src="assets/hi-lab-light.png" alt="硬件与智能实验室 · HI LAB" width="510">
</picture>

# 移动机器人规划与控制 2026 · MRPC2026

在 Jupyter 中补全 Python 和 C++ 代码，让无人机在 ROS 仿真器中规划路径、避开障碍并到达终点。

## 快速开始

- **Windows**　安装 [WSL 2 和 Ubuntu](https://learn.microsoft.com/zh-cn/windows/wsl/install)，开启 [Docker Desktop 的 WSL 集成](https://docs.docker.com/desktop/features/wsl/)。
- **Ubuntu**　安装 [Docker Engine](https://docs.docker.com/engine/install/ubuntu/)，配置[普通用户权限](https://docs.docker.com/engine/install/linux-postinstall/)。

将学生包解压到 Ubuntu 主目录，在终端进入含 `start_course.sh` 的目录。确认已安装 Python 3 和 Git，普通用户可运行 `docker info`。

```bash
docker pull osrf/ros:noetic-desktop-full  # 已有镜像可跳过
bash start_course.sh --bootstrap         # 首次启动
```

用浏览器打开终端打印的完整地址。下次运行 `bash start_course.sh`，结束时运行 `bash start_course.sh stop`。

## 作业要求

| 章节 | 任务 | 分值 |
|---|---|---:|
| 1 · 建模 | 编译 ROS 工程，补全坐标变换和动力学计算 | 30 |
| 2 · 规划 | 补全 A*，在 M0 生成并验证轨迹 | 30 |
| 3 · 控制 | 补全位置环和速度环，跟踪第 2 章轨迹，安全稳定到达 | 20 |
| 4 · 综合改进（选做） | 选择一轮五图结果，按用时、三项跟踪误差和两题简答综合排名 | 20 |

## 在 Jupyter 中作答

1. 第一章先把 `student_id` 改为自己的学号。每章从上往下按 **Shift+Enter** 运行，查看单元格下方的输出。
2. 点击代码格补全空缺。修改 `%%writefile` 单元后，重新运行该格写入源码，再按题面编译、测试。用 **Ctrl+S** 保存 Notebook。
3. 每章末尾将选定的运行编号填入 `SELECTED_RUN` 并运行。选做第 4 章时，填完两道简答，等到显示“已保存”。
4. 在最后完成的章节末尾将 `EXPORT_SUBMISSION` 改为 `True`，运行后下载并提交**一个 ZIP**。

[部署与 RViz 排查](notebook_course/v8/DEPLOYMENT.md) · 仍有问题请到学生版发布仓库的 **Issues** 提供系统、章节、复现步骤和报错，隐去学号及访问令牌。
