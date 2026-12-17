<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/hi-lab-dark.png">
  <img src="assets/hi-lab-light.png" alt="硬件与智能实验室 · HI LAB" width="510">
</picture>

# 移动机器人规划与控制 2026 大作业

## 1 作业要求
在本作业中，你需要在 Jupyter Notebook 中补全 Python 和 C++ 代码，让四旋翼无人机在基于 ROS1 的仿真器中规划路径、执行轨迹并到达终点。完成前三章后，你将得到基础得分。

若想得到附加分数，你还可以选做第四章，尝试联合改进规划器、控制器的设计和参数，让无人机更快、更稳、更准地飞行。附加分数将根据综合性能的班级排名赋分。

请仔细阅读 Notebook 中的文字指引，在章节末尾按要求保存作答。

要提交作业，请在第三章（未做选做题）或第四章（做了选做题）的末尾下载自动生成的 `.zip` 文档，将其提交到 `SYSU_HILAB_Course@163.com` ，邮件标题统一为“MRPC2026-学号-姓名”。

| 章节 | 任务 | 分值 |
|---|---|---:|
| 1 · 建模 | 编译 ROS 工程，补全坐标变换和动力学计算 | 30 |
| 2 · 规划 | 补全 A* 路径搜索，在给定地图中验证轨迹 | 30 |
| 3 · 控制 | 补全控制器位置环和速度环，让飞机跟踪第 2 章轨迹，安全稳定到达 | 20 |
| 4 · 综合改进（选做） | 在五个给定地图中测试改进，按飞行用时、轨迹跟踪误差和两道简答综合排名给分 | 20 |

## 2 快速开始

### 2.1 准备环境

本作业采用Docker实现快速部署，支持 Windows 或原生 Ubuntu 系统作为宿主机。
- 若使用**Windows**：先安装 [WSL 2 和 Ubuntu](https://learn.microsoft.com/zh-cn/windows/wsl/install) 以及 [Docker Desktop](https://docs.docker.com/desktop/setup/install/windows-install/)，并开启 [Docker Desktop 的 WSL 集成](https://docs.docker.com/desktop/features/wsl/)，后续在 WSL 中做作业，期间保持 Docker Desktop 运行。
- 若使用原生**Ubuntu**：安装 [Docker Engine](https://docs.docker.com/engine/install/ubuntu/)，配置[Docker的普通用户权限](https://docs.docker.com/engine/install/linux-postinstall/)（不按要求配置Docker权限可能会报错）。

确保环境中已安装Python 3 和 Git，以及在命令行执行 `docker info` （注意不加 `sudo` ）不报错后，方可进入下一步。

### 2.2 拉取作业、ROS容器镜像，并启动作业

以下操作均在宿主机中执行。进入宿主机后拉取作业，执行：
```bash
cd ~
git clone https://github.com/SYSU-HILAB/MRPC-2026.git
cd MRPC-2026
```
接着拉取ROS容器镜像，执行：（这一步若下载较慢可能耗时较长，已有同一镜像可跳过）
```bash
docker pull osrf/ros:noetic-desktop-full
```
首次启动作业，等待终端执行完成：
```bash
bash start_course.sh --bootstrap
```
按照终端提示，用浏览器打开终端打印的 Jupyter 网页地址，即可进入网页开始作答。

> 作答须知：
> 1. 第一章先把 `student_id` 改为自己的学号，**确保填写正确**后再运行单元格。你的作答与最终成绩将会绑定到此处填写的学号！
> 2. 每章从上往下按 **Shift+Enter** 运行，注意查看单元格下方的输出。
> 3. 用 **Ctrl+S** 保存 Notebook。
> 4. 等单元格执行完毕后再执行下方的单元格。
> 5. 修改、补全含 `%%writefile` 的代码单元后，重新运行该格可以将代码单元写入源码，再按文字提示编译、测试。

### 2.3 关闭作业与再次打开
关闭作业：（关闭前请在Jupyter Notebook中保存作答）
```bash
cd ~/MRPC-2026
bash start_course.sh stop # 该命令会关闭 Jupyter、停止当前作业的 Docker 容器。
```

再次打开作业：

```bash
cd ~/MRPC-2026
bash start_course.sh
```

按照终端提示，用浏览器打开终端打印的 Jupyter 网页地址，即可进入网页开始作答。

### 2.4 保存作答
每一章的末尾都需要保存该章节的作答。请按照文字指引，将选定的运行编号填入 `SELECTED_RUN` 并运行，即可从多次运行中保存你认为满意的一次结果作为提交。

### 2.5 提交作业
在最后完成的章节末尾将 `EXPORT_SUBMISSION` 改为 `True`，运行后下载并提交**一个 ZIP**，将这个ZIP文件提交到 `SYSU_HILAB_Course@163.com`，邮件标题统一为“MRPC2026-学号-姓名”。

如果不做选做题（第四章），即可在第三章末尾下载ZIP，提交作业。

## 3 疑难解答

- 关于作业的部署和报错：在发布前，本作业的部署、运行已在多台电脑、不同系统上反复验证通过。由于班级人数众多，请优先尝试自行排除部署疑问。对于使用Windows 10、11的同学，系统对WSL2、Docker Desktop、X11显示的支持已十分成熟，请优先仔细阅读2.1小节提供的链接。
- 其他一般性疑问：请在企业微信课程群中填写在线表格，优先查找是否已有同类问题，助教会不定时回复问题。