# 部署、存储与显示设置

首次部署与日常启动见[作业README](../../README.md)。以下命令均在作业目录执行；仓库和独立发布包共用同一份`start_course.sh`。

## Docker访问权限

先用**当前桌面登录用户**运行 `docker info`。只有 `sudo docker info` 成功时，需要按[Docker官方说明](https://docs.docker.com/engine/install/linux-postinstall/)配置用户组：

```bash
sudo groupadd -f docker
sudo usermod -aG docker "$USER"
```

注销并重新登录桌面，再执行 `docker info`。只新开一个终端不会更新整个桌面会话的用户组。Docker组具有管理容器及主机的权限，应由本机管理员授权。

**作业启动脚本不加sudo。** 整个脚本以root运行会切换工具目录、文件所有者和图形凭据，Jupyter也会拒绝默认的root启动。启动器会提前检查这一情况，避免创建另一份root工作目录。

如果普通用户和sudo执行 `docker info` 都失败，先检查Docker服务与 `docker context ls`，这时不应仅修改用户组。

### 已经用sudo启动过

回到普通用户终端，在**解压后的作业目录**中恢复这份作业的文件所有者：

```bash
pwd  # 确认当前目录含本作业的 release.json 和 start_course.sh
sudo chown -R --no-dereference "$(id -u):$(id -g)" .
bash start_course.sh setup --bootstrap
bash start_course.sh
```

若曾明确指定 `--data-dir` 或 `--tools-dir`，同样恢复那两个目录的所有者，并在上述setup命令中继续指定原路径。未指定时，普通用户会使用自己的默认目录；原先root目录里的缓存不会自动迁移。Notebook和答案仍保存在这份作业目录中。

新版入口会清理本目录此前以root创建、已经停止的网页容器，保留挂载的Notebook和数据文件。若旧root容器仍在运行，入口会提示其名称；先保存作业并按提示停止，再重新启动。

## 指定存储位置

默认实验数据保存在 `~/.local/share/mrpc2026/workspaces/` 下，Notebook工具保存在 `~/.cache/mrpc2026/notebook-tools`。数据目录包含构建缓存、日志和运行记录，作业目录保存Notebook与源码。

需要使用其他磁盘时，在**首次部署**时指定两个可写目录，将下面示例路径替换为实际路径：

```bash
bash start_course.sh setup --bootstrap \
  --data-dir /path/to/large-disk/mrpc-work \
  --tools-dir /path/to/large-disk/mrpc-tools
bash start_course.sh
```

入口会记住选择，后续无需重复填写。上述默认目录也遵循 `XDG_DATA_HOME` 和 `XDG_CACHE_HOME`。更换数据目录会打开另一份实验记录；已开始作业后继续使用同一目录。

## 使用RViz

Ubuntu从图形桌面的终端启动，保留该终端的 `DISPLAY`、`XAUTHORITY`；WSL2使用WSLg。启动后在Notebook中设置 `gui=True` 或 `SHOW_RVIZ=True`，即可打开对应实验的RViz窗口。任务结束后画面会保留，观察完执行 `lab.stop_debug()`。

Ubuntu的GNOME/Wayland凭据可能位于 `/run/user/用户编号/.mutter-Xwaylandauth.*`；使用当前终端给出的 `XAUTHORITY`，不要手动改成另一个用户或旧桌面会话的文件。新版入口兼容该文件中的空显示编号，并只向容器传递当前显示连接的凭据。

“已建立本地course-work分支”表示Git初始化成功。“RViz图形连接未启用”表示本次无法显示RViz，Notebook仍会继续启动；看到“Notebook已就绪”才表示网页服务成功。如果最终出现“Notebook启动未成功”，终端会显示 `startup.log` 路径和容器日志末尾，可将这些文本附到Issue中。

没有图形桌面时：

```bash
bash start_course.sh --headless
```

同时将Notebook中的 `gui` 和 `SHOW_RVIZ` 设为 `False`；数值实验仍可运行，RViz空间观察需在具备图形环境的电脑上完成。

## 找回入口或重启

`bash start_course.sh status` 显示本目录的网页地址，使用打印出的实际端口。端口被占用时入口会自动选择空闲端口。

需要重启时先保存Notebook，再执行 `bash start_course.sh restart`；随后刷新网页，重新执行章节初始化单元。停止或重启会结束当前内核，并清理同一作业、同一数据目录的 ROS、编译和控制器容器；已保存文件与实验记录保留。

同一作业目录重复启动会复用已有网页容器，不另开服务。仅关闭浏览器不会停止网页和保留中的 RViz；观察结束用 `lab.stop_debug()`，结束作业用 `bash start_course.sh stop`。内核或网页进程异常退出后，其实验容器会在约30–35秒内自动退出，无需清理Docker镜像。不同作业目录、其他项目和保存的数据不受影响。
