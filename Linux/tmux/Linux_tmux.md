# tmux 命令大全

面向远程 Linux / SSH、ROS2 开发与预设指令工具的常用命令速查手册。每条命令独立成块，可单独复制。并非穷举所有版本的内部命令及参数；完整列表以本机 `man tmux` 和 `tmux list-commands` 为准。

## 使用说明

- 所有代码块中的命令均在 Linux Shell 执行，而不是 tmux 的 Prefix + `:` 命令栏（配置文件中也不写 `tmux` 前缀）。
- 示例使用会话 `demo`、窗口 `0`、窗格 `0` 或 `1`，默认从 0 编号。若修改过编号或名称，请先查询实际目标。`swarm`、`monitor` 等也是示例名称。
- `-t demo:0.1` 表示目标为 demo 会话的第 0 个窗口、第 1 个窗格；`-s` 在部分命令中表示来源。窗格 ID（如 `%0`）在其生命周期内比位置编号稳定。
- 未指定目标的交互操作适合在当前 tmux 窗格的 Shell 中执行。独立 SSH 指令工具建议显式指定目标；需要客户端的操作还须有已连接客户端。attach 需要交互式终端（PTY）。
- `send-keys` 将按键送给窗格里的前台程序，不是直接调用 tmux 快捷键。执行 Shell 命令前，确认目标窗格处于 Shell 提示符状态。
- `kill-*`、同步输入、Ctrl+C 等会影响正在运行的程序。不要对正在实验的会话盲目执行。
- Detach 不会停止会话；但服务器重启、tmux 服务退出仍可能结束任务。

## 目录

- [1. 基础与帮助](#section-1)
- [2. Session：会话管理](#section-2)
- [3. Window：窗口管理](#section-3)
- [4. Pane：分屏与窗格管理](#section-4)
- [5. Layout：布局管理](#section-5)
- [6. 发送指令与远程控制](#section-6)
- [7. 历史输出、日志与复制](#section-7)
- [8. 配置与快捷键](#section-8)
- [9. 客户端、状态查询与脚本接口](#section-9)
- [10. 自动化实战](#section-10)
- [11. 快捷键速查](#section-11)


<a id="section-1"></a>

## 1. 基础与帮助

### 1.1 查看版本

```bash
tmux -V
```

### 1.2 查看完整手册

```bash
man tmux
```

### 1.3 列出所有可用命令

```bash
tmux list-commands
```

### 1.4 查看命令的参数

```bash
tmux list-commands split-window
```

### 1.5 查看所有快捷键绑定

```bash
tmux list-keys
```

### 1.6 查看前缀键绑定

```bash
tmux list-keys -T prefix
```

### 1.7 查看服务器信息

```bash
tmux info
```


<a id="section-2"></a>

## 2. Session：会话管理

### 2.1 创建会话并进入

```bash
tmux new-session -s demo
```

### 2.2 后台创建会话

```bash
tmux new-session -d -s demo
```

### 2.3 创建或接入已有会话

```bash
tmux new-session -A -s demo
```

### 2.4 查看全部会话

```bash
tmux list-sessions
```

### 2.5 接入最近使用的会话

```bash
tmux attach-session
```

### 2.6 接入指定会话

```bash
tmux attach-session -t demo
```

### 2.7 接入会话并分离其他客户端

```bash
tmux attach-session -d -t demo
```

### 2.8 分离当前客户端（在 tmux 内的 Shell 执行）

```bash
tmux detach-client
```

### 2.9 分离指定会话的所有客户端

```bash
tmux detach-client -s demo
```

### 2.10 切换当前客户端到指定会话

```bash
tmux switch-client -t demo
```

### 2.11 切换到下一个会话

```bash
tmux switch-client -n
```

### 2.12 切换到上一个会话

```bash
tmux switch-client -p
```

### 2.13 重命名会话

```bash
tmux rename-session -t demo swarm
```

### 2.14 检查会话是否存在（通过退出状态判断）

```bash
tmux has-session -t demo
```

### 2.15 销毁指定会话（会终止其中的程序）

```bash
tmux kill-session -t demo
```

### 2.16 销毁其他会话，保留 demo（危险）

```bash
tmux kill-session -a -t demo
```

### 2.17 销毁整个 tmux 服务器（危险）

```bash
tmux kill-server
```


<a id="section-3"></a>

## 3. Window：窗口管理

### 3.1 在指定会话新建窗口

```bash
tmux new-window -t demo: -n monitor
```

### 3.2 后台新建窗口，不切换焦点

```bash
tmux new-window -d -t demo: -n logs
```

### 3.3 在指定目录创建窗口

```bash
tmux new-window -t demo: -n work -c "$HOME"
```

### 3.4 查看指定会话的窗口

```bash
tmux list-windows -t demo
```

### 3.5 查看全部窗口

```bash
tmux list-windows -a
```

### 3.6 切换到指定窗口

```bash
tmux select-window -t demo:0
```

### 3.7 按名称切换窗口

```bash
tmux select-window -t demo:monitor
```

### 3.8 切换到下一个窗口

```bash
tmux next-window -t demo
```

### 3.9 切换到上一个窗口

```bash
tmux previous-window -t demo
```

### 3.10 切换到上次使用的窗口

```bash
tmux last-window -t demo
```

### 3.11 重命名窗口

```bash
tmux rename-window -t demo:0 monitor
```

### 3.12 交换两个窗口

```bash
tmux swap-window -s demo:0 -t demo:1
```

### 3.13 移动窗口到另一会话的空闲编号

```bash
tmux move-window -s demo:1 -t swarm:5
```

### 3.14 关闭指定窗口（会终止其中的程序）

```bash
tmux kill-window -t demo:1
```


<a id="section-4"></a>

## 4. Pane：分屏与窗格管理

### 4.1 左右分屏

```bash
tmux split-window -h -t demo:0.0
```

### 4.2 上下分屏

```bash
tmux split-window -v -t demo:0.0
```

### 4.3 在左侧创建新窗格

```bash
tmux split-window -hb -t demo:0.0
```

### 4.4 在上方创建新窗格

```bash
tmux split-window -vb -t demo:0.0
```

### 4.5 左右分屏，新窗格占 30%

```bash
tmux split-window -h -l 30% -t demo:0.0
```

### 4.6 在指定目录新建窗格

```bash
tmux split-window -h -c "$HOME" -t demo:0.0
```

### 4.7 后台分屏，不切换焦点

```bash
tmux split-window -hd -t demo:0.0
```

### 4.8 查看指定窗口的窗格

```bash
tmux list-panes -t demo:0
```

### 4.9 查看全部窗格

```bash
tmux list-panes -a
```

### 4.10 选择指定窗格

```bash
tmux select-pane -t demo:0.1
```

### 4.11 向左切换

```bash
tmux select-pane -L
```

### 4.12 向右切换

```bash
tmux select-pane -R
```

### 4.13 向上切换

```bash
tmux select-pane -U
```

### 4.14 向下切换

```bash
tmux select-pane -D
```

### 4.15 切换到上次使用的窗格

```bash
tmux last-pane
```

### 4.16 显示窗格编号

```bash
tmux display-panes
```

### 4.17 最大化或恢复窗格

```bash
tmux resize-pane -Z -t demo:0.0
```

### 4.18 向左调整边界 5 个字符

```bash
tmux resize-pane -L 5
```

### 4.19 向右调整边界 5 个字符

```bash
tmux resize-pane -R 5
```

### 4.20 向上调整边界 5 行

```bash
tmux resize-pane -U 5
```

### 4.21 向下调整边界 5 行

```bash
tmux resize-pane -D 5
```

### 4.22 设置窗格宽度

```bash
tmux resize-pane -t demo:0.0 -x 80
```

### 4.23 设置窗格高度

```bash
tmux resize-pane -t demo:0.0 -y 20
```

### 4.24 交换两个窗格

```bash
tmux swap-pane -s demo:0.0 -t demo:0.1
```

### 4.25 将窗格独立为新窗口

```bash
tmux break-pane -s demo:0.1
```

### 4.26 将另一个窗口的窗格合并到当前窗口

```bash
tmux join-pane -h -s demo:1.0 -t demo:0.0
```

### 4.27 设置窗格标题

```bash
tmux select-pane -t demo:0.0 -T localization
```

### 4.28 关闭指定窗格（会终止其中的程序）

```bash
tmux kill-pane -t demo:0.1
```

### 4.29 关闭其他窗格，保留指定窗格（危险）

```bash
tmux kill-pane -a -t demo:0.0
```


<a id="section-5"></a>

## 5. Layout：布局管理

### 5.1 均匀网格布局

```bash
tmux select-layout -t demo:0 tiled
```

### 5.2 所有窗格左右并排

```bash
tmux select-layout -t demo:0 even-horizontal
```

### 5.3 所有窗格上下排列

```bash
tmux select-layout -t demo:0 even-vertical
```

### 5.4 上方主窗格布局

```bash
tmux select-layout -t demo:0 main-horizontal
```

### 5.5 左侧主窗格布局

```bash
tmux select-layout -t demo:0 main-vertical
```

### 5.6 切换到下一种布局

```bash
tmux next-layout -t demo:0
```

### 5.7 切换到上一种布局

```bash
tmux previous-layout -t demo:0
```

### 5.8 旋转窗格位置

```bash
tmux rotate-window -t demo:0
```


<a id="section-6"></a>

## 6. 发送指令与远程控制

### 6.1 向窗格输入普通文本

```bash
tmux send-keys -t demo:0.0 -l 'ls -la'
```

### 6.2 向窗格发送回车

```bash
tmux send-keys -t demo:0.0 Enter
```

### 6.3 输入并执行一条命令

```bash
tmux send-keys -t demo:0.0 -l 'ls -la' \; send-keys -t demo:0.0 Enter
```

### 6.4 发送 Ctrl+C（通常中断前台程序）

```bash
tmux send-keys -t demo:0.0 C-c
```

### 6.5 发送 Ctrl+D（可能退出 Shell）

```bash
tmux send-keys -t demo:0.0 C-d
```

### 6.6 发送 Ctrl+Z（通常暂停前台程序）

```bash
tmux send-keys -t demo:0.0 C-z
```

### 6.7 发送 Ctrl+L

```bash
tmux send-keys -t demo:0.0 C-l
```

### 6.8 发送 Escape

```bash
tmux send-keys -t demo:0.0 Escape
```

### 6.9 发送上方向键

```bash
tmux send-keys -t demo:0.0 Up
```

### 6.10 发送下方向键

```bash
tmux send-keys -t demo:0.0 Down
```

### 6.11 发送 Tab

```bash
tmux send-keys -t demo:0.0 Tab
```

### 6.12 开启同一窗口的窗格同步输入

```bash
tmux set-window-option -t demo:0 synchronize-panes on
```

### 6.13 关闭同步输入

```bash
tmux set-window-option -t demo:0 synchronize-panes off
```

### 6.14 后台创建运行指定程序的窗口

```bash
tmux new-window -d -t demo: -n monitor 'top'
```

### 6.15 创建直接运行指定程序的窗格

```bash
tmux split-window -h -t demo:0.0 'watch -n 1 date'
```


<a id="section-7"></a>

## 7. 历史输出、日志与复制

### 7.1 进入历史输出查看模式

```bash
tmux copy-mode -t demo:0.0
```

### 7.2 退出历史输出查看模式

```bash
tmux send-keys -t demo:0.0 -X cancel
```

### 7.3 向上滚动一页（Copy Mode 中）

```bash
tmux send-keys -t demo:0.0 -X page-up
```

### 7.4 向下滚动一页（Copy Mode 中）

```bash
tmux send-keys -t demo:0.0 -X page-down
```

### 7.5 打印当前窗格可见输出

```bash
tmux capture-pane -p -t demo:0.0
```

### 7.6 打印全部可用历史输出

```bash
tmux capture-pane -p -S - -t demo:0.0
```

### 7.7 导出全部可用历史到文件

```bash
tmux capture-pane -p -S - -t demo:0.0 > pane.log
```

### 7.8 持续将新输出追加到日志（已开启时不重复开启）

```bash
tmux pipe-pane -o -t demo:0.0 'cat >> ~/tmux-pane.log'
```

### 7.9 停止持续日志记录

```bash
tmux pipe-pane -t demo:0.0
```

### 7.10 清空窗格历史记录（不可恢复）

```bash
tmux clear-history -t demo:0.0
```

### 7.11 捕获窗格内容到 tmux 缓冲区

```bash
tmux capture-pane -t demo:0.0
```

### 7.12 查看复制缓冲区

```bash
tmux list-buffers
```

### 7.13 显示最新复制缓冲区内容

```bash
tmux show-buffer
```

### 7.14 载入文件至复制缓冲区

```bash
tmux load-buffer input.txt
```

### 7.15 保存复制缓冲区到文件

```bash
tmux save-buffer buffer.txt
```

### 7.16 粘贴缓冲区到指定窗格

```bash
tmux paste-buffer -t demo:0.0
```

### 7.17 删除最新复制缓冲区

```bash
tmux delete-buffer
```


<a id="section-8"></a>

## 8. 配置与快捷键

### 8.1 开启鼠标

```bash
tmux set-option -g mouse on
```

### 8.2 关闭鼠标

```bash
tmux set-option -g mouse off
```

### 8.3 设置历史记录容量（主要影响新建窗格）

```bash
tmux set-option -g history-limit 50000
```

### 8.4 设置窗口编号从 1 开始

```bash
tmux set-option -g base-index 1
```

### 8.5 设置窗格编号从 1 开始

```bash
tmux set-window-option -g pane-base-index 1
```

### 8.6 开启窗口自动重新编号

```bash
tmux set-option -g renumber-windows on
```

### 8.7 设置 vi 风格历史查看模式

```bash
tmux set-window-option -g mode-keys vi
```

### 8.8 隐藏状态栏

```bash
tmux set-option -g status off
```

### 8.9 显示状态栏

```bash
tmux set-option -g status on
```

### 8.10 查看全局会话选项

```bash
tmux show-options -g
```

### 8.11 查看全局窗口选项

```bash
tmux show-window-options -g
```

### 8.12 查看指定会话选项

```bash
tmux show-options -t demo
```

### 8.13 查看指定窗口选项

```bash
tmux show-window-options -t demo:0
```

### 8.14 编辑永久配置文件

```bash
nano ~/.tmux.conf
```

### 8.15 重新加载配置文件

```bash
tmux source-file ~/.tmux.conf
```

### 8.16 新增快捷键：Prefix + H 左右分屏

```bash
tmux bind-key H split-window -h
```

### 8.17 移除自定义快捷键 H

```bash
tmux unbind-key H
```


<a id="section-9"></a>

## 9. 客户端、状态查询与脚本接口

### 9.1 列出已连接客户端

```bash
tmux list-clients
```

### 9.2 显示当前窗格 ID

```bash
tmux display-message -p '#{pane_id}'
```

### 9.3 显示当前会话名

```bash
tmux display-message -p '#{session_name}'
```

### 9.4 显示当前窗口编号

```bash
tmux display-message -p '#{window_index}'
```

### 9.5 显示指定窗格信息

```bash
tmux display-message -p -t demo:0.0 '#{pane_id} #{pane_current_command} #{pane_current_path}'
```

### 9.6 列出全部窗格的 ID、位置和当前程序

```bash
tmux list-panes -a -F '#{pane_id} #{session_name}:#{window_index}.#{pane_index} #{pane_current_command}'
```

### 9.7 通过稳定的窗格 ID 选择窗格（%0 为示例）

```bash
tmux select-pane -t %0
```

### 9.8 创建窗格并输出其 ID

```bash
tmux split-window -h -P -F '#{pane_id}' -t demo:0.0
```

### 9.9 创建独立 socket 的会话

```bash
tmux -L lab new-session -d -s demo
```

### 9.10 查看独立 socket 的会话

```bash
tmux -L lab list-sessions
```

### 9.11 连接独立 socket 的会话

```bash
tmux -L lab attach-session -t demo
```

<a id="section-10"></a>

## 10. 自动化实战

以下代码块是完整流程或配置示例，而不是单条命令速查。请按需使用。

### 10.1 创建四分屏工作空间

此脚本使用稳定的窗格 ID，不依赖编号设置。要求 `tmux_demo` 会话尚不存在；如果创建失败，脚本会停止。最后的 attach 需交互式终端，纯后台工具可删除最后一行。

```bash
#!/usr/bin/env bash
set -e
p0=$(tmux new-session -d -s tmux_demo -n work -P -F '#{pane_id}')
p1=$(tmux split-window -h -t "$p0" -P -F '#{pane_id}')
p2=$(tmux split-window -v -t "$p0" -P -F '#{pane_id}')
p3=$(tmux split-window -v -t "$p1" -P -F '#{pane_id}')
tmux select-layout -t tmux_demo:work tiled
tmux send-keys -t "$p0" -l 'watch -n 1 date'
tmux send-keys -t "$p0" Enter
tmux send-keys -t "$p1" -l 'top'
tmux send-keys -t "$p1" Enter
tmux attach-session -t tmux_demo
```

### 10.2 推荐的 ~/.tmux.conf 配置

保留默认前缀 Ctrl+B 和默认编号，不影响前文示例。历史容量主要对新建窗格生效。

```tmux
set -g mouse on
set -g history-limit 50000
set -g renumber-windows on
```

### 10.3 从另一台电脑通过 SSH 执行预设命令

将 `user@server` 替换为真实登录信息，并确保是创建会话的同一 Linux 用户。

```bash
ssh user@server 'tmux list-sessions'
```

### 10.4 通过 SSH 直接接入会话

```bash
ssh -t user@server 'tmux attach-session -t demo'
```

<a id="section-11"></a>

## 11. 快捷键速查

默认前缀：先按 Ctrl+B，松开后再按下表中的键。

| 按键 | 功能 |
| --- | --- |
| d | 分离客户端 |
| s | 选择会话 |
| c | 创建窗口 |
| n / p | 下一个 / 上一个窗口 |
| 0–9 | 按编号选择窗口 |
| w | 选择窗口 |
| , | 重命名窗口 |
| % | 左右分屏 |
| " | 上下分屏 |
| 方向键 | 切换窗格 |
| o | 循环切换窗格 |
| q | 显示窗格编号 |
| z | 最大化 / 恢复窗格 |
| x | 关闭窗格（需确认） |
| & | 关闭窗口（需确认） |
| Space | 切换布局 |
| [ | 进入历史查看模式 |
| ] | 粘贴缓冲区 |
| : | 进入 tmux 命令栏 |
| ? | 查看快捷键 |

## 官方资料

- [tmux 官网](https://tmux.app/)
- [官方 Getting Started](https://github.com/tmux/tmux/wiki/Getting-Started)
- [官方源码及手册](https://github.com/tmux/tmux)
