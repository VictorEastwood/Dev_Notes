# Jetson 上的 Clash Verge TUN 模式配置与排障

> 2026-12-30 实测。Jetson `192.168.31.51` 已完成修复，日常只需操作 **Tun Mode** 开关。下文的安装步骤用于重装、迁移或排障。

## 1. 日常使用

在 Clash Verge 的 **Home → Network Settings → Tun Mode** 页面，点击下方 **Tun Mode** 右侧的开关。选中上方的蓝色标签仅切换面板，以下方开关和状态文字为准。

- **下载前**打开开关，确认显示 `TUN Mode Enabled`。当前使用 Rule 模式，具体网站走代理还是直连由订阅规则决定。
- **下载后**关闭开关，确认显示 `TUN Mode Disabled`。切换可能中断已有下载，建议等下载结束再关。
- **平时**保持 TUN 和 System Proxy 关闭。无需停止 Clash Verge 后台服务。

点击开关旁的齿轮，保留以下设置，修改后点 **Save**。

| 界面选项 | 本机设置 | 说明 |
| --- | --- | --- |
| Tun Stack | Mips | 已验证可用 |
| Device Name | `Mihomo` | 区分大小写，必须与 systemd 设备名称一致 |
| Auto Route | **关闭** | 由下文的路由服务接管 IPv4 路由 |
| Auto Detect Interface | **开启** | 让 Mihomo 识别实际联网出口 |
| Auto Redirect / Strict Route | 均关闭 | 保留本机原有设置 |
| DNS Hijack / MTU | `any:53` / `1500` | 保留本机原有设置 |

**影响范围**：本方案只处理 IPv4。开启后，Jetson 本机各程序的公网 IPv4 流量通常都会进入 Mihomo。当前局域网 `192.168.31.0/24` 保留直连。其他内网网段、容器、VPN 或经 Jetson 转发的流量需单独核对路由。本机实测时 IP 转发已关闭，未改动路由器、内核、静态 IP 或系统 SELinux 设置。

## 2. 两个独立问题

实测环境为 Ubuntu 22.04.5 LTS、Jetson Linux R36.4.7、`5.15.148-tegra`（aarch64）、Clash Verge Rev 2.5.8、Mihomo 1.19.32，桌面用户为 `nvidia`。以下命令均在 **Jetson** 上执行。

| 现象 | 本机原因 | 处理 |
| --- | --- | --- |
| 安装服务时报 `SELinux executable labeling failed`，并提示 `can't apply partial context to unlabeled file` | 内核提供 SELinux 接口，但未加载策略。安装器调用 `chcon` 给无标签文件设置 `bin_t` 时失败 | 在仅供安装器使用的独立挂载命名空间内安装服务 |
| 服务安装成功，打开 TUN 仍报 `cleanup rules: operation not supported`，有时出现 `add route 0: file exists` | 内核支持 TUN，但缺少 IPv4 策略路由支持，Mihomo 自动路由无法按预期工作 | 关闭内置 Auto Route，按网卡生命周期添加和删除两条 IPv4 路由 |

### 先检查，再决定是否修复

```bash
uname -r
head -1 /etc/nv_tegra_release
dpkg-query -W clash-verge
/usr/bin/verge-mihomo -v
systemctl is-active clash-verge-service
ls -l /dev/net/tun
zgrep -E 'CONFIG_(TUN=|IP_ADVANCED_ROUTER|IP_MULTIPLE_TABLES|IPV6_MULTIPLE_TABLES)' /proc/config.gz
ip -4 rule
ip -4 route
findmnt /sys/fs/selinux
cat /sys/fs/selinux/enforce
ls -A /sys/fs/selinux/class | wc -l
sudo head -c 1 /sys/fs/selinux/policy | wc -c
ls -Zd /usr/bin/clash-verge-service /var/lib/clash-verge-service
```

本机 `CONFIG_TUN=y`，`CONFIG_IP_ADVANCED_ROUTER` 未启用，`ip -4 rule` 返回 `Operation not supported`。隔离测试中关闭 Auto Route 后可以创建 TUN 网卡。若其他机器支持策略路由且内置 Auto Route 正常，可跳过自定义路由服务。

本机 SELinux 的 `enforce` 为 `0`，策略类数量为零，读取策略报 `Invalid argument`，文件标签显示 `?`。**单凭 `enforce=0` 不能判断未加载策略。** 已加载策略、处于强制模式或状态不明确时，不要使用第 4 节的安装命令，应按目标系统的 SELinux 策略修复标签。

## 3. 备份

先关闭 TUN，确认 SSH 对端走物理网卡。以下示例以本次 SSH 客户端 `192.168.31.219` 为例，换机器时请用实际地址。使用桌面用户执行，不要在 root 的主目录下备份。

```bash
ip -4 route get 192.168.31.219
cvdir="$HOME/.local/share/io.github.clash-verge-rev.clash-verge-rev"
backup="$HOME/.local/state/clash-verge-jetson/$(date +%Y%m%d-%H%M%S)"
mkdir -p -m 700 "$backup"
install -m 600 "$cvdir/config.yaml" "$cvdir/verge.yaml" "$backup/"
ip -4 route > "$backup/routes.before"
printf '备份目录 %s\n' "$backup"
```

本次修复前的备份位于 `/home/nvidia/.local/state/clash-verge-jetson/20261230-192418/`，包含 `config.yaml`、`verge.yaml` 和 `routes.before`。配置可能含敏感信息，请勿公开上传。

## 4. 修复 Clash Verge 官方服务安装错误

**服务已运行时跳过本节。** 仅在确认出现第 2 节相同的 SELinux 状态和安装错误后执行。先从托盘完全退出 Clash Verge，以免旧的用户态核心占用端口。

```bash
sudo unshare --mount --propagation private /bin/sh -ec '
    umount /sys/fs/selinux
    test ! -e /sys/fs/selinux/enforce
    exec /usr/bin/clash-verge-service-install
'
```

这里的 `umount` 只影响安装进程的私有挂载命名空间。不要单独在主系统执行它，也无需修改启动参数或关闭 SELinux。安装器写入的服务文件会保留。

```bash
findmnt /sys/fs/selinux
systemctl is-enabled clash-verge-service
systemctl is-active clash-verge-service
test -S /run/clash-verge-service/service.sock && echo 'IPC socket OK'
sudo journalctl -u clash-verge-service -n 20 --no-pager
```

预期原系统仍挂载 `selinuxfs`，服务为 `enabled`、`active`，IPC 套接字存在。重新打开 Clash Verge，在日志中确认 `Core running mode changed: NotRunning -> Service`。若仍显示 `Sidecar`，先完全退出再重开，检查服务日志。

## 5. 配置由 UI 控制的 IPv4 路由

先按第 1 节保存设置，保持 **Tun Mode 关闭**。以下两个文件与本次部署内容一致。若目标路径已有自定义文件，先备份并对比。换用户时同时修改脚本中的 `/home/nvidia/` 和服务中的 `User=nvidia`。

### 工作原理

- 打开 TUN 后，Linux 创建 `Mihomo` 设备。systemd 按设备依赖启动路由服务，先以桌面用户读取 `verge.yaml`，确认 `enable_tun_mode: true`，再等待 TUN 网卡取得 IPv4 地址。
- 服务添加 `0.0.0.0/1` 和 `128.0.0.0/1`。两条路由覆盖 IPv4 地址空间。按最长前缀匹配，现有的 `192.168.31.0/24` 比 `/1` 更具体，局域网和同网段 SSH 仍走 Wi-Fi。原默认网关 `192.168.31.1` 一直保留。
- 关闭 TUN 或核心异常退出时，网卡消失，内核清除关联路由，systemd 同步停止路由服务。若 UI 仍开启，官方服务自动拉起核心后，路由会随网卡重新建立。单独关闭 GUI 窗口可能只是最小化到托盘，不能代替关闭 TUN。

### 安装脚本和 systemd 单元

以下代码可整段复制到 Jetson 终端。脚本只管理 `Mihomo` 上 metric 为 `77` 的两条路由。

```bash
sudo install -m 0755 -o root -g root /dev/stdin /usr/local/sbin/clash-verge-tun-routes <<'ROUTES'
#!/bin/sh
# Jetson lacks CONFIG_IP_MULTIPLE_TABLES. Keep the default route for bound sockets.
set -eu
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
dev=Mihomo
iface=/sys/class/net/$dev
route() { ip -4 route "$1" "$2" dev "$dev" metric 77; }
drop() { route del 0.0.0.0/1 2>/dev/null || :; route del 128.0.0.0/1 2>/dev/null || :; }
case "$1" in
  stop) drop; exit 0 ;;
  wanted)
    # Run as the desktop user. Ignore a stale device recreated after UI shutdown.
    file=/home/nvidia/.local/share/io.github.clash-verge-rev.clash-verge-rev/verge.yaml
    i=0
    while [ "$i" -lt 25 ] && [ -d "$iface" ]; do
        if [ -f "$file" ] && grep -qx 'enable_tun_mode: true' "$file"; then exit 0; fi
        i=$((i+1))
        sleep 0.1
    done
    exit 1 ;;
  start) ;;
  *) exit 2 ;;
esac
i=0
while [ "$i" -lt 60 ]; do
    if [ -r "$iface/tun_flags" ] && [ "$(cat "$iface/type")" = 65534 ] &&
        ip -4 -o addr show dev "$dev" up | grep -q ' inet '; then break; fi
    i=$((i+1))
    sleep 0.1
done
[ "$i" -lt 60 ] || { echo 'Mihomo TUN is not ready' >&2; exit 1; }
ip -4 route show default | grep -q '^default .*dev ' || { echo 'No physical default route' >&2; exit 1; }
route add 0.0.0.0/1
if ! route add 128.0.0.0/1; then
    route del 0.0.0.0/1 || :
    exit 1
fi
ROUTES
sudo install -m 0644 -o root -g root /dev/stdin /etc/systemd/system/clash-verge-tun-routes.service <<'UNIT'
[Unit]
Description=IPv4 split default routes for the Clash Verge Mihomo TUN
BindsTo=sys-subsystem-net-devices-Mihomo.device
After=sys-subsystem-net-devices-Mihomo.device
StartLimitIntervalSec=0

[Service]
Type=oneshot
RemainAfterExit=yes
User=nvidia
ExecCondition=/usr/local/sbin/clash-verge-tun-routes wanted
ExecStart=!/usr/local/sbin/clash-verge-tun-routes start
ExecStop=!/usr/local/sbin/clash-verge-tun-routes stop
TimeoutStartSec=10
CapabilityBoundingSet=CAP_NET_ADMIN
NoNewPrivileges=yes
ProtectHome=read-only
ProtectSystem=strict
PrivateTmp=yes

[Install]
WantedBy=sys-subsystem-net-devices-Mihomo.device
UNIT
```

### 检查并启用设备触发

```bash
sudo sh -n /usr/local/sbin/clash-verge-tun-routes
sudo systemd-analyze verify /etc/systemd/system/clash-verge-tun-routes.service
sudo systemctl daemon-reload
sudo systemctl enable clash-verge-tun-routes.service
systemctl show sys-subsystem-net-devices-Mihomo.device -p Wants -p ActiveState
```

关闭 TUN 时设备尚不存在，首次启用可能提示 `non-existent unit`。确认 `Wants=clash-verge-tun-routes.service`，随后在 UI 开启 TUN 验证。**无需执行 `enable --now` 或手动启动路由服务。** 本机已有 systemd 的网卡设备规则，无需额外安装 udev 规则。

## 6. 用 UI 验收

先在两个终端持续检查网关和 SSH 客户端。分别执行以下命令，若客户端不响应 ICMP，可用实际 SSH 会话和路由查询交叉检查。

```bash
ping -n -i 0.5 -w 300 192.168.31.1
```

```bash
ping -n -i 0.5 -w 300 192.168.31.219
```

在 UI 依次执行 **开启 → 关闭 → 再次开启 → 再次关闭**。每次切换等待约 2 至 3 秒，然后执行：

```bash
systemctl is-active clash-verge-service
systemctl is-active clash-verge-tun-routes
ip -br addr show Mihomo
ip -4 route
ip -4 route get 1.1.1.1
ip -4 route get 192.168.31.219
curl --noproxy '*' -4 -sS --max-time 12 -o /dev/null \
  -w 'HTTP=%{http_code} source=%{local_ip}\n' https://www.baidu.com/
```

| 检查项 | TUN 开启 | TUN 关闭 |
| --- | --- | --- |
| 官方服务 `clash-verge-service` | active | active |
| 路由服务 `clash-verge-tun-routes` | active (exited)，一次性脚本已成功执行 | inactive，正常待机 |
| `Mihomo` 网卡 | 本机为 `198.18.0.1/30` | 提示设备不存在，符合预期 |
| 公网 IPv4 路由 | `dev Mihomo`，可见两条 `/1` | 经 `192.168.31.1`，无两条 `/1` |
| SSH 客户端路由 | `dev wlP1p1s0` | `dev wlP1p1s0` |
| HTTPS 本地源地址 | `198.18.0.1` | `192.168.31.51` |

`--noproxy '*'` 可排除终端显式 HTTP 代理的干扰。请求经过 TUN 后仍可能被规则判定为 DIRECT，可在 Clash 的 Connections 中核对实际出口。

**开启时**再测试下载站点和网卡流量：

```bash
curl --noproxy '*' -4 -sS --max-time 15 -o /dev/null \
  -w 'GitHub HTTP=%{http_code} source=%{local_ip}\n' https://github.com/
ip -s link show Mihomo
```

**关闭后**对照修复前的路由表，并单独检查本地代理。下面使用本次备份路径，重新部署时换成自己的目录。

```bash
backup="$HOME/.local/state/clash-verge-jetson/20261230-192418"
ip -4 route | diff -u "$backup/routes.before" -
curl --noproxy '' --proxy http://127.0.0.1:7897 -sS --max-time 12 \
  -o /dev/null -w '本地代理 HTTP=%{http_code}\n' https://www.baidu.com/
```

路由比较没有输出表示完全一致。若 Wi-Fi 切换或 DHCP 更新，核对差异是否由联网环境变化引起。

### 本机验收记录

- 在 Jetson 的独立图形会话中实际点击 Clash Verge 开关，多轮开关均成功。完成后已恢复原桌面应用，TUN 与系统代理均关闭。
- 开启时百度、GitHub 和 example.com 最终均返回 HTTP 200。GitHub 首次出现过一次 TLS 错误，后续多次复测通过。
- 连续 5 分钟内，网关和 SSH 客户端分别发送 599 个 ICMP 请求，各收到 599 个响应，均为零丢包。
- 模拟 Mihomo 核心异常退出时，网卡和两条路由随即消失，原默认路由生效。开关仍处于开启状态时，官方服务自动重启核心，路由随之恢复。
- 关闭并重启 Clash Verge 后，IPv4 路由表与备份一致，直连和本地代理均返回 HTTP 200。未重启整机，未逐项测试其他应用或其他网段。

## 7. 常见问题与回滚

### 开关亮了，但外网流量没有进入 Mihomo

```bash
cvdir="$HOME/.local/share/io.github.clash-verge-rev.clash-verge-rev"
grep '^enable_tun_mode:' "$cvdir/verge.yaml"
grep -E '^  (auto-route|auto-detect-interface|device):' "$cvdir/config.yaml"
systemctl status clash-verge-tun-routes --no-pager
sudo journalctl -u clash-verge-tun-routes -u clash-verge-service -n 40 --no-pager
ip -4 route show dev Mihomo
```

检查设备名大小写、用户目录及 Auto Route。若更新或重置配置后恢复了 Auto Route，先关闭 TUN，重新保存第 1 节设置，再打开 TUN。若提示路由冲突，先核对其他 VPN 或已有的 `/1` 路由，不要清空整张路由表。

### 临时恢复直连

优先从 UI 关闭 TUN，同时确认系统代理和终端代理环境变量符合预期。若 UI 无响应，可先停止自定义路由服务：

```bash
sudo systemctl stop clash-verge-tun-routes.service
ip -4 route
ip -4 route get 192.168.31.219
```

停止服务只移除本方案添加的路由。若 TUN 仍开启，网卡重新出现时可能再次触发服务。

### 彻底撤销自定义路由方案

先在 UI 关闭 TUN 并从托盘完全退出 Clash Verge，再执行以下命令。它们会禁用路由服务，并将本次新增的两个文件移到单独目录，保留官方服务。

```bash
save="/var/backups/clash-verge-tun-$(date +%Y%m%d-%H%M%S)"
sudo install -d -m 700 "$save"
sudo systemctl disable --now clash-verge-tun-routes.service
sudo mv /etc/systemd/system/clash-verge-tun-routes.service "$save/"
sudo mv /usr/local/sbin/clash-verge-tun-routes "$save/"
sudo systemctl daemon-reload
ip -4 route
```

若还需恢复修复前的应用设置，先备份当前配置。恢复旧文件会覆盖之后对这两个文件的修改，并重新打开原先不兼容的 Auto Route。原内核上请保持 TUN 关闭。

```bash
cvdir="$HOME/.local/share/io.github.clash-verge-rev.clash-verge-rev"
backup="$HOME/.local/state/clash-verge-jetson/20261230-192418"
current="$HOME/.local/state/clash-verge-jetson/before-rollback-$(date +%Y%m%d-%H%M%S)"
mkdir -p -m 700 "$current" &&
  install -m 600 "$cvdir/config.yaml" "$cvdir/verge.yaml" "$current/" &&
  install -m 600 "$backup/config.yaml" "$backup/verge.yaml" "$cvdir/"
```

重新启动 Clash Verge，按第 6 节检查关闭状态。不要把 `routes.before` 当成命令脚本执行。
