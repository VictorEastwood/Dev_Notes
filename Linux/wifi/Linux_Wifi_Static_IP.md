# Linux｜将 WiFi 固定为 192.168.31.129

适用于 NetworkManager。仅修改 `Xiaomi_AX6000` 的 IPv4 配置，保留 IPv6 和有线配置。本例固定当前地址，网关与 DNS 均为 `192.168.31.1`。

## 1. 核对现有参数

```bash
nmcli -f GENERAL.CONNECTION,GENERAL.HWADDR,IP4 device show wlan0
nmcli -g ipv4.method,ipv4.addresses connection show "Xiaomi_AX6000"
```

若已是 `manual` 和 `192.168.31.129/24`，直接跳到第 3 步。其他网络应替换连接名、地址、前缀、网关和 DNS。建议在路由器中将该地址保留给无线 MAC `48:5A:B6:B4:1B:59`，避免 DHCP 重复分配。

## 2. 将 DHCP 改为静态地址

仅当原配置为自动获取地址和 DNS 时使用以下回退命令。通过 SSH 操作时先启动 4 分钟回退计时器，确认显示 `active` 再修改。若失联，设备会恢复 DHCP，地址可能变化。

```bash
sudo systemd-run --unit=wifi-ip-rollback --on-active=4min --timer-property=AccuracySec=1s \
  /bin/sh -ec 'nmcli con modify "Xiaomi_AX6000" ipv4.method auto ipv4.addresses "" ipv4.gateway "" ipv4.dns ""; nmcli con up "Xiaomi_AX6000" ifname wlan0'
systemctl is-active wifi-ip-rollback.timer
```

```bash
sudo nmcli connection modify "Xiaomi_AX6000" \
  ipv4.method manual ipv4.addresses 192.168.31.129/24 \
  ipv4.gateway 192.168.31.1 ipv4.dns 192.168.31.1
sudo nmcli device reapply wlan0
```

## 3. 验证并取消回退

```bash
ip -4 address show dev wlan0
ip -4 route show dev wlan0
nmcli -g ipv4.method,ipv4.addresses,ipv4.gateway,ipv4.dns connection show "Xiaomi_AX6000"
getent ahostsv4 www.baidu.com | head -1
```

确认地址为 `192.168.31.129/24`，默认路由含 `proto static`，域名可解析。在另一台电脑新开终端执行 `ssh cat@192.168.31.129`。

**若第 2 步启动了计时器，登录成功后务必在 4 分钟内在开发板上取消回退。**

```bash
sudo systemctl stop wifi-ip-rollback.timer
systemctl is-active wifi-ip-rollback.timer
```

预期为 `inactive`。NetworkManager 已保存设置，无需重启。
