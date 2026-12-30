# Linux 命令行｜扫描并连接 WiFi

适用于由 NetworkManager 管理无线网卡的 Linux。示例接口为 `wlan0`，WiFi 名称（SSID）为 `Xiaomi_AX6000`，加密方式为 WPA2。请按实际情况替换。

## 1. 找到无线接口

```bash
systemctl is-active NetworkManager
nmcli device status
nmcli radio
```

确认服务为 `active`，找到类型为 `wifi` 的接口。若为 `unmanaged`，先核对系统的网络管理方式。通过 SSH 操作时保留有线连接，避免重启网络服务。

## 2. 开启、扫描、连接

```bash
sudo nmcli radio wifi on
nmcli -f SSID,CHAN,SIGNAL,SECURITY device wifi list ifname wlan0 --rescan yes
```

若 `WIFI-HW` 为 `disabled`，先检查硬件开关。本例开发板见 [LubanCat-1 GPIO 教程](Linux_Lubuncat_Wifi_GPIO.md)。

首次连接时执行以下命令，在提示符内输入密码，避免写入命令历史。

```bash
sudo nmcli --ask device wifi connect "Xiaomi_AX6000" ifname wlan0
sudo nmcli connection modify "Xiaomi_AX6000" connection.autoconnect yes
```

已有配置时可直接执行 `sudo nmcli connection up "Xiaomi_AX6000" ifname wlan0`。若配置名与 SSID 不同，以 `nmcli connection show` 的 `NAME` 列为准。已连接时无需重复激活。

## 3. 验证无线连接

```bash
nmcli -f GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS,IP4.GATEWAY device show wlan0
curl -4 --interface wlan0 --noproxy '*' --max-time 8 -sS -o /dev/null -w 'HTTP %{http_code}  IP %{local_ip}\n' https://www.baidu.com/
```

状态应为 `connected`，且已获取 IPv4 地址。第二条命令通过无线接口测试外网，避免误用有线连接。需要固定地址时，继续阅读[固定 IP 教程](Linux_Wifi_Static_IP.md)。
