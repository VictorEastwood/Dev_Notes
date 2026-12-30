# LubanCat-1｜解除 WiFi 硬件禁用

仅适用于本例的 LubanCat-1（RK3566）、RTL8188EE（10ec:8179）和 libgpiod 1.x。设备树将 PCIe 的 `disable-gpios` 接到 `GPIO0_A6`。本板默认下拉会禁用无线，改为**输入弱上拉**即可恢复。其他板型请勿照搬引脚号。

## 1. 确认是否需要修复

```bash
nmcli radio
cat /sys/class/net/wlan0/phy80211/rfkill*/hard
systemctl is-enabled lubancat-wifi-bias.service
```

若 `hard` 为 `0` 且服务已启用，直接[连接 WiFi](Linux_Wifi_Cli.md)。若为 `1`，继续检查。找不到 `wlan0` 时先检查网卡和驱动。

## 2. 核对引脚并临时启用

```bash
tr '\0' '\n' < /proc/device-tree/compatible
lspci -nn | grep -i '10ec:8179'
od -An -tx1 /proc/device-tree/pcie@fe260000/disable-gpios
od -An -tx1 /sys/bus/gpio/devices/gpiochip0/of_node/phandle
sudo gpioinfo 0 | grep -E 'line +6:'
```

确认前一个 `od` 的前 4 字节与后一个一致，余下为 `00 00 00 06 00 00 00 00`，且第 6 号线为 `unused input`。不匹配就停止。

```bash
sudo gpioget -B pull-up 0 6
sudo nmcli radio wifi on
sleep 2
nmcli radio
```

预期读到 `1`，且 `WIFI-HW` 和 `WIFI` 均为 `enabled`。若仍禁用，先排查引脚和驱动，勿强制输出电平。

## 3. 开机自动上拉

本机已安装以下服务。新装系统时运行一次，已有同名服务时先用 `systemctl cat lubancat-wifi-bias.service` 核对。

```bash
sudo tee /etc/systemd/system/lubancat-wifi-bias.service >/dev/null <<'EOF'
[Unit]
Description=LubanCat-1 RTL8188EE Mini PCIe wireless enable (GPIO0_A6 input pull-up)
After=systemd-udev-trigger.service
ConditionPathExists=/dev/gpiochip0
ConditionPathExists=/proc/device-tree/pcie@fe260000/disable-gpios

[Service]
Type=oneshot
ExecCondition=/usr/bin/grep -aqxFz embedfire,lubancat-1 /proc/device-tree/compatible
ExecCondition=/usr/bin/grep -qxF PCI_ID=10EC:8179 /sys/bus/pci/devices/0000:01:00.0/uevent
ExecCondition=/usr/bin/python3 -c "from pathlib import Path; import sys; p=Path('/sys/bus/gpio/devices/gpiochip0/of_node/phandle').read_bytes(); d=Path('/proc/device-tree/pcie@fe260000/disable-gpios').read_bytes(); sys.exit(0 if len(p)==4 and d==p+bytes.fromhex('00000006 00000000') else 1)"
ExecStart=/bin/sh -ec 'test "$(/usr/bin/gpioget -B pull-up 0 6)" = 1'
RemainAfterExit=yes
NoNewPrivileges=yes

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now lubancat-wifi-bias.service
systemctl is-active lubancat-wifi-bias.service
```

预期为 `active`。下次开机用 `nmcli radio` 复核。要取消开机上拉，执行 `sudo systemctl disable lubancat-wifi-bias.service`，当前引脚状态保留至重启。
