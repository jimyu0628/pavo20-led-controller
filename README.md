# Pavo20-LED · 幻彩灯带控制板

一块用 **ESP32-C3 SuperMini** 做的穿越机 WS2812 灯带控制板：接上飞控就跟着 Betaflight 的灯效跑、也能被遥控开关一键关灯；不接飞控就是一块独立的灯带控制器。

> **当前发布版 1.3.08（2026-12-23）· 开发中 1.3.09** ｜ 硬件：ESP32-C3 SuperMini + WS2812B 灯带 ｜ 固件：ESP-IDF 原生（不是 WLED、不是 Arduino）
>
> 完整说明在 **[`docs/安装使用说明.md`](docs/安装使用说明.md)**（用户手册）、**[`docs/开发说明手册.md`](docs/开发说明手册.md)**（开发/排障）与 **[`CHANGELOG.md`](CHANGELOG.md)**（从 1.0.01 起的版本更新日志，每版同步维护）。本页只做速查。

---

## 一、它能做什么

| 能力 | 说明 |
|---|---|
| 10 种灯效 | 模式 0 = 显示飞控发来的灯效；1~9 = 本地灯效（常亮/呼吸/跑马灯/爆闪/彩虹…）；彩虹类以所选颜色为灯带起始色 |
| 接飞控 | 所有模式的亮灭都受遥控 **LEDLOW** 控制；拨两个来回接管，**掉电不记忆**（每次上电重新拨，防误关灯） |
| 不接飞控 | 独立工作，模式 1~9 本地跑；模式 0 全黑 + 最后一颗每 2 秒暗蓝心跳（「在等飞控」，不是坏了） |
| 单键操作 | 板载 BOOT 键：单击换模式、双击换色、三击换速、长按 0.8s 换亮度、长按 3s 标定灯数 |
| 网页控制 | 手机连热点调亮度/速度/颜色/灯带长度，**一改即刻生效**；颜色「自选」弹圆形全彩盘，灭灯把亮度拖到 0 |
| 调 Betaflight | 手机 App 走**蓝牙**、电脑配置器走 **TCP `tcp://192.168.4.1:5761`**，都是透传给飞控的真实参数 |
| 无线 OTA | 网页上传 `firmware.bin` 升级，失败自动回滚 |

无线默认**关着**（免得干扰 2.4G 遥控）：**5 秒内断电再上电两次**，热点和蓝牙广播一起打开，灯带蓝色慢闪即成功。

---

## 二、接线（6 个连接）

![接线引脚图](docs/接线图.png)

| # | 从 | 到 | 什么时候必须接 |
|---|---|---|---|
| ① | 5V 电源（飞控 BEC 或 DC-DC，**3A 起**） | 板子 5V + 灯带 5V | 必须 |
| ② | GND | 板子 + 灯带 + **飞控** + 电源 | 必须（共地） |
| ③ | 飞控 **LED_STRIP** 焊盘 | 板子 **GPIO4** | 要飞控控灯、模式 0 |
| ④ | 板子 **GPIO3** | 灯带 **DIN** | 必须 |
| ⑤ | 板子 **GPIO6（TX）** | 飞控空闲 UART 的 **RX** | 手机蓝牙 / 电脑 TCP 调参 |
| ⑥ | 飞控同一 UART 的 **TX** | 板子 **GPIO7（RX）** | 同上 |

**引脚约定**：`GPIO3` = 灯带数据输出、`GPIO4` = 飞控灯带信号输入、`GPIO6/GPIO7` = 飞控 UART1（调参透传，**必须 TX↔RX 交叉**）、`GPIO9` = BOOT 按键。
**`GPIO20 / GPIO21` 是板载 USB 串口，禁止接飞控**（接了会和电脑串口互拉，WiFi/蓝牙会莫名异常）。

几条硬要求：**共地**（飞控/板子/灯带/电源四处连一起）、**5V 与 GND 别接反**（反了烧灯珠）、信号线 **<10cm** 且远离电机线、55 颗全白约 **3.3A**（USB 口带不动，裸测先接 10~15 颗）。

---

## 三、刷机

**首次安装 / 救砖（USB）**

1. Chrome / Edge 打开 <https://esptool.spacehuhn.com/>
2. Connect → 选板子的串口（按住 BOOT 再插 USB 更稳）
3. 加载 **`merged.bin`**，地址**只填 `0x0`、只留这一个槽**（把页面默认的 0x1000/0x8000/0xe000/0x10000 删掉）
4. Program，等写完自动重启

> ⚠️ 刷 0x0 只能用 `merged.bin`。`firmware.bin` 是纯应用镜像，刷到 0x0 会盖掉 bootloader → 灯全灭、热点消失；用 merged.bin 重刷即可恢复。

**日常升级（无线 OTA）**：双击上电开无线 → 网页「设备」页选 **`firmware.bin`** → 开始升级（过程不能断电）。

**固件从哪来**：本地 `dist/1.3.08-{merged,firmware}.bin`，或 GitHub Release [`v1.3.08`](https://github.com/jimyu0628/pavo20-led-controller/releases/tag/v1.3.08) 附件。

---

## 四、编译

```bash
python -m platformio run -d D:/MyProg/Pavo20-LED
```

产物在 `.pio/build/esp32-c3/`：`firmware.bin`（OTA 用）、`bootloader.bin`、`partitions.bin`、`ota_data_initial.bin`。
构建前会自动运行 `scripts/apply_rmt_patch.py`，给 ESP-IDF 5.3.1 的 RMT RX 驱动打上官方 5.3.4 崩溃补丁（本地与 GitHub Actions 共用、幂等；diff 原件在 `patches/`，详见开发手册 §5.2.1）。
`merged.bin` 由这四段按 `0x0 / 0x8000 / 0x9000 / 0x10000` 合成，命令与「本机缺 pyserial 时的纯 Python 兜底」见开发手册 **§5.3**。版本号唯一来源是 `src/ota.cpp` 的 `OTA_VER`，改功能必须同步升号并追加 [`CHANGELOG.md`](CHANGELOG.md) 与开发手册 §8（维护规则见 `CHANGELOG.md` 文末）。

---

## 五、文档

| 文件 | 内容 |
|---|---|
| [`CHANGELOG.md`](CHANGELOG.md) | **版本更新日志**：1.0.01 ~ 1.3.08 每版改了什么 + 以后每版的维护规则 |
| [`docs/安装使用说明.md`](docs/安装使用说明.md) | **用户手册**：接线、按键、灯效、遥控接管、无线调参、升级、常见问题 |
| [`docs/开发说明手册.md`](docs/开发说明手册.md) | **开发手册**：架构、引脚、报文、版本日志 §8、解码/握手/判灭三个专题（§8.6~8.9） |
| [`docs/项目移交总结.md`](docs/项目移交总结.md) | 完整技术交接与历史遗留问题 |
| [`docs/接线图.png`](docs/接线图.png) / [`docs/接线引脚图.svg`](docs/接线引脚图.svg) | 接线引脚图（源文件 + 位图） |

---

## 六、目录

```
src/            固件源码（main / led_out / fc_input / effects / web_page / wifi_cfg / ble_uart / msp_tcp / ota）
docs/           用户手册、开发手册、接线图
dist/           本地固件产物（不入库）
tools/          本地调试脚本（preview_web.py 不开板子看网页、hs_sim.py 握手状态机回归）
.github/        GitHub Actions 云端编译
partitions_ota.csv  双分区布局（ota_0 / ota_1 + otadata）
```
