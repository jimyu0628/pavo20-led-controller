# -*- coding: utf-8 -*-
"""生成微信宣传图（HTML -> PNG，经 Edge 无头截图）。
运行：python docs/宣传素材/gen_posters.py
"""
import os, subprocess, shutil

HERE = os.path.dirname(os.path.abspath(__file__))
TMP = os.path.join(HERE, "_tmp")
os.makedirs(TMP, exist_ok=True)

EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
if not os.path.exists(EDGE):
    EDGE = r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"

CSS = r"""
*{margin:0;padding:0;box-sizing:border-box}
html,body{width:750px;height:1000px;overflow:hidden}
body{font-family:"Microsoft YaHei","PingFang SC","Noto Sans CJK SC",sans-serif;
 background:linear-gradient(160deg,#0b1020 0%,#121a33 45%,#0b1020 100%);color:#eaf0ff}
.page{width:750px;height:1000px;padding:56px 56px 48px;position:relative;display:flex;flex-direction:column}
.page:after{content:"";position:absolute;left:0;right:0;bottom:0;height:8px;
 background:linear-gradient(90deg,#38bdf8,#a78bfa,#f472b6,#fbbf24)}
.tag{display:inline-block;font-size:19px;letter-spacing:2px;color:#7dd3fc;
 border:1px solid #38bdf8;border-radius:999px;padding:7px 20px;align-self:flex-start}
h1{font-size:62px;line-height:1.18;font-weight:800;letter-spacing:1px;margin-top:30px}
h1 .hl{background:linear-gradient(90deg,#38bdf8,#a78bfa);-webkit-background-clip:text;
 -webkit-text-fill-color:transparent;background-clip:text}
h2{font-size:44px;font-weight:800;margin-top:24px;line-height:1.3}
.sub{font-size:25px;color:#a9b6d4;line-height:1.65;margin-top:18px}
.hr{height:1px;background:linear-gradient(90deg,#38bdf8,transparent);margin:30px 0}
.card{background:rgba(255,255,255,.055);border:1px solid rgba(125,211,252,.22);
 border-radius:18px;padding:24px 26px}
.num{display:inline-flex;width:42px;height:42px;border-radius:12px;align-items:center;justify-content:center;
 background:#38bdf8;color:#08101f;font-size:24px;font-weight:800;margin-right:14px;vertical-align:middle}
.card h3{font-size:28px;font-weight:800;display:inline-block;vertical-align:middle}
.card p{font-size:21px;color:#b9c6e4;line-height:1.6;margin-top:12px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:18px;margin-top:24px}
.grid .card{padding:20px}
.grid .card h3{font-size:24px}
.grid .card p{font-size:18px}
.num.sm{width:34px;height:34px;font-size:19px;border-radius:9px}
.foot{margin-top:auto;font-size:19px;color:#8fa2c8;line-height:1.6}
.foot b{color:#fbbf24}
.price{font-size:34px;color:#fbbf24;font-weight:800}
.big{font-size:38px;font-weight:800;line-height:1.45}
.row{display:flex;gap:16px;align-items:flex-start;margin-top:18px}
.dot{width:28px;height:28px;border-radius:50%;flex:0 0 28px;margin-top:6px}
.dot.bad{background:#ef4444;color:#fff;text-align:center;line-height:28px;font-size:20px;font-weight:800}
.dot.good{background:#22c55e;color:#06210f;text-align:center;line-height:28px;font-size:20px;font-weight:800}
.col{flex:1}
.col h4{font-size:24px;margin-bottom:8px}
.col.bad h4{color:#fca5a5}.col.good h4{color:#86efac}
.col.bad p{color:#e7c4c4}.col.good p{color:#c6e9d2}
.col p{font-size:20px;line-height:1.7;margin-bottom:14px}
.wire{display:flex;align-items:center;background:rgba(255,255,255,.05);border-radius:12px;
 padding:14px 18px;margin-top:12px;font-size:22px}
.sw{width:34px;height:34px;border-radius:9px;flex:0 0 34px;margin-right:16px;
 border:2px solid rgba(255,255,255,.5)}
.warn{margin-top:26px;background:rgba(251,191,36,.12);border:1px solid #fbbf24;
 border-radius:14px;padding:18px 22px;font-size:21px;color:#fde68a;line-height:1.6}
.path{background:rgba(56,189,248,.1);border:1px solid #38bdf8;border-radius:16px;
 padding:20px 22px;margin-top:18px}
.path .t{font-size:25px;font-weight:800;color:#7dd3fc;margin-bottom:10px}
.path .p{font-size:22px;line-height:1.7;color:#d7e3fb}
.path .p b{color:#fbbf24}
"""

def wrap(body):
    return ("<!doctype html><html><head><meta charset='utf-8'><style>" + CSS +
            "</style></head><body><div class='page'>" + body + "</div></body></html>")

PAGES = {}

PAGES["宣传图1-封面"] = wrap(r"""
  <span class='tag'>PAVO20-LED · 幻彩灯控板</span>
  <h1>一块板，<br><span class='hl'>两件事</span></h1>
  <div class='sub'>灯效听飞控的，地面站还能无线调参。<br>新手少踩坑，预算少花冤枉钱。</div>
  <div class='hr'></div>
  <div class='grid'>
    <div class='card'><span class='num sm'>1</span><h3>灯控板</h3><p>最多 128 颗灯珠<br>10 种灯效 · 飞控原样上屏<br>遥控一拨全灭</p></div>
    <div class='card'><span class='num sm'>2</span><h3>调参板</h3><p>蓝牙 + WiFi<br>地面站直连飞控<br>读真实参数</p></div>
  </div>
  <div class='card' style='margin-top:24px;border-color:#fbbf24'>
    <div class='big' style='color:#fbbf24'>双击上电 = 热点 + 蓝牙一起开</div>
    <p style='margin-top:10px'>不用再单独买蓝牙模块，也不用多焊两根线。</p>
  </div>
  <div class='foot'>当前版本 1.3.04 ｜ ESP32-C3 原生固件 ｜ <span class='price'>【XX 元】</span></div>
""")

PAGES["宣传图2-能干嘛"] = wrap(r"""
  <span class='tag'>它到底能干嘛</span>
  <h2>一个板子，<span class='hl'>干四件事</span></h2>
  <div class='grid' style='margin-top:30px'>
    <div class='card'><span class='num sm'>01</span><h3>灯控板</h3><p>不受 BF 的 32 颗限制，本地最多带 <b style='color:#fbbf24'>128 颗</b>灯珠。<br>飞控按 1:1/1:2/1:4 放大，整条都亮。</p></div>
    <div class='card'><span class='num sm'>02</span><h3>模式多 · 好开关</h3><p>10 种模式（BF 上屏 + 9 种内置）。<br>遥控拨一下全灭，手机 WiFi 网页也能关灯。</p></div>
    <div class='card'><span class='num sm'>03</span><h3>蓝牙调参</h3><p>插拨两次电池，蓝牙 + WiFi 一起开。<br>地面站透传读飞控真实参数。</p></div>
    <div class='card'><span class='num sm'>04</span><h3>OTA 升级</h3><p>网页传固件，<b style='color:#fbbf24'>不用插数据线</b>。<br>失败自动回滚，刷不砖。</p></div>
  </div>
  <div class='card' style='margin-top:30px'>
    <div class='big'>15 分钟没人用，无线自动关</div>
    <p>飞行时射频干净，不干扰遥控；灯照常亮，不影响飞行。</p>
  </div>
  <div class='foot'>蓝牙调参需 GPIO6/7 接飞控 UART（交叉）+ BF Ports 开 MSP 115200。</div>
""")

PAGES["宣传图3-对比"] = wrap(r"""
  <span class='tag'>买灯控，先看坑</span>
  <h2>别人让你猜，<br><span class='hl'>它让你看</span></h2>
  <div class='hr'></div>
  <div class='row'>
    <div class='dot bad'>×</div>
    <div class='col bad'><h4>常见情况</h4>
      <p>灯不亮 —— 是没数据？线接反？还是板子坏了？<br>
      地面站"串口已打开"，10 秒后通信失败。<br>
      想调飞控还得另买蓝牙模块、再焊两根线。</p></div>
  </div>
  <div class='row'>
    <div class='dot good'>√</div>
    <div class='col good'><h4>这块板</h4>
      <p>全黑时最后一颗每 2 秒闪暗蓝 —— "在等飞控"。<br>
      网页 <b style='color:#fbbf24'>bdiag</b> 一行 <b style='color:#fbbf24'>probe=ok/fail</b>，通没通一眼看出。<br>
      灯控 + 调参二合一，一根串口线全解决。</p></div>
  </div>
  <div class='card' style='margin-top:24px;border-color:#fbbf24'>
    <div class='big' style='color:#fbbf24'>钱要花在刀刃上，<br>不是花在踩坑上。</div>
  </div>
  <div class='foot'>网页版 Betaflight 没有 TCP，用蓝牙；SpeedyBee 连不上不是板子坏，用 Betaflight 验。</div>
""")

PAGES["宣传图4-接线"] = wrap(r"""
  <span class='tag'>新手最怕接线</span>
  <h2>6 根线，<span class='hl'>对颜色接</span></h2>
  <div class='sub' style='margin-top:10px'>照着下面接，不用查原理图。</div>
  <div style='margin-top:22px'>
    <div class='wire'><div class='sw' style='background:#ef4444'></div><div><b>① 红线 5V</b> → 板子 5V + 灯带 5V（电源 3A 起）</div></div>
    <div class='wire'><div class='sw' style='background:#9ca3af'></div><div><b>② 灰线 GND</b> → 板子 / 灯带 / 飞控 / 电源 四处共地</div></div>
    <div class='wire'><div class='sw' style='background:#eab308'></div><div><b>③ 黄线</b> 飞控 LED_STRIP → 板子 GPIO4</div></div>
    <div class='wire'><div class='sw' style='background:#eab308'></div><div><b>④ 黄线</b> 板子 GPIO3 → 灯带 DIN</div></div>
    <div class='wire'><div class='sw' style='background:#16a34a'></div><div><b>⑤ 绿线</b> GPIO6(TX) → 飞控 UART RX</div></div>
    <div class='wire'><div class='sw' style='background:#2563eb'></div><div><b>⑥ 蓝线</b> 飞控 UART TX → GPIO7(RX)</div></div>
  </div>
  <div class='warn'><b>绿蓝两根必须交叉！</b>接成直通 = 蓝牙能连上、却读不到参数。<br>只控灯不调参的话，绿蓝可以不接。</div>
  <div class='foot' style='margin-top:20px'> GPIO20/21 是板载 USB，<b>千万别接飞控</b>。5V 和 GND 接反会烧灯珠。</div>
""")

PAGES["宣传图5-无线调参"] = wrap(r"""
  <span class='tag'>地面站连不上飞控？</span>
  <h2>它就是那条<br><span class='hl'>无线串口线</span></h2>
  <div class='sub' style='margin-top:14px'>板子不造参数，地面站读到的全是飞控里的真数。</div>
  <div class='path'>
    <div class='t'>路 1 · 蓝牙</div>
    <div class='p'>手机 App / 电脑蓝牙 → 板子 → UART1 → 飞控<br>双击上电后直接搜 <b>PavoLED-XX</b>，免配对</div>
  </div>
  <div class='path'>
    <div class='t'>路 2 · WiFi</div>
    <div class='p'>桌面版 Betaflight → <b>tcp://192.168.4.1:5761</b> → 板子 → 飞控<br>网页版 Betaflight 没有 TCP，走蓝牙那条路</div>
  </div>
  <div class='card' style='margin-top:24px;border-color:#fbbf24'>
    <div class='big' style='color:#fbbf24'>通没通，看一眼就知道</div>
    <p>板子网页 →「连接」页 → <b>bdiag</b>：<br><b style='color:#86efac'>probe=ok</b> 串行通了；<b style='color:#fca5a5'>probe=fail</b> 查 GPIO6/7 交叉和飞控 Ports 的 MSP 115200。</p>
  </div>
  <div class='foot'>SpeedyBee 实测连不上、Betaflight 能连 —— 这是 App 侧问题，不是板子故障。</div>
""")


def render():
    made = []
    for name, html in PAGES.items():
        hp = os.path.join(TMP, name + ".html")
        pp = os.path.join(TMP, name + ".png")
        op = os.path.join(HERE, name + ".png")
        with open(hp, "w", encoding="utf-8") as f:
            f.write(html)
        url = "file:///" + hp.replace("\\", "/")
        cmd = [EDGE, "--headless=new", "--disable-gpu", "--hide-scrollbars",
               "--force-device-scale-factor=1", "--window-size=750,1000",
               "--screenshot=" + pp, url]
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=90)
        if not os.path.exists(pp):
            print("FAIL", name)
            continue
        shutil.copyfile(pp, op)
        made.append((op, os.path.getsize(op)))
    for p, s in made:
        print("OK", os.path.basename(p), s)
    shutil.rmtree(TMP, ignore_errors=True)

if __name__ == "__main__":
    render()
