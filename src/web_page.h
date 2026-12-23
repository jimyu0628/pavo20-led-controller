#pragma once
// ============================================================
// 内嵌网页（v32.21 · A+ 界面：灯光 / 连接 / 设备 三个功能区）
//
// 页面与固件的接口：
//   GET  /api/state   → 一条 JSON 给齐三页所有数值（字段见 wifi_cfg.cpp:sendState）
//   POST /api/set     → 一次提交五项参数（mode&color&spd&bright&count），回同样 JSON
//   POST /api/ota     → multipart 字段名 fw，写固件后设备自重启
//
// 页面里没有任何硬编码的假数据：设备名、SSID、IP、倒计时、运行时长、复位原因、
// 飞控帧数全部来自 /api/state，所以固件里不再需要 @@DEVNAME@@ 文本替换。
// ============================================================
static const char HTML_PAGE[] = R"rawliteral(<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0b0b0d">
<title>幻彩灯带控制板</title>
<style>
  :root{
    --bg:#0b0b0d; --card:#17171a; --card2:#1e1e22; --line:#2a2a30;
    --txt:#ececee; --dim:#8a8a92; --dim2:#5e5e66;
    --amber:#ffb454; --amber-d:#3a2a10; --blue:#2d7ff9; --green:#3ddc84; --red:#e8734a;
  }
  *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
  /* 滚动条常驻占位：三页内容长短不同，不加这个的话有没有滚动条会让整页宽度差 15px，
     切页时文字会横向抖一下。overflow-y:scroll 才是真正让它常驻的那一句，
     scrollbar-gutter 在根元素上单独用不生效。 */
  html{overflow-y:scroll;scrollbar-gutter:stable;scrollbar-width:thin;
       scrollbar-color:#33333d #0b0b0d}
  ::-webkit-scrollbar{width:9px;height:9px}
  ::-webkit-scrollbar-track{background:#0b0b0d}
  ::-webkit-scrollbar-thumb{background:#33333d;border-radius:9px;border:2px solid #0b0b0d}
  ::-webkit-scrollbar-thumb:hover{background:#43434e}
  body{margin:0;background:var(--bg);color:var(--txt);
       font-family:system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
       padding:14px 14px 30px;max-width:560px;margin:0 auto;font-size:15px}
  body.light{padding-bottom:18px}

  /* 顶栏 */
  header{display:flex;align-items:center;gap:11px;padding:2px 2px 10px}
  .logo{width:38px;height:38px;border-radius:11px;background:linear-gradient(150deg,#2a1c06,#181818);
        border:1px solid #3a2a10;display:flex;align-items:center;justify-content:center;flex:0 0 auto}
  .logo svg{width:21px;height:21px}
  .htxt{flex:1;min-width:0}
  .htxt h1{font-size:15.5px;margin:0;font-weight:650;letter-spacing:.2px}
  .htxt .m{font-size:12px;color:var(--dim);margin-top:3px;display:flex;gap:7px;align-items:center}
  .chip{font-size:10.5px;padding:2px 6px;border-radius:5px;background:#22222a;color:#b9b9c2;border:1px solid var(--line)}
  .live{display:flex;align-items:center;gap:5px;font-size:11.5px;color:var(--green);
        background:#0f2418;border:1px solid #1c4530;padding:4px 9px;border-radius:20px;flex:0 0 auto}
  .live.off{color:var(--red);background:#241008;border-color:#4a2410}
  .dot{width:6px;height:6px;border-radius:50%;background:var(--green);box-shadow:0 0 8px var(--green)}
  .live.off .dot{background:var(--red);box-shadow:0 0 8px var(--red)}
  .iconbtn{width:34px;height:34px;flex:0 0 auto;border-radius:10px;border:1px solid var(--line);
           background:#191920;color:#b9b9c2;font-family:inherit;font-size:15px;font-weight:700;
           display:flex;align-items:center;justify-content:center;cursor:pointer;line-height:1;
           transition:background .12s,transform .1s}
  .iconbtn:active{transform:scale(.93);background:#23232b}

  /* ================= 一级：功能区标签（灯光 / 连接 / 设备） ================= */
  .ftabs{position:sticky;top:0;z-index:8;display:flex;gap:2px;
         margin:0 -14px 12px;padding:0 14px;
         background:rgba(11,11,13,.96);backdrop-filter:blur(14px);
         border-bottom:1px solid var(--line)}
  .ftabs button{flex:1;background:none;border:0;color:var(--dim);font-family:inherit;
                font-size:14.5px;font-weight:600;letter-spacing:.5px;padding:12px 0 13px;
                cursor:pointer;position:relative;transition:color .15s}
  .ftabs button.on{color:#fff}
  .ftabs button.on::after{content:"";position:absolute;left:50%;transform:translateX(-50%);
                          bottom:-1px;width:34px;height:2.5px;border-radius:3px 3px 0 0;
                          background:var(--amber);box-shadow:0 0 10px rgba(255,180,84,.5)}
  .ftabs .badge{position:absolute;top:9px;right:calc(50% - 26px);width:5px;height:5px;border-radius:50%;
                background:var(--amber);box-shadow:0 0 7px rgba(255,180,84,.9);display:none}
  .ftabs button.dirty .badge{display:block}

  .fpage{display:none}
  .fpage.on{display:block;animation:fade .18s ease-out}
  @keyframes fade{from{opacity:0;transform:translateY(5px)}to{opacity:1;transform:none}}

  /* ================= 吸顶预览（只在灯光页） =================
     吸在一级标签栏下方（--ftab-h 由脚本实测后写入），短屏滚动时也能看到预演 */
  .preview{position:sticky;top:var(--ftab-h,44px);z-index:5;
           background:var(--bg);margin:0 0 10px;padding-top:3px}
  .preview canvas{display:block;width:100%;height:62px;background:#07070a;
                  border-radius:10px;border:1px solid #23232a;
                  box-shadow:inset 0 0 26px rgba(0,0,0,.9)}
  .pvi{display:flex;justify-content:space-between;align-items:baseline;gap:8px;margin-top:7px;min-height:18px}
  .pvi .pm{color:var(--amber);font-weight:700;font-size:13px;letter-spacing:.2px;white-space:nowrap}
  .pvi .pd{font-size:11px;color:var(--dim2);font-variant-numeric:tabular-nums;
           white-space:nowrap;overflow:hidden;text-overflow:ellipsis;text-align:right}
  .pvi .pd b{color:#c08a3e;font-weight:600}

  /* ================= 二级：灯光页内的五格参数标签 ================= */
  /* 1.2.03：格宽恒定 5 等分 —— 模式 0 收起三格后不再把剩下的两格拉宽，
     保证「当前模式」按钮和其它模式下的尺寸一样。 */
  .tabbar{display:grid;grid-template-columns:repeat(5,1fr);gap:6px;margin-bottom:10px}
  .tab{position:relative;display:flex;flex-direction:column;align-items:center;justify-content:center;
       gap:3px;min-height:54px;padding:7px 3px 8px;border-radius:11px;
       background:var(--card);border:1px solid var(--line);color:inherit;font-family:inherit;
       cursor:pointer;transition:background .13s,border-color .13s,transform .1s}
  .tab:active{transform:scale(.975)}
  .tab .tk{font-size:10px;color:var(--dim2);letter-spacing:.2px;white-space:nowrap;line-height:1}
  .tab .tv{font-size:13.5px;font-weight:700;line-height:1.15;color:#d9d9e2;
           font-variant-numeric:tabular-nums;white-space:nowrap;
           max-width:100%;overflow:hidden;text-overflow:ellipsis;padding:0 1px}
  /* 模式名较长（Betaflight）时缩一点字号，避免被省略号截成「Betaflig…」 */
  .tab .tv.sm{font-size:10.5px;letter-spacing:-.3px}
  .tab.on{background:var(--amber-d);border-color:#8a6320;
          box-shadow:inset 0 0 0 1px rgba(255,180,84,.18)}
  .tab.on .tk{color:#c9974a}
  .tab.on .tv{color:var(--amber)}
  .tab .d2{position:absolute;top:5px;right:6px;width:5px;height:5px;border-radius:50%;
           background:var(--amber);box-shadow:0 0 7px rgba(255,180,84,.9);display:none}
  .tab.dirty .d2{display:block}
  /* 1.2.02：模式 0（Betaflight）下「亮度/速度/颜色」三项不参与输出 —— 标签与面板一起隐藏，
     不给用户「调了没反应」的错觉；灯带长度仍保留（模式 0 的映射颗数要用它）。 */
  .tab.off{display:none}

  /* 五个调整页叠在同一格里，取最高页高度，切换不跳动 */
  .panelbox{background:var(--card);border:1px solid var(--line);border-radius:14px;
            padding:11px 13px 13px;margin-bottom:10px;
            display:grid;grid-template-columns:1fr;align-content:start}
  .panel{grid-area:1/1;display:flex;flex-direction:column;justify-content:center;
         visibility:hidden;opacity:0;pointer-events:none;transition:opacity .16s}
  .panel.show{visibility:visible;opacity:1;pointer-events:auto}
  .panel.off{display:none}
  .phead{display:flex;align-items:baseline;justify-content:space-between;gap:8px;margin:2px 0 4px}
  .phead .pt{font-size:12.5px;color:var(--dim);font-weight:600;letter-spacing:.6px}
  .phead .pv{font-size:13.5px;color:var(--amber);font-weight:700;letter-spacing:0;
             font-variant-numeric:tabular-nums;white-space:nowrap}

  /* ================= 卡片（连接页 / 设备页） ================= */
  .card{background:var(--card);border:1px solid var(--line);border-radius:14px;
        padding:12px 14px 13px;margin-bottom:10px}
  .card h2{font-size:11.5px;margin:0 0 5px;color:var(--dim2);font-weight:700;letter-spacing:.9px;
           display:flex;justify-content:space-between;align-items:baseline;gap:8px}
  .card h2 span{font-weight:400;letter-spacing:0;font-size:10.5px;color:var(--dim2);
                white-space:nowrap;flex:0 0 auto}
  .kv{display:flex;justify-content:space-between;align-items:center;gap:12px;
      padding:8px 0;font-size:13.5px}
  .kv + .kv{border-top:1px solid #202026}
  .kv .k{color:var(--dim);white-space:nowrap;flex:0 0 auto}
  .kv .v{font-weight:600;font-variant-numeric:tabular-nums;text-align:right;
         min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;color:#dcdce4}
  .kv .v.ok{color:var(--green)}
  .kv .v.amber{color:var(--amber)}
  .kv .v.mono{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;font-weight:500}
  /* v32.23：飞控灯色字节顺序 —— 点一下换一个的小药丸按钮 */
  .ordbtn{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;font-weight:700;
          letter-spacing:.5px;color:var(--amber);background:var(--amber-d);
          border:1px solid #8a6320;border-radius:999px;padding:3px 11px;cursor:pointer;
          -webkit-tap-highlight-color:transparent}
  .ordbtn:active{transform:scale(.96)}
  .ordbtn:disabled{opacity:.5;color:var(--dim2);background:var(--card2);border-color:var(--line)}
  .prog{height:4px;background:#2b2b33;border-radius:4px;overflow:hidden;margin:9px 0 2px}
  .prog i{display:block;height:100%;width:0;background:var(--amber);border-radius:4px;
          transition:width .9s linear}
  .note{font-size:11px;color:var(--dim2);line-height:1.75;margin-top:9px}
  .note b{color:#b9b9c2;font-weight:600}

  /* 页内大按钮 */
  .pbtn{display:flex;align-items:center;justify-content:center;gap:8px;width:100%;min-height:50px;
        margin-top:0;border-radius:12px;border:1px solid #2c2c34;background:var(--card2);
        color:#d6d6de;font-family:inherit;font-size:14.5px;font-weight:650;
        text-decoration:none;cursor:pointer}
  .pbtn svg{width:18px;height:18px;flex:0 0 auto}
  .pbtn.pri{background:linear-gradient(180deg,#3488ff,#2069e0);border-color:#4f97ff;color:#fff;
            box-shadow:0 6px 18px rgba(45,127,249,.26)}
  .pbtn:active{transform:scale(.99)}
  .stack{display:grid;gap:9px;margin-bottom:10px}

  /* 日志开关 + 日志框 */
  .toggle{display:flex;align-items:center;justify-content:space-between;font-size:13.5px;
          color:var(--dim);cursor:pointer;padding:6px 0 2px}
  /* v32.34：必须显式 inline-block。span 默认是 inline，宽高会被忽略 ——
     「调试信息」里的开关因为父级是 display:flex（flex 子项会被块化）才正常显示，
     而「蓝牙广播」那一行的开关是套在 <span class="v"> 里面的，不是 flex 子项，
     于是宽高失效、整个开关塌成 0 像素：页面上只看到「蓝牙广播」四个字，
     右边空的。这就是「开关没显式显示在右侧」的真正原因。 */
  .switch{display:inline-block;width:44px;height:26px;border-radius:20px;background:#2a2a33;position:relative;
          vertical-align:middle;transition:background .18s;flex:0 0 auto}
  .switch::after{content:"";position:absolute;top:3px;left:3px;width:20px;height:20px;
                 border-radius:50%;background:#8a8a92;transition:left .18s,background .18s}
  .switch.on{background:#5a3f14}
  .switch.on::after{left:21px;background:var(--amber)}
  /* v32.33：仿 iPhone 开关（51×31，白色滑块 27px，打开=系统绿 #34c759）。
     用在「连接」页的蓝牙广播行 —— 那一行整行可点，开关贴最右。 */
  .switch.ios{width:51px;height:31px;border-radius:16px;background:#39393d;
              transition:background .22s}
  .switch.ios::after{width:27px;height:27px;top:2px;left:2px;background:#fff;
                     box-shadow:0 2px 5px rgba(0,0,0,.38);transition:left .22s,background .22s}
  .switch.ios.on{background:#34c759}
  .switch.ios.on::after{left:22px;background:#fff}
  /* 日志：开关打开后才有工具条（暂停/复制）。
     日志每秒重写一次，手机上一滑动就被刷新，根本没法选中复制 —— 所以
     复制前先自动暂停，再抽全部内容。 */
  .logwrap{display:none;margin-top:9px}
  .logwrap.show{display:block}
  .logtools{display:flex;gap:7px;justify-content:flex-end;align-items:center;margin-bottom:7px}
  .mini{height:28px;padding:0 12px;border-radius:8px;border:1px solid #2a2a31;
        background:var(--card2);color:#b9b9c4;font-family:inherit;font-size:12px;
        font-weight:600;cursor:pointer;display:inline-flex;align-items:center;gap:5px;
        -webkit-tap-highlight-color:transparent}
  .mini svg{width:13px;height:13px;flex:0 0 auto}
  .mini:active{transform:scale(.96)}
  .mini.on{border-color:#8a6320;color:var(--amber);background:var(--amber-d)}
  .logbox{margin-top:0;background:#08080b;border:1px solid #202026;border-radius:9px;
          padding:8px 10px;font-family:ui-monospace,Menlo,Consolas,monospace;
          font-size:11px;line-height:1.85;color:#7f9a8a;white-space:pre-wrap;
          max-height:220px;overflow:auto;-webkit-user-select:text;user-select:text}

  /* 快捷档（大目标，戴手套好点） */
  .chips{display:grid;grid-template-columns:repeat(5,1fr);gap:6px;margin-top:10px}
  .chips.four{grid-template-columns:repeat(4,1fr)}
  .chips.three{grid-template-columns:repeat(3,1fr)}
  .chip2{min-height:34px;border-radius:8px;background:var(--card2);border:1px solid #26262c;
         color:#c0c0ca;font-family:inherit;font-size:12px;font-weight:600;cursor:pointer;
         font-variant-numeric:tabular-nums;padding:0 2px;transition:background .12s,color .12s}
  .chip2:active{transform:scale(.96)}
  .chip2.on{background:var(--amber-d);border-color:#8a6320;color:var(--amber)}

  /* 模式网格 */
  .modes{display:grid;grid-template-columns:1fr 1fr;gap:7px;margin-top:8px}
  .mode{display:flex;align-items:center;gap:8px;min-height:42px;padding:0 9px;border-radius:10px;
        background:var(--card2);border:1px solid #26262c;color:#c7c7d0;font-size:13px;
        text-align:left;font-family:inherit;cursor:pointer;
        transition:background .12s,border-color .12s,color .12s}
  .mode .n{width:18px;height:18px;border-radius:5px;background:#2c2c34;color:#7b7b85;font-size:10.5px;
           display:flex;align-items:center;justify-content:center;flex:0 0 auto;font-variant-numeric:tabular-nums}
  .mode:active{transform:scale(.985)}
  .mode.on{background:var(--amber-d);border-color:#8a6320;color:var(--amber);font-weight:600}
  .mode.on .n{background:#8a6320;color:#1a1000}

  /* ===== 通用轨道：点方块直选 + 按住拖动无级 ===== */
  .rail{position:relative;padding:15px 10px 4px;touch-action:none;cursor:pointer;
        user-select:none;-webkit-user-select:none}
  .rail .rt{position:relative;height:34px;background:#101014;border:1px solid #26262c;
            border-radius:9px;overflow:hidden;transition:border-color .14s,box-shadow .14s}
  .rail.dragging .rt{border-color:#8a6320;box-shadow:0 0 0 3px rgba(255,180,84,.09)}
  .rail .rf{position:absolute;left:0;top:0;bottom:0;width:0;pointer-events:none;
            background:linear-gradient(90deg,rgba(255,180,84,.06),rgba(255,180,84,.22))}
  .rail .rticks{position:absolute;inset:0;pointer-events:none}
  .rail .tick{position:absolute;top:50%;width:5px;height:15px;border-radius:2px;
              background:#33333d;transition:background .12s,box-shadow .12s}
  .rail .tick.on{background:var(--amber);box-shadow:0 0 9px rgba(255,180,84,.8)}
  .rail .rk{position:absolute;top:4px;bottom:4px;width:3px;transform:translateX(-50%);
            background:#fff;border-radius:2px;pointer-events:none;
            box-shadow:0 0 8px rgba(255,255,255,.55)}
  .rail .rb{position:absolute;top:-12px;left:0;transform:translateX(-50%);
            background:#f0f0f4;color:#111;font-size:12.5px;font-weight:700;
            padding:4px 9px;border-radius:11px;white-space:nowrap;
            opacity:0;transition:opacity .14s;pointer-events:none;z-index:4;
            font-variant-numeric:tabular-nums;box-shadow:0 3px 12px rgba(0,0,0,.5)}
  .rail.dragging .rb{opacity:1}
  .rail.dragging .rk{box-shadow:0 0 14px rgba(255,255,255,.8)}
  .rail .ends{display:flex;justify-content:space-between;margin-top:5px;
              font-size:10.5px;color:var(--dim2);font-variant-numeric:tabular-nums}

  /* 灯带长度：左右加减 */
  .stepwrap{display:flex;align-items:center;gap:9px}
  .stepwrap .rail{flex:1;min-width:0}
  .stp{width:46px;height:46px;flex:0 0 auto;border-radius:11px;background:var(--card2);
       border:1px solid #2c2c34;color:#d6d6de;font-family:inherit;font-size:23px;font-weight:600;
       line-height:1;display:flex;align-items:center;justify-content:center;cursor:pointer;
       transition:background .1s,transform .1s,color .1s}
  .stp:active{background:#2b2b35;transform:scale(.95);color:#fff}
  .stp.off{opacity:.3;pointer-events:none}

  /* 颜色：只点选 */
  .colors{display:grid;grid-template-columns:repeat(4,1fr);gap:11px 9px;margin-top:12px}
  .sw{background:none;border:0;padding:0;display:flex;flex-direction:column;align-items:center;
      gap:6px;cursor:pointer;font-family:inherit}
  .sw i{display:block;width:100%;aspect-ratio:1;border-radius:50%;border:2px solid #3a3a44;
        box-shadow:inset 0 0 0 1px rgba(0,0,0,.35);transition:transform .12s,box-shadow .12s,border-color .12s}
  .sw:active i{transform:scale(.93)}
  .sw.on i{border-color:#fff;transform:scale(1.04);box-shadow:0 0 0 3px rgba(255,255,255,.15)}
  .sw i.swc{display:flex;align-items:center;justify-content:center;
            background:conic-gradient(#ff3b30,#ffd60a,#22c55e,#22d3ee,#3b82f6,#e879f9,#ff3b30)}
  .sw i.swc em{display:block;width:58%;height:58%;border-radius:50%;
               border:2px solid rgba(0,0,0,.4);background:#000}
  .sw span{font-size:10.5px;color:var(--dim2);line-height:1}
  .sw.on span{color:var(--amber);font-weight:600}

  /* 提示 */
  .tip{display:flex;gap:6px;align-items:flex-start;font-size:11.5px;color:#8d8d97;
       background:#131317;border-radius:8px;padding:7px 9px;line-height:1.55;margin-top:10px}
  .tip b{color:var(--amber);font-weight:600}

  /* ===== 固件升级入口：设备页主视觉，一眼就要看到 ===== */
  .otacard{position:relative;display:flex;align-items:center;gap:12px;width:100%;
           margin:0 0 10px;padding:13px;border-radius:14px;cursor:pointer;
           font-family:inherit;text-align:left;overflow:hidden;
           border:1.5px solid #7c5618;
           background:linear-gradient(135deg,#2f2109 0%,#1f1607 52%,#2d200b 100%);
           box-shadow:0 8px 22px rgba(240,160,60,.15),inset 0 1px 0 rgba(255,214,150,.12);
           transition:border-color .15s,box-shadow .15s,transform .12s}
  .otacard::before{content:"";position:absolute;left:-30%;top:-130%;width:170%;height:230%;
                   background:radial-gradient(closest-side,rgba(255,196,110,.17),transparent 72%);
                   pointer-events:none}
  .otacard:active{transform:scale(.985)}
  .otacard .oi{position:relative;width:44px;height:44px;flex:0 0 auto;border-radius:13px;
               display:flex;align-items:center;justify-content:center;
               background:linear-gradient(180deg,#ffca7d,#ee9a2c);color:#231402;
               box-shadow:0 5px 14px rgba(255,170,60,.4)}
  .otacard .oi svg{width:23px;height:23px}
  .otacard .ot{position:relative;flex:1;min-width:0}
  .otacard .ot b{display:block;font-size:15.5px;font-weight:750;color:#ffd79a;letter-spacing:.3px}
  .otacard .ot em{display:block;font-style:normal;font-size:11.5px;line-height:1.55;
                  color:#a98a58;margin-top:3px}
  .otacard .ot em i{font-style:normal;color:#d9a964;font-variant-numeric:tabular-nums}
  .otacard .oa{position:relative;flex:0 0 auto;display:flex;align-items:center;color:#8d6d3a;
               transition:transform .18s}
  .otacard .oa svg{width:18px;height:18px}
  .otacard.on{border-color:#ffc06a;
              box-shadow:0 8px 26px rgba(255,180,80,.32),inset 0 1px 0 rgba(255,220,160,.2)}
  .otacard.on .oa{transform:rotate(90deg);color:#ffc06a}

  /* ===== 固件升级面板（设备页内展开） ===== */
  .otabox{display:none;margin-top:10px}
  .otabox.show{display:block;animation:fade .18s ease-out}
  .filepick{display:flex;align-items:center;justify-content:center;flex-direction:column;gap:4px;
            min-height:70px;padding:12px;border:1.5px dashed #3a3a44;border-radius:12px;
            background:#141418;color:#a9a9b3;font-size:13px;font-weight:600;
            text-align:center;cursor:pointer;transition:border-color .15s,background .15s,color .15s}
  .filepick small{display:block;font-size:10.5px;color:var(--dim2);font-weight:400;
                  line-height:1.5;margin-top:3px;word-break:break-all}
  .filepick.has{border-style:solid;border-color:#8a6320;background:#1a1409;color:var(--amber)}
  .filepick.has small{color:#9a7a44}
  .pbar{height:8px;background:#232329;border-radius:8px;overflow:hidden;margin:12px 0 0;display:none}
  .pbar.show{display:block}
  .pbar i{display:block;height:100%;width:0;border-radius:8px;
          background:linear-gradient(90deg,#f0a03c,#ffc06a);transition:width .18s ease-out}
  .pmeta{display:flex;justify-content:space-between;gap:8px;margin-top:6px;font-size:11px;
         color:var(--dim2);font-variant-numeric:tabular-nums;min-height:14px}
  .pmeta b{color:var(--amber);font-weight:600}
  .pbtn.amber{background:linear-gradient(180deg,#ffc06a,#f0a03c);border-color:#ffcf8a;color:#241503;
              box-shadow:0 6px 18px rgba(255,180,84,.26);min-height:54px;font-size:15.5px;
              font-weight:750;letter-spacing:.4px}
  /* 选好文件、可以点了 → 呼吸光，提醒你按这里 */
  .pbtn.amber:not([disabled]){animation:otaPulse 1.8s ease-in-out infinite}
  @keyframes otaPulse{
    0%,100%{box-shadow:0 6px 18px rgba(255,180,84,.26)}
    50%    {box-shadow:0 10px 30px rgba(255,198,112,.55)}
  }
  .otabox h2{font-size:15px}
  .otabox h2::before{content:"";display:inline-block;width:4px;height:14px;border-radius:2px;
                     background:linear-gradient(180deg,#ffc06a,#ef9c33);margin-right:8px;
                     vertical-align:-2px}
  .pbtn[disabled]{opacity:.45;pointer-events:none}
  .otaerr{font-size:11.5px;color:var(--red);margin-top:7px;line-height:1.6;display:none}
  .otaerr.show{display:block}

  /* ================= 使用手册（全屏浮层） ================= */
  .sheet{position:fixed;inset:0;z-index:30;display:none;flex-direction:column;
         background:var(--bg);max-width:560px;margin:0 auto}
  .sheet.show{display:flex;animation:slin .22s ease-out}
  @keyframes slin{from{opacity:0;transform:translateY(22px)}to{opacity:1;transform:none}}
  .shead{display:flex;align-items:center;gap:10px;padding:14px 14px 12px;
         border-bottom:1px solid var(--line);flex:0 0 auto}
  .shead h2{margin:0;font-size:16px;font-weight:650;flex:1}
  .shead .sub{font-size:11px;color:var(--dim2);font-weight:400;margin-left:6px}
  .sbody{flex:1;overflow-y:auto;-webkit-overflow-scrolling:touch;
         padding:12px 14px calc(22px + env(safe-area-inset-bottom))}
  .sec{background:var(--card);border:1px solid var(--line);border-radius:12px;
       margin-bottom:9px;overflow:hidden}
  .sec>summary{list-style:none;cursor:pointer;padding:13px 14px;font-size:14px;font-weight:650;
               display:flex;align-items:center;gap:9px;color:#e4e4ea}
  .sec>summary::-webkit-details-marker{display:none}
  .sec>summary::marker{display:none}
  .sec>summary::after{content:"";margin-left:auto;width:7px;height:7px;flex:0 0 auto;
                      border-right:2px solid var(--dim2);border-bottom:2px solid var(--dim2);
                      transform:rotate(-45deg) translate(-2px,-2px);transition:transform .18s}
  .sec[open]>summary::after{transform:rotate(45deg) translate(-2px,-2px)}
  .sec>summary .sn{width:21px;height:21px;border-radius:6px;background:#2c2214;color:var(--amber);
                   font-size:11px;font-weight:700;display:flex;align-items:center;
                   justify-content:center;flex:0 0 auto;font-variant-numeric:tabular-nums}
  .sec .sc{padding:0 14px 13px;font-size:13px;line-height:1.8;color:#b6b6bf}
  .sec .sc p{margin:0 0 9px}
  .sec .sc p:last-child{margin-bottom:0}
  .sec .sc b{color:#e8e8ee;font-weight:650}
  .sec .sc em{color:var(--amber);font-style:normal;font-weight:600}
  .sec .sc ol,.sec .sc ul{margin:0 0 9px;padding-left:19px}
  .sec .sc li{margin-bottom:5px}
  .sec .sc code{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:11.5px;
                background:#0d0d11;border:1px solid #26262c;border-radius:5px;
                padding:1px 5px;color:#d8b47a;white-space:nowrap}
  .snote{font-size:11.5px;color:var(--dim2);line-height:1.8;padding:4px 4px 0}
  body.lock{overflow:hidden}

  /* ================= 自选色圆形全彩盘弹窗（1.3.07） ================= */
  .picker{display:none;position:fixed;inset:0;z-index:30;align-items:flex-end;justify-content:center}
  .picker.show{display:flex}
  .picker .pmask{position:absolute;inset:0;background:rgba(0,0,0,.65)}
  .picker .pbox{position:relative;width:100%;max-width:560px;background:#16161c;
                border:1px solid var(--line);border-bottom:0;border-radius:18px 18px 0 0;
                padding:16px 16px calc(18px + env(safe-area-inset-bottom));
                box-shadow:0 -12px 40px rgba(0,0,0,.5)}
  .picker .phd{display:flex;align-items:center;justify-content:space-between;margin-bottom:12px}
  .picker .phd b{font-size:15px;color:#f2f2f6}
  .picker .phd span{font-size:12px;color:var(--amber);font-variant-numeric:tabular-nums}
  .picker .pwheel{position:relative;width:min(72vw,272px);height:min(72vw,272px);
                  margin:2px auto 14px;border-radius:50%;touch-action:none;cursor:crosshair;
                  background:radial-gradient(circle,#fff 0%,rgba(255,255,255,0) 100%),
                             conic-gradient(#ff0000 0deg,#ffff00 60deg,#00ff00 120deg,
                                            #00ffff 180deg,#0000ff 240deg,#ff00ff 300deg,#ff0000 360deg)}
  .picker .pcur{position:absolute;width:20px;height:20px;border-radius:50%;
                border:2px solid #fff;outline:2px solid #111;transform:translate(-50%,-50%);
                pointer-events:none}
  .picker .pnow{display:flex;align-items:center;justify-content:center;gap:9px;
                font-size:11.5px;color:var(--dim2);margin-bottom:4px}
  .picker .pnow i{display:block;width:26px;height:26px;border-radius:7px;border:1px solid #3a3a44}
  .picker .pclose{margin-top:12px;width:100%;min-height:44px;border-radius:10px;
                  border:1px solid #3a3a44;background:#24242c;color:#e6e6ee;
                  font-family:inherit;font-size:14px;font-weight:600;cursor:pointer}

  #toast{position:fixed;left:50%;bottom:24px;transform:translateX(-50%) translateY(16px);
         background:#f0f0f4;color:#111;font-size:12.5px;font-weight:600;padding:8px 15px;border-radius:20px;
         opacity:0;transition:.2s;pointer-events:none;white-space:nowrap;z-index:20}
  #toast.show{opacity:1;transform:translateX(-50%) translateY(0)}
</style>
</head>
<body class="light">

<header>
  <div class="logo">
    <svg viewBox="0 0 24 24" fill="none" stroke="#ffb454" stroke-width="1.8" stroke-linecap="round">
      <path d="M2 12h3M8 12h1M13 12h1M18 12h1M22 12h.01"/>
      <circle cx="5" cy="12" r="1.6" fill="#ffb454" stroke="none"/>
      <circle cx="11" cy="12" r="1.6" fill="#ffb454" stroke="none"/>
      <circle cx="16" cy="12" r="1.6" fill="#ffb454" stroke="none"/>
      <circle cx="20.5" cy="12" r="1.6" fill="#ffb454" stroke="none"/>
    </svg>
  </div>
  <div class="htxt">
    <h1>幻彩灯带控制板</h1>
    <div class="m"><span id="devName">连接中…</span><span class="chip" id="verChip">—</span></div>
  </div>
  <button class="iconbtn" id="helpOpen" aria-label="使用手册" title="使用手册">?</button>
  <div class="live" id="live"><span class="dot"></span><span id="liveN">在线</span></div>
</header>

<!-- ===== 一级：三个功能区 ===== -->
<nav class="ftabs" id="ftabs">
  <button class="on" data-f="light">灯光<i class="badge"></i></button>
  <button data-f="conn">连接</button>
  <button data-f="dev">设备</button>
</nav>

<!-- ============ 灯光 ============ -->
<section class="fpage on" data-f="light">
  <div class="preview">
    <canvas id="cv"></canvas>
    <div class="pvi">
      <span class="pm" id="pvMode">—</span>
      <span class="pd" id="pvDesc"></span>
    </div>
  </div>

  <div class="tabbar" id="tabbar"></div>

  <div class="panelbox">
    <!-- 模式 -->
    <section class="panel" data-k="mode">
      <div class="phead"><span class="pt">灯光模式</span><span class="pv" id="vMode">—</span></div>
      <div class="modes" id="modes"></div>
    </section>

    <!-- 亮度 -->
    <section class="panel" data-k="bright">
      <div class="phead"><span class="pt">亮度</span><span class="pv" id="vBright">—</span></div>
      <div class="rail" id="railBright">
        <div class="rt"><div class="rf"></div><div class="rticks"></div><div class="rk"></div></div>
        <div class="rb">—</div>
        <div class="ends"><span>0 关灯</span><span>100 最亮</span></div>
      </div>
      <div class="chips" id="chBright"></div>
      <div class="tip"><span>·</span><span><b>点方块</b>直选档位，<b>按住左右拖</b>无级微调。</span></div>
    </section>

    <!-- 速度 -->
    <section class="panel" data-k="spd">
      <div class="phead"><span class="pt" id="spdTitle">速度</span><span class="pv" id="vSpd">—</span></div>
      <div class="rail" id="railSpd">
        <div class="rt"><div class="rf"></div><div class="rticks"></div><div class="rk"></div></div>
        <div class="rb">—</div>
        <div class="ends" id="spdEnds"><span>很慢</span><span>很快</span></div>
      </div>
      <div class="chips three" id="chSpd"></div>
      <div class="tip"><span>·</span><span id="spdTip">常亮模式不用速度；呼吸、跑马灯、彩虹类才看得出差别。</span></div>
    </section>

    <!-- 颜色（7 预设 + 自选色盘） -->
    <section class="panel" data-k="color">
      <div class="phead"><span class="pt">颜色</span><span class="pv" id="vColor">—</span></div>
      <div class="colors" id="colors"></div>
      <div class="tip"><span>·</span><span>彩虹类模式的<b>灯带起始颜色</b>由这里决定（从所选色相开始渐变）；点「自选」弹出色盘可挑任意起始色，<b>改完即刻生效</b>。要灭灯把亮度拖到 0。</span></div>
    </section>

    <!-- 灯带长度 -->
    <section class="panel" data-k="count">
      <div class="phead"><span class="pt">灯带长度（颗数）</span><span class="pv" id="vCount">—</span></div>
      <div class="stepwrap">
        <button class="stp" id="cntMinus" aria-label="减少一颗">&minus;</button>
        <div class="rail" id="railCount">
          <div class="rt"><div class="rf"></div><div class="rticks"></div><div class="rk"></div></div>
          <div class="rb">—</div>
          <div class="ends"><span>1</span><span class="cmax">64</span></div>
        </div>
        <button class="stp" id="cntPlus" aria-label="增加一颗">+</button>
      </div>
      <div class="chips four" id="chCount"></div>
      <div class="tip"><span>·</span><span>轨道粗调，<b>长按 &minus; / +</b> 一颗一颗精调。设多了不会坏，多出来的不点亮。</span></div>
    </section>
  </div>
</section>

<!-- ============ 连接 ============ -->
<section class="fpage" data-f="conn">
  <div class="card">
    <h2>WiFi 热点<span>AP 模式</span></h2>
    <div class="kv"><span class="k">网络名称</span><span class="v mono" id="cSsid">—</span></div>
    <div class="kv"><span class="k">密码</span><span class="v mono">12345678</span></div>
    <div class="kv"><span class="k">访问地址</span><span class="v mono" id="cIp">—</span></div>
    <div class="kv"><span class="k">在线设备</span><span class="v ok" id="cSta">—</span></div>
    <div class="kv"><span class="k">空闲自动关闭</span><span class="v amber" id="cIdle">—</span></div>
    <div class="prog"><i id="idlebar"></i></div>
    <div class="note" id="cIdleNote">连续 15 分钟没有设备连接、没有网页操作、没有蓝牙连接时，WiFi 与蓝牙才会自动关闭，只保留灯带功能（重新开启需断电重启）。只要手机还连着热点，就永不自动关。</div>
  </div>

  <div class="card">
    <h2>蓝牙调参<span>与热点同名</span></h2>
    <div class="kv" id="bleRow" style="cursor:pointer">
      <span class="k">蓝牙广播</span>
      <span class="v"><span class="switch ios" id="bleSw" role="switch" aria-checked="false"></span></span>
    </div>
    <div class="kv"><span class="k">广播名称</span><span class="v mono" id="bSsid">—</span></div>
    <div class="kv"><span class="k">状态</span><span class="v" id="bState">—</span></div>
    <div class="kv"><span class="k">透传通道</span><span class="v" id="bDiag">—</span></div>
    <div class="note" id="bNote">广播已关（默认）：手机搜不到本机，WiFi / USB 调参照常。</div>
    <div class="note">手机系统蓝牙里连这台设备，再在 Betaflight App 的端口列表里选它即可，不需要配对码。</div>
    <div class="note">蓝牙是<b>透传</b>给飞控的：需要把 <b>GPIO6 / GPIO7</b> 接到飞控一个空闲 UART（TX / RX 交叉），并在 BF 的 <b>Ports</b> 里打开那一路的 <b>MSP</b>（115200）。只接 LED 线时能连上但读不到参数。</div>
  </div>

  <div class="card">
    <h2>Betaflight 链路<span>UART1</span></h2>
    <div class="kv"><span class="k">波特率</span><span class="v">115200</span></div>
    <div class="kv"><span class="k">LED 数据帧</span><span class="v" id="fcFrames">—</span></div>
    <div class="kv"><span class="k">灯色字节顺序</span><span class="v"><button class="ordbtn" id="fcOrder" type="button">—</button></span></div>
    <div class="kv"><span class="k">WiFi 发射功率</span><span class="v"><button class="ordbtn" id="txpBtn" type="button">—</button></span></div>
    <div class="kv"><span class="k">关灯响应</span><span class="v"><button class="ordbtn" id="dimBtn" type="button">—</button></span></div>
    <div class="kv" id="fcCtlRow" style="cursor:pointer">
      <span class="k">飞控 LEDLOW 总开关（所有模式）</span>
      <span class="v"><span class="switch ios" id="fcCtlSw" role="switch" aria-checked="true"></span></span>
    </div>
    <div class="kv"><span class="k">飞控 LED 状态</span><span class="v" id="fcLedNow">—</span></div>
    <div class="kv" id="gfixRow" style="cursor:pointer">
      <span class="k">抑制单颗跳变</span>
      <span class="v"><span class="switch ios" id="gfixSw" role="switch" aria-checked="true"></span></span>
    </div>
    <div class="kv" id="tstRow" style="cursor:pointer">
      <span class="k">冻结画面自检</span>
      <span class="v"><span class="switch ios" id="tstSw" role="switch" aria-checked="false"></span></span>
    </div>
    <div class="kv" id="rampRow" style="cursor:pointer">
      <span class="k">灰阶阶梯自检</span>
      <span class="v"><span class="switch ios" id="rampSw" role="switch" aria-checked="false"></span></span>
    </div>
    <div class="note">本地 9 个灯效：<b>没接飞控就常亮</b>；接上后亮/灭跟着飞控走（飞控把 LED 关掉这边就灭，颜色仍按本地灯效）。</div>
    <div class="note">「抑制单颗跳变」：纯色时如果只是<b>孤立一颗</b>灯忽然变色/灭掉（左右邻居都没动），先沿用上一帧，连续 3 帧都这样才认账 —— 用来挡掉信号线上的偶发干扰。真实的整片变化（扫描、彩虹）不受影响；觉得画面拖了可以关掉。</div>
    <div class="note"><b>「冻结画面自检」是排故用的</b>：打开后把当前这一帧冻住、原样重发，期间完全不碰飞控也不跑灯效。
      如果这时灯带<b>还会随机变暗</b>，说明毛病在输出侧（电平/反射/供电），改固件没用；<b>纹丝不动</b>就是解码侧。看完记得关掉。</div>
    <div class="note"><b>「灰阶阶梯自检」补的正是上面那个开关看不到的一半</b>：画面静止时「灯珠没锁干净 / 上一帧残留」根本看不出来（上一帧和本帧一样，错也错成一样）。
      这一项发的是<b>已知亮度阶梯</b>（第 1 颗最暗、最后 1 颗最亮）。<b>阶梯平滑、位置不动</b> = ESP32→灯带这段通路没问题；<b>有台阶跳变 / 某几颗明显偏暗 / 位置在晃</b> = 输出侧硬件（3.3V 电平不够、线太长、地没共好、锁存复位不足）。</div>
    <div class="kv"><span class="k">网络调参端口</span><span class="v mono" id="mspUrl">tcp://192.168.4.1:5761</span></div>
    <div class="kv"><span class="k">TCP 客户端</span><span class="v mono" id="mspState">—</span></div>
    <div class="note">电脑端 Betaflight 配置器选 <b>Manual Selection</b>，填 <b>tcp://192.168.4.1:5761</b>。</div>
    <div class="note">灯色不对（设成<b>红</b>显示成<b>绿</b>、设成<b>蓝</b>显示成<b>红</b>）就点一下上面的顺序按钮换下一个，换到红的就是红的为止 —— 会自动记住，不用重启。</div>
  </div>

  <div class="stack">
    <a class="pbtn pri" href="https://app.betaflight.com" target="_blank" rel="noopener">
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
        <path d="M3 17l6-6 4 4 8-8"/><path d="M21 7v5h-5"/>
      </svg>
      打开 Betaflight 调参
    </a>
  </div>
  <div class="note">
    连着本热点时这个按钮打不开：本热点不联外网，所有域名都会被指回 192.168.4.1。
    要离线用，请先断开热点、用移动数据打开 app.betaflight.com 并「添加到主屏幕」。
  </div>
</section>

<!-- ============ 设备 ============ -->
<section class="fpage" data-f="dev">
  <div class="card">
    <h2>设备信息</h2>
    <div class="kv"><span class="k">设备名</span><span class="v mono" id="dName">—</span></div>
    <div class="kv"><span class="k">固件版本</span><span class="v mono" id="dVer">—</span></div>
    <div class="kv"><span class="k">构建时间</span><span class="v mono" id="dBld">—</span></div>
    <div class="kv"><span class="k">灯带长度</span><span class="v" id="dCount">—</span></div>
    <div class="kv"><span class="k">复位原因</span><span class="v" id="dRst">—</span></div>
    <div class="kv"><span class="k">运行时长</span><span class="v mono" id="uptime">—</span></div>
  </div>

  <button type="button" class="otacard" id="otaOpen">
    <span class="oi">
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round">
        <path d="M12 16.5V4.2"/><path d="M7 8.6l5-4.4 5 4.4"/><path d="M4.5 19.6h15"/>
      </svg>
    </span>
    <span class="ot">
      <b>固件升级</b>
      <em>WiFi OTA · 不用插线 · 当前 <i id="otaCur">—</i></em>
    </span>
    <span class="oa">
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round">
        <path d="M9 5.5l6.5 6.5L9 18.5"/>
      </svg>
    </span>
  </button>

  <!-- v32.35：OTA 面板紧跟「固件升级」按钮，夹在按钮和「使用手册」之间。
       用户反馈：点开后展开区出现在「使用手册」下面一行，视觉上跟按钮断开了。 -->
  <div class="card otabox" id="otabox">
    <h2>固件升级<span>WiFi OTA</span></h2>
    <label class="filepick" id="fwPick">
      <input type="file" id="fwFile" accept=".bin" hidden>
      <span id="fwLabel">选择 firmware.bin
        <small>从 GitHub Actions 构件里下，别超过 1.5 MB</small>
      </span>
    </label>
    <div class="pbar" id="pbar"><i id="pfill"></i></div>
    <div class="pmeta"><span id="pml">未开始</span><span id="pmr"></span></div>
    <div class="otaerr" id="otaerr"></div>
    <div class="stack" style="margin:11px 0 0">
      <button class="pbtn amber" id="otaGo" disabled>开始升级</button>
    </div>
    <div class="note">
      升级大约 10~30 秒，<b style="color:#e8734a">期间绝对不能断电</b>。写入失败会自动回滚到旧固件，不会变砖。
      完成后设备自动重启，热点会消失一两秒，需要重新连接。
    </div>
  </div>

  <div class="stack">
    <button class="pbtn" id="helpOpen2">
      <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
        <circle cx="12" cy="12" r="9"/><path d="M9.2 9.3a2.9 2.9 0 1 1 4 2.7c-.8.4-1.2 1-1.2 1.8v.3"/><path d="M12 17.2v.01"/>
      </svg>
      使用手册
    </button>
  </div>

  <div class="card">
    <h2>调试信息<span>可复制</span></h2>
    <div class="toggle" id="dbgRow">
      <span>显示运行日志</span>
      <span class="switch" id="dbgSw"></span>
    </div>
    <div class="logwrap" id="logwrap">
      <div class="logtools">
        <button type="button" class="mini" id="logPause">暂停刷新</button>
        <button type="button" class="mini" id="logCopy">
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2"
               stroke-linecap="round" stroke-linejoin="round">
            <rect x="9" y="9" width="11" height="11" rx="2.5"/>
            <path d="M6.5 15H5.5A1.5 1.5 0 0 1 4 13.5v-8A1.5 1.5 0 0 1 5.5 4h8A1.5 1.5 0 0 1 15 5.5v1"/>
          </svg>
          复制
        </button>
      </div>
      <div class="logbox" id="logbox"></div>
    </div>
  </div>
</section>

<!-- ===== 自选色圆形全彩盘（1.3.07：拖动即写进灯带，完成关闭弹窗） ===== -->
<div class="picker" id="picker">
  <div class="pmask" onclick="closePicker()"></div>
  <div class="pbox">
    <div class="phd"><b>自选颜色</b><span id="pickerHex">#000000</span></div>
    <div class="pwheel" id="pWheel"><div class="pcur" id="pCur"></div></div>
    <div class="pnow"><i id="pSwatch"></i><span>拖动圆盘即写进灯带 · 断电记忆</span></div>
    <button class="pclose" type="button" onclick="closePicker()">完成</button>
  </div>
</div>

<div id="toast"></div>

<!-- ================= 使用手册 ================= -->
<div class="sheet" id="sheet">
  <div class="shead">
    <h2>使用手册<span class="sub" id="sheetName">PavoLED</span></h2>
    <button class="iconbtn" id="helpClose" aria-label="关闭">&times;</button>
  </div>
  <div class="sbody">

    <details class="sec" open>
      <summary><span class="sn">1</span>怎样打开无线（1.1.01 起）</summary>
      <div class="sc">
        <p><b>无线默认是关的</b>：平时上电就起飞，不启动 WiFi / 蓝牙，免得干扰遥控、也不占算力。要调参得先把它打开。</p>
        <ol>
          <li>断开飞控电池，等灯灭。</li>
          <li>接上电池上电，在 <b>5 秒内</b>再断开。</li>
          <li>再次接上电池上电 —— 这次<b>WiFi 热点和蓝牙广播一起打开</b>。</li>
          <li>灯带变成<b>蓝色慢闪</b>（30% 亮度，亮/灭各 0.8 秒），就是「无线已开、等你操作」。</li>
        </ol>
        <p>做任意操作后蓝闪停止、恢复平时灯效：按板载按键、在网页改一次灯光设置、上传固件、手机连上蓝牙，或拨动遥控的 LED 开关。5 秒窗口从<b>第一次上电那一刻</b>算起，超了就重做一遍。网页软重启、OTA 后的自动重启<b>不算</b>双击。</p>
        <hr>
        <p>连无线：手机 WiFi 列表找 <code>PavoLED-XX</code>（XX 是本机 MAC 末字节），密码 <code>12345678</code>；连上后自动弹控制台，没弹就用浏览器打开 <code>192.168.4.1</code>。</p>
        <p>华为 / 荣耀手机只在通知栏弹「已连接，需登录」，点它进页面；点不动就直接开浏览器。本热点<em>不联外网</em>，手机提示「此网络无法上网，是否切换」要选<b>保持连接</b>。</p>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">2</span>调灯光</summary>
      <div class="sc">
        <p>最上面三格是功能区：<b>灯光 / 连接 / 设备</b>。灯光页里再分五格参数（<b>模式 0 只剩「当前模式 + 灯带长度」两格</b>）：</p>
        <ul>
          <li><b>当前模式</b> —— 10 种，点一下就选中（还没写进灯带）。</li>
          <li><b>亮度 / 速度</b> —— 点方块直选档位，按住轨道左右拖是无级微调。亮度 0 等于关灯。</li>
          <li><b>颜色</b> —— 7 个常用色一点就换；最后一个「<b>自选</b>」弹出<b>圆形全彩盘</b>：角度选色相、离圆心远近选饱和度，明暗用上面的「亮度」，拖动即写进灯带、点「完成」收起（断电记忆）。要灭灯把「亮度」拖到 0。</li>
          <li><b>灯带长度</b> —— 轨道粗调，两边的 <b>&minus; / +</b> 一颗一颗精调，长按会连发。范围 1~<span class="cmax">64</span>。</li>
        </ul>
        <p><b>改完立即生效，没有「应用」按钮</b>（1.3.06 起）：点模式、拖亮度/速度/长度、选颜色或色盘选色，灯带马上跟着变，断电也会记住。</p>
        <p>常亮模式不用速度；彩虹类（07~09）沿灯带渐变，<b>颜色</b>一栏决定灯带的起始颜色（白/黑默认从红开始）。</p>
        <p><b>模式 0（Betaflight）下，亮度 / 速度 / 颜色三格会自动收起来</b>：这三项固件在模式 0 里完全不读，颜色和动画都由飞控的 LED 设置决定，滑了也不会变。要用本地灯效才把它们放出来（切回模式 1~9 即恢复）。「灯带长度」仍然有效——它决定飞控多少颗映射到本板多少颗（1:1 / 1:2 / 1:4）。</p>
        <p>末尾有几颗不亮不是坏了：灯带实际颗数比设置的多，多出来的不点亮而已，把「灯带长度」调大即可。</p>
        <div class="note"><b>模式 0 与飞控遥控（1.1.08 起；1.3.01 起可快拨）</b>：开机默认在模式 1~9，灯效本地独立跑，飞控开关<b>暂时不管灯</b>。
        要让飞控遥控接管，把遥控上控制 LED 的开关<b>连拨两个来回</b>就行（1.3.01 把握手判据独立成 350ms，不必再停 3 秒）：
        <ol>
          <li><b>关 0.4 秒 → 开 0.3 秒</b>：飞控停发期间本板静默超过 350ms 即算一次「关」，恢复收到 3 帧即算「回到开」——这是一个来回；</li>
          <li><b>再来一遍</b>（关 0.4 → 开 0.3）——两个来回、全程 6 秒内完成，接管成立；</li>
          <li>之后<b>再拨到「关」</b>，灯带才真正灭，此后所有模式都跟飞控走。</li>
        </ol>
        慢一点也行（关停 1~3 秒再开），但<b>不要再点一下就回</b>：静默不足 350ms 分不清「停发」和「丢帧」，一律不算。
        「连接」页的「飞控 LED 状态」会实时显示进度：<code>未握手 0/2 来回 · 飞控在发数据</code> → <code>未握手 1/2 来回 · 静默 0.9s</code> → <code>已接管</code>。
        <b>计数能往上涨就说明飞控的 LEDLOW 信号是好的</b>。<b>每次上电都要重新拨</b>（掉电不记忆，避免误接管）。</div>
        <div class="note"><b>确认飞控 LEDLOW 是否正常，由易到难三招</b>：<br>
        ① <b>看「飞控 LED 状态」那行</b>——拨「关」时静默能涨过 350ms、来回数从 0/2 变 1/2，信号就是通的（不用电脑、不用看日志）；<br>
        ② <b>看灯带</b>——接管后拨「关」，灯带应立刻全黑；拨「开」立刻恢复；<br>
        ③ <b>看 BF 配置器</b>——电脑打开 Betaflight 的 LED 页，拨开关看右侧预览是否停止刷新，这是最直接的信号证据。<br>
        另外：模式 0 空闲（没飞控数据）时整条全黑，但<b>最后一颗每 2 秒极暗地蓝闪一下</b>，表示板子还活着、在等飞控——黑着并不是坏了。</div>
        <div class="note"><b>拨「关」多久才黑（1.3.02）</b>：默认约 <b>0.35 秒</b>，和拨「开」几乎一样快。
        嫌慢就到「连接」页点「<b>关灯响应</b>」切到 <b>快 0.25s</b>；如果切快之后飞行中灯带偶发闪黑（说明丢帧多），切回 <b>标准</b> 或 <b>保守 1.2s</b>。
        这一档只改「确认飞控停发要等多久」，不影响解码与灯效内容。</div>
        <div class="note"><b>1.2.00 正式版 · 模式 0 = 飞控灯效上屏</b>：飞控发来的 WS2812 数据经 <b>色序映射 → 1:1/1:2/1:4 比例 → 暗切/孤立抑制</b> 后驱动灯带，颜色与 BF 里的预览一致；<b>本板的亮度/速度/颜色三格在模式 0 下一律不参与</b>（1.2.02 起界面直接收起，免得以为调了有用）。1.1.09~1.1.15 那几版为了排查接收链路，曾临时改成「原码直出」（跳过以上全部加工），现验证通过、已恢复正式路径。<br><b>接收内核：RMT 硬件边沿捕获</b>——由 RMT 外设用 20MHz 硬件时钟锁存每个边沿，CPU 晚到不影响数值（旧版用 CPU 忙等测宽，会在中断延迟下整段漏掉低电平，表现为 L=0、位数凭空多一半）。帧头天然对齐：硬件从第一个上升沿开始记，第 0 颗就是飞控的第 0 颗，所以<b>不再做残位补偿、也不再按「差几颗」右移</b>（那两套补偿在硬件接收下会把整帧旋转/平移，正是旧版「BF 2 颗红 → 1 红 1 青 1 绿」的成因）。</div>
        <div class="note"><b>还留着诊断行（「设备」页运行日志）</b>：<code>LED 帧 · 解出 N 颗 · 本帧 1 码 · 帧内位差 · 采集链</code>。<b>采集链</b> 末尾的 <b>RMT错误</b> 必须为 0——非 0 表示接收根本没武装成功，与接线无关；<b>帧内位差</b> 恒为 0 说明没有判反的位；<b>中断进入</b> 长期为 0 而采集窗是「开」，才需要查 GPIO4 接线或飞控是否在发数据。色序默认 <b>GRB</b>（WS2812 线上本来就是 GRB）。</div>
        <div class="note"><b>1.2.01 诊断加固（功能与 1.2.00 相同）· 专治「手机连上热点就掉线、热点从此消失」</b><br>
        这个现象只有一个解释：<b>芯片复位了</b>。软件关热点是有序关闭、热点还能再开；而复位后「双击」标志已被清掉，<b>热点不会自己回来，必须重新双击上电</b>——与现场完全一致。1.2.01 加了四件取证工具：<br>
        ① <b>复位原因中文化</b>：<code>[BOOT]</code> 行直接写「复位原因 9(掉压)」，不再只给数字。9=供电跌压，6=任务看门狗，4=异常崩溃。<br>
        ② <b>红灯闪码</b>：崩完复位后热点不会回来、手机也连不上，但灯带一定在。开机绿灯自检后会补一段<b>红闪</b>，数闪几下就知道上次怎么死的：<b>1=掉压 · 2=看门狗 · 3=崩溃 · 4=其它</b>（各闪两轮）。正常上电不闪。<br>
        ③ <b>无线落点</b>：<code>[BOOT] 上次无线落点 手机已连接@37s</code>。主循环每帧都在改「阶段落点」，崩在无线里根本看不出来，所以单独存一份 RTC 快照，精确到「AP已启动 / 手机已连接 / 手机断开 / 打开页面 / 页面轮询 / 联网探测 / 关闭无线」。<br>
        ④ <b>内存水位</b>：<code>[MEM] 堆 空闲 N KB · 最低 N KB · 手机连上时 N KB</code>。<b>最低值很低（&lt;20KB）</b>偏内存耗尽；<b>手机连上时还充裕却仍复位</b>偏供电。<br>
        另外把 <b>WiFi 发射功率做成可调（5~20dBm，默认降到 5dBm）</b>：手机连上的瞬间是整机电流跃升点，功率越低峰值电流越小。若降到 5dBm 后掉线消失，基本可确认是供电余量不足；若 5dBm 手机连不上，往上加一档即可（断电记忆）。httpd 并发连接也从 7 条收到 4 条，减少连上瞬间的内存与 socket 压力。</div>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">3</span>用手机调 Betaflight（蓝牙）</summary>
      <div class="sc">
        <p>蓝牙广播名和热点同名（<code>PavoLED-XX</code>），不需要配对码。</p>
        <div class="note"><b>先看接线</b>：蓝牙调参是把本板当飞控的<b>串口通道</b>用——板子的 <b>GPIO6（TX）</b> 接飞控某个空闲 UART 的 <b>RX</b>、<b>GPIO7（RX）</b> 接同一个 UART 的 <b>TX</b>（两根必须<b>交叉</b>）。只接了 LED 线时，蓝牙能连上、但一读参数就报错，那不是板子坏了。飞控那边还要在 <b>Ports</b> 里把那一路 UART 的 <b>MSP</b> 打开、波特率 <b>115200</b>。</div>
        <ol>
          <li>双击上电打开无线：<b>WiFi 热点和蓝牙广播会同时开</b>，不用再单独开蓝牙。</li>
          <li>手机系统蓝牙里直接搜 <code>PavoLED-XX</code>（「连接」页「蓝牙调参」那张卡的状态应显示<b>广播中</b>）。</li>
          <li>连上后打开 Betaflight App，端口列表里选这台设备，正常调参。</li>
        </ol>
        <p>连上蓝牙的那一刻蓝闪就会停止、恢复平时灯效；蓝牙是这台板子<em>透传</em>给飞控的，App 里看到的参数就是飞控真实的参数。</p>
        <p>「连接」页的状态分三种：<b>广播中</b>（等人连）→ <b>已连接（未订阅）</b>（蓝牙连上了，App 还没开数据通道）→ <b>已连接</b>（通道通了，可以调参）。</p>
        <p>不想边飞边广播：到「连接」页把<b>蓝牙广播</b>开关关掉即可（只停广播包，WiFi 调参与 USB 透传不受影响，随时能再开）。下次双击上电会重新自动打开。</p>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">4</span>电脑上调参（网络 / TCP）</summary>
      <div class="sc">
        <p>电脑连上本热点后，Betaflight 配置器选 <b>Manual Selection</b>，地址填 <code>tcp://192.168.4.1:5761</code>。</p>
        <p>手机网页版的 app.betaflight.com 也能用，但<b>连着本热点时打不开</b>——它要外网。做法是：先断开热点，用移动数据打开网页版，「添加到主屏幕」，之后再连热点从主屏幕图标进。</p>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">5</span>固件升级（OTA）</summary>
      <div class="sc">
        <ol>
          <li>设备页 → <b>固件升级（WiFi OTA）</b> → 选择 <code>firmware.bin</code>。</li>
          <li>点「开始升级」，进度条走完后设备自己重启。期间<em>绝对不能断电</em>。</li>
          <li>重启时热点会断一下，重新连接即可。</li>
        </ol>
        <p>写入失败会自动回滚旧固件，不会变砖。文件大小要在 1.5 MB 以内，从 GitHub Actions 的构件里拿，别用源码压缩包。</p>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">6</span>热点为什么会自动关闭</summary>
      <div class="sc">
        <p>临时会话从<em>最后一次操作</em>算起，<b>15 分钟</b>没人在用，WiFi 和蓝牙就一起关掉，灯带恢复平时灯效继续工作。在网页调灯光、上传固件、按键、连蓝牙、拨遥控 LED 开关都会重新计时；只是开着网页不操作不算。</p>
        <p><b>手机只要还连着这个热点就一直算在用，永远不会自动关</b>；把手机 WiFi 断开、又不点页面，倒计时才开始走。「连接」页有剩余秒数，能看着它归零。</p>
        <p>关掉后不能再从网页打开。要再用无线，重做「5 秒内断电再上电两次」的双击动作即可。这也是为什么无线默认关着——飞行时它根本不会启动。</p>
      </div>
    </details>

    <details class="sec">
      <summary><span class="sn">7</span>遇到问题</summary>
      <div class="sc">
        <p><b>找不到热点 / 连不上蓝牙</b> —— 无线默认关着，先做「5 秒内断电再上电两次」，成功时灯带蓝色慢闪。</p>
        <p><b>灯带在蓝色慢闪</b> —— 无线已开、还没检测到任何操作。按一下按键或在网页改一次灯光设置就恢复正常灯效。</p>
        <p><b>网页打不开</b> —— 先确认手机还连着这个热点；再确认没有 15 分钟没人在用被自动关掉；必要时重做双击上电。</p>
        <p><b>蓝牙连上了、App 读不到参数</b> —— 按顺序查：① <b>GPIO6/GPIO7 两根串口线接了没、是不是接反</b>（板子 TX 要接飞控 RX）；② 飞控 <b>Ports</b> 里那一路 UART 的 <b>MSP</b> 有没有开、波特率是不是 <b>115200</b>；③ 这个 UART 别被接收机占着。只接了 LED 线时能连上但读不到参数，属正常。</p>
        <p><b>灯带完全不亮</b> —— 亮度是不是拖到 0 了、自选色是不是选了纯黑；再看飞控里有没有打开 <code>LED_STRIP</code> 功能。</p>
        <p><b>只有前几颗亮</b> —— 「灯带长度」设小了，调大。</p>
        <p><b>飞行器不动但灯带在跑</b> —— 正常，灯带逻辑独立于飞控状态。</p>
        <p><b>Betaflight 模式颜色不对</b> —— 设成红显示成绿、设成蓝显示成红，就是灯色字节顺序跟飞控不一致：到「连接」页，点一下<b>灯色字节顺序</b>那个小药丸，换一个再看，换到红的就是红的为止（会自动记住，不用重启）。</p>
        <p><b>切到灯效模式灯却没变</b> —— 只有「Betaflight」模式才由飞控接管灯带；其余模式彻底本地渲染。若切了完全没反应，先看「连接」页的 LED 帧数是不是在涨。</p>
        <p><b>电脑配置器连不上</b> —— 检查端口填的是 <code>tcp://192.168.4.1:5761</code>，不是 192.168.4.1:5761（少了 tcp:// 会被当网页地址）。</p>
        <p><b>设备重启 / 看日志</b> —— 本页不提供重启按钮（防止误触），断电重新上电即可。</p>
      </div>
    </details>

    <div class="snote">这份手册内置在固件里，断网也能看。版本 <span id="sheetVer">—</span>。</div>
  </div>
</div>

<script>
/* ================= 固件侧的常量与状态 ================= */
var MODES = ["Betaflight","常亮","呼吸","跑马灯","双边跑马灯","导向","爆闪","彩虹呼吸","彩虹渐变","双边彩虹"];

/* 顺序必须与 effects.cpp 的 COLORS[] 一致：白红黄蓝绿青品红、自选色（1.3.06 起第 8 格是色盘） */
var COLORS = [
  {n:"白",   h:-1,  s:0,   css:"#ffffff"},
  {n:"红",   h:0,   s:100, css:"#ff3b30"},
  {n:"黄",   h:60,  s:100, css:"#ffd60a"},
  {n:"蓝",   h:240, s:100, css:"#3b82f6"},
  {n:"绿",   h:120, s:100, css:"#22c55e"},
  {n:"青",   h:180, s:100, css:"#22d3ee"},
  {n:"品红", h:300, s:100, css:"#e879f9"},
  {n:"自选", h:-1,  s:0,   css:"#0b0b0d", custom:true}
];

/* 灯带缓冲上限的默认值（须与 config.h 的 STRIP_MAX_LEDS 一致）。
   真正以 /api/state 的 maxc 为准；拿到后若不同会重建一次轨道，见 ensureCountRail()。 */
var COUNT_MAX = 128;

/* base = 灯带上正在跑的那套；st = 界面里正在改的那套 */
var base = {mode:1, color:0, spd:55, bright:50, count:55, cr:0, cg:0, cb:0};
var st   = {mode:1, color:0, spd:55, bright:50, count:55, cr:0, cg:0, cb:0,
            customDirty:false, ford:3, fordn:"RBG", txp:5, dimw:1};
var dev  = null;      // 最近一次 /api/state 的原始 JSON
var MAXC = COUNT_MAX;
/* 1.1.09：模式 0 帧快照（frgb = 已映射的 RGB，用于预览条） */
var fcRgb = [];       // [[r,g,b], …] 每颗 0~255

var TABS = [
  {k:"mode",   n:"当前模式"},
  {k:"bright", n:"亮度"},
  {k:"spd",    n:"速度"},
  {k:"color",  n:"颜色"},
  {k:"count",  n:"灯带长度"}
];

/* ================= 工具 ================= */
function $(id){ return document.getElementById(id); }
var INIT_HASH = (location.hash || "").replace("#","");
function clamp(v,a,b){ return v<a?a:(v>b?b:v); }
function p2hex(v){ var h = clamp(v|0,0,255).toString(16); return h.length < 2 ? "0" + h : h; }
function rgbHex(){ return "#" + p2hex(st.cr) + p2hex(st.cg) + p2hex(st.cb); }
function rgb2hsv(r,g,b){
  r/=255; g/=255; b/=255;
  var mx=Math.max(r,g,b), mn=Math.min(r,g,b), d=mx-mn, h=0;
  if(d>0){
    if(mx===r) h=((g-b)/d)%6;
    else if(mx===g) h=(b-r)/d+2;
    else h=(r-g)/d+4;
    h=(h*60+360)%360;
  }
  return [h, mx>0 ? d/mx*100 : 0, mx];
}
function spdLabel(v){
  if(v < 20) return "很慢";
  if(v < 40) return "慢";
  if(v < 65) return "中";
  if(v < 85) return "快";
  return "很快";
}
/* 1.1.07：模式 6「爆闪」的档位 = 两轮之间的长停顿时长（ms）。
   65 档 = 704ms，与改版前一致；公式须与固件 fxPeriodMs() 逐字相同。 */
function gapMs(v){ return Math.max(64, Math.min(1054, 704 + (v - 65) * 10)); }
function isFlash(){ return st.mode === 6; }
function tabVal(k){
  if(k === "mode")   return MODES[st.mode] || "—";
  if(k === "bright") return st.bright + "%";
  if(k === "spd")    return isFlash() ? (gapMs(st.spd) + "ms") : (st.spd + "");
  if(k === "color")  return (st.color === 7) ? "自选色" : (COLORS[st.color] ? COLORS[st.color].n : "—");
  return st.count + "";
}
function isDirty(k){
  return st[k] !== base[k];
}
/* 1.2.02：模式 0（Betaflight）= 飞控灯效上屏，亮度/速度/颜色这三项固件根本不读，
   调了也不会变 —— 直接把标签和面板藏起来。灯带长度要留（决定映射多少颗）。 */
var MODE0_HIDE = {bright:1, spd:1, color:1};
function tabHidden(k){ return st.mode === 0 && MODE0_HIDE[k] === 1; }
function dirtyList(){
  var out = [];
  for(var i=0;i<TABS.length;i++){
    if(tabHidden(TABS[i].k)) continue;     // 藏起来的格子不参与改动检测
    if(isDirty(TABS[i].k)) out.push(TABS[i]);
  }
  if(st.customDirty) out.push({k:"color", n:"自选色"});
  return out;
}
function shake(ms){ if(navigator.vibrate){ try{ navigator.vibrate(ms); }catch(e){} } }

/* ================= 一级：功能区切换 ================= */
var curFeature = "light";
var featureBtns = $("ftabs").querySelectorAll("button");
function goFeature(f){
  curFeature = f;
  var pages = document.querySelectorAll(".fpage");
  for(var i=0;i<pages.length;i++) pages[i].classList.toggle("on", pages[i].getAttribute("data-f") === f);
  for(var k=0;k<featureBtns.length;k++) featureBtns[k].classList.toggle("on", featureBtns[k].getAttribute("data-f") === f);
  document.body.classList.toggle("light", f === "light");
  window.scrollTo(0, 0);
  if(f === "light"){ for(var r in rails){ if(rails[r] && rails[r]._render) rails[r]._render(); } }
}
for(var fi=0;fi<featureBtns.length;fi++){
  (function(b){ b.onclick = function(){ goFeature(b.getAttribute("data-f")); }; })(featureBtns[fi]);
}

/* ================= 二级：五格参数标签 ================= */
var tabEls = {};
function buildTabs(){
  var box = $("tabbar");
  box.innerHTML = "";
  for(var i=0;i<TABS.length;i++){
    (function(t){
      var b = document.createElement("button");
      b.className = "tab";
      b.innerHTML = '<span class="tk">' + t.n + '</span><span class="tv"></span><i class="d2"></i>';
      b.onclick = function(){ selectTab(t.k); };
      box.appendChild(b);
      tabEls[t.k] = b;
    })(TABS[i]);
  }
}

var curTab = "mode";
function selectTab(k){
  curTab = k;
  var panelBox = document.querySelectorAll(".panel");
  for(var i=0;i<panelBox.length;i++){
    panelBox[i].classList.toggle("show", panelBox[i].getAttribute("data-k") === k);
  }
  for(var key in tabEls) tabEls[key].classList.toggle("on", key === k);
  for(var r in rails){ if(rails[r] && rails[r]._render) rails[r]._render(); }
}

/* 1.2.02：按当前模式决定「哪些参数格子存在」。
   模式 0 只留「当前模式 + 灯带长度」，其余三项连带标签一起收掉。
   1.2.03：**格宽不动** —— 固定 5 等分，收起的三格只留空位，这样剩下的
   「当前模式」按钮宽度和其它模式下完全一致（之前按可见数均分会把它拉成半屏宽）。 */
function applyModePanels(){
  var i, k;
  for(i=0;i<TABS.length;i++){
    k = TABS[i].k;
    if(tabEls[k]) tabEls[k].classList.toggle("off", tabHidden(k));
  }
  var panels = document.querySelectorAll(".panel");
  for(i=0;i<panels.length;i++){
    panels[i].classList.toggle("off", tabHidden(panels[i].getAttribute("data-k")));
  }
  if(tabHidden(curTab)) selectTab("mode");   // 正在看的那页被收掉了 → 退回「当前模式」
}

/* ================= 通用轨道 ================= */
var rails = {};
function makeRail(cfg){
  var box    = $(cfg.id);
  var track  = box.querySelector(".rt");
  var fill   = box.querySelector(".rf");
  var knob   = box.querySelector(".rk");
  var bubble = box.querySelector(".rb");
  var tickBox= box.querySelector(".rticks");

  var span = cfg.max - cfg.min;
  function pct(v){ return span === 0 ? 0 : (v - cfg.min) / span; }
  function fromPct(p){ return Math.round(cfg.min + p * span); }

  var ticks = [];
  if(cfg.ticks){
    for(var k=0;k<cfg.ticks.length;k++){
      var v = cfg.ticks[k];
      var d = document.createElement("i");
      d.className = "tick";
      var lp = pct(v) * 100;
      d.style.left = lp.toFixed(3) + "%";
      /* 贴两端的方块不再 -50% 位移，否则一半被 overflow 裁掉 */
      d.style.transform = "translate(" + (lp < 2 ? "0" : (lp > 98 ? "-100%" : "-50%")) + ",-50%)";
      tickBox.appendChild(d);
      ticks.push({v:v, el:d});
    }
  }

  function render(){
    var v = cfg.get();
    var p = clamp(pct(v), 0, 1);
    if(fill) fill.style.width = (p*100).toFixed(2) + "%";
    knob.style.left = (p*100).toFixed(2) + "%";
    if(bubble) bubble.textContent = cfg.fmt(v);
    var best = -1, bd = 1e9;
    for(var i=0;i<ticks.length;i++){
      var dd = Math.abs(ticks[i].v - v);
      if(dd < bd){ bd = dd; best = i; }
    }
    for(var i=0;i<ticks.length;i++) ticks[i].el.classList.toggle("on", i === best);
  }

  var dragging = false;
  function valueAt(clientX){
    var r = track.getBoundingClientRect();
    var p = (clientX - r.left) / r.width;
    return fromPct(clamp(p, 0, 1));
  }
  function put(v){
    if(v !== cfg.get()){
      cfg.set(v);
      shake(6);
    }
    render();
    syncAll();
  }

  box.addEventListener("pointerdown", function(e){
    if(e.pointerType === "mouse" && e.button !== 0) return;
    dragging = true;
    box.classList.add("dragging");
    try{ box.setPointerCapture(e.pointerId); }catch(err){}
    put(valueAt(e.clientX));
    e.preventDefault();
  });
  box.addEventListener("pointermove", function(e){
    if(!dragging) return;
    put(valueAt(e.clientX));
    e.preventDefault();
  });
  function stop(){
    if(!dragging) return;
    dragging = false;
    box.classList.remove("dragging");
  }
  box.addEventListener("pointerup", stop);
  box.addEventListener("pointercancel", stop);

  box._render = render;
  render();
  rails[cfg.id] = box;
  return box;
}

/* ================= 颜色（7 预设 + 自选色盘） ================= */
function buildColors(){
  var box = $("colors");
  box.innerHTML = "";
  for(var i=0;i<COLORS.length;i++){
    (function(c, idx){
      var b = document.createElement("button");
      b.className = "sw";
      b.type = "button";
      b.innerHTML = c.custom
          ? '<i class="swc"><em></em></i><span>' + c.n + '</span>'
          : '<i style="background:' + c.css + '"></i><span>' + c.n + '</span>';
      b.onclick = function(){
        if(c.custom){
          /* 打开色盘本身不算「改颜色」—— 等用户在盘里选到颜色才立即提交，
             免得从别的预设色点进来时先按旧自选色（可能全黑）闪一下 */
          pickerPrevColor = st.color;
          pickedInSession = false;
          openPicker();
        }else{
          st.color = idx;
          shake(6);
          syncAll();
        }
      };
      box.appendChild(b);
    })(COLORS[i], i);
  }
}
function renderColors(){
  var box = $("colors");
  for(var i=0;i<box.children.length;i++){
    box.children[i].classList.toggle("on", i === st.color);
    if(COLORS[i] && COLORS[i].custom){
      var em = box.children[i].querySelector("em");
      if(em) em.style.backgroundColor = rgbHex();
    }
  }
}

/* 1.3.07：圆形全彩 HSV 色盘 —— 角度=色相、半径=饱和度，V 固定 100%（明暗用外面的亮度面板）。
   拖动即写进灯带，点「完成」收起弹窗。 */
var pickerPrevColor = 0, pickedInSession = false, pickH = 0, pickS = 0, pickDrag = false;
function rgbHexOf(rgb){ return "#" + p2hex(rgb[0]) + p2hex(rgb[1]) + p2hex(rgb[2]); }
function hsvToRgb(h, s, v){
  h = ((h % 360) + 360) % 360; s /= 100; v /= 100;
  var c = v * s, x = c * (1 - Math.abs((h / 60) % 2 - 1)), m = v - c, r=0, g=0, b=0;
  if(h < 60){r=c;g=x} else if(h < 120){r=x;g=c} else if(h < 180){g=c;b=x}
  else if(h < 240){g=x;b=c} else if(h < 300){r=x;b=c} else {r=c;b=x}
  return [Math.round((r+m)*255), Math.round((g+m)*255), Math.round((b+m)*255)];
}
function drawWheelCursor(){
  var a = (pickH - 90) * Math.PI / 180, rad = (pickS / 100) * 50;
  $("pCur").style.left = (50 + rad * Math.cos(a)) + "%";
  $("pCur").style.top  = (50 + rad * Math.sin(a)) + "%";
}
function pickHsv(h, s){
  pickH = Math.round(((h % 360) + 360) % 360);
  pickS = clamp(Math.round(s), 0, 100);
  var rgb = hsvToRgb(pickH, pickS, 100), hex = rgbHexOf(rgb);
  drawWheelCursor();
  $("pickerHex").textContent = hex;
  $("pSwatch").style.background = hex;
  if(st.color === 7 && st.cr === rgb[0] && st.cg === rgb[1] && st.cb === rgb[2]) return;
  st.cr = rgb[0]; st.cg = rgb[1]; st.cb = rgb[2];
  st.color = 7;
  st.customDirty = true;
  pickedInSession = true;
  shake(5);
  syncAll();
}
function wheelPick(e){
  var b = $("pWheel").getBoundingClientRect();
  var dx = e.clientX - (b.left + b.width/2), dy = e.clientY - (b.top + b.height/2);
  var s = Math.min(100, Math.sqrt(dx*dx+dy*dy) / (b.width/2) * 100);
  pickHsv(Math.atan2(dy, dx) * 180 / Math.PI + 90, s);
}
function buildPicker(){
  var el = $("pWheel");
  el.addEventListener("pointerdown", function(e){
    pickDrag = true;
    if(el.setPointerCapture) el.setPointerCapture(e.pointerId);
    wheelPick(e);
  });
  el.addEventListener("pointermove", function(e){ if(pickDrag) wheelPick(e); });
  el.addEventListener("pointerup", function(){ pickDrag = false; });
  el.addEventListener("pointercancel", function(){ pickDrag = false; });
}
function openPicker(){
  var hs = rgb2hsv(st.cr, st.cg, st.cb);
  pickH = Math.round(hs[0]) % 360; pickS = Math.round(hs[1]);
  drawWheelCursor();
  $("pickerHex").textContent = rgbHex();
  $("pSwatch").style.background = rgbHex();
  $("picker").classList.add("show");
  document.body.classList.add("lock");
}
function closePicker(){
  $("picker").classList.remove("show");
  document.body.classList.remove("lock");
  if(!pickedInSession && st.color !== pickerPrevColor){
    st.color = pickerPrevColor;
    syncAll();
  }
}

/* ================= 模式 ================= */
function buildModes(){
  var box = $("modes");
  box.innerHTML = "";
  for(var i=0;i<MODES.length;i++){
    (function(i){
      var b = document.createElement("button");
      b.className = "mode";
      b.innerHTML = '<span class="n">' + ("0"+i).slice(-2) + '</span><span>' + MODES[i] + '</span>';
      b.onclick = function(){
        st.mode = i;
        shake(6);
        syncAll();
      };
      box.appendChild(b);
    })(i);
  }
}
function renderModes(){
  var bs = $("modes").children;
  for(var k=0;k<bs.length;k++) bs[k].classList.toggle("on", k === st.mode);
}

/* ================= 灯带长度：− / + 长按连发 ================= */
function stepCount(d){
  var v = clamp(st.count + d, 1, MAXC);
  if(v === st.count) return;
  st.count = v;
  shake(5);
  syncAll();
}
function holdBtn(el, fn){
  var t1 = null, t2 = null;
  function start(e){
    e.preventDefault();
    fn();
    t1 = setTimeout(function(){ t2 = setInterval(fn, 110); }, 430);
  }
  function end(){ clearTimeout(t1); clearInterval(t2); }
  el.addEventListener("pointerdown", start);
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
  el.addEventListener("pointerleave", end);
}

/* ================= 常用档（chips） ================= */
var CHIPS = {
  chBright: { get:function(){return st.bright;}, set:function(v){st.bright=v;},
              items:[[0,"关"],[25,"25"],[50,"50"],[75,"75"],[100,"100"]] },
  chSpd:    { get:function(){return st.spd;},    set:function(v){st.spd=v;},
              items:[[10,"慢"],[50,"中"],[90,"快"]] },
  /* 只有「灯带长度」需要按本机上限裁掉画不下的档位（max:true），
     亮度/速度的上限就是 100，别拿 MAXC 去比 —— 踩过：亮度 75/100 被吞掉 */
  chCount:  { get:function(){return st.count;},  set:function(v){st.count=v;}, max:true,
              items:[[32,"32"],[55,"55"],[64,"64"]] }
};
function buildChips(){
  for(var id in CHIPS){
    (function(cfg){
      var box = $(id);
      if(!box) return;
      box.innerHTML = "";
      for(var i=0;i<cfg.items.length;i++){
        (function(v, l){
          if(cfg.max && v > MAXC) return;   // 只有长度档要按上限裁
          var b = document.createElement("button");
          b.className = "chip2";
          b.textContent = l;
          b.dataset.v = v;
          b.onclick = function(){
            cfg.set(v);
            shake(6);
            syncAll();
          };
          box.appendChild(b);
        })(cfg.items[i][0], cfg.items[i][1]);
      }
    })(CHIPS[id]);
  }
}
function renderChips(){
  for(var id in CHIPS){
    var box = $(id);
    if(!box) continue;
    var cur = CHIPS[id].get();
    for(var i=0;i<box.children.length;i++){
      box.children[i].classList.toggle("on", Number(box.children[i].dataset.v) === cur);
    }
  }
}

/* ================= 统一刷新（1.3.06：有改动即自动提交，无需「应用」） ================= */
var saving = false;
function syncAll(){
  var i, t;

  applyModePanels();          // 1.2.02：先按模式收起/放出参数格，再算改动与刷新
  for(i=0;i<TABS.length;i++){
    t = TABS[i];
    var el = tabEls[t.k];
    if(!el) continue;
    var tvEl = el.querySelector(".tv");
    var tvTxt = tabVal(t.k);
    tvEl.textContent = tvTxt;
    tvEl.classList.toggle("sm", tvTxt.length > 4);   // 「Betaflight」这种长名字缩字号
    el.classList.toggle("on", t.k === curTab);
  }

  $("pvMode").textContent = MODES[st.mode] || "—";
  // 1.2.02：模式 0 的亮度/速度/颜色三项已从界面收起（固件不读），描述里只留颗数
  $("pvDesc").innerHTML = st.mode === 0
      ? "<b>飞控灯效上屏</b> · 亮度/速度/颜色由 BF 决定 · " + (fcRgb.length ? fcRgb.length + " 颗" : "等待飞控帧")
      : "亮度 " + st.bright + "% · " + (isFlash() ? "间隔 " + gapMs(st.spd) + "ms" : "速度 " + st.spd) +
        " · " + st.count + " 颗 · " + ((st.color === 7) ? ("自选 " + rgbHex()) : (COLORS[st.color] ? COLORS[st.color].n : "—"));

  $("vMode").textContent   = MODES[st.mode] || "—";
  $("vBright").textContent = st.bright + "%";
  $("vSpd").textContent    = isFlash() ? (gapMs(st.spd) + "ms") : (spdLabel(st.spd) + " " + st.spd);
  // 1.1.07：爆闪模式下速度面板改叫「间隔」，提示同步切换
  $("spdTitle").textContent = isFlash() ? "间隔（停顿）" : "速度";
  $("spdEnds").innerHTML    = isFlash() ? "<span>短</span><span>长</span>"
                                        : "<span>很慢</span><span>很快</span>";
  $("spdTip").textContent   = isFlash()
      ? "闪两下后停多久 —— 65 档约 0.7 秒，闪光节奏本身不变。"
      : "常亮模式不用速度；呼吸、跑马灯、彩虹类才看得出差别。";
  // 常用档按钮的文字：爆闪时「慢/中/快」改「短/中/长」（档位值不变，仍 10/50/90）
  var spdBtns = $("chSpd").children;
  if(spdBtns.length === 3){
    var labs = isFlash() ? ["短","中","长"] : ["慢","中","快"];
    for(i=0;i<3;i++) spdBtns[i].textContent = labs[i];
  }
  $("vColor").textContent  = (st.color === 7) ? ("自选 " + rgbHex()) : (COLORS[st.color] ? COLORS[st.color].n : "—");
  $("vCount").textContent  = st.count + " 颗";

  var dc = $("dCount");
  dc.textContent = st.count + " 颗";
  dc.className = "v" + (st.count !== base.count ? " amber" : "");

  renderModes();
  renderColors();
  renderChips();
  if(rails.railBright) rails.railBright._render();
  if(rails.railSpd)    rails.railSpd._render();
  if(rails.railCount)  rails.railCount._render();

  $("cntMinus").classList.toggle("off", st.count <= 1);
  $("cntPlus").classList.toggle("off", st.count >= MAXC);

  /* 1.3.06：取消「应用」按钮 —— 参数一变就自动 POST，立刻写进灯带。
     有请求在途时先不重发，等回读回来发现还有差值会自动补发下一轮。 */
  if(!saving && dirtyList().length > 0) commit();
}

/* ================= 即时提交：一次 POST 全量提交 ================= */
function commit(){
  if(saving) return;
  saving = true;
  var sentCustom = st.customDirty;
  var sentCr = st.cr, sentCg = st.cg, sentCb = st.cb;
  var body = "mode="   + st.mode   + "&color=" + st.color +
             "&spd="   + st.spd    + "&bright=" + st.bright +
             "&count=" + st.count;
  if(sentCustom) body += "&cr=" + sentCr + "&cg=" + sentCg + "&cb=" + sentCb;
  shake(6);
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 6000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    saving = false;
    if(j && typeof j.mode === "number"){
      if(sentCustom && st.cr === sentCr && st.cg === sentCg && st.cb === sentCb) st.customDirty = false;
      absorb(j);                 // 以设备回读的值为准（含边界钳制后的结果）
      syncAll();
    }else{
      syncAll();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    saving = false;
    syncAll();
    toast("上传失败：确认手机还连着本热点");
  };
  req.send(body);
}

/* ================= 飞控灯色字节顺序（v32.23） ================= */
/* 板上 WS2812 常见 GRB，但飞控侧（ledstrip_grb_rgb 设置 / LED 芯片批次）可能不同，
   顺序错就表现为「设红显示绿、设蓝显示红」。这里点一下换下一个，设备立即按新顺序
   还原、并写进 NVS（断电不忘），不用重新刷固件。 */
var ORDER_NAMES = ["GRB","RGB","BRG","RBG","GBR","BGR"];
function cycleFcOrder(){
  var btn = $("fcOrder");
  if(btn.disabled) return;
  var next = ((st.ford|0) + 1) % 6;
  btn.disabled = true;
  btn.textContent = "…";
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 6000;
  req.onload = function(){
    btn.disabled = false;
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.ford === "number"){
      st.ford  = j.ford;
      st.fordn = j.fordn || ORDER_NAMES[j.ford] || "";
      renderFcOrder();
      toast("灯色顺序 " + st.fordn);
    }else{
      renderFcOrder();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    btn.disabled = false;
    renderFcOrder();
    toast("上传失败：确认手机还连着本热点");
  };
  req.send("ford=" + next);
}
function renderFcOrder(){
  var b = $("fcOrder");
  if(!b) return;
  b.textContent = (st.fordn || ORDER_NAMES[st.ford|0] || "—") + " ⇄";
}

/* ================= 1.2.01 WiFi 发射功率 ================= */
/* 现场「手机连上热点就掉线、热点消失、重新搜不到」= 整机复位（不是软件关热点）。
   手机连上的瞬间 AP 从只发 beacon 变成握手+DHCP+逐包 ACK，是峰值电流的跃升点；
   供电（BEC 5V）余量不足时会跌到掉压阈值以下 → 直接复位。
   功率越低峰值电流越小，所以默认给到最低的 5dBm，先用「能不能稳住」验证供电假设。
   反过来若 5dBm 手机连不上，往上加一档即可（断电记忆，不必重刷固件）。 */
var TXP_STEPS = [5, 7, 10, 13, 17, 20];
function cycleTxPwr(){
  var btn = $("txpBtn");
  if(!btn || btn.disabled) return;
  var cur = st.txp|0;
  var idx = TXP_STEPS.indexOf(cur);
  var next = TXP_STEPS[(idx < 0 ? 0 : idx + 1) % TXP_STEPS.length];
  btn.disabled = true;
  btn.textContent = "…";
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 6000;
  req.onload = function(){
    btn.disabled = false;
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.txp === "number"){
      st.txp = j.txp;
      renderTxPwr();
      toast("发射功率 " + st.txp + " dBm" + (st.txp <= 7 ? "（省电优先，连接距离变短）" : ""));
    }else{
      renderTxPwr();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    btn.disabled = false;
    renderTxPwr();
    toast("上传失败：确认手机还连着本热点");
  };
  req.send("txp=" + next);
}
function renderTxPwr(){
  var b = $("txpBtn");
  if(!b) return;
  b.textContent = (st.txp|0) + " dBm ⇄";
}

/* ================= 1.3.02 关灯响应（判灭窗档位） ================= */
/* 现象：握手成功后拨 LEDLOW「关」，灯带要等一会儿才黑；拨「开」却几乎立刻亮。
   原因不是输出慢，是「关」必须等「飞控停发」被确认：判灭窗原先固定 1200ms，
   而模式 1~9 平时每 400ms 才嗅探一帧，静默天然抖 0~400ms，只能留大余量。
   1.3.02 起接管后改为常开采集（每帧约 70ms 刷新一次），判灭窗就能缩到 350ms。
   三档只改这一个窗口，不动解码/渲染/握手：档位越小关得越快，抗丢帧余量越小。 */
var DIM_STEPS = [250, 350, 1200];
var DIM_NAMES = ["快 0.25s", "标准 0.35s", "保守 1.2s"];
function cycleDim(){
  var btn = $("dimBtn");
  if(!btn || btn.disabled) return;
  var next = ((st.dimw|0) + 1) % DIM_STEPS.length;
  btn.disabled = true;
  btn.textContent = "…";
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 6000;
  req.onload = function(){
    btn.disabled = false;
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.dimw === "number"){
      st.dimw = j.dimw;
      renderDim();
      toast("关灯响应 " + DIM_NAMES[st.dimw|0] +
            ((st.dimw|0) === 2 ? "（飞行中若偶发闪黑可切这里）" : ""));
    }else{
      renderDim();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    btn.disabled = false;
    renderDim();
    toast("上传失败：确认手机还连着本热点");
  };
  req.send("dimw=" + next);
}
function renderDim(){
  var b = $("dimBtn");
  if(!b) return;
  b.textContent = (DIM_NAMES[st.dimw|0] || "—") + " ⇄";
}

/* ================= BLE 广播开关（v32.32；1.3.03 起随无线会话自动开） ================= */
/* 双击上电开无线时，蓝牙广播会跟 WiFi 一起开，所以进页面看到的状态就是「广播中」。
   想省电/减干扰可以在这里关掉：只停广播，协议栈与 UART 透传不动，随时可以再开。
   开关即时生效、断电记忆；但下次双击上电又会自动打开（与 WiFi 同时）。 */
function renderBleSw(){
  var sw = $("bleSw");
  if(sw) sw.classList.toggle("on", (st.bleen|0) === 1);
  var n = $("bNote");
  if(n) n.textContent = (st.bleen|0) === 1
    ? "广播中：手机蓝牙里能搜到本机（随无线会话自动开启）。调完参数可以关掉，飞行时少一层干扰。"
    : "广播已关：手机搜不到本机，WiFi 调参（tcp://192.168.4.1:5761）与 USB 调参照常。下次双击上电会再自动打开。";
}
function toggleBle(){
  var on = ((st.bleen|0) === 1) ? 0 : 1;
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 8000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.bleen === "number"){
      st.bleen = j.bleen;
      renderBleSw();
      toast(j.bleen ? "蓝牙广播已打开，手机可以搜到本机了"
                    : "蓝牙广播已关闭，灯带干扰最小");
    }else{
      renderBleSw();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    renderBleSw();
    toast("上传失败：确认手机还连着本热点");
  };
  req.send("bleen=" + on);
}

/* ================= 连接页：飞控 LEDLOW 总开关 ================= */
/* 1.0.03：判据是「飞控还在不在发数据」+ 空闲电平，与帧内容无关——
   有帧            → LEDLOW 未生效 → 允许亮，显示当前模式；
   静默 + 线低      → 飞控在、只是停发 = LEDLOW 生效 → 一律全黑；
   静默 + 线高      → 线悬空（输入上拉拉高）= 没接飞控 → 允许亮，本地灯效独立跑。
   fcctl=总使能，fchs=遥控是否已拨两次握手(1=接管中)，fcled=允许亮(1)/一律灭(0)，
   fclive=最近有没有帧，lnhi=空闲电平。1.1.08：握手前本地独立，握手后才受飞控开关控制。
   1.3.00：hsf/hsms 让握手进度可见；1.3.01 起 hsf = 已完成的「关→开」来回数(0/1/2)，
   握手判据独立成 FC_HS_HOLD_MS=350ms（静默超过它才算一次「关」），
   所以 0.4 秒的快速拨动也能计数；点一下（<350ms）仍不算，因为分不清停发与丢帧。 */
function renderFcCtl(){
  var sw = $("fcCtlSw");
  if(sw) sw.classList.toggle("on", (st.fcctl|0) === 1);
  var n = $("fcLedNow");
  if(!n) return;
  if((st.fcctl|0) !== 1){
    n.textContent = "总开关已关 · 不看飞控";
  }else if((st.fchs|0) !== 1){
    /* 1.3.00：未握手时显示「已完成几个来回 + 当前静默」——现场不用看日志就知道拨动有没有被认出来。
       1.3.01：握手的判灭窗独立成 350ms，所以这里也按 350ms 分界（不再是 1200ms）。 */
    var cnt = st.hsf|0, sm = st.hsms|0, tail;
    if(sm <= 350)             tail = "飞控在发数据";
    else if((st.lnhi|0) === 1) tail = "线悬空 · 没接到飞控";
    else                      tail = "静默 " + (sm/1000).toFixed(1) + "s";
    n.textContent = "未握手 " + cnt + "/2 来回 · " + tail;
  }else if((st.fclive|0) === 1){
    n.textContent = "已接管 · 飞控在发数据 · 允许亮";
  }else if((st.lnhi|0) === 1){
    n.textContent = "已接管 · 未接飞控 · 允许亮";
  }else{
    n.textContent = "已接管 · LEDLOW 生效 · 一律全黑";
  }
}
function toggleFcCtl(){
  var on = ((st.fcctl|0) === 1) ? 0 : 1;
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 8000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.fcctl === "number"){
      st.fcctl = j.fcctl; st.fcled = j.fcled; st.fclive = j.fclive; st.lnhi = j.lnhi;
      renderFcCtl();
      toast(j.fcctl ? "已启用：LEDLOW 关灯时所有模式一律灭，没飞控则照常亮"
                    : "已关闭：模式 1~9 一直亮，不看飞控");
    }else{
      renderFcCtl();
      toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    renderFcCtl();
    toast("设置失败：确认手机还连着本热点");
  };
  req.send("fcctl=" + on);
}

/* v32.37：单颗跳变抑制。纯色时「孤立一颗忽然变色/灭」先沿用上一帧，
   连续 3 帧都这样才认账 —— 挡掉信号线上的偶发干扰，不碰真实的整片变化。 */
function renderGfix(){
  var sw = $("gfixSw");
  if(sw) sw.classList.toggle("on", (st.gfix|0) !== 0);
}
function toggleGfix(){
  var on = ((st.gfix|0) !== 0) ? 0 : 1;
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 8000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.gfix === "number"){
      st.gfix = j.gfix; renderGfix();
      toast(j.gfix ? "已开启：单颗乱跳会被挡掉" : "已关闭：完全按飞控收到的显示");
    }else{
      renderGfix(); toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    renderGfix(); toast("设置失败：确认手机还连着本热点");
  };
  req.send("gfix=" + on);
}

/* v32.38：冻结画面自检 —— 排「解码 vs 输出」用的开关。
   打开后固件把当前这一帧冻住原样重发，完全不碰飞控；怕用户忘了关，
   页面上给它一个显眼的提示条，并且 3 分钟后自动提醒一次。 */
function renderTst(){
  var sw = $("tstSw");
  if(sw) sw.classList.toggle("on", (st.tst|0) === 1);
}
function toggleTst(){
  var on = ((st.tst|0) === 1) ? 0 : 1;
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 8000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.tst === "number"){
      st.tst = j.tst; renderTst();
      toast(j.tst ? "已冻结：画面固定重发，现在看灯还闪不闪" : "已恢复：飞控/灯效重新接管");
    }else{
      renderTst(); toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    renderTst(); toast("设置失败：确认手机还连着本热点");
  };
  req.send("tst=" + on);
}

/* v32.39：灰阶阶梯自检 —— 发一条已知亮度阶梯，专验「输出通路」。
   冻结自检只能证明「没有时序抖动」，证明不了「灯珠都锁对了」：
   画面静止时上一帧和本帧内容相同，锁存不全也看不出来。 */
function renderRamp(){
  var sw = $("rampSw");
  if(sw) sw.classList.toggle("on", (st.ramp|0) === 1);
}
function toggleRamp(){
  var on = ((st.ramp|0) === 1) ? 0 : 1;
  var req = new XMLHttpRequest();
  req.open("POST", "/api/set", true);
  req.setRequestHeader("Content-Type", "application/x-www-form-urlencoded");
  req.timeout = 8000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(j && typeof j.ramp === "number"){
      st.ramp = j.ramp; st.tst = j.tst; renderRamp(); renderTst();
      toast(j.ramp ? "已发送亮度阶梯：看阶梯平滑不平滑、位置稳不稳" : "已退出阶梯自检");
    }else{
      renderRamp(); toast("设备没回话，稍后再试");
    }
  };
  req.onerror = req.ontimeout = function(){
    renderRamp(); toast("设置失败：确认手机还连着本热点");
  };
  req.send("ramp=" + on);
}

/* ================= 从设备状态同步 ================= */
var upBase = 0, upAt = 0;
var RST = {1:"上电复位",2:"外部复位",3:"软件重启",4:"内核崩溃",5:"中断看门狗",
           6:"任务看门狗",7:"看门狗",8:"深睡唤醒",9:"电压跌落",10:"SDIO",
           11:"USB",12:"JTAG",13:"EFUSE",14:"电源抖动",15:"CPU 锁死"};
/* v32.33：崩溃落点（固件里 stageMark 打的标记），重启后仍能读出来 */
var STAGE = {1:"启动初始化",2:"主循环空闲",3:"灯效渲染",4:"飞控映射",
             5:"灯带输出",6:"无线轮询",7:"按键处理"};
var upTick = 0;

function absorb(j){
  /* 1.3.06：改完立即提交，没有「待应用」状态。
     请求在途(saving)时保留界面正在改的值，避免旧回读把拖动中的数值打回去。 */
  dev = j;
  if(typeof j.maxc === "number" && j.maxc > 0){
    MAXC = j.maxc;
    ensureCountRail();   // 上限与本地默认值不同时重建「灯带长度」轨道
  }
  var jr = (typeof j.cr === "number") ? j.cr : 0;
  var jg = (typeof j.cg === "number") ? j.cg : 0;
  var jb = (typeof j.cb === "number") ? j.cb : 0;
  base = {mode:j.mode, color:j.color, spd:j.spd, bright:j.bright, count:j.count,
          cr:jr, cg:jg, cb:jb};
  if(!saving){
    var holdCustom = st.customDirty, hcr = st.cr, hcg = st.cg, hcb = st.cb;
    st = {mode:base.mode, color:base.color, spd:base.spd, bright:base.bright,
          count:base.count, cr:jr, cg:jg, cb:jb,
          customDirty:holdCustom, ford:st.ford, fordn:st.fordn};
    if(holdCustom){ st.cr = hcr; st.cg = hcg; st.cb = hcb; }
  }
  /* 灯色顺序不属于灯光 5 项，单独跟设备同步 */
  if(typeof j.ford === "number"){
    st.ford  = j.ford;
    st.fordn = j.fordn || "";
  }
  /* v32.32：BLE 广播开关（同样不属于「待应用」的 5 项，直接跟设备同步） */
  if(typeof j.bleen === "number") st.bleen = j.bleen;
  if(typeof j.fcctl === "number") st.fcctl = j.fcctl;
  if(typeof j.fchs === "number") st.fchs = j.fchs;   // 1.1.08：遥控握手状态
  if(typeof j.hsf === "number")  st.hsf  = j.hsf;    // 1.3.00：已计入的翻转次数 0/1/2
  if(typeof j.hsms === "number") st.hsms = j.hsms;   // 1.3.00：距最近一帧的毫秒数
  if(typeof j.gfix === "number") st.gfix = j.gfix;
  if(typeof j.fcled === "number") st.fcled = j.fcled;
  if(typeof j.fclive === "number") st.fclive = j.fclive;
  if(typeof j.lnhi === "number") st.lnhi = j.lnhi;
  if(typeof j.tst === "number") st.tst = j.tst;      // v32.38：冻结自检状态
  if(typeof j.ramp === "number") st.ramp = j.ramp;   // v32.39：灰阶阶梯自检状态
  if(typeof j.txp === "number") st.txp = j.txp;      // 1.2.01：发射功率
  if(typeof j.dimw === "number") st.dimw = j.dimw;   // 1.3.02：关灯响应档位
  renderBleSw();
  renderFcCtl();
  renderGfix();
  renderTst();
  renderRamp();
  renderTxPwr();
  renderDim();
  if(typeof j.up === "number"){ upBase = j.up; upAt = Date.now(); }
  absorbFcFrame(j);   // 1.1.09：模式 0 帧快照（预览条展示真实颜色）
  renderDev(j);
}

/* 1.1.09：解析飞控帧快照。frgb 形如 "FF0000,00FF00,…"（每颗 6 位 hex）。
   非模式 0 时清掉，避免切回模式 0 时先闪一帧旧数据。 */
function absorbFcFrame(j){
  if((j.mode|0) !== 0){ fcRgb = []; return; }
  var arr = [], parts = (j.frgb || "").split(",");
  for(var i=0;i<parts.length;i++){
    if(parts[i].length !== 6) continue;
    var v = parseInt(parts[i], 16);
    if(isNaN(v)) continue;
    arr.push([(v>>16)&255, (v>>8)&255, v&255]);
  }
  fcRgb = arr;
}

function hhmmss(s){
  var h = Math.floor(s/3600), m = Math.floor(s%3600/60), q = Math.floor(s%60);
  function p2(v){ return (v<10?"0":"") + v; }
  return p2(h)+":"+p2(m)+":"+p2(q);
}
function bleText(s){
  if(!s) return "—";
  if(s.indexOf("off") >= 0)  return {t:"已关闭", c:""};
  if(s.indexOf("idle") >= 0) return {t:"未广播（已关）", c:""};
  if(s.indexOf("err") >= 0 || s.indexOf("fail") >= 0) return {t:"异常", c:"amber"};
  if(s.indexOf("conn") >= 0) return {t:s.indexOf("no sub") >= 0 ? "已连接（未订阅）" : "已连接", c:"ok"};
  return {t:"广播中", c:"ok"};
}

function renderDev(j){
  $("devName").textContent = j.ssid || "PavoLED";
  $("verChip").textContent = j.v || "—";
  $("sheetName").textContent = j.ssid || "PavoLED";
  $("sheetVer").textContent  = j.v || "—";
  document.title = (j.ssid || "幻彩灯带") + " · 控制台";

  /* 连接页 */
  $("cSsid").textContent = j.ssid || "—";
  $("cIp").textContent   = j.ip || "—";
  $("cSta").textContent  = (j.sta|0) + " 台";
  $("bSsid").textContent = j.ssid || "—";
  var bl = bleText(j.ble);
  $("bState").textContent = bl.t;
  $("bState").className = "v" + (bl.c ? " " + bl.c : "");
  $("bDiag").textContent = j.bdiag || "—";
  $("fcFrames").textContent = (typeof j.fc === "number")
      ? (j.fc + " 帧" + (typeof j.lend === "number" && j.lend ? " · 末帧 " + j.lend + " 颗" : "")
              + (j.bad ? " · 丢弃 " + j.bad : ""))
      : "—";
  renderFcOrder();
  $("mspUrl").textContent   = "tcp://" + (j.ip || "192.168.4.1") + ":5761";
  $("mspState").textContent = j.msp || "—";

  /* 倒计时：idle < 0 表示有人在用，不会关 */
  var idle = (typeof j.idle === "number") ? j.idle : -1;
  if(idle < 0){
    $("cIdle").textContent = "不会关闭";
    $("cIdle").className = "v ok";
    $("idlebar").style.width = "100%";
  }else{
    $("cIdle").textContent = "00:" + (idle<10?"0":"") + idle;
    $("cIdle").className = "v amber";
    $("idlebar").style.width = (idle/60*100).toFixed(0) + "%";
  }

  /* 设备页 */
  $("dName").textContent = j.ssid || "—";
  $("dVer").textContent  = j.v || "—";
  $("dBld").textContent  = j.bld || "—";
  if($("otaCur")) $("otaCur").textContent = j.v || "—";
  $("dRst").textContent  = RST[j.rs] || ("代码 " + j.rs);

  /* 调试日志 */
  var lend = j.lend|0, need = j.need|0, board = j.count|0, ratio = j.ratio|0;
  var needTxt = "";
  if(need > 0){
    // v32.34：这里原来写「飞控应发 N 颗」，可 N 是本板按比例算出来的**期望值**，
    // 不是飞控真在发的数量 —— 现场看到「解出 42 · 飞控应发 23 · 差 19 颗」，
    // 误以为是解码错了。现在分成两句：本板要用几颗、飞控实际在发几颗。
    needTxt = " · 本板要用前 " + need + " 颗（" + board + " 颗 ÷ 1:" + ratio + "）";
    if(lend > need + 1){
      needTxt += " · 飞控实际在发 " + lend + " 颗，多出的用不上（想对齐就把 BF 的 LED 数量改成 "
                 + need + "）";
    }else if(lend < need - 1){
      needTxt += " · 飞控只发了 " + lend + " 颗，比本板要的少 " + (need - lend)
                 + " 颗（检查 BF 的 LED 数量和保存/重启）";
    }
  }
  var rsn = RST[j.rs] || ("代码 " + j.rs);
  var lastSt = (j.lstg|0) > 0
      ? " · 上次跑到「" + (STAGE[j.lstg|0] || ("#" + (j.lstg|0))) + "」时中断（已跑 " + (j.lup|0) + "s）"
      : "";
  logText = "[固件] " + (j.v||"?") + " · build " + (j.bld||"?") + "\n" +
            "[WiFi] " + (j.ssid||"?") + " " + (j.ip||"?") + " · 在线 " + (j.sta|0) +
                     " · 空闲 " + (idle < 0 ? "在用" : idle + "s") + "\n" +
            "[DNS ] 劫持 " + (j.dns ? "ok" : "fail") + "\n" +
            "[BLE ] " + (j.ble === "ble idle"
                         ? "ble idle · 协议栈在跑、按设置不广播（要手机调参就打开上面的开关）"
                         : (j.ble||"?")) + "\n" +
            "[BLE ] " + (j.bdiag||"?") + "\n" +
            "[MSP ] " + (j.msp||"?") + "\n" +
            "[LED ] 发送 " + (j.tx|0) + "/s · 失败 " + (j.txf|0) +
                     " · 循环卡顿 " + (j.lpm|0) + "ms\n" +
            /* v32.39：输出侧自证。txsum 是「真正交给 DMA 的那段字节」的校验和，
               txchg 是「与上一帧不同」的次数 —— 画面静止时必须恒为 0。
               txchg 恒 0 而灯还在变，就等于证明线上发的字节没变过，问题只能在灯珠侧。 */
            "[LED ] 输出校验 " + (((j.txsum|0)>>>0).toString(16).toUpperCase()) +
                     " · 5s 内变 " + (j.txchg|0) + " 次" +
                     (((j.txchg|0) === 0) ? "（字节流一帧没变过 ✓）" : "（字节流在变，属解码/映射侧）") +
                     " · 连发 " + (j.rep|0) + "× · 复位 " + (j.rus|0) + "µs" +
                     (((j.ramp|0) === 1) ? " · 灰阶自检中" : ((j.tst|0) === 1 ? " · 冻结自检中" : "")) + "\n" +
            "[RX  ] LED 帧 " + (j.fc|0) + " · 字节顺序 " + (j.fordn||"?") +
                     " · 位周期 " + (j.per|0) + "ns\n" +
            // v32.33：「解出」= 本帧收到的位数 ÷ 24，不是飞控配置；
            // 「本板」用的是灯带长度（v32.32 这里错拿了标定状态位，永远显示 0 颗）
            "[RX  ] 解出 " + lend + " 颗 / " + (j.bits|0) + " 位" + needTxt + "\n" +
            /* 1.0.05：两个 1 码数并排 —— 一眼分清「判据错」还是「信号里就没颜色」。
               ones  = 按占空比判（现行判决依据）
               onest = 按自适应阈值判（旧依据，只作对照）
               ones>0 而灯黑 → 映射/输出侧；ones=0 而 onest 很大 → 阈值把整帧吃掉了；
               两个都 0 且 h0 只有几百 ns → 飞控真在发全黑帧。 */
            "[RX  ] 本帧 1 码 " + (j.ones|0) + " 个（阈值判 " + (j.onest|0) + "）" +
                     " · 0 码高 " + (j.h0|0) + "ns · 1 码高 " +
                     ((j.h1|0) > 0 ? ((j.h1|0) + "ns") : "—（本帧没有 1 码）") +
                     (((j.ones|0) === 0 && (j.bits|0) >= 24)
                        ? (((j.onest|0) > 32) ? " ⚠ 占空比判 0、阈值判有色 —— 阈值偏了"
                                              : " ⚠ 全黑帧（飞控发的就是黑）")
                        : "") + "\n" +
            /* v32.37：帧长波动范围 + 帧间隔 —— 判断「图案左右抽动 / 两帧粘连」的两个硬指标 */
            "[RX  ] 帧长 " + ((j.hvmin|0) > 0 ? ((j.hvmin|0) + "~" + (j.hvmax|0) + " 颗") : "—") +
                     " · 帧间隔 " + (j.gms|0) + "ms" +
                     (((j.hvmax|0) - (j.hvmin|0)) > 3 ? "（帧头丢位在抖，图案会左右挪）" : "") +
                     ((j.gms|0) > 0 && (j.gms|0) < 5 ? "（偏短，可能两帧连在一起）" : "") + "\n" +
            /* v32.38：帧内位差 —— 与上一帧（帧尾对齐）不同的位数。
               纯色静止时必须是 0；不是 0 就是我们把某些位判反了，
               一位判反=某颗灯某通道某 bit 翻转，落在高位正是「这颗暗一半」。 */
            "[RX  ] 帧内位差 " + (j.bdif|0) + " 位" +
                     "（5s 峰值 " + (j.bdmax|0) + " · 差异帧 " + (j.bdn|0) + "）" +
                     (((j.bdmax|0) === 0) ? " ✓ 一帧都没判反"
                      : (((j.bdmax|0) <= 8 && (j.bdn|0) <= 5) ? "（偶发判反，灯会个别闪）"
                      : "（判反多 —— 解码不稳，这就是灯忽明忽暗的来源）")) + "\n" +
            "[RX  ] " + (((j.hex|0) === 1)
                        ? ("帧头对齐 ✓ 硬件从第一个边沿收 · 尾部余 " + (j.dropb|0) + " 位（丢弃，前面各颗不受影响）")
                        : ("帧头残位 " + (j.dropb|0) + " 位（已补齐成第 1 颗）")) +
                     " · 断流 " + (j.gap|0) +
                     " · 毛刺 " + (j.spk|0) + " · 合并 " + (j.mrg|0) +
                     " · 临界位 " + (j.near|0) + "\n" +
            "[RX  ] 存疑帧 " + (j.mis|0) + "（帧内出过断流/毛刺，那几帧颜色会错位）\n" +
            "[RX  ] 高位 " + (j.hmin|0) + "~" + (j.hmax|0) + "ns · 阈值 " + (j.thr|0) +
                     "ns · 最长位 " + (j.gmax|0) + "ns · 捕获 " + (j.cap|0) + "µs\n" +
            "[RX  ] 残片 " + (j.frag|0) + "（短 " + (j.frs|0) + " · 长 " + (j.fro|0) +
                     " · 线常高 " + (j.drp|0) + "）· 帧头不齐 " + (j.hbad|0) +
                     " · 幽灵边沿 " + (j.ghost|0) +
                     " · 静默 " + (j.mute|0) + " · 自愈 " + (j.rxs|0) +
                     " · 窗口超时 " + (j.capd|0) + "\n" +
            /* 1.1.15：帧头不齐 = 这一笔接收的第一段电平不是长低（可能帧中途武装）。
               只记数、不再丢帧：解码前本来就会跳掉开头的低电平段。 */
            /* 1.1.11【采集链路分层诊断】零帧时靠这三个数定死锅在哪一层：
               ISR进入(rxdone)=0 且 窗开(rxact)=1 → GPIO4 没有上升沿 → 信号没到板子（接线/飞控没发）；
               ISR进入>0 但 判帧结束(rxseen)=0 → ISR 进了却没走完一帧 → 边沿/测宽问题；
               窗没开(rxact=0) → 主循环没给采集（模式/互斥）。 */
            /* 1.1.15：RMT错误(rmterr) = rmt_receive 的返回码。非 0 就说明「接收从未
               武装成功」，任何接线检查都是白费——先看这个数。0 = 武装正常。 */
            "[RX  ] 采集链 中断进入 " + (j.rxdone|0) + " · 帧结束 " + (j.rxseen|0) +
                     " · 采集窗 " + ((j.rxact|0) ? "开" : "关") +
                     " · RMT错误 " + (j.rmterr|0) +
                     ((j.rmterr|0) !== 0
                       ? "  ← 接收武装失败（RMT 参数/状态非法），一个边沿都收不到，与接线无关"
                       : ((j.rxdone|0) === 0 && (j.rxact|0) === 1
                         ? "  ← 窗开着但中断一次没进：GPIO4 无信号，查接线/飞控是否发帧"
                         : ((j.rxdone|0) > 0 && (j.rxseen|0) === 0
                           ? "  ← 中断进了但没走完帧：查边沿测宽"
                           : ""))) + "\n" +
            "[RX  ] 飞控静默 " + (j.sil|0) + "s（距上一帧「解出来」的帧，不是中断次数）" +
                     ((j.sil|0) > 2 ? " —— 真收不到了！" : "") + "\n" +
            "[RX  ] 线路原始 帧尾4颗 " + (j.head || "-") + "\n" +
            /* v32.43 诊断：前 8 颗（已按色序映射）。纯红时应该全是 FF0000（蓝绿为零）。
               出现 FFFFFF / 00FFFF 这类 = 0 码被判成 1（B/G 混进 1）；
               出现 FF8000 / 7FFF00 这类渐变 = 整帧平移（帧头位数算错），不是判错。 */
            "[RX  ] 前8颗 " + (j.rxh || "-") + "\n" +
            /* 1.1.14【24 位网格体检】本帧前 24 个「1 码」的 bit 序号。
               GRB 下 1 颗纯红 = G(8 个 0) + R(8 个 1) → 1 码应在 8~15；
               2 颗纯红 → 8~15 与 32~39。若第二段是 36~43，帧内多插了 4 位，
               后面每颗都会错位（现场「1 红 1 青 1 绿」就是这个）。 */
            "[RX  ] 1码位置 " + (j.onepos || "-") + "\n" +
            /* v32.43 诊断：本帧高位直方图，16 段 × 100ns（0-100,100-200,…1500-1600ns）。
               前几段有量 = 0 码簇，靠后某段有量 = 1 码簇，中间段全 0 = 有救（调阈值）；
               中间每段都有几百上千位 = 两簇糊在一起，任何阈值都会误判 → 改硬件。 */
            "[RX  ] 高位分布 " + (j.hst || "-") + "\n" +
            /* v32.39e：跨帧累计直方图（≈1s 全部帧，读后清零）—— 本帧没有 1 码而它有
               = 帧在黑/数据之间交替（=跳变根源）；它也没有 = 线上真没有 1 码。 */
            "[RX  ] 窗口直方图 " + (j.hwin || "-") +
                     " · 帧分类 黑/中/数据 " + (j.fb || "-") +
                     (((j.df|0) > 0)
                       ? (" · 累计数据帧 " + (j.df|0) + " · 最近一次 +" + Math.round((j.dlms||0)/1000) + "s")
                       : " · 本开机周期飞控没发过任何颜色帧") + "\n" +
            /* v32.39e：本帧前 96 位位宽 RLE（50ns 单位）。纯红正常 = `5×16 11×8` 循环
               （16 个 0 码 + 8 个 1 码 × 24 位一盏）；全是 5 = 没有 1 码；
               11 段被切碎/拉长 = 信号质量问题。 */
            "[RX  ] 本帧位宽 " + (j.whs || "-") + "\n" +
            /* 1.1.12：原始边沿 RLE —— 记录点已移到「合并判据之前」，显示合并前单次波形。
               H高L低=判据 ×连续个数；0/1=判成 0/1 码，x=被合并/噪声丢弃的段。
               干净两簇 H≈350L≈800=0 与 H≈700L≈650=1 → 波形正常，查测宽/合并门限；
               大量 L<150 的 x 段、H150~1600 → 线上波形异常，查接线/共地/飞控。 */
            "[RX  ] 原始边沿 " + (j.edge || "-") + "\n" +
            /* v32.43 / 1.0.04：全黑帧一眼可辨 —— 一帧里 1 码 0 个。
               1.1.10：不再一口咬定「BF 内容黑」——先看上面「原始边沿」有没有 H≈700 的段：
               有 → 线上有 1 码却被判/丢掉（判据问题）；没有 → 才是 BF 侧没发颜色。 */
            ((((j.ones|0) === 0 && (j.bits|0) >= 24) ||
              (function(f){var a=(f||"").split("/");return a.length===3 &&
                 (a[0]|0)>0 && (a[2]|0)===0;})(j.fb))
              ? "[RX  ] ⚠ 本帧 1 码 0 个 —— 先看「原始边沿」：有 H≈700 段=判据丢了 1 码；" +
                "只有 H≈300 段=线上真没颜色（查 BF 亮度/LEDLOW/接线）\n" : "") +
            // v32.37：纯色静止时 odif（帧间变化颗数）和 oiso（被抑制颗数）都应该接近 0。
            //   odif 长期非 0 且波动 → 解出来的帧本身在变；oiso 大 → 单颗跳变抑制在干活。
            // v32.38：把「变化」拆成「大幅（≥72，肉眼可见）/ 微差（1~71，抖动）」，再给最大差值。
            //   原来只有一个「变化 44 颗」，判据是「差 ≠ 0」，1 LSB 也算 —— 纯色静止时
            //   永远显示 44~45 颗，看着像整条在乱跳，实际可能只是抖动，白吓了好几轮。
            "[FC  ] 变化 大幅 " + (j.odif|0) + " 颗（应为 0）· 微差 " + (j.omic|0) +
                     " 颗 · 最大差 " + (j.omax|0) + " · 抑制 " + (j.oiso|0) +
                     " · 开关 " + ((j.gfix|0) !== 0 ? "开" : "关（完全照收）") + "\n" +
            // 1.0.03 三态 + 1.1.08 握手：一眼分清「没接飞控」「LEDLOW 掐数据」「还没握手」
            "[FC  ] 灯效模式 " + ((j.fcctl|0) !== 1 ? "总开关已关 · 不看飞控"
                     : ((j.fchs|0) !== 1 ? "未握手 · " + (j.hsf|0) + "/2 来回 · 静默 " +
                                            ((j.hsms|0)/1000).toFixed(1) + "s（快拨：关0.4s / 开0.3s，两轮）"
                     : ((j.fclive|0) === 1 ? "已接管 · 飞控在发数据 · 显示当前模式"
                     : ((j.lnhi|0) === 1 ? "已接管 · 未接飞控（线悬空）· 本地灯效照跑"
                                          : "已接管 · 飞控静默（线被驱低）· LEDLOW 生效 · 一律全黑")))) + "\n" +
            // 1.2.01【掉线取证】手机连上热点的一瞬间是整机电流的跃升点（AP 从只发 beacon
            //   变成握手+DHCP+逐包 ACK）。若此时供电余量不足 → 掉压复位；若堆快耗尽 → panic。
            //   两个数分开看：hmin（开机以来最低堆）很低（<20KB）偏内存问题；
            //   hcn（手机连上那一刻的堆）正常而仍复位 → 偏供电问题。
            //   wmk = 上次重启前无线最后完成的动作，能定位「死在哪一步」。
            "[MEM] 堆 空闲 " + (j.heap|0) + " KB · 最低 " + (j.hmin|0) + " KB · 手机连上时 " +
                     ((j.hcn|0) > 0 ? (j.hcn|0) + " KB" : "—") + " · 连过 " + (j.staN|0) + " 次" +
                     " · 发射 " + (j.txp|0) + " dBm" +
                     ((j.hmin|0) > 0 && (j.hmin|0) < 20 ? "  ← 最低值偏低，内存可能是瓶颈" : "") + "\n" +
            "[BOOT] 上次无线落点 " + (j.wmk || "无记录") + "\n" +
            "[BOOT] " + (j.boot||"?") + "\n" +
            "[BOOT] 复位 " + rsn + lastSt;
  if(dbgOn && !logPaused) $("logbox").textContent = logText;
  if(dbgOn && !logPaused){
    var lb0 = $("logbox");
    lb0.scrollTop = lb0.scrollHeight;   // 跟到最新一行，省得手动拖
  }
}

/* ================= 轮询 /api/state ================= */
var logText = "", dbgOn = false, logPaused = false;
function setLive(on, txt){
  $("live").classList.toggle("off", !on);
  $("liveN").textContent = txt;
}
function pull(){
  if(otaRunning) return;   // OTA 上传时别抢带宽
  var req = new XMLHttpRequest();
  req.open("GET", "/api/state", true);
  req.timeout = 4000;
  req.onload = function(){
    var j = null;
    try{ j = JSON.parse(req.responseText); }catch(e){}
    if(!j || typeof j.mode !== "number"){ setLive(false, "异常"); return; }
    /* 1.2.00：刷完固件后，已经打开的页面只轮询 JSON、不会自己重载 DOM，
       表现就是「固件是新的、日志文案/机内手册还是上一版」（1.1.15 现场
       就是这个坑：日志里看不到新增的 `RMT错误`）。这里发现固件版本和
       URL 里的 ?v= 对不上就自动重载一次，不必再手动 Ctrl+F5。
       服务端本来就会把 / 302 到 /?v=<版本>，所以重载后一定收敛，不会循环。 */
    try{
      var mv = /[?&]v=([^&]*)/.exec(location.search);
      if(j.ver && (!mv || mv[1] !== j.ver)){
        location.replace("/?v=" + encodeURIComponent(j.ver));
        return;
      }
    }catch(e){}
    setLive(true, "在线 " + (j.sta|0));
    absorb(j);
    syncAll();
  };
  req.onerror = req.ontimeout = function(){ setLive(false, "断开"); };
  req.send();
}
setInterval(pull, 1000);

/* 运行时长按秒自走，不等下一次轮询，看起来才顺 */
setInterval(function(){
  var s = upBase + (upAt ? (Date.now() - upAt)/1000 : 0);
  $("uptime").textContent = hhmmss(s);
}, 1000);

/* ================= 灯带预览（Canvas） ================= */
function px(i, n, t){
  // 1.1.07：模式 6「爆闪」的档位控制「两轮之间的长停顿」，闪光两下固定时长。
  //   停顿 = clamp(704 + (档位-65)*10, 64, 1054) ms；65 档 = 704ms
  //   总周期 = 332ms 闪光 + 停顿；与固件 fxPeriodMs() 完全同式。
  var gap6 = Math.max(64, Math.min(1054, 704 + (st.spd - 65) * 10));
  var per  = st.mode === 6 ? (332 + gap6) : Math.max(300, 2400 - st.spd * 21);
  var ph   = (t % per) / per;
  var d    = Math.max(1, n - 1);
  var c    = COLORS[st.color] || COLORS[0];
  var h = c.h, s = c.s, v = 1;
  if(st.color === 7){         // 1.3.08：自选色走 RGB 直出，v 从 1 起（RGB 自身已含明度，避免双重压暗）
    h = 0; s = 0; v = 1;
  }
  /* 1.3.09：彩虹类（7~9）以所选颜色的色相为灯带起始色（白/黑无色相，回落 0° 红） */
  var h0 = (st.color === 7) ? rgb2hsv(st.cr, st.cg, st.cb)[0]
                            : (c.h >= 0 ? c.h : 0);

  switch(st.mode){
    case 0: {
      /* 1.1.09：不再画假扫描光点 —— 有飞控帧就展示真实颜色（色序映射后，和 BF 预览同色）。
         drawStrip 会优先用 pxRgb() 直接画 rgb()；这里保留旧式作为「没收到帧」时的提示。 */
      var q = ((t / 2600) % 1);
      var dd0 = Math.abs(i / d - q);
      v = 0.14 + 0.86 * Math.exp(-dd0 * dd0 * 90);
      break;
    }
    case 1: v = 1; break;
    case 2: v = 0.06 + 0.94 * (0.5 + 0.5 * Math.sin(ph * 6.2832 - 1.5708)); break;
    case 3: {
      // 1.3.09：系数 0.9→0.225（/4），亮灯部分加长一倍，顿挫感更少
      var p3 = ph * n;
      var dd3 = Math.abs(i - p3); dd3 = Math.min(dd3, n - dd3);
      v = Math.exp(-dd3 * dd3 * 0.225);
      break;
    }
    case 4: {
      var p1 = ph * n, p2 = (1 - ph) * n;
      var a1 = Math.abs(i - p1), a2 = Math.abs(i - p2);
      v = Math.max(Math.exp(-a1*a1*0.225), Math.exp(-a2*a2*0.225));
      break;
    }
    case 5: {
      var p5 = ph * n;
      var dd5 = (i - p5 + n) % n;
      var tail = n * 0.45;
      v = dd5 < tail ? Math.pow(1 - dd5 / tail, 2.0) : 0;
      break;
    }
    case 6: {
      // 爆闪：闪光两下固定 124/83/124ms，其余是长停顿（由档位控制）
      var ms6 = ph * per;
      v = (ms6 < 124 || (ms6 >= 207 && ms6 < 332)) ? 1 : 0;
      break;
    }
    case 7:
      h = (h0 + i / d * 720) % 360;   // 1.3.09：h0 起始色 + 两圈彩虹
      v = 0.08 + 0.92 * (0.5 + 0.5 * Math.sin(ph * 6.2832));
      break;
    case 8:
      h = (h0 + i / d * 720 + ph * 360) % 360;  // 空间两圈，时间仍一圈
      v = 1;
      break;
    case 9:
      h = (h0 + Math.abs(2 * i / d - 1) * 360) % 360;
      v = 1;
      break;
  }

  /* 与固件 renderEffect() 同口径：彩虹类选纯黑（自选色默认）视为关灯 */
  if(st.mode >= 7 && st.color === 7 && st.cr === 0 && st.cg === 0 && st.cb === 0) v = 0;
  v *= st.bright / 100;
  if(st.mode >= 7) s = 100;
  return [h, s, v];
}

/* 1.1.09：模式 0 真实帧预览 —— 返回第 i 颗的 [r,g,b]（0~255），
   没数据（无飞控帧 / 非模式 0）返回 null，交给 px() 画旧式提示。 */
function pxRgb(i){
  if(st.mode !== 0 || !fcRgb.length) return null;
  if(i >= fcRgb.length) return [0,0,0];   // 飞控实际颗数少于灯带长度：超出部分灭
  return fcRgb[i];
}

function drawStrip(t){
  var cv = $("cv");
  if(!cv) return;
  var dpr = window.devicePixelRatio || 1;
  var w = cv.clientWidth, h = cv.clientHeight;
  if(!w || !h) return;
  if(cv.width !== Math.round(w*dpr) || cv.height !== Math.round(h*dpr)){
    cv.width  = Math.round(w*dpr);
    cv.height = Math.round(h*dpr);
  }
  var g = cv.getContext("2d");
  g.setTransform(dpr,0,0,dpr,0,0);
  g.clearRect(0,0,w,h);

  var n   = st.count;
  var pad = 7;
  var span= w - pad*2;
  var gap = span / n;
  var r   = Math.max(1.0, Math.min(gap * 0.42, h * 0.40));
  var cy  = h / 2;

  for(var i=0;i<n;i++){
    var x = pad + gap * (i + 0.5);
    var rgb = pxRgb(i);            // 1.1.09：模式 0 真实帧优先
    var c = rgb ? null : px(i, n, t);
    var v = rgb ? Math.max(rgb[0],rgb[1],rgb[2])/255 : c[2];

    g.beginPath();
    g.arc(x, cy, Math.max(r, 1), 0, 6.2832);
    g.fillStyle = "rgba(255,255,255,0.075)";
    g.fill();

    if(v > 0.015){
      var col;
      if(rgb){
        // 1.1.09：真实帧直接按 rgb 画，**不乘本板亮度** —— 固件透明转发也不做亮度，
        // 两边同口径才能对照；乘了会让预览比实物暗，反而看不出色序问题。
        col = "rgb(" + rgb[0] + "," + rgb[1] + "," + rgb[2] + ")";
      }else if(st.color === 7 && st.mode < 7){
        // 1.3.08：自选色直接按 RGB × 效果包络 × 亮度画，与固件 activeColor() 同口径
        // 1.3.09：彩虹类（7~9）的自选色只取色相作起点，仍走 hsl 分支画彩虹
        var b = Math.min(1, v);
        col = "rgb(" + Math.round(st.cr * b) + "," + Math.round(st.cg * b) + "," + Math.round(st.cb * b) + ")";
      }else{
        var l = 13 + 47 * Math.min(1, v);
        col = "hsl(" + c[0].toFixed(0) + "," + c[1].toFixed(0) + "%," + l.toFixed(1) + "%)";
      }
      g.fillStyle = col;
      g.shadowColor = col;
      g.shadowBlur = 4 + 11 * v;
      g.beginPath();
      g.arc(x, cy, r, 0, 6.2832);
      g.fill();
      g.shadowBlur = 0;
    }
  }
}

var t0 = 0;
function loop(ts){
  if(!t0) t0 = ts;
  if(curFeature === "light") drawStrip(ts - t0);
  requestAnimationFrame(loop);
}

/* ================= toast ================= */
var tt = null;
function toast(t){
  var d = $("toast");
  d.textContent = t;
  d.classList.add("show");
  clearTimeout(tt);
  tt = setTimeout(function(){ d.classList.remove("show"); }, 1600);
}

/* ================= 连接页：BLE 广播开关 ================= */
var bleRow = $("bleRow");
if(bleRow) bleRow.addEventListener("click", toggleBle);

/* 1.0.02：连接页 —— 飞控 LEDLOW 总开关（点整行都能切） */
var fcCtlRow = $("fcCtlRow");
if(fcCtlRow) fcCtlRow.addEventListener("click", toggleFcCtl);
var gfixRow = $("gfixRow");
if(gfixRow) gfixRow.addEventListener("click", toggleGfix);
var tstRow = $("tstRow");
if(tstRow) tstRow.addEventListener("click", toggleTst);
var rampRow = $("rampRow");
if(rampRow) rampRow.addEventListener("click", toggleRamp);
var txpBtnEl = $("txpBtn");
if(txpBtnEl) txpBtnEl.addEventListener("click", cycleTxPwr);   // 1.2.01：发射功率逐档调
var dimBtnEl = $("dimBtn");
if(dimBtnEl) dimBtnEl.addEventListener("click", cycleDim);     // 1.3.02：关灯响应逐档调

/* ================= 设备页：日志开关 ================= */
$("dbgRow").addEventListener("click", function(){
  dbgOn = !dbgOn;
  $("dbgSw").classList.toggle("on", dbgOn);
  var lw = $("logwrap");
  lw.classList.toggle("show", dbgOn);
  if(dbgOn) $("logbox").textContent = logText || "还没收到设备状态…";
  shake(6);
});

/* ================= 设备页：日志暂停 / 复制（v32.33） =================
   日志每秒重写一次，手机上一滑动就被刷掉，没法选中更没法复制。
   这里给两个按钮：暂停刷新（冻住当前内容慢慢看）、复制（抽全文到剪贴板，
   并自动暂停 —— 复制到一半内容变了会很莫名其妙）。 */
$("logPause").addEventListener("click", function(){
  logPaused = !logPaused;
  this.textContent = logPaused ? "继续刷新" : "暂停刷新";
  this.classList.toggle("on", logPaused);
  if(!logPaused) $("logbox").textContent = logText;
});
function copyText(txt, cb){
  if(navigator.clipboard && navigator.clipboard.writeText){
    navigator.clipboard.writeText(txt).then(function(){ cb(true); },
                                            function(){ cb(fallback()); });
  }else{
    cb(fallback());
  }
  function fallback(){
    // 本机是 http://192.168.4.1，不属于安全上下文，navigator.clipboard 多半没有，
    // 只能走老办法：临时 textarea + execCommand（iOS 要先 select 再 setSelectionRange）
    var ta = document.createElement("textarea");
    ta.value = txt;
    ta.setAttribute("readonly", "");
    ta.style.cssText = "position:fixed;top:0;left:0;width:1px;height:1px;opacity:0;";
    document.body.appendChild(ta);
    ta.select();
    try{ ta.setSelectionRange(0, txt.length); }catch(e){}
    var ok = false;
    try{ ok = document.execCommand("copy"); }catch(e){ ok = false; }
    document.body.removeChild(ta);
    return ok;
  }
}
$("logCopy").addEventListener("click", function(){
  if(!dbgOn){
    dbgOn = true;
    $("dbgSw").classList.add("on");
    $("logwrap").classList.add("show");
    $("logbox").textContent = logText || "";
  }
  logPaused = true;                    // 复制期间冻住，免得边复制边变
  var bp = $("logPause");
  bp.textContent = "继续刷新";
  bp.classList.add("on");
  copyText(logText || "", function(ok){
    toast(ok ? "日志已复制（刷新已暂停）"
             : "复制被浏览器拦了，请长按日志框手动选择");
  });
});

/* ================= 使用手册 ================= */
var sheet = $("sheet");
function openHelp(){
  sheet.classList.add("show");
  document.body.classList.add("lock");
  sheet.querySelector(".sbody").scrollTop = 0;
}
function closeHelp(){
  sheet.classList.remove("show");
  document.body.classList.remove("lock");
}
$("helpOpen").addEventListener("click", openHelp);
$("helpOpen2").addEventListener("click", openHelp);
$("helpClose").addEventListener("click", closeHelp);

/* ================= 固件升级：真·POST /api/ota =================
   multipart 字段名必须是 fw（见 src/ota.cpp）。
   进度用 XHR 的上传进度，比 fetch 靠谱（fetch 没有上传进度）。
   ========================================================= */
var OTA_MAX = 1.5 * 1024 * 1024;
var otaFile = null, otaRunning = false;

function fmtSize(b){
  if(b < 1024) return b + " B";
  if(b < 1048576) return (b / 1024).toFixed(1) + " KB";
  return (b / 1048576).toFixed(2) + " MB";
}
function otaErr(msg){
  var e = $("otaerr");
  if(msg){ e.textContent = msg; e.classList.add("show"); }
  else e.classList.remove("show");
}

$("otaOpen").addEventListener("click", function(e){
  e.preventDefault();
  var box = $("otabox");
  var on = !box.classList.contains("show");
  box.classList.toggle("show", on);
  $("otaOpen").classList.toggle("on", on);
  if(on) setTimeout(function(){ box.scrollIntoView({ block:"center", behavior:"smooth" }); }, 60);
});

$("fwFile").addEventListener("change", function(){
  var f = this.files && this.files[0];
  otaErr("");
  if(!f) return;
  if(!/\.bin$/i.test(f.name)){
    otaErr("这不是 .bin 固件。请选 GitHub Actions 构件里的 firmware.bin，不是源码压缩包。");
    return;
  }
  if(f.size > OTA_MAX){
    otaErr("文件 " + fmtSize(f.size) + "，超过 1.5 MB 上限。检查是不是下错了文件。");
    return;
  }
  if(f.size < 100 * 1024){
    otaErr("文件只有 " + fmtSize(f.size) + "，可能不完整。固件正常在 700 KB 以上。");
    return;
  }
  otaFile = f;
  $("fwPick").classList.add("has");
  $("fwLabel").innerHTML = f.name + "<small>" + fmtSize(f.size) + " · 点这里可以重选</small>";
  $("otaGo").disabled = false;
  $("otaGo").textContent = "开始升级";
  $("pfill").style.width = "0%";
  $("pbar").classList.remove("show");
  $("pml").textContent = "准备好了";
  $("pmr").textContent = "";
});

$("otaGo").addEventListener("click", function(){
  if(otaRunning || !otaFile) return;
  otaRunning = true;
  var go = $("otaGo");
  go.disabled = true;
  go.textContent = "上传中…";
  otaErr("");
  $("pbar").classList.add("show");
  $("pfill").style.width = "0%";
  $("pml").textContent = "正在上传";
  $("pmr").textContent = "0%";

  var fd = new FormData();
  fd.append("fw", otaFile);

  var xhr = new XMLHttpRequest();
  xhr.open("POST", "/api/ota", true);
  xhr.upload.onprogress = function(e){
    if(!e.lengthComputable) return;
    var p = clamp(e.loaded / e.total * 100, 0, 100);
    $("pfill").style.width = p.toFixed(1) + "%";
    $("pmr").textContent = Math.round(p) + "%";
    if(p >= 100){
      $("pml").innerHTML = "已上传，<b>设备写入中…</b>";
    }
  };
  xhr.onload = function(){
    otaRunning = false;
    var j = null;
    try{ j = JSON.parse(xhr.responseText); }catch(e){}
    if(j && j.ok){
      $("pfill").style.width = "100%";
      $("pmr").textContent = "100%";
      $("pml").innerHTML = "写入完成，<b>设备重启中…</b>";
      go.textContent = "已完成";
      toast("升级完成，设备正在重启");
      shake([12,60,12,60,12]);
      setTimeout(function(){
        $("pml").textContent = "重启后热点会消失几秒，请重新连接";
        $("pmr").textContent = "";
      }, 2400);
    }else{
      go.textContent = "重试";
      go.disabled = false;
      $("pml").textContent = "升级失败";
      $("pmr").textContent = "";
      otaErr("设备返回：" + ((j && j.msg) || xhr.responseText || "无响应") + "（旧固件仍在，可重试）");
    }
  };
  xhr.onerror = function(){
    /* 上传到一半断线是正常的：设备写完就重启，连接会被掐掉 */
    otaRunning = false;
    $("pfill").style.width = "100%";
    $("pmr").textContent = "100%";
    $("pml").innerHTML = "连接中断，<b>设备可能正在重启</b>";
    go.textContent = "已完成";
    toast("连接中断，请等 10 秒后重连热点");
  };
  xhr.send(fd);
});

/* ================= 初始化 ================= */
buildTabs();
buildModes();
buildColors();
buildPicker();
buildChips();

makeRail({
  id:"railBright", min:0, max:100,
  ticks:[0,10,20,30,40,50,60,70,80,90,100],
  get:function(){ return st.bright; },
  set:function(v){ st.bright = v; },
  fmt:function(v){ return v + "%"; }
});

makeRail({
  id:"railSpd", min:1, max:100,
  ticks:[1,25,50,75,100],
  get:function(){ return st.spd; },
  set:function(v){ st.spd = v; },
  fmt:function(v){ return isFlash() ? (gapMs(v) + "ms") : (spdLabel(v) + " " + v); }
});

/* 灯带长度轨道：刻度按上限均分。上限以设备报的 maxc 为准 ——
   改 config.h 的 STRIP_MAX_LEDS，页面不用动。 */
function buildCountRail(){
  var tickBox = document.querySelector("#railCount .rticks");
  tickBox.innerHTML = "";          // 重建前先清空，否则旧刻度会叠着留下来
  var t = [1];
  for(var i=1;i<=6;i++){
    var v = Math.round(MAXC * i / 7);
    if(v > 1 && t[t.length-1] !== v) t.push(v);
  }
  if(t[t.length-1] !== MAXC) t.push(MAXC);
  makeRail({
    id:"railCount", min:1, max:MAXC, ticks:t,
    get:function(){ return st.count; },
    set:function(v){ st.count = v; },
    fmt:function(v){ return v + " 颗"; }
  });
  var cms = document.querySelectorAll(".cmax");
  for(var ci=0;ci<cms.length;ci++) cms[ci].textContent = MAXC;
}
var builtMax = 0;
function ensureCountRail(){
  if(builtMax === MAXC) return;
  builtMax = MAXC;
  if(st.count   > MAXC) st.count   = MAXC;
  if(base.count > MAXC) base.count = MAXC;
  buildCountRail();
  buildChips();                    // 长度的快捷档也按新上限重画
}
ensureCountRail();

holdBtn($("cntMinus"), function(){ stepCount(-1); });
holdBtn($("cntPlus"),  function(){ stepCount(+1); });
/* 1.3.06：不再有「应用」按钮，所有改动经 syncAll() 自动即时提交 */
$("fcOrder").addEventListener("click", cycleFcOrder);   // v32.23：灯色顺序点一下换一个

selectTab("mode");
syncAll();
goFeature(INIT_HASH === "conn" || INIT_HASH === "dev" ? INIT_HASH : "light");
requestAnimationFrame(loop);
pull();                 // 立刻拉一次，别等第一个 1 秒

/* 一级标签栏实测高度 → 预览吸顶位置（不写死，字号或系统字体变了也不会错位） */
function syncTabH(){
  var h = $("ftabs").offsetHeight;
  if(h) document.documentElement.style.setProperty("--ftab-h", h + "px");
}
syncTabH();
window.addEventListener("resize", syncTabH);
window.addEventListener("orientationchange", function(){ setTimeout(syncTabH, 200); });
</script>
</body>
</html>)rawliteral";
