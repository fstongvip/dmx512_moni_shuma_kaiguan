#include "web_server.h"
#include "ART_NET.h"
#include "app_mode.h"
#include "udp_debug.h"
#include "shumaliang.h"
#include "tiaoquan.h"
#include "stepper.h"
#include "ch32v30x_it.h"
#include "wchnet.h"
#include "debug.h"
#include <errno.h>
#include <limits.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern peizhi_cfg_t *CFG;
extern shumaliang_cfg_t *SM_CFG;
extern u8 MACAddr[6];
extern u8 IPAddr[4];
extern u16 DMX_A;
extern uint8_t dmx_data[512];

/* ================= 网络缓冲与状态 ================= */
#define WEB_SOCK_INVALID       0xFFu
#define WEB_TCP_RX_RING_SIZE   2048u
#define WEB_REQ_BUF_SIZE       1536u
#define WEB_HDR_BUF_SIZE       256u
#define WEB_JSON_BUF_SIZE      2048u
#define WEB_TX_CHUNK_SIZE      1400u
#define WEB_RX_IDLE_MS         3000u
#define WEB_MAX_CONN_MS        8000u
#define WEB_TX_TIMEOUT_MS      4000u
#define WEB_CLOSE_TIMEOUT_MS   1200u

static u8 s_listen_sock = WEB_SOCK_INVALID;
static u8 s_client_sock = WEB_SOCK_INVALID;
static u8 s_closing     = 0u;
static u32 s_last_act_ms = 0u;
static u32 s_conn_start_ms = 0u;
static u32 s_close_start_ms = 0u;

static u8   s_tcp_rx_ring[WEB_TCP_RX_RING_SIZE] __attribute__((aligned(4)));
static char s_req_buf[WEB_REQ_BUF_SIZE];
static u32  s_req_len = 0u;
static u8   s_req_ready = 0u;

static char s_tx_hdr[WEB_HDR_BUF_SIZE];
static u32  s_tx_hdr_len = 0u;
static u32  s_tx_hdr_off = 0u;

static char s_json_buf[WEB_JSON_BUF_SIZE];
static const char *s_tx_body = NULL;
static u32  s_tx_body_len = 0u;
static u32  s_tx_body_off = 0u;
static u8   s_tx_active = 0u;

/* ================= 内置离线 Web 上位机页面（无外部 CDN，无 alert/confirm） ================= */
static const char s_index_html[] =
"<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<link rel='icon' href=\"data:image/svg+xml,<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'><rect width='32' height='32' rx='6' fill='%230ea5e9'/><text x='16' y='22' font-size='16' text-anchor='middle' fill='%230b1120' font-family='monospace' font-weight='bold'>DX</text></svg>\">"
"<title>DMX 控制板控制台</title>"
"<style>"
":root{--bg:#0b1120;--panel:#111a2e;--panel2:#17223a;--line:#263554;--fg:#e2e8f0;--mut:#8da2c0;--acc:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;}"
"*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.45 -apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,'PingFang SC','Microsoft YaHei',sans-serif;}"
".wrap{max-width:1120px;margin:0 auto;padding:12px 14px 48px}"
".top{display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:space-between;background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px 14px;margin-bottom:12px}"
".brand{display:flex;align-items:center;gap:10px}.dot{width:10px;height:10px;border-radius:50%;background:var(--warn);flex:none}.dot.on{background:var(--ok)}.dot.off{background:var(--err)}"
".title{font-size:16px;font-weight:700;letter-spacing:.3px}.sub{font-size:12px;color:var(--mut);font-family:ui-monospace,Consolas,monospace}"
".badges{display:flex;flex-wrap:wrap;gap:6px}.b{background:var(--panel2);border:1px solid var(--line);border-radius:6px;padding:3px 8px;font-size:12px;font-family:ui-monospace,Consolas,monospace}.b.err{border-color:var(--err);color:#fca5a5;background:#2a1218}"
".tabs{display:flex;gap:8px;margin-bottom:12px;flex-wrap:wrap}"
".tab{background:var(--panel);border:1px solid var(--line);color:var(--mut);padding:8px 16px;border-radius:8px;cursor:pointer;font-size:14px;font-weight:600}"
".tab.act{background:#0c2d48;border-color:var(--acc);color:var(--fg)}"
".card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:14px;margin-bottom:12px}"
".card h3{margin:0 0 10px;font-size:14px;color:var(--acc);display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px}"
".bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-bottom:10px}"
"button,.btn{background:var(--panel2);color:var(--fg);border:1px solid var(--line);border-radius:7px;padding:6px 12px;cursor:pointer;font-size:13px;font-weight:600;transition:background .12s,border-color .12s}"
"button:hover{border-color:var(--acc)}button:active{transform:translateY(1px)}"
"button.pri{background:#0369a1;border-color:#0284c7;color:#fff}button.ok{background:#166534;border-color:#15803d;color:#fff}button.warn{background:#92400e;border-color:#d97706;color:#fff}button.dan{background:#7f1d1d;border-color:#dc2626;color:#fff}"
".grid-sw{display:grid;grid-template-columns:repeat(auto-fill,minmax(115px,1fr));gap:8px}"
".sw{display:flex;flex-direction:column;align-items:center;gap:4px;padding:12px 8px;border-radius:8px;background:var(--panel2);border:1px solid var(--line);cursor:pointer;user-select:none}"
".sw.on{background:#143628;border-color:var(--ok);color:#bbf7d0}.sw .ch{font-size:12px;color:var(--mut);font-family:ui-monospace,Consolas,monospace}.sw .st{font-size:15px;font-weight:700}"
".grid-an{display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:10px}"
".an{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:10px}"
".an .row{display:flex;justify-content:space-between;font-family:ui-monospace,Consolas,monospace;font-size:12px;margin-bottom:6px}"
"input[type=range]{width:100%;accent-color:var(--acc)}"
".grid-m{display:grid;grid-template-columns:repeat(auto-fill,minmax(250px,1fr));gap:10px}"
".mc{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:11px}"
".mc .mh{display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;font-weight:700}"
".kv{display:grid;grid-template-columns:1fr 1fr;gap:4px 8px;font-size:12px;font-family:ui-monospace,Consolas,monospace;color:var(--mut);margin-bottom:8px}.kv b{color:var(--fg);font-weight:600}"
".mbtns{display:flex;gap:5px;flex-wrap:wrap}.mbtns button{flex:1;padding:5px 6px;font-size:12px}"
".form{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:10px}"
".fg{display:flex;flex-direction:column;gap:4px}.fg label{font-size:12px;color:var(--mut)}"
"input[type=text],input[type=number],select{background:#0b1324;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:7px 9px;font-size:13px;font-family:ui-monospace,Consolas,monospace;width:100%}"
"input:focus,select:focus{outline:none;border-color:var(--acc)}"
".tw{overflow-x:auto}table{width:100%;border-collapse:collapse;font-size:12px;font-family:ui-monospace,Consolas,monospace}"
"th,td{border-bottom:1px solid var(--line);padding:6px 5px;text-align:left;white-space:nowrap}th{color:var(--mut);font-weight:600}td input{min-width:68px;padding:4px 6px!important;font-size:12px!important}"
".hide{display:none}.msg{position:fixed;right:14px;bottom:14px;max-width:340px;padding:10px 14px;border-radius:8px;background:#1e293b;border:1px solid var(--acc);color:var(--fg);font-size:13px;z-index:99;box-shadow:0 8px 24px rgba(0,0,0,.45);display:none}"
".msg.ok{border-color:var(--ok)}.msg.err{border-color:var(--err)}.msg.warn{border-color:var(--warn)}"
".note{font-size:12px;color:var(--mut);margin-top:6px}"
".dmxbar{display:flex;flex-wrap:wrap;gap:4px}.dx{width:38px;padding:3px 2px;background:var(--panel2);border:1px solid var(--line);border-radius:4px;text-align:center;font:11px/1.2 ui-monospace,Consolas,monospace}.dx span{display:block;color:var(--mut);font-size:10px}"
"</style></head><body><div class='wrap'>"
"<div class='top'>"
"  <div class='brand'><span id='dot' class='dot'></span><div><div class='title' id='dname'>DMX 控制板</div><div class='sub' id='dsub'>连接中...</div></div></div>"
"  <div class='badges'><span class='b' id='btype'>类型: -</span><span class='b' id='bdmx'>DMX: -</span><span class='b' id='bup'>运行: -</span><span class='b' id='brst'>复位: -</span><span class='b err hide' id='bfs'>断线保护</span></div>"
"</div>"
"<div class='tabs'>"
"  <button class='tab act' data-t='ctrl'>实时控制</button>"
"  <button class='tab' id='tab-p' data-t='param'>参数设置</button>"
"  <button class='tab' data-t='cfg'>网络与系统</button>"
"</div>"
"<section id='s-ctrl'>"
"  <div id='ctrl-body' class='card'><h3>正在读取设备状态...</h3></div>"
"  <div id='dmx-card' class='card hide'><h3><span>DMX 通道监控</span><span class='note' style='margin:0'>相对起始地址</span></h3><div id='dmx-grid' class='dmxbar'></div></div>"
"</section>"
"<section id='s-param' class='hide'>"
"  <div class='card'><h3><span>运动参数配置</span><span class='bar' style='margin:0'><button id='btn-p-load'>重新读取</button><button id='btn-p-save' class='pri'>全部保存到 Flash</button></span></h3>"
"  <div id='param-body'></div><div class='note'>提示：先点击单路“应用”在 RAM 中调试，确认无误后再点“全部保存到 Flash”。Flash 写盘自带 2 秒冷却保护。</div></div>"
"</section>"
"<section id='s-cfg' class='hide'>"
"  <div class='card'><h3>网络与 DMX 配置</h3>"
"    <div class='form'>"
"      <div class='fg'><label>设备名称 (最多20字符)</label><input id='c-name' type='text' maxlength='20'></div>"
"      <div class='fg'><label>本机 IP</label><input id='c-ip' type='text'></div>"
"      <div class='fg'><label>子网掩码</label><input id='c-mask' type='text'></div>"
"      <div class='fg'><label>默认网关</label><input id='c-gw' type='text'></div>"
"      <div class='fg'><label>Art-Net 目标 IP</label><input id='c-dest' type='text'></div>"
"      <div class='fg'><label>DMX 起始地址 (1~512)</label><input id='c-dmx' type='number' min='1' max='512'></div>"
"      <div class='fg'><label>工作模式</label><select id='c-mode'>"
"        <option value='0'>0 - 无输入输出</option>"
"        <option value='1'>1 - DMX 输入</option>"
"        <option value='2'>2 - 网络输入</option>"
"        <option value='3'>3 - 网络 + DMX 输入</option>"
"        <option value='4'>4 - DMX 输入 -> 网络输出</option>"
"        <option value='5'>5 - 网络输入 -> DMX 输出</option>"
"      </select></div>"
"    </div>"
"    <div class='bar' style='margin-top:12px'><button id='btn-c-save' class='pri'>保存配置</button><button id='btn-c-load'>刷新配置</button></div>"
"    <div class='note'>修改 IP、掩码、网关或工作模式后设备将自动重启生效，届时请在浏览器输入新 IP 访问。</div>"
"  </div>"
"  <div class='card'><h3>切换设备类型（需重启）</h3>"
"    <div class='bar'>"
"      <select id='t-sel' style='max-width:220px'>"
"        <option value='1'>1 - 开关量 (16路 GPIO)</option>"
"        <option value='2'>2 - 模拟量 (16路 PWM)</option>"
"        <option value='3'>3 - 数码量 (8路步进电机)</option>"
"        <option value='4'>4 - 跳泉 (8路脉冲 N/V)</option>"
"      </select>"
"      <button id='btn-type' class='warn'>切换类型并重启</button>"
"    </div>"
"    <div class='note'>切换前会先停机进入安全状态并保存至 Flash；同一固件支持四种板型。</div>"
"  </div>"
"  <div class='card'><h3>系统维护</h3>"
"    <div class='bar'><button id='btn-reb' class='warn'>重启设备</button><button id='btn-fac' class='dan'>恢复出厂设置</button></div>"
"    <div class='note'>危险操作需再次点击按钮确认，防止误触。出厂默认 IP 为 192.168.1.10，类型恢复为数码量(3)。</div>"
"  </div>"
"</section>"
"</div><div id='msg' class='msg'></div>"
"<script>"
"(function(){"
"var TNAME=['未定义','开关量','模拟量','数码量','跳泉'];"
"var MNAME=['待机','顺时针','逆时针','定位','归零'];"
"var STTXT=['操作成功','已保存，设备即将重启生效','IP 或子网掩码非法','参数超出允许范围','Flash 写入失败或处于2秒冷却中'];"
"var curType=-1,tab='ctrl',busy=false,pollT=0,msgT=0,anT={},conf={},lastSt=null;"
"var $=function(id){return document.getElementById(id)};"
"function toast(txt,k){var m=$('msg');m.textContent=txt;m.className='msg '+(k||'');m.style.display='block';clearTimeout(msgT);msgT=setTimeout(function(){m.style.display='none'},3200);}"
"function confirmBtn(id,label,fn){var b=$(id);b.onclick=function(){if(!conf[id]){conf[id]=1;b.dataset.old=b.textContent;b.textContent='再点一次确认'+label;setTimeout(function(){if(conf[id]){conf[id]=0;b.textContent=b.dataset.old;}},4000);return;}conf[id]=0;b.textContent=b.dataset.old;fn();};}"
"function api(path,body){"
"  var opt={method:body?'POST':'GET',cache:'no-store',headers:{}};"
"  if(body){opt.headers['Content-Type']='application/json';opt.body=JSON.stringify(body);}"
"  var ac=typeof AbortController!=='undefined'?new AbortController():null;"
"  var tm=ac?setTimeout(function(){ac.abort()},2600):0;"
"  if(ac)opt.signal=ac.signal;"
"  return fetch(path,opt).then(function(r){clearTimeout(tm);if(!r.ok)throw new Error('HTTP '+r.status);return r.json();},function(e){clearTimeout(tm);throw e;});"
"}"
"function runCmd(b){if(busy){setTimeout(function(){runCmd(b)},80);return;}busy=true;api('/api/cmd',b).then(function(){busy=false;pollSoon(120);},function(){busy=false;toast('指令发送失败','err');});}"
"function mk(tag,cls,txt){var e=document.createElement(tag);if(cls)e.className=cls;if(txt!==undefined)e.textContent=txt;return e;}"
"function fmtUp(ms){var s=Math.floor(ms/1000),h=Math.floor(s/3600),m=Math.floor((s%3600)/60),x=s%60;return h+'h '+m+'m '+x+'s';}"
"function buildCtrl(t){"
"  curType=t;var root=$('ctrl-body');root.innerHTML='';"
"  $('tab-p').classList.toggle('hide',!(t===3||t===4));"
"  $('dmx-card').classList.toggle('hide',!(t>=1&&t<=4));"
"  if(t===1){"
"    var h=mk('h3');h.appendChild(mk('span','','开关量控制 (16路)'));"
"    var bar=mk('span','bar');bar.style.margin='0';"
"    var b1=mk('button','ok','全部开启');b1.onclick=function(){runCmd({cmd:'all',val:255})};"
"    var b0=mk('button','dan','全部关闭');b0.onclick=function(){runCmd({cmd:'all',val:0})};"
"    bar.appendChild(b1);bar.appendChild(b0);h.appendChild(bar);root.appendChild(h);"
"    var g=mk('div','grid-sw');"
"    for(var i=0;i<16;i++){(function(i){"
"      var d=mk('div','sw');d.id='sw-'+i;"
"      d.appendChild(mk('div','ch','CH '+(i+1)));"
"      var s=mk('div','st','OFF');s.id='sws-'+i;d.appendChild(s);"
"      d.onclick=function(){var on=d.classList.contains('on');runCmd({cmd:'d',ch:i+1,val:on?0:255});};"
"      g.appendChild(d);"
"    })(i);}root.appendChild(g);"
"  }else if(t===2){"
"    var h=mk('h3');h.appendChild(mk('span','','模拟量 PWM 控制 (16路)'));"
"    var bar=mk('span','bar');bar.style.margin='0';"
"    var b1=mk('button','pri','全亮 255');b1.onclick=function(){runCmd({cmd:'all',val:255})};"
"    var b0=mk('button','','全关 0');b0.onclick=function(){runCmd({cmd:'all',val:0})};"
"    bar.appendChild(b1);bar.appendChild(b0);h.appendChild(bar);root.appendChild(h);"
"    var g=mk('div','grid-an');"
"    for(var i=0;i<16;i++){(function(i){"
"      var d=mk('div','an');var r=mk('div','row');r.appendChild(mk('span','','CH '+(i+1)));"
"      var v=mk('span','','0 (0%)');v.id='anv-'+i;r.appendChild(v);d.appendChild(r);"
"      var sl=mk('input');sl.type='range';sl.min='0';sl.max='255';sl.value='0';sl.id='ans-'+i;"
"      sl.oninput=function(){var x=+sl.value;v.textContent=x+' ('+Math.round(x*100/255)+'%)';sl.dataset.drag='1';clearTimeout(anT[i]);anT[i]=setTimeout(function(){runCmd({cmd:'d',ch:i+1,val:x});},90);};"
"      sl.onchange=function(){sl.dataset.drag='0';runCmd({cmd:'d',ch:i+1,val:+sl.value});};"
"      d.appendChild(sl);g.appendChild(d);"
"    })(i);}root.appendChild(g);"
"  }else if(t===3){"
"    var h=mk('h3');h.appendChild(mk('span','','数码量步进电机控制 (8路)'));"
"    var bar=mk('span','bar');bar.style.margin='0';"
"    var bz=mk('button','pri','全部回零');bz.onclick=function(){runCmd({cmd:'z',id:255})};"
"    var bs=mk('button','dan','全部停止');bs.onclick=function(){runCmd({cmd:'m',id:255,val:0})};"
"    bar.appendChild(bz);bar.appendChild(bs);h.appendChild(bar);root.appendChild(h);"
"    var g=mk('div','grid-m');"
"    for(var i=0;i<8;i++){(function(i){"
"      var c=mk('div','mc');var mh=mk('div','mh');mh.appendChild(mk('span','','电机 '+(i+1)));"
"      var st=mk('span','b','-');st.id='ms-'+i;mh.appendChild(st);c.appendChild(mh);"
"      var kv=mk('div','kv');"
"      kv.appendChild(mk('span','','位置 '));var p=mk('b','','0');p.id='mp-'+i;kv.lastChild.appendChild(p);"
"      kv.appendChild(mk('span','','目标 '));var tg=mk('b','','0');tg.id='mt-'+i;kv.lastChild.appendChild(tg);"
"      kv.appendChild(mk('span','','速度 '));var sp=mk('b','','0');sp.id='mv-'+i;kv.lastChild.appendChild(sp);"
"      kv.appendChild(mk('span','','零点 '));var z=mk('b','','-');z.id='mz-'+i;kv.lastChild.appendChild(z);"
"      c.appendChild(kv);"
"      var bs2=mk('div','mbtns');"
"      var c1=mk('button','','顺转');c1.onclick=function(){runCmd({cmd:'m',id:i,val:1})};"
"      var c2=mk('button','','逆转');c2.onclick=function(){runCmd({cmd:'m',id:i,val:2})};"
"      var c3=mk('button','dan','停');c3.onclick=function(){runCmd({cmd:'m',id:i,val:0})};"
"      var c4=mk('button','pri','回零');c4.onclick=function(){runCmd({cmd:'z',id:i})};"
"      bs2.appendChild(c1);bs2.appendChild(c2);bs2.appendChild(c3);bs2.appendChild(c4);c.appendChild(bs2);g.appendChild(c);"
"    })(i);}root.appendChild(g);"
"  }else if(t===4){"
"    var h=mk('h3');h.appendChild(mk('span','','跳泉脉冲控制 (8路 N/V)'));"
"    var bar=mk('span','bar');bar.style.margin='0';"
"    var b1=mk('button','ok','全部顺跳');b1.onclick=function(){runCmd({cmd:'m',id:255,val:1})};"
"    var b2=mk('button','pri','全部逆跳');b2.onclick=function(){runCmd({cmd:'m',id:255,val:2})};"
"    var bs=mk('button','dan','全部停止');bs.onclick=function(){runCmd({cmd:'m',id:255,val:0})};"
"    bar.appendChild(b1);bar.appendChild(b2);bar.appendChild(bs);h.appendChild(bar);root.appendChild(h);"
"    var g=mk('div','grid-m');"
"    for(var i=0;i<8;i++){(function(i){"
"      var c=mk('div','mc');var mh=mk('div','mh');mh.appendChild(mk('span','','通道 '+(i+1)));"
"      var st=mk('span','b','-');st.id='ms-'+i;mh.appendChild(st);c.appendChild(mh);"
"      var kv=mk('div','kv');"
"      kv.appendChild(mk('span','','位置 '));var p=mk('b','','0');p.id='mp-'+i;kv.lastChild.appendChild(p);"
"      kv.appendChild(mk('span','','脉冲N '));var tg=mk('b','','0');tg.id='mt-'+i;kv.lastChild.appendChild(tg);"
"      kv.appendChild(mk('span','','针电平 '));var z=mk('b','','0');z.id='mz-'+i;kv.lastChild.appendChild(z);"
"      kv.appendChild(mk('span','','DMX向 '));var d=mk('b','','0');d.id='mv-'+i;kv.lastChild.appendChild(d);"
"      c.appendChild(kv);"
"      var bs2=mk('div','mbtns');"
"      var c1=mk('button','ok','顺跳');c1.onclick=function(){runCmd({cmd:'m',id:i,val:1})};"
"      var c2=mk('button','pri','逆跳');c2.onclick=function(){runCmd({cmd:'m',id:i,val:2})};"
"      var c3=mk('button','dan','停止');c3.onclick=function(){runCmd({cmd:'m',id:i,val:0})};"
"      bs2.appendChild(c1);bs2.appendChild(c2);bs2.appendChild(c3);c.appendChild(bs2);g.appendChild(c);"
"    })(i);}root.appendChild(g);"
"  }else{"
"    root.appendChild(mk('h3','','当前板型未定义'));"
"    root.appendChild(mk('div','note','请切换到【网络与系统】标签页，选择正确的设备类型（开关量/模拟量/数码量/跳泉）并重启。'));"
"  }"
"}"
"function renderStatus(d){"
"  lastSt=d;$('dot').className='dot on';"
"  $('dname').textContent=d.name||'DMX-ART';"
"  $('dsub').textContent=d.ip+'  |  MAC '+d.mac;"
"  $('btype').textContent='类型: '+(TNAME[d.type]||d.type)+'('+d.type+')';"
"  $('bdmx').textContent='DMX: '+d.dmx_start;"
"  $('bup').textContent='运行: '+fmtUp(d.uptime_ms);"
"  $('brst').textContent='复位: '+d.reset;"
"  $('bfs').classList.toggle('hide',!d.failsafe);"
"  if(curType!==d.type)buildCtrl(d.type);"
"  var dx=d.dmx||[];"
"  if(d.type===1){for(var i=0;i<16;i++){var v=dx[i]||0,e=$('sw-'+i);if(e){e.classList.toggle('on',v>127);$('sws-'+i).textContent=v>127?'ON':'OFF';}}}"
"  else if(d.type===2){for(var i=0;i<16;i++){var v=dx[i]||0,sl=$('ans-'+i);if(sl&&sl.dataset.drag!=='1'){sl.value=v;$('anv-'+i).textContent=v+' ('+Math.round(v*100/255)+'%)';}}}"
"  else if(d.type===3&&d.motors){for(var i=0;i<8;i++){var m=d.motors[i];if(!m)continue;$('mp-'+i).textContent=m.p;$('mt-'+i).textContent=m.t;$('mv-'+i).textContent=m.s+'Hz';$('mz-'+i).textContent=m.z?'已归零':'未归零';$('ms-'+i).textContent=(m.r?'运行 ':'停止 ')+(MNAME[m.m]||m.m);}}"
"  else if(d.type===4&&d.motors){for(var i=0;i<8;i++){var m=d.motors[i];if(!m)continue;$('mp-'+i).textContent=m.p;$('mt-'+i).textContent=m.x;$('mz-'+i).textContent=m.z?'高':'低';$('mv-'+i).textContent=m.m===2?'逆跳':(m.m===1?'顺跳':'停');$('ms-'+i).textContent=m.r?'运行中':'待机';}}"
"  var dg=$('dmx-grid');if(dg&&!$('dmx-card').classList.contains('hide')){"
"    if(dg.children.length!==dx.length){dg.innerHTML='';for(var i=0;i<dx.length;i++){var c=mk('div','dx');c.appendChild(mk('span','',String(d.dmx_start+i)));c.appendChild(mk('b','','0'));dg.appendChild(c);}}"
"    for(var i=0;i<dx.length;i++){dg.children[i].lastChild.textContent=dx[i];}"
"  }"
"}"
"function loadCfg(){if(busy){setTimeout(loadCfg,120);return;}busy=true;api('/api/cfg').then(function(c){busy=false;$('c-name').value=c.name||'';$('c-ip').value=c.ip||'';$('c-mask').value=c.mask||'';$('c-gw').value=c.gw||'';$('c-dest').value=c.dest||'';$('c-dmx').value=c.dmx_start||1;$('c-mode').value=String(c.work_mode);$('t-sel').value=String(c.type>=1&&c.type<=4?c.type:3);},function(){busy=false;toast('读取配置失败','err');});}"
"function loadParams(){if(busy){setTimeout(loadParams,120);return;}busy=true;api('/api/params').then(function(p){busy=false;var box=$('param-body');box.innerHTML='';"
"  if(p.type===3){var tw=mk('div','tw'),tb=mk('table'),th=mk('tr');['路','细分(步/圈)','最大速度(Hz)','加速度','归零速度','零点偏移','预偏移','自动归零','操作'].forEach(function(x){th.appendChild(mk('th','',x))});tb.appendChild(th);"
"    p.items.forEach(function(it,i){var tr=mk('tr');tr.appendChild(mk('td','','M'+(i+1)));"
"      var keys=['xf','ms','ac','zs','zo','po'];var ins={};"
"      keys.forEach(function(k){var td=mk('td'),in1=mk('input');in1.type='number';in1.value=it[k];ins[k]=in1;td.appendChild(in1);tr.appendChild(td);});"
"      var tda=mk('td'),sa=mk('select');sa.innerHTML='<option value=\"1\">开</option><option value=\"0\">关</option>';sa.value=String(it.az);tda.appendChild(sa);tr.appendChild(tda);"
"      var tdo=mk('td'),bo=mk('button','pri','应用');bo.onclick=function(){sendParam({id:i,xf:+ins.xf.value,ms:+ins.ms.value,ac:+ins.ac.value,zs:+ins.zs.value,zo:+ins.zo.value,po:+ins.po.value,az:+sa.value});};tdo.appendChild(bo);tr.appendChild(tdo);tb.appendChild(tr);});"
"    tw.appendChild(tb);box.appendChild(tw);"
"  }else if(p.type===4){var tw=mk('div','tw'),tb=mk('table'),th=mk('tr');['路','脉冲数 N (1~65535)','速度 V (500~25000Hz)','操作'].forEach(function(x){th.appendChild(mk('th','',x))});tb.appendChild(th);"
"    p.items.forEach(function(it,i){var tr=mk('tr');tr.appendChild(mk('td','','A'+(i+1)));"
"      var td1=mk('td'),in1=mk('input');in1.type='number';in1.value=it.n;td1.appendChild(in1);tr.appendChild(td1);"
"      var td2=mk('td'),in2=mk('input');in2.type='number';in2.value=it.v;td2.appendChild(in2);tr.appendChild(td2);"
"      var tdo=mk('td'),bo=mk('button','pri','应用');bo.onclick=function(){sendParam({id:i,n:+in1.value,v:+in2.value});};tdo.appendChild(bo);tr.appendChild(tdo);tb.appendChild(tr);});"
"    tw.appendChild(tb);box.appendChild(tw);"
"  }else{box.appendChild(mk('div','note','开关量与模拟量无需运动参数。'));}"
"},function(){busy=false;toast('读取参数失败','err');});}"
"function sendParam(o){if(busy){setTimeout(function(){sendParam(o)},80);return;}busy=true;api('/api/params',o).then(function(r){busy=false;toast(STTXT[r.st]||('返回 '+r.st),r.st<=1?'ok':'err');},function(){busy=false;toast('参数下发失败','err');});}"
"function pollSoon(ms){clearTimeout(pollT);pollT=setTimeout(poll,ms);}"
"function poll(){"
"  if(tab!=='ctrl'){pollSoon(1500);return;}"
"  if(busy){pollSoon(250);return;}"
"  busy=true;api('/api/status').then(function(d){busy=false;renderStatus(d);pollSoon(650);},function(){busy=false;$('dot').className='dot off';pollSoon(1200);});"
"}"
"document.querySelectorAll('.tab').forEach(function(b){b.onclick=function(){"
"  tab=b.dataset.t;document.querySelectorAll('.tab').forEach(function(x){x.classList.toggle('act',x===b)});"
"  $('s-ctrl').classList.toggle('hide',tab!=='ctrl');$('s-param').classList.toggle('hide',tab!=='param');$('s-cfg').classList.toggle('hide',tab!=='cfg');"
"  if(tab==='cfg')loadCfg();else if(tab==='param')loadParams();else pollSoon(80);"
"};});"
"$('btn-c-load').onclick=loadCfg;$('btn-p-load').onclick=loadParams;"
"$('btn-p-save').onclick=function(){sendParam({action:'save'});};"
"$('btn-c-save').onclick=function(){"
"  if(busy){toast('忙，请稍候','warn');return;}busy=true;"
"  var dmMax=curType===3?465:(curType===4?505:(curType===1||curType===2?497:512));"
"  api('/api/cfg',{name:$('c-name').value.trim(),ip:$('c-ip').value.trim(),mask:$('c-mask').value.trim(),gw:$('c-gw').value.trim(),dest:$('c-dest').value.trim(),dmx_start:+$('c-dmx').value,work_mode:+$('c-mode').value})"
"  .then(function(r){busy=false;var m=r.st===3?('参数越界（当前板型 DMX 起始地址最大 '+dmMax+'）'):(STTXT[r.st]||('返回 '+r.st));toast(m,r.st===0?'ok':(r.st===1?'warn':'err'));},function(){busy=false;toast('保存请求失败','err');});"
"};"
"confirmBtn('btn-type','切换类型',function(){var nt=+$('t-sel').value;busy=true;api('/api/type',{type:nt}).then(function(r){busy=false;toast(STTXT[r.st]||('返回 '+r.st),r.st<=1?'warn':'err');},function(){busy=false;toast('切换失败','err');});});"
"confirmBtn('btn-reb','重启',function(){busy=true;api('/api/reboot',{}).then(function(){busy=false;toast('设备正在重启，请几秒后刷新页面','warn');},function(){busy=false;toast('重启请求失败','err');});});"
"confirmBtn('btn-fac','恢复出厂',function(){busy=true;api('/api/factory',{}).then(function(r){busy=false;toast(r.st<=1?'已恢复出厂配置，设备重启后生效（默认IP 192.168.1.10）':STTXT[r.st],r.st<=1?'warn':'err');},function(){busy=false;toast('恢复出厂失败','err');});});"
"pollSoon(100);"
"})();"
"</script></body></html>";

/* ================= 安全字符串/JSON 工具 ================= */
static u32 jprintf(char *buf, u32 cap, u32 pos, const char *fmt, ...)
{
    int n;
    va_list ap;
    if(pos >= cap) return cap;
    va_start(ap, fmt);
    n = vsnprintf(buf + pos, cap - pos, fmt, ap);
    va_end(ap);
    if(n < 0) return pos;
    if((u32)n >= (cap - pos)) return cap - 1u;
    return pos + (u32)n;
}

static u32 jstr_esc(char *buf, u32 cap, u32 pos, const char *s, u32 max_in)
{
    u32 i;
    pos = jprintf(buf, cap, pos, "\"");
    for(i = 0; i < max_in && s[i] != '\0'; i++)
    {
        unsigned char c = (unsigned char)s[i];
        if(c == '"' || c == '\\')
        {
            if(pos + 2u >= cap) break;
            buf[pos++] = '\\';
            buf[pos++] = (char)c;
        }
        else if(c < 0x20u)
        {
            if(pos + 1u >= cap) break;
            buf[pos++] = ' ';
        }
        else
        {
            if(pos + 1u >= cap) break;
            buf[pos++] = (char)c;
        }
    }
    pos = jprintf(buf, cap, pos, "\"");
    return pos;
}

/* 跳过 JSON 字符串值与嵌套结构，避免设备名等字段值里的 "\"ip\":" 误命中键名 */
static const char *json_find_val(const char *json, const char *key)
{
    const char *p = json;
    u32 klen;
    if(json == NULL || key == NULL) return NULL;
    klen = (u32)strlen(key);
    while(*p != '\0' && *p != '{') p++;
    if(*p == '{') p++;

    while(*p != '\0')
    {
        const char *kstart;
        u32 len;
        while(*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ',') p++;
        if(*p == '}' || *p == '\0') break;
        if(*p != '"')
        {
            p++;
            continue;
        }
        kstart = ++p;
        while(*p != '\0' && *p != '"')
        {
            if(*p == '\\' && p[1] != '\0') p += 2;
            else p++;
        }
        len = (u32)(p - kstart);
        if(*p != '"') break;
        p++;
        while(*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        if(*p != ':') continue;
        p++;
        while(*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;

        if(len == klen && memcmp(kstart, key, klen) == 0)
        {
            return p;
        }
        /* 跳过当前值（仅针对顶层简单 JSON：字符串 / 字面量 / 数字 / 简单数组） */
        if(*p == '"')
        {
            p++;
            while(*p != '\0' && *p != '"')
            {
                if(*p == '\\' && p[1] != '\0') p += 2;
                else p++;
            }
            if(*p == '"') p++;
        }
        else if(*p == '{' || *p == '[')
        {
            int depth = 1;
            char open = *p++;
            char close = (open == '{') ? '}' : ']';
            while(*p != '\0' && depth > 0)
            {
                if(*p == '"')
                {
                    p++;
                    while(*p != '\0' && *p != '"')
                    {
                        if(*p == '\\' && p[1] != '\0') p += 2;
                        else p++;
                    }
                    if(*p == '"') p++;
                    continue;
                }
                if(*p == open) depth++;
                else if(*p == close) depth--;
                p++;
            }
        }
        else
        {
            while(*p != '\0' && *p != ',' && *p != '}') p++;
        }
    }
    return NULL;
}

static u8 json_get_i32(const char *json, const char *key, int32_t *out)
{
    const char *v = json_find_val(json, key);
    char *endp = NULL;
    long val;
    if(v == NULL || out == NULL) return 0u;
    if(*v != '-' && (*v < '0' || *v > '9')) return 0u;
    errno = 0;
    val = strtol(v, &endp, 10);
    if(endp == v || errno == ERANGE || val < (long)INT32_MIN || val > (long)INT32_MAX) return 0u;
    *out = (int32_t)val;
    return 1u;
}

static void utf8_copy_trunc(char *dst, u32 dst_sz, const char *src)
{
    u32 n = 0u;
    if(dst == NULL || dst_sz == 0u || src == NULL) return;
    while(src[n] != '\0' && n + 1u < dst_sz)
    {
        unsigned char c = (unsigned char)src[n];
        u32 clen = 1u;
        if((c & 0xE0u) == 0xC0u) clen = 2u;
        else if((c & 0xF0u) == 0xE0u) clen = 3u;
        else if((c & 0xF8u) == 0xF0u) clen = 4u;
        if(n + clen >= dst_sz) break;
        for(u32 k = 0; k < clen && src[n + k] != '\0'; k++)
        {
            dst[n + k] = src[n + k];
        }
        n += clen;
    }
    dst[n] = '\0';
}

static u8 json_get_str(const char *json, const char *key, char *out, u32 out_sz)
{
    const char *v = json_find_val(json, key);
    u32 n = 0u;
    if(v == NULL || out == NULL || out_sz == 0u || *v != '"') return 0u;
    v++;
    while(*v != '\0' && *v != '"')
    {
        char c = *v++;
        if(c == '\\' && *v != '\0')
        {
            c = *v++;
            if(c == 'n' || c == 'r' || c == 't') c = ' ';
        }
        if(n + 1u < out_sz) out[n++] = c;
    }
    out[n] = '\0';
    return (*v == '"') ? 1u : 0u;
}

static u8 parse_ipv4(const char *s, u8 out[4])
{
    u32 i;
    const char *p = s;
    if(s == NULL || out == NULL) return 0u;
    for(i = 0; i < 4u; i++)
    {
        u32 val = 0u;
        u32 digits = 0u;
        while(*p >= '0' && *p <= '9')
        {
            val = val * 10u + (u32)(*p - '0');
            if(val > 255u) return 0u;
            digits++;
            p++;
        }
        if(digits == 0u || digits > 3u) return 0u;
        out[i] = (u8)val;
        if(i < 3u)
        {
            if(*p != '.') return 0u;
            p++;
        }
    }
    return (*p == '\0') ? 1u : 0u;
}

static u8 json_get_ip(const char *json, const char *key, u8 out[4])
{
    char tmp[20];
    if(!json_get_str(json, key, tmp, sizeof(tmp))) return 0u;
    return parse_ipv4(tmp, out);
}

/* ================= HTTP 响应准备 ================= */
static void Web_SetResponse(int code, const char *status_txt, const char *ctype, const char *body, u32 body_len)
{
    int hlen;
    if(body == NULL) body_len = 0u;
    hlen = snprintf(s_tx_hdr, sizeof(s_tx_hdr),
                    "HTTP/1.1 %d %s\r\n"
                    "Content-Type: %s\r\n"
                    "Content-Length: %u\r\n"
                    "Cache-Control: no-store\r\n"
                    "X-Content-Type-Options: nosniff\r\n"
                    "Connection: close\r\n\r\n",
                    code, status_txt, ctype, (unsigned int)body_len);
    if(hlen < 0) hlen = 0;
    if((u32)hlen >= sizeof(s_tx_hdr)) hlen = (int)(sizeof(s_tx_hdr) - 1u);
    s_tx_hdr_len = (u32)hlen;
    s_tx_hdr_off = 0u;
    s_tx_body = body;
    s_tx_body_len = body_len;
    s_tx_body_off = 0u;
    s_tx_active = 1u;
    s_last_act_ms = g_ms_tick;
}

static void Web_SendJson(int code, const char *status_txt, u32 json_len)
{
    Web_SetResponse(code, status_txt, "application/json; charset=utf-8", s_json_buf, json_len);
}

static void Web_SendStatusCode(int code, const char *status_txt, u8 st)
{
    u32 n = jprintf(s_json_buf, sizeof(s_json_buf), 0u, "{\"st\":%u}", (unsigned int)st);
    Web_SendJson(code, status_txt, n);
}

/* ================= API 处理 ================= */
static void Handle_ApiStatus(void)
{
    u8 t = App_GetType();
    u32 dmx_cnt = (t == SHEBEI_TYPE_DIGITAL) ? (MOTOR_NUM * 6u) :
                  (t == SHEBEI_TYPE_TIAOQUAN) ? MOTOR_NUM : 16u;
    u32 avail = (DMX_A < 512u) ? (512u - (u32)DMX_A) : 0u;
    u32 i, p = 0u;
    char name_buf[21];

    if(dmx_cnt > avail) dmx_cnt = avail;
    memcpy(name_buf, CFG->shebei_name, 20u);
    name_buf[20] = '\0';

    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "{\"name\":");
    p = jstr_esc(s_json_buf, sizeof(s_json_buf), p, name_buf, 20u);
    p = jprintf(s_json_buf, sizeof(s_json_buf), p,
                ",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\""
                ",\"ip\":\"%u.%u.%u.%u\""
                ",\"type\":%u"
                ",\"dmx_start\":%u"
                ",\"mode\":%u"
                ",\"uptime_ms\":%lu"
                ",\"failsafe\":%u"
                ",\"reset\":",
                MACAddr[0], MACAddr[1], MACAddr[2], MACAddr[3], MACAddr[4], MACAddr[5],
                IPAddr[0], IPAddr[1], IPAddr[2], IPAddr[3],
                (unsigned int)t,
                (unsigned int)(DMX_A + 1u),
                (unsigned int)CFG->gongzuo_moshi,
                (unsigned long)g_ms_tick,
                (unsigned int)App_IsFailSafeActive());
    p = jstr_esc(s_json_buf, sizeof(s_json_buf), p, App_GetResetCause(), 16u);

    p = jprintf(s_json_buf, sizeof(s_json_buf), p, ",\"dmx\":[");
    for(i = 0; i < dmx_cnt; i++)
    {
        p = jprintf(s_json_buf, sizeof(s_json_buf), p, "%s%u", i ? "," : "",
                    (unsigned int)dmx_data[(u32)DMX_A + i]);
    }
    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "]");

    if(t == SHEBEI_TYPE_DIGITAL || t == SHEBEI_TYPE_TIAOQUAN)
    {
        p = jprintf(s_json_buf, sizeof(s_json_buf), p, ",\"motors\":[");
        for(i = 0; i < MOTOR_NUM; i++)
        {
            u8 zero_ok = 0u;
            u8 mode = 0u;
            u32 max_pos = 0u;
            int32_t spd = motors[i].is_running ? (int32_t)motors[i].cur_speed : 0;

            if(t == SHEBEI_TYPE_TIAOQUAN)
            {
                zero_ok = TqGpioLevel((uint8_t)i);
                mode = TqDmxDir((uint8_t)i);
                max_pos = tq_axes[i].pulses;
            }
            else
            {
                zero_ok = (dmx_motors[i]._ZeroState == GUILING_CHENGGONG && !dmx_motors[i].zero_timed_out) ? 1u : 0u;
                mode = (u8)motors[i].mode;
                max_pos = dmx_motors[i]._maxPos;
            }

            p = jprintf(s_json_buf, sizeof(s_json_buf), p,
                        "%s{\"p\":%ld,\"t\":%ld,\"s\":%ld,\"z\":%u,\"r\":%u,\"m\":%u,\"x\":%lu}",
                        i ? "," : "",
                        (long)motors[i].current_pos,
                        (long)motors[i].target_pos,
                        (long)spd,
                        (unsigned int)zero_ok,
                        (unsigned int)(motors[i].is_running ? 1u : 0u),
                        (unsigned int)mode,
                        (unsigned long)max_pos);
        }
        p = jprintf(s_json_buf, sizeof(s_json_buf), p, "]");
    }
    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "}");
    Web_SendJson(200, "OK", p);
}

static void Handle_ApiGetCfg(void)
{
    u32 p = 0u;
    char name_buf[21];
    u16 start = (u16)(((u16)CFG->dmx_start_addr[1] << 8) | CFG->dmx_start_addr[0]);
    memcpy(name_buf, CFG->shebei_name, 20u);
    name_buf[20] = '\0';

    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "{\"name\":");
    p = jstr_esc(s_json_buf, sizeof(s_json_buf), p, name_buf, 20u);
    p = jprintf(s_json_buf, sizeof(s_json_buf), p,
                ",\"ip\":\"%u.%u.%u.%u\""
                ",\"mask\":\"%u.%u.%u.%u\""
                ",\"gw\":\"%u.%u.%u.%u\""
                ",\"dest\":\"%u.%u.%u.%u\""
                ",\"dmx_start\":%u"
                ",\"work_mode\":%u"
                ",\"type\":%u}",
                CFG->src_ip[0], CFG->src_ip[1], CFG->src_ip[2], CFG->src_ip[3],
                CFG->mask[0], CFG->mask[1], CFG->mask[2], CFG->mask[3],
                CFG->gateway[0], CFG->gateway[1], CFG->gateway[2], CFG->gateway[3],
                CFG->dest_ip[0], CFG->dest_ip[1], CFG->dest_ip[2], CFG->dest_ip[3],
                (unsigned int)start,
                (unsigned int)CFG->gongzuo_moshi,
                (unsigned int)App_GetType());
    Web_SendJson(200, "OK", p);
}

static void Handle_ApiSetCfg(const char *body)
{
    static device_cfg_t s_cfg;
    char name_tmp[24];
    u8 ip_tmp[4];
    int32_t v;
    u8 st;

    DevCfg_Fill(&s_cfg);

    if(json_get_str(body, "name", name_tmp, sizeof(name_tmp)))
    {
        memset(s_cfg.shebei_name, 0, sizeof(s_cfg.shebei_name));
        utf8_copy_trunc((char *)s_cfg.shebei_name, (u32)sizeof(s_cfg.shebei_name), name_tmp);
    }
    if(json_find_val(body, "ip") != NULL)
    {
        if(!json_get_ip(body, "ip", ip_tmp)) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_IP); return; }
        memcpy(s_cfg.src_ip, ip_tmp, 4u);
    }
    if(json_find_val(body, "mask") != NULL)
    {
        if(!json_get_ip(body, "mask", ip_tmp)) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_IP); return; }
        memcpy(s_cfg.mask, ip_tmp, 4u);
    }
    if(json_find_val(body, "gw") != NULL)
    {
        if(!json_get_ip(body, "gw", ip_tmp)) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_IP); return; }
        memcpy(s_cfg.gateway, ip_tmp, 4u);
    }
    if(json_find_val(body, "dest") != NULL)
    {
        if(!json_get_ip(body, "dest", ip_tmp)) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_IP); return; }
        memcpy(s_cfg.dest_ip, ip_tmp, 4u);
    }
    if(json_get_i32(body, "dmx_start", &v))
    {
        if(v < 1 || v > 512) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE); return; }
        s_cfg.dmx_start_addr = (u16)v;
    }
    if(json_get_i32(body, "work_mode", &v))
    {
        if(v < 0 || v > GONGZUO_MODE_DMX_OUT_NET_IN) { Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE); return; }
        s_cfg.gongzuo_moshi = (u8)v;
    }

    st = DevCfg_Apply(&s_cfg);
    Web_SendStatusCode(200, "OK", st);
    if(st == DEV_ST_NEED_REBOOT)
    {
        App_ScheduleReboot(350u);
    }
}

static void Handle_ApiType(const char *body)
{
    int32_t nt;
    u8 st;
    if(!json_get_i32(body, "type", &nt) || nt < SHEBEI_TYPE_SWITCH || nt > SHEBEI_TYPE_TIAOQUAN)
    {
        Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
        return;
    }
    st = DevCfg_SwitchType((u8)nt);
    Web_SendStatusCode(200, "OK", st);
    if(st == DEV_ST_NEED_REBOOT)
    {
        App_ScheduleReboot(350u);
    }
}

static void Handle_ApiGetParams(void)
{
    u8 t = App_GetType();
    u32 i, p = 0u;
    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "{\"type\":%u,\"items\":[", (unsigned int)t);
    if(t == SHEBEI_TYPE_DIGITAL)
    {
        for(i = 0; i < MOTOR_NUM; i++)
        {
            p = jprintf(s_json_buf, sizeof(s_json_buf), p,
                        "%s{\"xf\":%lu,\"ms\":%lu,\"ac\":%lu,\"zs\":%lu,\"zo\":%ld,\"po\":%ld,\"az\":%u}",
                        i ? "," : "",
                        (unsigned long)dmx_motors[i]._maxPos,
                        (unsigned long)dmx_motors[i]._maxSpeed,
                        (unsigned long)dmx_motors[i]._accel,
                        (unsigned long)dmx_motors[i]._ZeroSpeed,
                        (long)dmx_motors[i].zero_offset,
                        (long)dmx_motors[i].pre_zero_offset,
                        (unsigned int)dmx_motors[i].auto_zero);
        }
    }
    else if(t == SHEBEI_TYPE_TIAOQUAN)
    {
        for(i = 0; i < MOTOR_NUM; i++)
        {
            p = jprintf(s_json_buf, sizeof(s_json_buf), p,
                        "%s{\"n\":%u,\"v\":%u}",
                        i ? "," : "",
                        (unsigned int)tq_axes[i].pulses,
                        (unsigned int)tq_axes[i].speed);
        }
    }
    p = jprintf(s_json_buf, sizeof(s_json_buf), p, "]}");
    Web_SendJson(200, "OK", p);
}

static void Handle_ApiSetParams(const char *body)
{
    u8 t = App_GetType();
    char act[16];
    int32_t id;

    if(json_get_str(body, "action", act, sizeof(act)))
    {
        if(strcmp(act, "save") == 0)
        {
            u8 ok = 1u;
            if(t == SHEBEI_TYPE_DIGITAL) ok = ShuMa_SaveParams();
            else if(t == SHEBEI_TYPE_TIAOQUAN) ok = TqSaveParams();
            else ok = App_SaveParams();
            Web_SendStatusCode(200, "OK", ok ? DEV_ST_OK : DEV_ST_FLASH_ERR);
            return;
        }
        if(strcmp(act, "reinit") == 0)
        {
            int32_t rid = 255;
            (void)json_get_i32(body, "id", &rid);
            if(t == SHEBEI_TYPE_DIGITAL) ShuMa_RequestReinit((u8)rid);
            else if(t == SHEBEI_TYPE_TIAOQUAN) TqRequestReinit((u8)rid);
            Web_SendStatusCode(200, "OK", DEV_ST_OK);
            return;
        }
    }

    if(!json_get_i32(body, "id", &id) || id < 0 || id >= MOTOR_NUM)
    {
        Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
        return;
    }

    if(t == SHEBEI_TYPE_TIAOQUAN)
    {
        int32_t n = (int32_t)tq_axes[id].pulses;
        int32_t v = (int32_t)tq_axes[id].speed;
        (void)json_get_i32(body, "n", &n);
        (void)json_get_i32(body, "v", &v);
        if(n < TQ_N_MIN || n > TQ_N_MAX || v < TQ_V_MIN || v > TQ_V_MAX)
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        if(TqSetAxis((uint8_t)id, (uint32_t)n, (uint32_t)v))
        {
            TqMarkParamChanged((uint8_t)id);
        }
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }
    if(t == SHEBEI_TYPE_DIGITAL)
    {
        int32_t xf = (int32_t)dmx_motors[id]._maxPos;
        int32_t ms = (int32_t)dmx_motors[id]._maxSpeed;
        int32_t ac = (int32_t)dmx_motors[id]._accel;
        int32_t zs = (int32_t)dmx_motors[id]._ZeroSpeed;
        int32_t zo = dmx_motors[id].zero_offset;
        int32_t po = dmx_motors[id].pre_zero_offset;
        int32_t az = (int32_t)dmx_motors[id].auto_zero;
        (void)json_get_i32(body, "xf", &xf);
        (void)json_get_i32(body, "ms", &ms);
        (void)json_get_i32(body, "ac", &ac);
        (void)json_get_i32(body, "zs", &zs);
        (void)json_get_i32(body, "zo", &zo);
        (void)json_get_i32(body, "po", &po);
        (void)json_get_i32(body, "az", &az);
        if(xf < 800 || xf > 25600 || ms < 500 || ms > 25000 ||
           ac < 1000 || ac > 50000 || zs < 300 || zs > 2500 ||
           zo < -3200 || zo > 3200 || po < 0 || po > 2000 ||
           az < 0 || az > 1)
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        ShuMa_SetMotorParams((uint8_t)id, (uint16_t)xf, (float)ms, (float)ac,
                             (float)zs, zo, po, (uint8_t)az);
        if(SM_CFG != NULL)
        {
            SM_CFG->xinfen[id * 2]     = (u8)(xf & 0xFF);
            SM_CFG->xinfen[id * 2 + 1] = (u8)((xf >> 8) & 0xFF);
        }
        /* 已直接调用 ShuMa_SetMotorParams 生效，只需同步参数缓存，不再触发 300ms 二次停机归零 */
        ShuMa_SyncParamCache();
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }

    Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
}

static void Handle_ApiCmd(const char *body)
{
    u8 t = App_GetType();
    char cmd[8];
    if(!json_get_str(body, "cmd", cmd, sizeof(cmd)))
    {
        Web_SendStatusCode(400, "Bad Request", DEV_ST_BAD_RANGE);
        return;
    }

    if(strcmp(cmd, "d") == 0)
    {
        int32_t ch, val;
        if(!json_get_i32(body, "ch", &ch) || !json_get_i32(body, "val", &val) ||
           ch < 1 || ch > 512 || val < 0 || val > 255 || ((u32)DMX_A + (u32)ch - 1u) >= 512u)
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        dmx_data[(u32)DMX_A + (u32)ch - 1u] = (u8)val;
        App_TouchControlActivity();
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }
    if(strcmp(cmd, "all") == 0)
    {
        int32_t val;
        u32 i;
        if(!json_get_i32(body, "val", &val) || val < 0 || val > 255)
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        for(i = 0; i < 16u && ((u32)DMX_A + i) < 512u; i++)
        {
            dmx_data[(u32)DMX_A + i] = (u8)val;
        }
        App_TouchControlActivity();
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }
    if(strcmp(cmd, "m") == 0)
    {
        int32_t id, val;
        if(!json_get_i32(body, "id", &id) || !json_get_i32(body, "val", &val) ||
           val < 0 || val > 2 || (id < 0 || (id >= MOTOR_NUM && id != 255)))
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        App_TouchControlActivity();
        if(t == SHEBEI_TYPE_TIAOQUAN)
        {
            TqJump((uint8_t)id, (uint8_t)val);
        }
        else if(t == SHEBEI_TYPE_DIGITAL)
        {
            if(id == 255)
            {
                u32 i;
                for(i = 0; i < MOTOR_NUM; i++)
                {
                    Stepper_Stop((uint8_t)i);
                    dmx_motors[i]._ZeroState = GUILING_CHENGGONG;
                    dmx_motors[i].stop_hold = 1u;
                    if(App_DmxWindowOk())
                    {
                        u32 k;
                        dmx_data[DMX_A + i * 6u + 1u] = 0u;
                        for(k = 0; k < 5u; k++) dmx_motors[i].hold_snap[k] = dmx_data[DMX_A + i * 6u + k];
                    }
                }
            }
            else
            {
                if(App_DmxWindowOk()) dmx_data[DMX_A + (u32)id * 6u + 1u] = (u8)val;
                if(val == 0)
                {
                    Stepper_Stop((uint8_t)id);
                    dmx_motors[id]._ZeroState = GUILING_CHENGGONG;
                    dmx_motors[id].stop_hold = 1u;
                    if(App_DmxWindowOk())
                    {
                        u32 k;
                        for(k = 0; k < 5u; k++) dmx_motors[id].hold_snap[k] = dmx_data[DMX_A + (u32)id * 6u + k];
                    }
                }
                else
                {
                    dmx_motors[id].stop_hold = 0u;
                }
            }
        }
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }
    if(strcmp(cmd, "z") == 0)
    {
        int32_t id;
        if(!json_get_i32(body, "id", &id) || (id < 0 || (id >= MOTOR_NUM && id != 255)))
        {
            Web_SendStatusCode(200, "OK", DEV_ST_BAD_RANGE);
            return;
        }
        App_TouchControlActivity();
        if(t == SHEBEI_TYPE_TIAOQUAN)
        {
            TqJump((uint8_t)id, TQ_DIR_STOP);
        }
        else if(t == SHEBEI_TYPE_DIGITAL)
        {
            if(id == 255)
            {
                u32 i;
                for(i = 0; i < MOTOR_NUM; i++) ShuMa_StartZero((uint8_t)i);
            }
            else
            {
                ShuMa_StartZero((uint8_t)id);
            }
        }
        Web_SendStatusCode(200, "OK", DEV_ST_OK);
        return;
    }
    Web_SendStatusCode(400, "Bad Request", DEV_ST_BAD_RANGE);
}

/* ================= HTTP 请求解析与路由 ================= */
static int find_content_length(const char *hdr, u32 hdr_len)
{
    u32 i;
    const char *key = "content-length:";
    u32 klen = 15u;
    for(i = 0; i + klen < hdr_len; i++)
    {
        u32 j, match = 1u;
        for(j = 0; j < klen; j++)
        {
            unsigned char a = (unsigned char)hdr[i + j];
            if(a >= 'A' && a <= 'Z') a = (unsigned char)(a + 32u);
            if(a != (unsigned char)key[j]) { match = 0u; break; }
        }
        if(match)
        {
            const char *p = hdr + i + klen;
            while(*p == ' ' || *p == '\t') p++;
            if(*p < '0' || *p > '9') return -1;
            return (int)strtol(p, NULL, 10);
        }
    }
    return 0;
}

static const char *find_header_val(const char *hdr, u32 hdr_len, const char *name)
{
    u32 i, klen = (u32)strlen(name);
    for(i = 0; i + klen < hdr_len; i++)
    {
        u32 j, match = 1u;
        if(i > 0u && hdr[i - 1u] != '\n') continue;
        for(j = 0; j < klen; j++)
        {
            unsigned char a = (unsigned char)hdr[i + j];
            unsigned char b = (unsigned char)name[j];
            if(a >= 'A' && a <= 'Z') a = (unsigned char)(a + 32u);
            if(b >= 'A' && b <= 'Z') b = (unsigned char)(b + 32u);
            if(a != b) { match = 0u; break; }
        }
        if(match)
        {
            const char *p = hdr + i + klen;
            while(*p == ' ' || *p == '\t') p++;
            return p;
        }
    }
    return NULL;
}

/* 浏览器跨站 POST 必带 Origin；若存在则必须与 Host 一致，防止局域网内其他网页伪造控制/恢复出厂请求 */
static u8 check_origin_ok(const char *hdr, u32 hdr_len)
{
    const char *orig = find_header_val(hdr, hdr_len, "origin:");
    const char *host = find_header_val(hdr, hdr_len, "host:");
    char ohost[48], hval[48];
    u32 n = 0u;
    if(orig == NULL) return 1u;
    if(host == NULL) return 0u;
    if(strncmp(orig, "http://", 7) == 0) orig += 7;
    else if(strncmp(orig, "https://", 8) == 0) orig += 8;
    else return 0u;
    while(*orig != '\0' && *orig != '\r' && *orig != '\n' && *orig != '/' && n + 1u < sizeof(ohost))
    {
        char c = *orig++;
        if(c >= 'A' && c <= 'Z') c = (char)(c + 32);
        ohost[n++] = c;
    }
    ohost[n] = '\0';
    n = 0u;
    while(*host != '\0' && *host != '\r' && *host != '\n' && *host != ' ' && n + 1u < sizeof(hval))
    {
        char c = *host++;
        if(c >= 'A' && c <= 'Z') c = (char)(c + 32);
        hval[n++] = c;
    }
    hval[n] = '\0';
    return (strcmp(ohost, hval) == 0) ? 1u : 0u;
}

static void Web_DispatchRequest(void)
{
    char method[8];
    char path[48];
    const char *p = s_req_buf;
    const char *hdr_end = strstr(s_req_buf, "\r\n\r\n");
    u32 hdr_len = (hdr_end != NULL) ? ((u32)(hdr_end - s_req_buf) + 4u) : s_req_len;
    const char *body = (hdr_end != NULL) ? (hdr_end + 4) : "";
    u32 i;

    for(i = 0; i < sizeof(method) - 1u && *p != '\0' && *p != ' '; i++) method[i] = *p++;
    method[i] = '\0';
    if(*p == ' ') p++;
    for(i = 0; i < sizeof(path) - 1u && *p != '\0' && *p != ' ' && *p != '?'; i++) path[i] = *p++;
    path[i] = '\0';

    if(strcmp(method, "GET") == 0)
    {
        if(strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)
        {
            Web_SetResponse(200, "OK", "text/html; charset=utf-8",
                            s_index_html, (u32)(sizeof(s_index_html) - 1u));
            return;
        }
        if(strcmp(path, "/favicon.ico") == 0)
        {
            Web_SetResponse(204, "No Content", "text/plain", "", 0u);
            return;
        }
        if(strcmp(path, "/api/status") == 0) { Handle_ApiStatus(); return; }
        if(strcmp(path, "/api/cfg") == 0)    { Handle_ApiGetCfg(); return; }
        if(strcmp(path, "/api/params") == 0) { Handle_ApiGetParams(); return; }
    }
    else if(strcmp(method, "POST") == 0)
    {
        if(!check_origin_ok(s_req_buf, hdr_len))
        {
            Web_SetResponse(403, "Forbidden", "text/plain", "Forbidden", 9u);
            return;
        }
        if(strcmp(path, "/api/cfg") == 0)     { Handle_ApiSetCfg(body); return; }
        if(strcmp(path, "/api/type") == 0)    { Handle_ApiType(body); return; }
        if(strcmp(path, "/api/params") == 0)  { Handle_ApiSetParams(body); return; }
        if(strcmp(path, "/api/cmd") == 0)     { Handle_ApiCmd(body); return; }
        if(strcmp(path, "/api/reboot") == 0)
        {
            Web_SendStatusCode(200, "OK", DEV_ST_OK);
            App_ScheduleReboot(350u);
            return;
        }
        if(strcmp(path, "/api/factory") == 0)
        {
            u8 st = DevCfg_Factory();
            Web_SendStatusCode(200, "OK", st);
            if(st == DEV_ST_NEED_REBOOT) App_ScheduleReboot(350u);
            return;
        }
    }

    Web_SetResponse(404, "Not Found", "text/plain", "Not Found", 9u);
}

static void Web_ResetSession(void)
{
    s_req_len = 0u;
    s_req_buf[0] = '\0';
    s_req_ready = 0u;
    s_tx_hdr_len = 0u;
    s_tx_hdr_off = 0u;
    s_tx_body = NULL;
    s_tx_body_len = 0u;
    s_tx_body_off = 0u;
    s_tx_active = 0u;
    s_closing = 0u;
}

static void Web_PumpSend(void)
{
    u32 rem, send_len;
    u8 err;

    if(s_client_sock == WEB_SOCK_INVALID || !s_tx_active || s_closing) return;

    if(s_tx_hdr_off < s_tx_hdr_len)
    {
        rem = s_tx_hdr_len - s_tx_hdr_off;
        send_len = (rem > WEB_TX_CHUNK_SIZE) ? WEB_TX_CHUNK_SIZE : rem;
        err = WCHNET_SocketSend(s_client_sock, (u8 *)(s_tx_hdr + s_tx_hdr_off), &send_len);
        if(err == WCHNET_ERR_SUCCESS && send_len > 0u)
        {
            s_tx_hdr_off += send_len;
            s_last_act_ms = g_ms_tick;
        }
        return;
    }

    if(s_tx_body != NULL && s_tx_body_off < s_tx_body_len)
    {
        rem = s_tx_body_len - s_tx_body_off;
        send_len = (rem > WEB_TX_CHUNK_SIZE) ? WEB_TX_CHUNK_SIZE : rem;
        /* CFG0_TCP_SEND_COPY=1，WCHNET 会拷贝出去，不会修改 Flash 只读内容 */
        err = WCHNET_SocketSend(s_client_sock, (u8 *)(s_tx_body + s_tx_body_off), &send_len);
        if(err == WCHNET_ERR_SUCCESS && send_len > 0u)
        {
            s_tx_body_off += send_len;
            s_last_act_ms = g_ms_tick;
        }
        return;
    }

    /* 全部发完，发起四次挥手优雅断开，释放唯一 TCP 槽位 */
    s_tx_active = 0u;
    s_closing = 1u;
    s_close_start_ms = g_ms_tick;
    (void)WCHNET_SocketClose(s_client_sock, TCP_CLOSE_NORMAL);
}

/* ================= 对外接口 ================= */
void WebServer_Init(void)
{
    SOCK_INF inf;
    u8 err;

    Web_ResetSession();
    s_client_sock = WEB_SOCK_INVALID;
    memset(&inf, 0, sizeof(inf));
    inf.SourPort  = WEB_SERVER_PORT;
    inf.ProtoType = PROTO_TYPE_TCP;
    err = WCHNET_SocketCreat(&s_listen_sock, &inf);
    if(err != WCHNET_ERR_SUCCESS)
    {
        s_listen_sock = WEB_SOCK_INVALID;
        printf("WebServer socket create err=%u\r\n", (unsigned int)err);
        return;
    }
    err = WCHNET_SocketListen(s_listen_sock);
    if(err != WCHNET_ERR_SUCCESS)
    {
        printf("WebServer listen err=%u\r\n", (unsigned int)err);
        return;
    }
    printf("WebServer Ready on http://%u.%u.%u.%u/ (sock=%u)\r\n",
           CFG->src_ip[0], CFG->src_ip[1], CFG->src_ip[2], CFG->src_ip[3],
           (unsigned int)s_listen_sock);
}

void WebServer_HandleSockInt(u8 socketid, u8 initstat)
{
    if(socketid == s_listen_sock) return;

    if(initstat & SINT_STAT_CONNECT)
    {
        if(s_client_sock != WEB_SOCK_INVALID && s_client_sock != socketid)
        {
            (void)WCHNET_SocketClose(socketid, TCP_CLOSE_ABANDON);
            return;
        }
        Web_ResetSession();
        s_client_sock = socketid;
        s_last_act_ms = g_ms_tick;
        s_conn_start_ms = g_ms_tick;
        WCHNET_ModifyRecvBuf(socketid, (u32)(uintptr_t)s_tcp_rx_ring, sizeof(s_tcp_rx_ring));
    }

    if(socketid != s_client_sock)
    {
        if(initstat & (SINT_STAT_DISCONNECT | SINT_STAT_TIM_OUT)) return;
        return;
    }

    if(initstat & SINT_STAT_RECV)
    {
        u32 avail = WCHNET_SocketRecvLen(socketid, NULL);
        if(avail > 0u)
        {
            u32 space = (s_req_len + 1u < WEB_REQ_BUF_SIZE) ? (WEB_REQ_BUF_SIZE - 1u - s_req_len) : 0u;
            u32 to_read = (avail < space) ? avail : space;
            if(!s_req_ready && !s_tx_active && !s_closing && to_read > 0u)
            {
                u32 got = to_read;
                if(WCHNET_SocketRecv(socketid, (u8 *)(s_req_buf + s_req_len), &got) == WCHNET_ERR_SUCCESS)
                {
                    s_req_len += got;
                    s_req_buf[s_req_len] = '\0';
                    s_last_act_ms = g_ms_tick;
                }
            }
            else if(avail > 0u)
            {
                /* 缓冲已满或正在回复，丢弃多余数据以免 WCHNET 重复触发中断 */
                u8 drop[64];
                u32 left = avail;
                while(left > 0u)
                {
                    u32 n = (left > sizeof(drop)) ? sizeof(drop) : left;
                    if(WCHNET_SocketRecv(socketid, drop, &n) != WCHNET_ERR_SUCCESS || n == 0u) break;
                    left -= n;
                }
                if(!s_req_ready && !s_tx_active && !s_closing && space == 0u)
                {
                    Web_SetResponse(413, "Payload Too Large", "text/plain", "Too Large", 9u);
                    s_req_ready = 1u;
                }
            }
        }

        if(!s_req_ready && !s_tx_active && !s_closing && s_req_len > 0u)
        {
            char *hdr_end = strstr(s_req_buf, "\r\n\r\n");
            if(hdr_end != NULL)
            {
                u32 hdr_len = (u32)(hdr_end - s_req_buf) + 4u;
                int clen = find_content_length(s_req_buf, hdr_len);
                if(clen < 0 || clen >= (int)WEB_REQ_BUF_SIZE || (hdr_len + (u32)clen) >= WEB_REQ_BUF_SIZE)
                {
                    Web_SetResponse(413, "Payload Too Large", "text/plain", "Bad Length", 10u);
                    s_req_ready = 1u;
                }
                else if(s_req_len >= (hdr_len + (u32)clen))
                {
                    s_req_buf[hdr_len + (u32)clen] = '\0';
                    s_req_ready = 1u;
                    Web_DispatchRequest();
                    Web_PumpSend();
                }
            }
        }
    }

    if(initstat & (SINT_STAT_DISCONNECT | SINT_STAT_TIM_OUT))
    {
        Web_ResetSession();
        s_client_sock = WEB_SOCK_INVALID;
    }
}

void WebServer_Poll(void)
{
    if(s_client_sock == WEB_SOCK_INVALID) return;

    if(s_closing)
    {
        if((uint32_t)(g_ms_tick - s_close_start_ms) >= WEB_CLOSE_TIMEOUT_MS)
        {
            (void)WCHNET_SocketClose(s_client_sock, TCP_CLOSE_ABANDON);
            Web_ResetSession();
            s_client_sock = WEB_SOCK_INVALID;
        }
        return;
    }

    if(s_tx_active)
    {
        Web_PumpSend();
        if(s_tx_active && (uint32_t)(g_ms_tick - s_last_act_ms) >= WEB_TX_TIMEOUT_MS)
        {
            (void)WCHNET_SocketClose(s_client_sock, TCP_CLOSE_ABANDON);
            Web_ResetSession();
            s_client_sock = WEB_SOCK_INVALID;
        }
        return;
    }

    if((uint32_t)(g_ms_tick - s_last_act_ms) >= WEB_RX_IDLE_MS ||
       (uint32_t)(g_ms_tick - s_conn_start_ms) >= WEB_MAX_CONN_MS)
    {
        (void)WCHNET_SocketClose(s_client_sock, TCP_CLOSE_ABANDON);
        Web_ResetSession();
        s_client_sock = WEB_SOCK_INVALID;
    }
}
