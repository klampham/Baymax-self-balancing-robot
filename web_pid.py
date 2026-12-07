# ============================================================================
#  WEB_PID.PY — GIAO DIỆN WEB WI-FI CHỈNH PID (NON-BLOCKING)
#  Wi-Fi AP: Baymax-PID / 12345678  ->  http://192.168.4.1
#  Tính năng:
#   - Nhập số trực tiếp + Thanh trượt + Nút +/- chọn bước (0.5 / 0.1 / 0.01 / 0.001)
#   - Chống double-tap zoom trên điện thoại (touch-action: manipulation)
#   - Nút Bật/Tắt Motor, Đặt góc 0, Lưu Flash (pid_cfg.json), Mặc định
#   - Non-blocking (select.poll(0)) -> không làm khựng vòng PID 200 Hz
# ============================================================================

import json
import network
import select
import socket

AP_SSID  = "Baymax-PID"
AP_PASS  = "12345678"
CFG_FILE = "pid_cfg.json"

HTML_PAGE = """<!DOCTYPE html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Baymax PID</title><style>
html,body,button,input{touch-action:manipulation}
*{box-sizing:border-box;font-family:system-ui,sans-serif}
body{margin:0;padding:12px;background:#0f172a;color:#e2e8f0}
.c{max-width:460px;margin:auto}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.b{background:#1e293b;border-radius:12px;padding:12px;margin-bottom:10px}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;text-align:center}
.v{font-size:20px;font-weight:700;color:#38bdf8}.l{font-size:11px;color:#94a3b8}
.r{margin:10px 0}.rh{display:flex;justify-content:space-between;align-items:center;font-size:13px;margin-bottom:4px}
.ctrl{display:flex;gap:6px;align-items:center}
input[type=range]{flex:1;accent-color:#38bdf8;height:28px;min-width:0}
input[type=number]{width:76px;background:#0f172a;color:#38bdf8;border:1px solid #334155;border-radius:6px;padding:4px 6px;font-size:14px;font-weight:700;text-align:right}
.bt{border:0;border-radius:8px;padding:8px 10px;font-weight:700;color:#fff;cursor:pointer;-webkit-user-select:none;user-select:none}
.sm{background:#334155;width:40px;height:36px;padding:0;font-size:18px}
.sm:active{background:#475569}
.stbar{display:flex;gap:6px;align-items:center;margin-bottom:8px;font-size:12px;color:#94a3b8}
.stb{flex:1;background:#0f172a;color:#cbd5e1;border:1px solid #334155;border-radius:6px;padding:6px 0;font-weight:700;font-size:12px}
.stb.act{background:#2563eb;color:#fff;border-color:#3b82f6}
.row{display:flex;gap:8px;margin-top:8px}.row .bt{flex:1;padding:11px}
.on{background:#16a34a}.off{background:#dc2626}.bl{background:#2563eb}.pu{background:#7c3aed}.gy{background:#475569}
#msg{text-align:center;font-size:12px;color:#86efac;min-height:16px;margin-top:6px}
</style></head><body><div class=c>
<div class=top><h3 style="margin:0">Baymax PID</h3>
<label style="font-size:12px;color:#94a3b8"><input id=lv type=checkbox checked> Live</label></div>
<div class=b><div class=g>
<div><div class=v id=a>0.00</div><div class=l>Góc (°)</div></div>
<div><div class=v id=t>0.00</div><div class=l>Target (°)</div></div>
<div><div class=v id=sp>0</div><div class=l>Speed</div></div>
</div><div style="display:flex;justify-content:space-between;margin-top:6px" class=l>
<span>|g|: <b id=gn>0.90</b></span><span>dt: <b id=dt>5.0</b> ms</span><span id=st>Online</span></div></div>
<div class=row style="margin-bottom:10px">
<button id=arm class="bt on" onclick="tgArm()">MOTOR: BẬT</button>
<button class="bt pu" onclick="act('/zero','Đã đặt góc 0!')">ĐẶT GÓC 0</button>
</div>
<div class=b>
<div class=stbar><span>Bước +/-:</span>
<button class=stb onclick="setSt(0.5,this)">0.5</button>
<button class="stb act" onclick="setSt(0.1,this)">0.1</button>
<button class=stb onclick="setSt(0.01,this)">0.01</button>
<button class=stb onclick="setSt(0.001,this)">0.001</button>
</div>
<div id=sl></div></div>
<div class=row>
<button class="bt bl" onclick="act('/save','Đã lưu Flash!')">LƯU FLASH</button>
<button class="bt gy" onclick="act('/reset','Đã reset!')">MẶC ĐỊNH</button>
</div><div id=msg></div></div><script>
const F=[
['kp','KP_REV (Độ cứng)',0,10],
['ki','KI_REV (Giữ góc)',0,5],
['kd','KD_REV (Giảm lắc)',0,1],
['kv','KV (Phanh chống trôi)',0,5],
['kpos','KPOS (Giữ vị trí)',0,3],
['off','Offset góc (°)',-5,5],
['rps','MAX_REV/s (Tốc độ)',0.5,4.5],
['acc','MAX_ACCEL (Gia tốc)',5,80]
];
let C={},A=1,STP=0.1,tm=0;
const sl=document.getElementById('sl');
F.forEach(f=>{
sl.innerHTML+=`<div class=r><div class=rh><span>${f[1]}</span>
<input id=n_${f[0]} type=number step=any onchange="num('${f[0]}',this.value)"></div>
<div class=ctrl><button class="bt sm" onclick="add('${f[0]}',-1)">-</button>
<input id=i_${f[0]} type=range min=${f[2]} max=${f[3]} step=0.001 oninput="mv('${f[0]}',this.value)">
<button class="bt sm" onclick="add('${f[0]}',1)">+</button></div></div>`;
});
function setSt(s,el){STP=s;document.querySelectorAll('.stb').forEach(b=>b.classList.remove('act'));el.classList.add('act');}
function ui(){F.forEach(f=>{let v=+C[f[0]]||0;document.getElementById('i_'+f[0]).value=v;document.getElementById('n_'+f[0]).value=Number(v.toFixed(4));});}
function mv(k,v){C[k]=+v;document.getElementById('n_'+k).value=Number((+v).toFixed(4));clearTimeout(tm);tm=setTimeout(push,80);}
function num(k,v){let x=parseFloat(v);if(isNaN(x))return;C[k]=x;document.getElementById('i_'+k).value=x;push();}
function add(k,dir){let x=Math.round(((+C[k]||0)+dir*STP)*10000)/10000;let el=document.getElementById('i_'+k);if(x<+el.min)x=+el.min;if(x>+el.max)x=+el.max;C[k]=x;el.value=x;document.getElementById('n_'+k).value=x;push();}
function push(){let q=F.map(f=>f[0]+'='+C[f[0]]).join('&');fetch('/set?'+q).catch(()=>{});}
function tgArm(){A=A?0:1;fetch('/arm?v='+A).then(()=>updArm()).catch(()=>{});}
function updArm(){let b=document.getElementById('arm');b.textContent=A?'MOTOR: BẬT':'MOTOR: TẮT';b.className='bt '+(A?'on':'off');}
function act(u,m){fetch(u).then(r=>r.json()).then(j=>{if(j.kp!==undefined){C=j;ui();}msg(m);}).catch(()=>{});}
function msg(m){let e=document.getElementById('msg');e.textContent=m;setTimeout(()=>{if(e.textContent==m)e.textContent='';},2000);}
fetch('/cfg').then(r=>r.json()).then(j=>{C=j;ui();});
setInterval(()=>{if(!document.getElementById('lv').checked)return;
fetch('/s').then(r=>r.json()).then(j=>{
document.getElementById('a').textContent=j.a.toFixed(2);
document.getElementById('t').textContent=j.t.toFixed(2);
document.getElementById('sp').textContent=j.s;
document.getElementById('gn').textContent=j.g.toFixed(2);
document.getElementById('dt').textContent=j.d.toFixed(1);
document.getElementById('st').textContent='Online';
if(j.e!==A){A=j.e;updArm();}
}).catch(()=>{document.getElementById('st').textContent='Mất kết nối';});},700);
</script></body></html>"""


def load_cfg(cfg, default_cfg):
    try:
        with open(CFG_FILE, "r") as f:
            data = json.load(f)
        for k in default_cfg:
            if k in data:
                cfg[k] = None if data[k] is None else float(data[k])
    except Exception:
        pass


def save_cfg(cfg):
    try:
        with open(CFG_FILE, "w") as f:
            json.dump(cfg, f)
    except Exception:
        pass


def _parse_qs(qs):
    res = {}
    for pair in qs.split("&"):
        if "=" in pair:
            k, v = pair.split("=", 1)
            res[k] = v
    return res


def _send(cl, body, ctype="text/plain"):
    cl.sendall("HTTP/1.1 200 OK\r\nContent-Type: " + ctype + "\r\nConnection: close\r\n\r\n")
    cl.sendall(body)


class WebPID:
    def __init__(self, cfg, default_cfg, on_apply, on_zero, on_arm):
        self.cfg = cfg
        self.default_cfg = default_cfg
        self.on_apply = on_apply
        self.on_zero = on_zero
        self.on_arm = on_arm

        try:
            network.WLAN(network.STA_IF).active(False)
        except Exception:
            pass

        ap = network.WLAN(network.AP_IF)
        ap.active(True)
        ap.ifconfig(("192.168.4.1", "255.255.255.0", "192.168.4.1", "192.168.4.1"))
        try:
            ap.config(essid=AP_SSID, password=AP_PASS, authmode=network.AUTH_WPA_WPA2_PSK, max_clients=2)
        except Exception:
            ap.config(essid=AP_SSID, password=AP_PASS)

        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("0.0.0.0", 80))
        self.srv.listen(2)
        self.srv.setblocking(False)

        self.poller = select.poll()
        self.poller.register(self.srv, select.POLLIN)
        print("WiFi AP:", AP_SSID, "| Pass:", AP_PASS, "| http://192.168.4.1")

    def poll(self, angle, target, speed, norm, dt_ms, armed):
        if not self.poller.poll(0):
            return
        try:
            cl, _ = self.srv.accept()
        except OSError:
            return
        try:
            cl.settimeout(0.25)
            req = cl.recv(512)
            if not req:
                cl.close()
                return
            line = req.split(b"\r\n", 1)[0].decode()
            parts = line.split(" ")
            path = parts[1] if len(parts) > 1 else "/"
            qs = ""
            if "?" in path:
                path, qs = path.split("?", 1)

            if path == "/s":
                _send(cl, '{"a":%.2f,"t":%.2f,"s":%d,"g":%.2f,"d":%.1f,"e":%d}' % (
                    angle, target, int(speed), norm, dt_ms, 1 if armed else 0
                ), "application/json")
            elif path == "/set":
                q = _parse_qs(qs)
                for k in self.cfg:
                    if k in q:
                        try:
                            self.cfg[k] = float(q[k])
                        except ValueError:
                            pass
                self.on_apply()
                _send(cl, "OK")
            elif path == "/":
                _send(cl, HTML_PAGE, "text/html")
            elif path == "/cfg":
                _send(cl, json.dumps(self.cfg), "application/json")
            elif path == "/arm":
                self.on_arm(_parse_qs(qs).get("v", "0") == "1")
                _send(cl, "OK")
            elif path == "/zero":
                self.on_zero()
                _send(cl, json.dumps(self.cfg), "application/json")
            elif path == "/save":
                save_cfg(self.cfg)
                _send(cl, json.dumps(self.cfg), "application/json")
            elif path == "/reset":
                for k in self.default_cfg:
                    if k not in ("base", "nb"):
                        self.cfg[k] = self.default_cfg[k]
                self.on_apply()
                save_cfg(self.cfg)
                _send(cl, json.dumps(self.cfg), "application/json")
            else:
                cl.sendall("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n")
        except Exception:
            pass
        finally:
            try:
                cl.close()
            except Exception:
                pass

    def close(self):
        try:
            self.srv.close()
        except Exception:
            pass
