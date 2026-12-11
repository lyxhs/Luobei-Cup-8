#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""牌框标注小工具（本地网页版）

用法：
    python label_tool.py            # 默认处理 dataset_orig 里需要修的图
浏览器打开 http://127.0.0.1:8765

操作：
    拖动框内部      移动框
    拖动右下角      改框大小
    回车 / 空格     保存并下一张
    S               跳过（下次还会出现）
    X               标记"这张没法标"，以后不再出现
    B               上一张（回去改）

标签直接写进 yolo_set/labels/<名字>.txt，已被你确认过的 65 张不会出现在这里。
"""

import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", ".."))
SET_DIR = os.path.join(WS, "yolo_set")
KEEP_DIR = os.path.join(WS, "yolo_keep")
PROGRESS = os.path.join(SET_DIR, "label_progress.json")
PORT = int(os.environ.get("PORT", "8765"))

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>牌框标注</title>
<style>
 body{margin:0;background:#141414;color:#ddd;font:14px/1.5 system-ui,"Microsoft YaHei"}
 #bar{padding:8px 12px;display:flex;gap:14px;align-items:center;flex-wrap:wrap}
 #bar b{color:#6cf}
 #wrap{position:relative;display:inline-block;margin:0 12px 12px}
 canvas{display:block;cursor:crosshair;background:#000}
 #hint{opacity:.6;margin-left:auto}
 kbd{background:#2a2a2a;border:1px solid #444;border-radius:4px;padding:1px 5px}
</style></head><body>
<div id="bar">
  <span>进度 <b id="pos">-</b></span>
  <span id="name" style="color:#6cf"></span>
  <span id="state"></span>
  <span id="hint">拖框 / 拖右下角缩放 / <kbd>Enter</kbd> 保存下一张 / <kbd>S</kbd> 跳过 / <kbd>X</kbd> 没法标 / <kbd>B</kbd> 上一张</span>
</div>
<div id="wrap"><canvas id="cv"></canvas></div>
<script>
let list=[], i=0, img=new Image(), box=null, drag=null;
const cv=document.getElementById('cv'), ctx=cv.getContext('2d');
const HIT=14;

async function boot(){
  list = await (await fetch('/list')).json();
  document.getElementById('pos').textContent = list.length ? ('1/'+list.length) : '0';
  load();
}

function load(){
  if(i>=list.length){ show('全部标完了'); return; }
  const it=list[i];
  document.getElementById('name').textContent=it.name;
  document.getElementById('pos').textContent=(i+1)+'/'+list.length;
  img=new Image();
  img.onload=()=>{
    const maxW=Math.min(960, window.innerWidth-40), maxH=Math.max(320, window.innerHeight-120);
    const s=Math.min(maxW/img.width, maxH/img.height);
    cv.width=Math.round(img.width*s); cv.height=Math.round(img.height*s);
    cv.dataset.scale=s;
    box = it.box ? it.box.map(v=>v) : [img.width*0.3, img.height*0.3, img.width*0.4, img.width*0.4];
    paint();
  };
  img.src='/img/'+encodeURIComponent(it.name)+'?t='+Date.now();
}

function paint(){
  const s=Number(cv.dataset.scale)||1;
  ctx.drawImage(img,0,0,cv.width,cv.height);
  if(box){
    const [x,y,w,h]=box.map(v=>v*s);
    ctx.strokeStyle='#39d353'; ctx.lineWidth=2; ctx.strokeRect(x,y,w,h);
    ctx.fillStyle='#39d353'; ctx.fillRect(x+w-6,y+h-6,12,12);
    ctx.fillStyle='rgba(0,0,0,.6)'; ctx.fillRect(x,y-20,86,18);
    ctx.fillStyle='#39d353'; ctx.font='12px system-ui';
    ctx.fillText(Math.round(box[2])+'×'+Math.round(box[3]), x+4, y-6);
  }
}

function toImg(e){
  const s=Number(cv.dataset.scale)||1;
  const r=cv.getBoundingClientRect();
  return [(e.clientX-r.left)/s, (e.clientY-r.top)/s];
}

cv.addEventListener('mousedown', e=>{
  const [mx,my]=toImg(e);
  if(!box){
    box=[mx,my,1,1];
    drag={mode:'create', x0:mx, y0:my};
    e.preventDefault();
    return;
  }
  const [x,y,w,h]=box;
  const nearCorner = Math.abs(mx-(x+w))<HIT/ (Number(cv.dataset.scale)||1) && Math.abs(my-(y+h))<HIT/(Number(cv.dataset.scale)||1);
  if(nearCorner) drag={mode:'resize', ox:mx-x, oy:my-y};
  else if(mx>x&&mx<x+w&&my>y&&my<y+h) drag={mode:'move', ox:mx-x, oy:my-y};
  else {   // 空白处按下：直接拉一个新框
    box=[mx,my,1,1];
    drag={mode:'create', x0:mx, y0:my};
  }
  e.preventDefault();
});

window.addEventListener('mousemove', e=>{
  if(!drag||!box) return;
  const [mx,my]=toImg(e);
  if(drag.mode==='create'){
    box[0]=Math.min(drag.x0, mx); box[1]=Math.min(drag.y0, my);
    box[2]=Math.abs(mx-drag.x0); box[3]=Math.abs(my-drag.y0);
  }else if(drag.mode==='move'){
    box[0]=Math.max(0, Math.min(img.width-box[2], mx-drag.ox));
    box[1]=Math.max(0, Math.min(img.height-box[3], my-drag.oy));
  }else{
    box[2]=Math.max(24, Math.min(img.width-box[0], mx-box[0]));
    box[3]=Math.max(24, Math.min(img.height-box[1], my-box[1]));
  }
  paint();
});
window.addEventListener('mouseup', ()=>{
  if(drag && drag.mode==='create' && box && (box[2]<8 || box[3]<8)) box=null;
  drag=null;
  paint();
});

async function save(){
  if(!box) return;
  const r=await fetch('/save',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({name:list[i].name, box:[box[0],box[1],box[2],box[3]],
                         w:img.width, h:img.height})});
  const j=await r.json();
  show(j.ok?'已保存':'保存失败');
  i++; load();
}

async function drop(){
  await fetch('/drop',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({name:list[i].name})});
  i++; load();
}

function back(){ if(i>0){ i--; load(); } }
function show(t){ document.getElementById('state').textContent=t; }

window.addEventListener('keydown', e=>{
  if(e.key==='Enter'||e.key===' '){ e.preventDefault(); save(); }
  else if(e.key==='s'||e.key==='S'){ i++; load(); }
  else if(e.key==='x'||e.key==='X'){ drop(); }
  else if(e.key==='b'||e.key==='B'){ back(); }
});

boot();
</script></body></html>
"""


def worklist():
    fb = set()
    p = os.path.join(SET_DIR, "fallback.txt")
    if os.path.exists(p):
        with open(p) as f:
            fb = {l.strip() for l in f if l.strip()}
    done = set()
    if os.path.exists(PROGRESS):
        with open(PROGRESS) as f:
            j = json.load(f)
        done = set(j.get("done", [])) | set(j.get("dropped", []))

    keep = set(os.listdir(os.path.join(KEEP_DIR, "images"))) if os.path.isdir(os.path.join(KEEP_DIR, "images")) else set()
    items = []
    imgdir = os.path.join(SET_DIR, "images")
    for name in sorted(os.listdir(imgdir)):
        if not name.lower().endswith(".jpg"):
            continue
        if name in fb or name in keep or name in done:
            continue
        lab = os.path.join(SET_DIR, "labels", name[:-4] + ".txt")
        box = None
        if os.environ.get("PREFILL", "0") == "1" and os.path.exists(lab):
            try:
                with open(lab) as f:
                    _c, cx, cy, bw, bh = f.read().split()
                from PIL import Image as _I
                with _I.open(os.path.join(imgdir, name)) as im:
                    W, H = im.size
                w = float(bw) * W
                h = float(bh) * H
                box = [float(cx) * W - w / 2.0, float(cy) * H - h / 2.0, w, h]
            except Exception:
                box = None
        items.append({"name": name, "box": box})
    return items


def load_progress():
    if os.path.exists(PROGRESS):
        with open(PROGRESS) as f:
            return json.load(f)
    return {"done": [], "dropped": []}


def save_progress(j):
    with open(PROGRESS, "w") as f:
        json.dump(j, f, ensure_ascii=False, indent=1)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = unquote(self.path.split("?")[0])
        if path == "/":
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if path == "/list":
            return self._send(200, json.dumps(worklist(), ensure_ascii=False))
        if path.startswith("/img/"):
            name = os.path.basename(path[5:])
            fp = os.path.join(SET_DIR, "images", name)
            if not os.path.exists(fp):
                return self._send(404, "{}")
            with open(fp, "rb") as f:
                return self._send(200, f.read(), "image/jpeg")
        return self._send(404, "{}")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        try:
            data = json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            data = {}
        j = load_progress()
        name = os.path.basename(data.get("name", ""))
        if not name:
            return self._send(400, json.dumps({"ok": False}))
        if self.path == "/save":
            x, y, w, h = data["box"]
            W, H = data["w"], data["h"]
            cx, cy = (x + w / 2.0) / W, (y + h / 2.0) / H
            nw, nh = w / float(W), h / float(H)
            lab = os.path.join(SET_DIR, "labels", name[:-4] + ".txt")
            with open(lab, "w") as f:
                f.write("0 %.6f %.6f %.6f %.6f\n" % (cx, cy, nw, nh))
            if name not in j["done"]:
                j["done"].append(name)
            save_progress(j)
            return self._send(200, json.dumps({"ok": True}))
        if self.path == "/drop":
            if name not in j["dropped"]:
                j["dropped"].append(name)
            save_progress(j)
            return self._send(200, json.dumps({"ok": True}))
        return self._send(404, "{}")


if __name__ == "__main__":
    todo = worklist()
    print("待标 %d 张 -> http://127.0.0.1:%d" % (len(todo), PORT))
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
