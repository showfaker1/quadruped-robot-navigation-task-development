"""Generate a standalone, read-only route viewer without a browser or ROS."""

import base64
import json
from pathlib import Path
import struct
import zlib

from mapdata import _Grid, _yaml, validate_loop


def _png(grid):
    """Palette PNG, one pixel per original PGM cell. Top row stays at +Y."""

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    desc = _yaml((grid.folder / "map.yaml").read_bytes(), "map.yaml")
    occupied = float(desc["occupied_thresh"])
    lut = []
    for pixel in range(256):
        probability = (pixel if grid.negate else 255 - pixel) / 255
        lut.append(0 if probability < grid.free else 2 if probability > occupied else 1)
    w, h = grid.width, grid.height
    packed = bytearray()
    compressor = zlib.compressobj(6)
    table = bytes(lut)
    for offset in range(0, w * h, w):
        row = bytes(grid.pixels[offset : offset + w]).translate(table)
        packed.extend(compressor.compress(b"\x00" + row))
    packed.extend(compressor.flush())
    raw = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 3, 0, 0, 0))
        + chunk(b"PLTE", bytes.fromhex("fcfbf5 bed0ce 233d47"))
        + chunk(b"IDAT", packed)
        + chunk(b"IEND", b"")
    )
    return base64.b64encode(raw).decode("ascii")


def export(run: Path, route: dict, dest: Path, name: str) -> None:
    """Export a checked loop to a new self-contained HTML file."""
    run, dest = Path(run), Path(dest)
    validate_loop(run, route)
    grid = _Grid(run)
    if grid.hashes != route["map_sha256"]:
        raise ValueError("生成预览期间地图已变化")
    data = dict(
        name=name,
        tag=run.name,
        png=_png(grid),
        w=grid.width,
        h=grid.height,
        ox=grid.x,
        oy=grid.y,
        res=grid.resolution,
        yaw=route["start"]["yaw"],
        points=[[p["x"], p["y"]] for p in route["waypoints"][:-1]],
    )
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("x", encoding="utf-8", newline="\n") as output:
        output.write(_HTML.replace("@@DATA@@", payload))


_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src data:; style-src 'unsafe-inline'; script-src 'unsafe-inline'">
<title>Lite3 · 闭环航点预览</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f0f4f3;color:#15343d;font:14px/1.6 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
header,main,footer{max-width:1536px;margin:auto}
header,nav,.row,.key{display:flex;align-items:center;gap:12px}
header{padding:23px 28px 18px;flex-wrap:wrap}
header strong{color:white;background:#103e46;border-radius:8px;padding:5px 12px;font-size:18px;letter-spacing:.5px}
h1{font-size:21px;margin:0;overflow-wrap:anywhere}
header span{margin-left:auto;color:#4d6c73;font-weight:500}
main{display:grid;grid-template-columns:minmax(0,1fr) 306px;gap:16px;padding:0 28px}
section,aside{background:#fff;border-radius:15px;border:1px solid #ccd9d8;overflow:hidden}
section{display:flex;flex-direction:column}
nav{padding:10px 13px;gap:6px;flex-wrap:wrap}
button{color:#183c44;background:white;border:1px solid #cddad9;border-radius:7px;cursor:pointer;
font:inherit;font-weight:600;padding:6px 11px;line-height:1.45;touch-action:manipulation}
button:hover{background:#e9f4f2;border-color:#147e79}button:focus-visible{outline:3px solid #fc962f;outline-offset:2px}
nav button:first-child{background:#116a68;color:white;border-color:#116a68}
#zoom{margin-left:auto;font-size:12px;color:#5b7479}
#view{background:#bed0ce;min-height:440px;height:clamp(476px,calc(100vh - 235px),860px);
position:relative;overflow:hidden;cursor:grab;touch-action:none;user-select:none;flex:1}
#view:active{cursor:grabbing}
#map,svg,#pins{position:absolute;left:0;top:0;pointer-events:none}
#map{image-rendering:pixelated;transform-origin:0 0}
svg,#pins{width:100%;height:100%}
#pins button{pointer-events:auto;position:absolute;border-radius:24px;padding:0;height:30px;
background:#10625f;color:white;border:2px solid white;box-shadow:0 1px 4px #243f4650;font-size:13px;
transform:translate(-50%,-50%);transition:background .15s}
#pins button:hover,#pins button[aria-current=true],#choices button[aria-current=true]{background:#b8431f;color:white;border-color:#fff}
#scale{position:absolute;left:12px;bottom:12px;background:#fffE;border-radius:6px;font-size:11px;
text-align:center;pointer-events:none;padding:4px 9px 7px}
#scale i{display:block;height:5px;border:solid #14333a;border-width:0 2px 2px}
.key{padding:12px 15px;flex-wrap:wrap;font-size:12px;color:#48646b;gap:8px 13px}
.key span:before{content:"";background:var(--c);display:inline-block;width:10px;height:10px;margin-right:5px;
box-shadow:inset 0 0 0 1px #15343d30;border-radius:2px}
.key b{margin-left:auto;font-weight:500;color:#344f55}
aside{padding:20px}
.row{justify-content:space-between}h2{font-size:19px;margin:0}
small{font-size:12px;color:#57737b}
#choices{display:grid;grid-template-columns:repeat(5,1fr);gap:6px;margin:15px 0 20px;max-height:240px;overflow:auto}
#choices button{padding:7px 0;font-size:14px}
#details{background:#f3f7f6;border-radius:11px;padding:14px}
#leg{font-size:20px;font-weight:700;color:#ad411f}
dl{margin:10px 0 0;display:grid;grid-template-columns:1fr auto;gap:9px}
dt{color:#557079}dd{font-weight:600;margin:0;text-align:right}
.row button{flex:1}
p{font-size:13px;color:#516e74;margin:11px 0}
aside .row:last-of-type{margin-top:13px}
footer{padding:14px 28px 22px;color:#617a80;font:12px/1.8 ui-monospace,monospace;overflow-wrap:anywhere}
@media(max-width:850px){main{grid-template-columns:100%;padding:0 12px}header,footer{padding:14px}
header span{margin-left:0;width:100%}#choices{grid-template-columns:repeat(7,1fr)}#view{height:55vh;flex:auto;min-height:320px}
.key b{margin-left:0}nav{gap:4px}#zoom{font-size:11px}nav button{padding:6px 8px}}
</style>
<header><strong>Lite3</strong><h1 id="title"></h1><span id="summary"></span></header>
<main>
<section aria-label="离线地图">
<nav><button id="fit">看路线</button><button id="all">整张地图</button>
<span id="zoom"></span><button id="minus" aria-label="缩小">−</button><button id="plus" aria-label="放大">＋</button></nav>
<div id="view"><img alt="实录栅格地图" id="map" draggable="false"><svg id="lines" aria-hidden="true"></svg>
<div id="pins"></div><div id="scale"></div></div>
<div class="key"><span style="--c:#fcfbf5">空闲</span><span style="--c:#233d47">占用</span>
<span style="--c:#bed0ce">未知</span><b>连线只表示航点顺序，不代表 NavFn 规划轨迹。</b></div>
</section>
<aside>
<div class="row"><h2>闭环航点</h2><small>点击编号聚焦</small></div>
<div id="choices"></div>
<div id="details" aria-live="polite">
<div id="leg"></div>
<dl><dt>当前点 X</dt><dd id="x"></dd><dt>当前点 Y</dt><dd id="y"></dd>
<dt>到下一点直线距离</dt><dd id="dist"></dd>
<dt>出段方位角</dt><dd id="heading"></dd><dt>前后段夹角变化</dt><dd id="turn"></dd></dl>
</div>
<div class="row"><button id="prev">← 上一点</button><button id="next">下一点 →</button></div>
<p id="note"></p>
<small>拖动平移，滚轮缩放，按左右键切换航点。<br>本页仅供离线核对，不发送导航指令。</small>
</aside>
</main>
<footer id="meta"></footer>
<script>
"use strict";
const D=@@DATA@@, P=D.points, N=P.length;
const $=id=>document.getElementById(id), text=(id,v)=>$(id).textContent=v;
const view=$("view"), map=$("map"), tau=2*Math.PI;
const at=i=>P[(i+N)%N], len=(a,b)=>Math.hypot(b[0]-a[0],b[1]-a[1]);
const angle=(a,b)=>Math.atan2(b[1]-a[1],b[0]-a[0]), deg=a=>(a*360/tau).toFixed(1)+"°";
const fmt=n=>n.toFixed(2)+" m";
let W,H,S,C,active=0,mode="route",drag=null;
text("title",D.name+" · 航点预览");
text("summary",N+" 个航点　·　闭环直线总长 "+fmt(P.reduce((s,p,i)=>s+len(p,at(i+1)),0)));
text("note","回到 1 号点时，记录的起步朝向为 "+deg(D.yaw)+"。上表角度按相邻航点连线计算，逆时针为正。");
text("meta","map  /  "+D.tag+"　·　"+D.w+" × "+D.h+"　·　"+(D.res*100).toFixed(2)+" cm / 格");
map.src="data:image/png;base64,"+D.png;
const pointWidth=Math.max(30,String(N).length*8+13);
function button(id,i){
  const b=document.createElement("button");
  b.textContent=i+1; b.title="聚焦 "+(i+1)+" 号点"; b.setAttribute("aria-label",b.title);
  b.onclick=()=>select(i); $(id).append(b); return b;
}
const choices=P.map((_,i)=>button("choices",i)), pins=P.map((_,i)=>button("pins",i));
const xy=([x,y])=>[W/2+(x-C[0])*S,H/2-(y-C[1])*S];
function update(){
  const p=P[active], q=at(active+1), out=angle(p,q);
  const diff=out-angle(at(active-1),p), turn=Math.atan2(Math.sin(diff),Math.cos(diff));
  text("leg",(active+1)+" → "+((active+1)%N+1)+(active===N-1?"　回起点":""));
  text("x",fmt(p[0]));text("y",fmt(p[1]));text("dist",fmt(len(p,q)));text("heading",deg(out));
  text("turn",Math.abs(turn)<0.001?"直行":(turn>0?"左 ":"右 ")+deg(Math.abs(turn)));
  choices.forEach((b,i)=>[b,pins[i]].forEach(el=>el.setAttribute("aria-current",String(i===active))));
}
function fit(points){
  const xs=points.map(p=>p[0]), ys=points.map(p=>p[1]);
  const a=Math.min(...xs), b=Math.max(...xs), c=Math.min(...ys), d=Math.max(...ys);
  C=[(a+b)/2,(c+d)/2];
  S=Math.min(Math.max(32,W-125)/Math.max(b-a,.4),Math.max(32,H-120)/Math.max(d-c,.4));
}
function reset(what){
  mode=what;W=view.clientWidth;H=view.clientHeight;
  if(what==="route")fit(P);
  if(what==="all")fit([[D.ox,D.oy],[D.ox+D.w*D.res,D.oy+D.h*D.res]]);
  if(what==="focus"){
    const p=P[active], q=at(active+1);
    fit([p,q]); S=Math.min(S,Math.min(W,H)/1.2);
  }
  draw();
}
function select(i){
  active=(i+N)%N;update();reset("focus");
  const b=choices[active],box=$("choices");
  if(b.offsetTop-box.offsetTop<box.scrollTop || b.offsetTop-box.offsetTop+b.offsetHeight>box.scrollTop+box.clientHeight)
    box.scrollTop=b.offsetTop-box.offsetTop-box.clientHeight/2;
}
function zoom(f,x=W/2,y=H/2){
  const prev=S;mode="free";
  S=Math.max(Math.min(W/(D.w*D.res),H/(D.h*D.res))*.5,Math.min(3000,S*f));
  C=[C[0]+(x-W/2)*(1/prev-1/S),C[1]-(y-H/2)*(1/prev-1/S)];draw();
}
function draw(){
  const [left,top]=xy([D.ox,D.oy+D.h*D.res]);
  map.style.transform="translate("+left+"px,"+top+"px) scale("+(S*D.res)+")";
  const step=Math.pow(10,Math.floor(Math.log10(82/S))), size=([5,2,1].find(i=>i*step*S<=82)||1)*step;
  text("scale",+(size.toPrecision(3))+" m");
  const bar=document.createElement("i");bar.style.width=(size*S)+"px";$("scale").append(bar);
  text("zoom",Math.round(S)+" px/m");
  const pts=P.map(xy), out=[], placed=[];
  const line=(p,q,color,width)=>out.push('<path fill="none" stroke-linecap="round" stroke="'+color+'" stroke-width="'+width+'" d="M'+p+' L'+q+'"/>');
  function leg(i){
    const p=pts[i],q=pts[(i+1)%N],color=i===active?"#c4461c":"#087a76";
    line(p,q,"#ffffffe6",6);line(p,q,color,i===active?3.8:2.5);
    if(len(p,q)>36) out.push('<path fill="'+color+'" transform="translate('+[(p[0]+q[0])/2,(p[1]+q[1])/2]+') rotate('+(angle(p,q)*360/tau)+')" d="M-5,-5 L6,0 L-5,5Z"/>');
  }
  pts.forEach((_,i)=>{if(i!==active)leg(i)});leg(active);
  // Lay out labels in screen pixels. Tight pairs keep their true positions and get leader lines.
  for(let i=0;i<N;i++){
    const p=pts[i], b=pins[i];b.hidden=true;
    if(p[0]<0||p[0]>W||p[1]<0||p[1]>H)continue;
    let best,score=Infinity;
    for(let r=0;r<210;r+=r?17:29){
      const count=r?16:1;
      for(let k=0;k<count;k++){
        const a=tau*k/count-Math.PI/2, x=p[0]+r*Math.cos(a), y=p[1]+r*Math.sin(a);
        if(x<pointWidth/2+2||x>W-pointWidth/2-2||y<18||y>H-18||(x<125&&y>H-58))continue;
        if(placed.some(q=>Math.abs(q[0]-x)<pointWidth+4&&Math.abs(q[1]-y)<34))continue;
        let value=r;
        for(let j=0;j<N;j++)if(i!==j&&len(pts[j],[x,y])<pointWidth/2+6)value+=105;
        if(value<score){score=value;best=[x,y]}
      }
      if(score<=r)break;
    }
    if(!best)continue;
    placed.push(best);b.hidden=false;b.style.width=pointWidth+"px";
    b.style.left=best[0]+"px";b.style.top=best[1]+"px";
    if(len(best,p)>1)line(p,best,"#294f58",1.3);
  }
  pts.forEach((p,i)=>out.push('<circle cx="'+p[0]+'" cy="'+p[1]+'" r="4.2" stroke="white" stroke-width="1.6" fill="'+(i===active?"#b8431f":"#10625f")+'"/>'));
  $("lines").innerHTML=out.join("");
}
$("fit").onclick=()=>reset("route");$("all").onclick=()=>reset("all");
$("plus").onclick=()=>zoom(1.4);$("minus").onclick=()=>zoom(1/1.4);
$("prev").onclick=()=>select(active-1);$("next").onclick=()=>select(active+1);
view.onwheel=e=>{e.preventDefault();const r=view.getBoundingClientRect();zoom(e.deltaY<0?1.2:1/1.2,e.clientX-r.left,e.clientY-r.top)};
view.onpointerdown=e=>{if(e.target===view){drag=[e.clientX,e.clientY,C];view.setPointerCapture(e.pointerId)}};
view.onpointermove=e=>{if(drag){mode="free";C=[drag[2][0]-(e.clientX-drag[0])/S,drag[2][1]+(e.clientY-drag[1])/S];draw()}};
view.onlostpointercapture=()=>drag=null;
window.onkeydown=e=>{if(e.key==="ArrowLeft")select(active-1);if(e.key==="ArrowRight")select(active+1);if(e.key==="Escape")reset("route")};
update();reset("route");new ResizeObserver(()=>reset(mode)).observe(view);
</script></html>
"""
