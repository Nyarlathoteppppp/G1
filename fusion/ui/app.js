"use strict";
const $ = id => document.getElementById(id);
const all = selector => Array.from(document.querySelectorAll(selector));
function node(tag, text, cls) {
  const element = document.createElement(tag);
  if (text !== undefined) element.textContent = text;
  if (cls) element.className = cls;
  return element;
}
const pressed = (el, on) => el.setAttribute("aria-pressed", String(on));
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const picture = frame => "/frame/" + frame + ".jpg";
const stateLabels = {draft:"草稿", reviewed:"已复核", archived:"已归档"};
const viewLabels = {pending:"待核对", accepted:"已接受", rejected:"已排除"};
const sourceLabels = {manual:"手动选点", corrected:"手动修正", projection:"投影建议", imported:"导入标注"};
const handPicked = v => v.state === "accepted" && ["manual","corrected"].includes(v.source);
const firstView = o => o.views.find(handPicked) || o.views.find(v=>v.state==="accepted") || o.views[0];
const fieldKeys = ["name", "region", "aliases", "feature"];
let site, objects=[], sections=[], frameIndex=new Map(), frameNo, frameReady=false;
const edits=[];
let edit, blind=false, changed=false, filter="active", busySave=false, calculating="", fitError="", revision=0;
const activeView = () => edit.views.find(v=>v.frame===frameNo);
const activePhoto = () => site.frames[frameIndex.get(frameNo)];
const isArchived = () => edit.status==="archived";
const remaining = () => edit.views.filter(v=>v.state==="pending");
const manualCount = () => edit.views.filter(handPicked).length;

async function api(path, payload) {
  const options = payload ? {method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(payload)} : {cache:"no-store"};
  let response;
  try { response=await fetch("/api/"+path, options); }
  catch { throw Error("连接本机工作台失败。请确认服务正在运行。"); }
  const data=await response.json();
  if(!response.ok) throw Error(data.error || "本机服务返回错误 "+response.status);
  return data;
}
let toastTimer;
function notify(message, error=false) {
  clearTimeout(toastTimer);
  $("toast").classList.toggle("error",error);
  $("toast").textContent=message;
  $("toast").hidden=false;
  toastTimer=setTimeout(()=>$("toast").hidden=true,error?5800:3000);
}
function modal(title, lines, actions) {
  return new Promise(resolve=>{
    const d=$("modal");
    $("modalTitle").textContent=title;
    $("modalText").replaceChildren(...lines.map(line=>node("p",line)));
    $("modalButtons").replaceChildren(...actions.map(([label,cls,value])=>{
      const button=node("button",label,cls);
      button.onclick=()=>d.close(value);
      return button;
    }));
    d.returnValue="";
    d.onclose=()=>resolve(d.returnValue);
    d.showModal();
  });
}
$("cancel").onclick=()=>$("modal").close("");
$("help").onclick=()=>modal("现场标注步骤",[
  "1　新建地标，在照片上点选固定、清楚且容易在多张照片中认出的同一细节，例如按键中心。避免选在人、反光或玻璃倒影上。",
  "2　系统会自动找其他视角。逐张核对，点击照片修正，或接受、排除建议。找不到合适画面时，用帧号或滑条切换，自行补点。",
  "3　至少在两帧照片上亲手点选或修正。直接接受投影只作辅助记录，不计入几何拟合。看过地图和误差后再复核。",
  "← → 切换相邻帧，按住 Shift 每次切换十帧。滚轮缩放，放大后拖动平移。点击缩放百分比还原。",
  "地图标记代表物体表面的观测位置。导出内容不含机器人停靠点或运动指令。"
],[["知道了","primary","ok"]]);

function toggleDrawer(open) {
  $("directory").classList.toggle("open",open);
  $("shade").hidden=!open;
}
$("openList").onclick=()=>toggleDrawer(true);
$("closeList").onclick=$("shade").onclick=()=>toggleDrawer(false);
window.matchMedia("(max-width: 1110px)").addEventListener("change",()=>toggleDrawer(false));
function remember(id) {
  const u=new URL(location.href);
  u.hash=id?encodeURIComponent(id):"";
  history.replaceState(null,"",u);
}
function renderList() {
  const q=$("query").value.trim().toLowerCase();
  const items=objects.filter(o=>{
    if (filter==="active"?o.status==="archived":o.status!==filter) return false;
    return [o.name,o.region,...o.aliases].join(" ").toLowerCase().includes(q);
  });
  $("numObjects").textContent=items.length;
  for(const b of all("#statuses button"))pressed(b,b.dataset.filter===filter);
  const nodes=items.map(o=>{
    const btn=node("button",undefined,"obj"), view=firstView(o);
    const cover=node("div",undefined,"cover");
    if (view) {
      const img=node("img");img.alt="";img.loading="lazy";img.src=picture(view.frame);
      img.style.objectPosition=((view.uv[0]+.5)/site.width*100)+"% "+((view.uv[1]+.5)/site.height*100)+"%";
      cover.append(img);
    } else {
      cover.innerHTML='<svg><use href="#i-pin"/></svg>';
    }
    const text=node("div"), badge=node("i",undefined,"state "+o.status);
    text.append(node("strong",o.name||"未命名地标"),node("small",(o.region||"未分区")+" · "+o.views.filter(v=>v.state==="accepted").length+" 个视角"));
    badge.title=stateLabels[o.status];
    btn.append(cover,text,badge);btn.title=[o.name,o.region,stateLabels[o.status]].join(" · ");
    pressed(btn,o.id===edit.id);
    btn.onclick=()=>chooseObject(o);
    return btn;
  });
  if(!nodes.length)nodes.push(node("p",q?"未找到匹配地标":filter==="active"?"暂无地标，点击新建开始标注。":"这一分类暂无地标。"));
  $("objects").replaceChildren(...nodes);
}
$("query").oninput=renderList;
for(const b of all("#statuses button"))b.onclick=()=>{filter=b.dataset.filter;renderList()};
$("create").onclick=()=>chooseObject(null);
function blank() {
  return {id:"",name:"",region:"",aliases:[],feature:"",status:"draft",views:[],fit:null};
}
async function chooseObject(o) {
  if (o&&edit.id===o.id) {toggleDrawer(false);return}
  if (changed) {
    const action=await modal("当前地标尚未保存",["切换后，未保存的选点和文字会丢失。要先保存草稿吗？"],
      [["继续编辑","ghost",""],["放弃修改","outline danger","discard"],["保存草稿","primary","save"]]);
    if(!action || action==="save"&&!await save("draft"))return;
  }
  toggleDrawer(false);
  if(!o){filter="active";$("query").value=""}
  openObject(o || blank());
  if(innerWidth<=815)window.scrollTo({top:0});
}
function openObject(o, preferred) {
  revision++; calculating=""; fitError=o.fit_error||"";
  edit=structuredClone(o);changed=false;edits.length=0;
  if(edit.status==="archived")filter="archived";
  if(filter!=="active"&&edit.status!==filter)filter="active";
  for(const field of fieldKeys) {
    $(field).value=field==="aliases"?edit.aliases.join("，"):edit[field]||"";
    $(field).disabled=isArchived();
  }
  remember(o.id);
  renderList();
  $("objects").querySelector('[aria-pressed="true"]')?.scrollIntoView({block:"nearest"});
  $("fields").scrollTop=0;
  const wanted=preferred || remaining()[0]?.frame || firstView(o)?.frame || frameNo || site.initial_frame;
  gotoFrame(frameIndex.has(wanted)?wanted:site.frames[0].frame);
  renderEdit();
}
for(const field of fieldKeys)$(field).oninput=()=>{
  edit[field]=field==="aliases"?[...new Set($(field).value.split(/[,，、;；]/).map(s=>s.trim()).filter(Boolean))]:$(field).value.trim();
  changed=true;renderActions();if(field==="feature")renderDecision();
};

function renderActions() {
  const archived=isArchived(), n=manualCount(), p=remaining().length;
  $("saveState").textContent=changed?"有未保存的修改":edit.id?"已存本机":"新建地标";
  $("saveState").classList.toggle("changed",changed);
  $("status").className=changed?"draft":edit.status;
  $("status").textContent=changed?"编辑中":edit.id?stateLabels[edit.status]:"新建";
  $("archive").hidden=!edit.id||archived;
  $("archive").disabled=busySave;
  $("draft").textContent=archived?"恢复为草稿":edit.status==="reviewed"?"转为草稿":"保存草稿";
  $("draft").disabled=busySave||(!changed&&edit.status==="draft")||Boolean(calculating);
  $("review").hidden=archived;
  const needs=[];
  if(!edit.name)needs.push("填写名称");
  if(n<2)needs.push("再手动选 "+(2-n)+" 帧");
  if(p)needs.push("核对 "+p+" 张建议");
  if(!needs.length&&!edit.fit)needs.push("等待有效拟合");
  $("review").disabled=busySave||!!calculating||!!needs.length||archived||(!changed&&edit.status==="reviewed");
  let hint=needs.length?"复核前需"+needs.join("、")+"。":"请核实选点细节、位置和误差后再保存。";
  if(!changed&&edit.status==="reviewed")hint="已人工复核。编辑后可以重新复核。";
  if(archived)hint="已退出检索，恢复为草稿后可继续编辑。";
  if(busySave)hint="正在保存到本机…";
  $("reviewHint").textContent=hint;
}
async function save(status) {
  if(busySave)return false;
  if(!edit.name){
    notify("请填写地标名称。",true);
    toggleDrawer(false);$("name").focus();return false;
  }
  if(calculating){notify("正在更新视角与坐标，请稍后保存。");return false}
  if(status==="draft"&&edit.status==="reviewed") {
    const ok=await modal("转为草稿",["转为草稿后，此地标会暂时退出已复核目录。"],[["取消","outline",""],["转为草稿","primary","yes"]]);
    if(!ok)return false;
  }
  busySave=true;document.querySelector("main").inert=true;renderActions();
  try {
    const payload={id:edit.id,name:edit.name,region:edit.region,aliases:edit.aliases,
      feature:edit.feature,views:edit.views,status};
    const {object}=await api("save",payload);
    const at=objects.findIndex(o=>o.id===object.id);
    if(at>=0)objects[at]=object;else objects.unshift(object);
    openObject(object,frameNo);
    notify("已保存 · "+(object.name||"未命名地标")+" · "+stateLabels[status]);
    return true;
  } catch(e) { notify(e.message,true);return false; }
  finally { busySave=false;document.querySelector("main").inert=false;renderActions() }
}
$("archive").onclick=async()=>{
  if(await modal("归档地标",["归档后可在目录中恢复。当前选点和修改将一并保存，后续检索会排除此项。"],[["取消","outline",""],["确认归档","primary","yes"]]))await save("archived");
};
$("review").onclick=()=>save("reviewed");
$("draft").onclick=()=>save("draft");
window.addEventListener("beforeunload",event=>{if(changed){event.preventDefault();event.returnValue=true}});
$("export").onclick=async event=>{
  if(!changed)return;
  event.preventDefault();
  if(await modal("导出已保存的目录",["正在编辑的修改还没有保存。继续下载磁盘上的版本吗？"],[["取消","outline",""],["导出已保存项","primary","yes"]])) {
    const link=node("a");link.href=$("export").href;link.download=$("export").download;link.click();
  }
};

// Keep independent observations distinct from merely acknowledged projections.
// On short screens crop only the preview. Keep the full map available on click.
function centerMap() {
  const box=$("showMap"), plan=$("miniPlan"), point=plan.querySelector(".mapMarker");
  const y=point.hidden ? .5 : parseFloat(point.style.top)/100;
  const offset=clamp(plan.offsetHeight*y-box.clientHeight/2,0,Math.max(0,plan.offsetHeight-box.clientHeight));
  plan.style.transform="translateY("+(-offset)+"px)";
}
const mapResize=new ResizeObserver(centerMap);
mapResize.observe($("showMap"));mapResize.observe($("miniPlan"));
function renderFit() {
  const fit=edit.fit;
  const [xmin,ymin,xmax,ymax]=site.bounds;
  $("stats").replaceChildren();
  $("coords").textContent="";
  $("risks").replaceChildren();
  $("risks").classList.toggle("error",!!fitError);
  for(const mark of all(".mapMarker")){
    mark.hidden=!fit;
    if(fit){
      mark.style.left=100*(fit.xyz[0]-xmin)/(xmax-xmin)+"%";
      mark.style.top=100*(ymax-fit.xyz[1])/(ymax-ymin)+"%";
    }
  }
  centerMap();
  const display=$("fitState");
  display.className="";
  if(fitError) {
    display.textContent="请重新核对";display.className="warn";
    $("risks").textContent=fitError;
  } else if(fit) {
    display.textContent=fit.used+" 帧参与拟合";
    display.className=fit.warnings.length?"warn":"good";
    $("coords").textContent="表面 XYZ　"+fit.xyz.map(v=>v.toFixed(2)).join("，")+" m";
    const stats=[["重投影中位数",fit.median_px.toFixed(1)+" px"],["雷达偏差中位数",fit.gap_cm.toFixed(1)+" cm"],["相机位移",fit.baseline_m.toFixed(2)+" m"]];
    for(const [name,value] of stats) {
      const cell=node("div");cell.append(node("small",name),node("b",value));$("stats").append(cell);
    }
    for (const warning of fit.warnings) $("risks").append(node("p",warning));
  } else {
    display.textContent=calculating?"计算中…":"尚未定位";
    $("coords").textContent="选点后在这里查看物体的表面位置。";
  }
  $("planTitle").textContent=site.title+" · "+(edit.name||"地标位置");
  $("mapCaption").textContent=(fit?$("coords").textContent+"　":"")+"坐标表示表面观测点，不能作为机器人停靠位置。";
}
$("showMap").onclick=()=>{renderFit();$("bigMap").showModal()};
$("closeMap").onclick=()=>$("bigMap").close();
function stamp(mark, uv) {
  mark.style.left=100*(uv[0]+.5)/site.width+"%";
  mark.style.top=100*(uv[1]+.5)/site.height+"%";
}
function renderStrip() {
  const strip=$("filmstrip");
  const pending=remaining().length;
  const total=edit.views.length;
  $("progress").textContent=total?"人工 "+manualCount()+" · 待核 "+pending+" · 共 "+total:"";
  $("emptyStrip").hidden=!!total;
  // Keep each photo element while marking the same object. Rebuilding every
  // image after a single correction needlessly re-fetches the whole strip.
  for(const [i,v] of edit.views.entries()){
    let btn=strip.children[i];
    if(!btn||Number(btn.dataset.frame)!==v.frame) {
      const old=btn;
      btn=node("button");
      const still=node("div",undefined,"still"),img=node("img"),desc=node("div");
      img.src=picture(v.frame);img.loading="lazy";img.alt="";
      still.append(img,node("i"));
      desc.append(node("b","#"+v.frame),node("span"));
      btn.append(still,desc);
      btn.dataset.frame=String(v.frame);
      btn.onclick=()=>gotoFrame(v.frame);
      if(old)old.replaceWith(btn);else strip.append(btn);
    }
    btn.className="shot "+v.state;
    stamp(btn.querySelector("i"),v.uv);
    btn.querySelector("span").textContent=v.state==="accepted"?(handPicked(v)?"人工":"辅助"):viewLabels[v.state];
    btn.title="第 "+v.frame+" 帧 · "+sourceLabels[v.source]+" · "+viewLabels[v.state];
  }
  while(strip.children.length>total)strip.lastElementChild.remove();
  selectShot();
}
function selectShot() {
  const strip=$("filmstrip");
  for(const shot of strip.children) {
    const picked=Number(shot.dataset.frame)===frameNo;
    pressed(shot,picked);
    if(picked) {
      const b=shot.getBoundingClientRect(),a=strip.getBoundingClientRect();
      if(b.left<a.left||b.right>a.right)strip.scrollLeft+=b.left-a.left-(a.width-b.width)/2;
    }
  }
}
function renderDecision() {
  const v=activeView(), f=activePhoto(), canEdit=!isArchived()&&f.eligible;
  const marker=$("marker"),badge=$("frameBadge");
  const hideable=!!v&&(v.source==="projection"||v.source==="imported")&&canEdit;
  if(!hideable)blind=false;
  $("filmstrip").classList.toggle("blind",blind);
  $("undo").hidden=!edits.length;
  $("undo").disabled=!!calculating;
  $("blind").hidden=!hideable;
  $("blind").textContent=blind?"显示建议":"隐藏建议";pressed($("blind"),blind);
  marker.hidden=!v||blind;
  if(v) {stamp(marker,v.uv);marker.className=v.state}
  badge.className="badge "+(!f.eligible?"unsupported":v?.state||"");
  badge.textContent=!f.eligible?"仅供浏览":v?sourceLabels[v.source]+" · "+viewLabels[v.state]:"可选点";
  $("readout").hidden=!v||blind;
  if(v)$("readout").textContent="u "+Math.round(v.uv[0])+"　v "+Math.round(v.uv[1]);
  $("focus").disabled=!v||blind;
  $("photo").style.cursor=canEdit?"crosshair":zoom>1?"grab":"default";
  const pending=remaining();
  $("reject").hidden=!v||isArchived()||v.state==="rejected";
  $("accept").hidden=!v||!canEdit||v.state==="accepted"||blind;
  $("accept").title=["projection","imported"].includes(v?.source)?"保留为辅助记录，未经手动调整的建议不参与拟合":"恢复这个选点";
  $("nextPending").hidden=isArchived()||!pending.some(s=>s!==v);
  $("suggest").disabled=!!calculating||!manualCount()||isArchived();
  $("suggest").querySelector("span").textContent=calculating==="suggest"?"寻找中…":"自动找视角";
  let title, hint;
  if(isArchived()) {title="此地标已归档";hint="恢复为草稿后可修改选点。"}
  else if(!f.eligible) {title="本帧配准依据不足";hint="请切换到其他照片，当前画面仅供参考。"}
  else if(calculating==="suggest") {title="正在寻找其他视角";hint="系统根据手动选点寻找同一位置。"}
  else if(fitError) {title="暂时无法定位";hint=fitError}
  else if(!v) {title=edit.views.length?"在这张照片上补点":"请点选物体表面的固定细节";hint=edit.feature?"对准「"+edit.feature+"」点击。":"选择清晰的边角或按键中心，避开反光和遮挡。"}
  else if(blind) {title="独立选点"+(edit.feature?" · "+edit.feature:"");hint="已隐藏建议，在照片上点击真实细节即可修正。"}
  else if(v.state==="pending") {title="核对同一细节"+(edit.feature?" · "+edit.feature:"");hint="手动点选可修正并参与拟合。直接接受仅作辅助记录。"}
  else if(v.state==="rejected"){title="已排除此视角";hint="可在照片上重新选点，或接受原位置。"}
  else if(!handPicked(v)){title="已保留为辅助视角";hint="要参与拟合，请在照片上亲手点击同一细节。"}
  else {
    title=edit.feature||"手动观测点";
    const r=edit.fit?.residuals.find(x=>x.frame===frameNo);
    hint=r?"本帧重投影误差 "+r.px.toFixed(1)+" px · 雷达偏差 "+r.gap_cm.toFixed(1)+" cm":calculating?"正在拟合雷达点…":"点击照片可调整位置。";
  }
  $("currentState").textContent=title;$("currentState").title=title;
  $("hint").textContent=hint;
}
function renderEdit() {
  renderFit();renderStrip();renderDecision();renderActions();
}
async function calculate(suggest=false) {
  const ticket=++revision;
  calculating=suggest?"suggest":"fit";
  fitError="";edit.fit=null;
  renderEdit();
  try {
    const data=await api(calculating,{views:edit.views});
    if(ticket!==revision)return;
    edit.fit=data.fit;
    if(suggest) {
      if(data.suggestions.length){
        edit.views.push(...data.suggestions);changed=true;
        notify("找到 "+data.suggestions.length+" 张候选。请逐张核对同一细节。");
      }else notify("没有其他匹配画面，可切换帧号手动补点。");
    }
  } catch(e) {
    if(ticket!==revision)return;
    fitError=e.message;
  } finally {
    if(ticket===revision) {calculating="";renderEdit()}
  }
}
function snapshot() {
  edits.push({frame:frameNo,views:structuredClone(edit.views)});
}
$("undo").onclick=()=>{
  const old=edits.pop();
  if(!old)return;
  edit.views=old.views;
  changed=true;
  gotoFrame(old.frame);
  calculate();
};
function record(uv) {
  if(isArchived()||!frameReady||!activePhoto().eligible)return;
  snapshot();
  const v=activeView(), initial=!edit.views.length;
  blind=false;
  if(v) {
    v.uv=uv;v.state="accepted";
    if(v.source!=="manual")v.source="corrected";
    delete v.gap_cm;delete v.baseline_m;
  } else edit.views.push({frame:frameNo,uv,source:"manual",state:"accepted"});
  if(initial&&!edit.region) {
    edit.region=activePhoto().region;
    $("region").value=edit.region;
  }
  changed=true;
  calculate(initial);
}
function decide(state) {
  const v=activeView();
  if(!v||isArchived())return;
  snapshot();v.state=state;changed=true;calculate();
}
$("blind").onclick=()=>{blind=!blind;if(blind)zoomAt(1);renderDecision()};
$("suggest").onclick=()=>calculate(true);
$("accept").onclick=()=>decide("accepted");
$("reject").onclick=()=>decide("rejected");
$("nextPending").onclick=()=>{
  const current=edit.views.indexOf(activeView());
  const after=edit.views.slice(current+1).find(v=>v.state==="pending")||remaining()[0];
  if(after)gotoFrame(after.frame);
};

// Image coordinates refer to the centre of each source pixel, (0,0) at upper left.
const photo=$("photo"), frame=$("frame"), plane=$("plane"), lens=$("cursorZoom");
let zoom=1, tx=0, ty=0, photoWidth=1, photoHeight=1, pointer=null;
function applyZoom() {
  tx=clamp(tx,photoWidth*(1-zoom),0);ty=clamp(ty,photoHeight*(1-zoom),0);
  plane.style.transform="translate("+tx+"px,"+ty+"px) scale("+zoom+")";
  plane.style.setProperty("--inverse",1/zoom);
  $("scale").textContent=Math.round(zoom*100)+"%";
  $("smaller").disabled=zoom<=1;$("larger").disabled=zoom>=8;
  lens.hidden=true;
}
function sizePhoto() {
  const stage=$("stage");
  const ratio=Math.min(stage.clientWidth/site.width,stage.clientHeight/site.height);
  if(ratio<=0)return;
  const w=site.width*ratio,h=site.height*ratio;
  tx*=w/photoWidth;ty*=h/photoHeight;
  photoWidth=w;photoHeight=h;
  photo.style.width=w+"px";photo.style.height=h+"px";
  applyZoom();
}
function zoomAt(amount, x=photoWidth/2, y=photoHeight/2) {
  const next=clamp(amount,1,8);
  tx=x-(x-tx)*next/zoom;ty=y-(y-ty)*next/zoom;
  zoom=next;applyZoom();
}
function zoomMarker(amount) {
  const v=activeView();
  if(!v||blind){zoomAt(amount);return}
  zoom=clamp(amount,1,8);
  tx=photoWidth*(.5-zoom*(v.uv[0]+.5)/site.width);
  ty=photoHeight*(.5-zoom*(v.uv[1]+.5)/site.height);
  applyZoom();
}
$("smaller").onclick=()=>zoomAt(zoom/1.5);
$("scale").onclick=()=>zoomAt(1);
$("larger").onclick=()=>zoom===1?zoomMarker(1.5):zoomAt(zoom*1.5);
$("focus").onclick=()=>zoomMarker(zoom<3?3:1);
function pos(event) {
  const rect=photo.getBoundingClientRect();
  const x=event.clientX-rect.left,y=event.clientY-rect.top;
  const u=clamp(Math.floor((x-tx)/zoom/photoWidth*site.width),0,site.width-1);
  const v=clamp(Math.floor((y-ty)/zoom/photoHeight*site.height),0,site.height-1);
  return {x,y,uv:[u,v]};
}
function magnify(event) {
  if(!frameReady||isArchived()||!activePhoto().eligible||zoom>=3)return;
  const {x,y,uv:[u,v]}=pos(event);
  const canvas=lens.querySelector("canvas"),ctx=canvas.getContext("2d");
  lens.hidden=false;
  const d=lens.offsetWidth;
  lens.style.left=(x+d+24<photoWidth?x+20:x-d-20)+"px";
  lens.style.top=clamp(y-d/2,6,photoHeight-d-6)+"px";
  ctx.clearRect(0,0,150,150);
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(frame,u-11,v-11,23,23,0,0,150,150);
}
photo.onwheel=e=>{
  e.preventDefault();
  const {x,y}=pos(e);
  zoomAt(zoom*Math.exp(-clamp(e.deltaY*(e.deltaMode===1?16:1),-175,175)*.003),x,y);
};
photo.onpointerdown=e=>{
  if(e.button!==0||!e.isPrimary)return;
  photo.setPointerCapture(e.pointerId);
  pointer={id:e.pointerId,x:e.clientX,y:e.clientY,startX:tx,startY:ty,moved:false,frame:frameNo};
};
photo.onpointermove=e=>{
  if(!pointer){
    if(e.pointerType==="mouse")magnify(e);return;
  }
  if(e.pointerId!==pointer.id)return;
  const dx=e.clientX-pointer.x,dy=e.clientY-pointer.y;
  if(!pointer.moved&&Math.hypot(dx,dy)<5)return;
  pointer.moved=true;tx=pointer.startX+dx;ty=pointer.startY+dy;applyZoom();
};
photo.onpointerup=e=>{
  if(!pointer||pointer.id!==e.pointerId)return;
  const p=pointer;pointer=null;lens.hidden=true;
  if(!p.moved&&p.frame===frameNo)record(pos(e).uv);
};
photo.onpointerleave=()=>lens.hidden=true;
photo.onpointercancel=photo.onlostpointercapture=()=>{pointer=null;lens.hidden=true};
function loadPhoto(num) {
  frameReady=false;$("noPhoto").hidden=false;$("noPhoto").textContent="加载照片…";
  frame.onload=()=>{if(num===frameNo){frameReady=true;$("noPhoto").hidden=true}};
  frame.onerror=()=>{$("noPhoto").textContent="未读到第 "+num+" 帧，请换一张照片。"};
  frame.src=picture(num);
}
function gotoFrame(num) {
  const index=frameIndex.get(num);
  if(index===undefined){
    notify("当前数据中没有第 "+num+" 帧。",true);
    $("frameId").value=frameNo;return;
  }
  const same=frameNo===num;
  blind=false;
  frameNo=num;$("frameId").value=num;
  $("seek").value=index;
  $("seek").style.setProperty("--part",100*index/Math.max(site.frames.length-1,1)+"%");
  $("prev").disabled=!index;$("next").disabled=index===site.frames.length-1;
  $("regionSelect").value=sections.find(s=>s.start<=index&&index<=s.end).key;
  const details=activePhoto();
  $("frameBadge").title=details.region+" · "+(details.eligible?"可配准":"配准支持不足");
  if(!same&&!$("toast").classList.contains("error"))$("toast").hidden=true;
  if(!same||!frameReady)loadPhoto(num);
  zoomAt(1);renderDecision();selectShot();
}
function step(delta) {
  const index=clamp(frameIndex.get(frameNo)+delta,0,site.frames.length-1);
  gotoFrame(site.frames[index].frame);
}
$("prev").onclick=()=>step(-1);
$("next").onclick=()=>step(1);
$("frameId").onchange=()=>gotoFrame(Number($("frameId").value));
$("frameId").onkeydown=e=>{if(e.key==="Enter")$("frameId").blur()};
$("frameId").onfocus=()=>$("frameId").select();
$("seek").oninput=()=>gotoFrame(site.frames[Number($("seek").value)].frame);
$("regionSelect").onchange=()=>gotoFrame(Number($("regionSelect").value));
window.onkeydown=e=>{
  if(e.key==="Escape")toggleDrawer(false);
  if(!edit||busySave||document.querySelector("dialog[open]")||e.metaKey||e.ctrlKey||e.altKey||["INPUT","SELECT"].includes(e.target.tagName))return;
  if(e.key==="ArrowLeft"||e.key==="ArrowRight") {
    e.preventDefault();step((e.key==="ArrowLeft"?-1:1)*(e.shiftKey?10:1));
  }
};
function prepareFrames() {
  frameIndex=new Map();sections=[];
  let section;
  for(const [i,f] of site.frames.entries()) {
    frameIndex.set(f.frame,i);
    if(!section||section.region!==f.region) {
      section={start:i,end:i,region:f.region};sections.push(section);
    }
    section.end=i;
  }
  const names=new Set();
  $("regionSelect").replaceChildren();$("regions").replaceChildren();
  for(const s of sections) {
    const candidates=site.frames.slice(s.start,s.end+1);
    const choice=candidates.find(f=>f.frame===site.initial_frame&&f.eligible)||candidates.find(f=>f.eligible)||candidates[0];
    s.key=String(choice.frame);
    names.add(s.region);
    $("regionSelect").add(new Option(s.region+" · "+candidates[0].frame+"–"+candidates.at(-1).frame,s.key));
  }
  for(const name of names)$("regions").append(new Option(name,name));
  $("seek").max=site.frames.length-1;$("frameId").max=site.frames.at(-1).frame;
  document.documentElement.style.setProperty("--aspect",site.width+" / "+site.height);
  sizePhoto();new ResizeObserver(sizePhoto).observe($("stage"));
}
async function init() {
  $("retry").hidden=true;
  try {
    const [config,doc]=await Promise.all([api("site"),api("objects")]);
    site=config;objects=doc.objects;
    $("siteTitle").textContent=site.title;$("siteTitle").title=site.title;
    $("mapId").textContent=site.map_id;$("mapId").title=site.map_id;
    document.title=site.title+" · 场地标注";
    $("loading").hidden=true;document.querySelector("main").hidden=false;
    prepareFrames();
    const chosen=objects.find(o=>encodeURIComponent(o.id)===location.hash.slice(1))||objects.find(o=>o.status!=="archived");
    openObject(chosen||blank());
  } catch(e) {
    $("loading").hidden=false;document.querySelector("main").hidden=true;
    $("loadText").textContent="未能载入工作台。"+e.message;
    $("retry").hidden=false;
  }
}
$("retry").onclick=init;
init();
