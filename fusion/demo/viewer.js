// The page contains only local data and uses a Z-up orthographic camera.
"use strict";
const $ = (id) => document.getElementById(id);
const scene = JSON.parse($("scene").textContent);
const { anchors, stats, trajectory, forward } = scene;
const stage = $("stage"),
  cloud = $("cloud"),
  overlay = $("overlay");
const ctx = overlay.getContext("2d");
const gl = cloud.getContext("webgl2", { antialias: true, alpha: true });
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add = (a, b, k = 1) => a.map((x, i) => x + b[i] * k);
const dist = (a, b) => Math.hypot(...add(a, b, -1));
const mean = (arr) => arr.reduce((a, b) => add(a, b, 1 / arr.length), [0, 0, 0]);
const refs = anchors.filter((a) => a.inlier !== false).map((a) => a.lidar);
// A long recording should not push the check points to the edge of the viewport.
const home = mean([mean(refs), mean(trajectory)]);
let center = home,
  yaw,
  tilt,
  scale,
  right,
  up,
  eye,
  W,
  H,
  dpr,
  mode = "both";
let selected = -1,
  at = 0,
  timer,
  drawing = false,
  program,
  layers,
  extent,
  ceiling;
let pins = [],
  gesture = null;
const fitColor = "#87d3f8",
  checkColor = "#fcc079";
const fmt = (n) => n.toLocaleString("en-US");
const cm = (n) => n.toFixed(2);
const frame = $("timeline");
const setPressed = (button, yes) => button.setAttribute("aria-pressed", String(yes));

async function decompress(txt) {
  const raw = atob(txt);
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; ++i) bytes[i] = raw.charCodeAt(i);
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("deflate"));
  return new Response(stream).arrayBuffer();
}

function makeProgram() {
  const vert = `#version 300 es
  layout(location=0) in vec3 xyz;
  layout(location=1) in vec3 rgb;
  uniform vec3 right, up, eye, center;
  uniform vec2 scale;
  uniform float pointSize, maxZ, light, clipDepth;
  uniform bool radar;
  out vec4 color;
  void main(){
    vec3 p = xyz * 0.001;
    vec3 q = p-center;
    gl_Position = vec4(vec2(dot(q,right),dot(q,up))*scale,-dot(q,eye)/clipDepth,1.);
    if(p.z>maxZ) gl_Position=vec4(3.,3.,3.,1.);
    gl_PointSize = pointSize;
    vec3 cyan = mix(vec3(.08,.47,.60),vec3(.33,.95,.93),clamp(.35+(q.z+.6)*.47,0.,1.));
    color = radar?vec4(cyan,light):vec4(min(rgb*1.07+.018,1.),.97);
  }`;
  const frag = `#version 300 es
  precision mediump float;
  in vec4 color;
  out vec4 outColor;
  void main(){
    if (distance(gl_PointCoord,vec2(0.5))>0.51) discard;
    outColor = color;
  }`;
  const p = gl.createProgram();
  for (const [kind, code] of [
    [gl.VERTEX_SHADER, vert],
    [gl.FRAGMENT_SHADER, frag],
  ]) {
    const shader = gl.createShader(kind);
    gl.shaderSource(shader, code);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
    gl.attachShader(p, shader);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  gl.useProgram(p);
  const attrs = {};
  for (const field of [
    "right",
    "up",
    "eye",
    "center",
    "scale",
    "pointSize",
    "maxZ",
    "light",
    "clipDepth",
    "radar",
  ])
    attrs[field] = gl.getUniformLocation(p, field);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  gl.enable(gl.BLEND);
  gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
  return attrs;
}

function buffer(positions, colors) {
  const obj = gl.createVertexArray();
  gl.bindVertexArray(obj);
  function bind(id, arr, type, norm) {
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(id);
    gl.vertexAttribPointer(id, 3, type, norm, 0, 0);
  }
  bind(0, positions, gl.FLOAT, false);
  if (colors) bind(1, colors, gl.UNSIGNED_BYTE, true);
  gl.bindVertexArray(null);
  return { obj, n: positions.length / 3 };
}

function axes() {
  const s = Math.sin(yaw),
    c = Math.cos(yaw),
    st = Math.sin(tilt),
    ct = Math.cos(tilt);
  right = [c, s, 0];
  up = [-s * st, c * st, ct];
  eye = [s * ct, -c * ct, st];
}
function project(p) {
  const q = add(p, center, -1);
  return [W / 2 + dot(q, right) * scale, H / 2 - dot(q, up) * scale];
}
function drawCloud() {
  gl.viewport(0, 0, cloud.width, cloud.height);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  for (const [name, vec] of Object.entries({ right, up, eye, center })) gl.uniform3fv(program[name], vec);
  gl.uniform2f(program.scale, (2 * scale) / W, (2 * scale) / H);
  gl.uniform1f(program.maxZ, $("cap").checked ? ceiling : 1e8);
  gl.uniform1f(program.clipDepth, extent.radius * 2 + dist(center, extent.center) + 1);
  const size = Math.min(4.5, 1.12 + scale * 0.0064);
  function draw(key, radar, alpha, px) {
    gl.uniform1i(program.radar, radar);
    gl.uniform1f(program.light, alpha);
    gl.uniform1f(program.pointSize, px * dpr);
    gl.bindVertexArray(layers[key].obj);
    gl.drawArrays(gl.POINTS, 0, layers[key].n);
  }
  const power = $("mix").valueAsNumber / 100;
  if (mode !== "visual" && power > 0) draw("lidar", true, power, size * 0.92);
  // Keep the two independently captured layers legible at the same depth.
  if (mode !== "lidar") {
    gl.clear(gl.DEPTH_BUFFER_BIT);
    draw("visual", false, 1, size * 1.15);
  }
  gl.bindVertexArray(null);
}

function path(points, color, width, close = false) {
  ctx.beginPath();
  points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  if (close) ctx.closePath();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}
function disc(x, y, r, fill, border, width = 1.5) {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, Math.PI * 2);
  ctx.fillStyle = fill;
  ctx.fill();
  if (border) {
    ctx.strokeStyle = border;
    ctx.lineWidth = width;
    ctx.stroke();
  }
}
function drawTrack() {
  const trail = trajectory.map(project);
  path(trail, "#031116cf", 5);
  path(trail, "#6ce8bd", 2.2);
  disc(...trail[0], 4, "#0c3b36", "#8afbd3");
  disc(...trail[trail.length - 1], 4, "#0c3b36", "#8afbd3");
  const origin = trajectory[at],
    n = forward[at],
    camera = trail[at];
  const front = add(origin, n, 0.42),
    left = [-n[1], n[0], 0];
  const pts = [camera, project(add(front, left, 0.26)), project(add(front, left, -0.26))];
  path(pts, "#fff2c0", 1.7, true);
  ctx.fillStyle = "#ffd08075";
  ctx.fill();
  disc(...camera, 6, "#152532", "#fff3c9", 2);
  disc(...camera, 2.5, "#ffce73");
}

function annotate() {
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  if ($("route").checked) drawTrack();
  pins = [];
  if ($("marks").checked) {
    const indices = anchors.map((_, i) => i);
    if (selected >= 0) indices.unshift(...indices.splice(selected, 1));
    for (const i of indices) {
      const a = anchors[i],
        color = a.inlier === false ? "#ed8681" : a.role === "check" ? checkColor : fitColor;
      const q = project(a.lidar),
        v = project(a.visual);
      const [x, y] = q;
      if (x < -10 || x > W + 10 || y < 0 || y > H) continue;
      if (i === selected) {
        path([q, v], "#f9ead7", 2);
        disc(...v, 5, "#20180a", "#fff2b6", 2);
      }
      const dx = a.role === "check" ? 16 : -15;
      let sx = x + dx,
        sy = y + (a.role === "check" ? -30 : 30);
      for (let j = 0; j < 8 && pins.some((k) => Math.hypot(k.x - sx, k.y - sy) < 26); ++j)
        sy += (sy < y ? -1 : 1) * 24;
      path([q, [sx, sy]], "#04121cba", 3);
      path([q, [sx, sy]], color, 1.3);
      disc(x, y, 3.6, "#0b1825", color, 1.7);
      disc(sx, sy, 11, i === selected ? color : "#081a28", color, 1.7);
      ctx.font = "600 12px system-ui,sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillStyle = i === selected ? "#092030" : color;
      ctx.fillText(i + 1, sx, sy);
      pins.push({ x: sx, y: sy, i });
    }
  }
  // A world-space scale bar for an orthographic view.
  const val = Math.min(W < 560 ? 55 : 104, W * 0.17) / scale;
  let length = 10 ** Math.floor(Math.log10(val));
  if (val / length >= 5) length *= 5;
  else if (val / length >= 2) length *= 2;
  let x = 17,
    y = H - 22;
  ctx.font = "12px ui-monospace,monospace";
  ctx.textAlign = "left";
  ctx.textBaseline = "bottom";
  ctx.shadowColor = "#000";
  ctx.shadowBlur = 4;
  ctx.fillStyle = "#fff";
  ctx.fillText(length >= 1 ? length + " m" : +(length * 100).toFixed(1) + " cm", x, y - 5);
  path(
    [
      [x, y - 3],
      [x, y],
      [x + length * scale, y],
      [x + length * scale, y - 3],
    ],
    "#fff",
    1.8,
  );
  ctx.shadowBlur = 0;
}

function render() {
  axes();
  if (!drawing) {
    drawing = true;
    requestAnimationFrame(() => {
      drawing = false;
      drawCloud();
      annotate();
    });
  }
}
function resize() {
  const before = Math.min(W, H);
  W = stage.clientWidth;
  H = stage.clientHeight;
  dpr = window.devicePixelRatio || 1;
  for (const c of [cloud, overlay]) {
    c.width = Math.round(W * dpr);
    c.height = Math.round(H * dpr);
  }
  if (before) {
    scale *= Math.min(W, H) / before;
    render();
  }
}
function syncList() {
  [...$("list").children].forEach((btn, i) => setPressed(btn, i === selected));
  if (selected < 0) {
    $("selected").textContent = anchors.some((a) => a.inlier === false)
      ? "蓝色用于拟合，橙色留作核验，红色为剔除点。点击编号比较落点。"
      : "蓝色点用于拟合，橙色点留作核验。点击编号可查看两侧落点。";
    return;
  }
  const a = anchors[selected],
    d = add(a.visual, a.lidar, -1);
  $("selected").textContent =
    "视觉相对雷达偏差　ΔX " +
    (100 * d[0]).toFixed(1) +
    "　ΔY " +
    (100 * d[1]).toFixed(1) +
    "　ΔZ " +
    (100 * d[2]).toFixed(1) +
    " cm。白圈为视觉点。";
}
function preset(view = "iso") {
  selected = -1;
  syncList();
  center = home.slice();
  yaw = -2.08;
  tilt = 0.61;
  if (view === "top") {
    yaw = -Math.PI / 2;
    tilt = Math.PI / 2;
  }
  if (view === "side") {
    yaw = -Math.PI / 2;
    tilt = 0.06;
  }
  if (view === "all") {
    center = extent.center.slice();
    scale = (Math.min(W, H) * 0.46) / extent.radius;
  } else {
    axes();
    const points = [...refs, ...trajectory];
    const width = Math.max(...points.map((p) => Math.abs(dot(add(p, center, -1), right))));
    const height = Math.max(...points.map((p) => Math.abs(dot(add(p, center, -1), up))));
    scale = Math.min(W / (2 * width + 2.1), H / (2 * height + 2.7));
  }
  document.querySelectorAll("[data-view]").forEach((b) => setPressed(b, b.dataset.view === view));
  setPressed($("fit"), view === "all");
  render();
}
function focus(i) {
  if (i === selected) {
    preset();
    return;
  }
  selected = i;
  $("marks").checked = true;
  center = mean([anchors[i].lidar, anchors[i].visual]);
  scale = Math.min(W, H) / 1.65;
  tilt = 1.12;
  yaw = -1.96;
  document.querySelectorAll("#view button").forEach((b) => setPressed(b, false));
  syncList();
  render();
}
function updateFrame() {
  at = frame.valueAsNumber - 1;
  $("frame").textContent = "帧 " + (at + 1) + " / " + trajectory.length;
  $("position").textContent = scene.frames_ok[at]
    ? trajectory[at].map((n) => n.toFixed(2)).join("  ") + " m"
    : "当前帧未参与融合";
  annotate();
}
function stop() {
  clearInterval(timer);
  timer = null;
  setPressed($("play"), false);
  $("play").setAttribute("aria-label", "播放轨迹");
  $("play").querySelector("path").setAttribute("d", "M4 2 16 9 4 16Z");
}

function events() {
  document.querySelectorAll("[data-mode]").forEach(
    (btn) =>
      (btn.onclick = () => {
        mode = btn.dataset.mode;
        document.querySelectorAll("[data-mode]").forEach((b) => setPressed(b, b === btn));
        $("mix").disabled = mode === "visual";
        render();
      }),
  );
  document.querySelectorAll("[data-view]").forEach((btn) => (btn.onclick = () => preset(btn.dataset.view)));
  $("fit").onclick = () => preset("all");
  $("reset").onclick = () => preset();
  for (const k of ["cap", "route", "marks", "mix"]) $(k).oninput = render;
  $("minus").onclick = () => {
    scale *= 0.8;
    render();
  };
  $("plus").onclick = () => {
    scale *= 1.25;
    render();
  };
  frame.max = trajectory.length;
  frame.oninput = () => {
    stop();
    $("route").checked = true;
    updateFrame();
  };
  $("play").onclick = () => {
    if (timer) {
      stop();
      return;
    }
    if (at === trajectory.length - 1) at = -1;
    $("route").checked = true;
    setPressed($("play"), true);
    $("play").setAttribute("aria-label", "暂停轨迹");
    $("play").querySelector("path").setAttribute("d", "M3 2H7V16H3ZM11 2H15V16H11Z");
    timer = setInterval(() => {
      frame.value = at + 2;
      updateFrame();
      if (at >= trajectory.length - 1) stop();
    }, 200);
  };
  cloud.oncontextmenu = (e) => e.preventDefault();
  cloud.ondblclick = () => preset();
  const ptr = (e) => {
    const b = stage.getBoundingClientRect();
    return [e.clientX - b.left, e.clientY - b.top];
  };
  function zoom(k, x, y) {
    const a = 1 / scale;
    scale *= k;
    const delta = a - 1 / scale;
    center = add(add(center, right, (x - W / 2) * delta), up, (H / 2 - y) * delta);
    render();
  }
  cloud.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      zoom(Math.exp(-e.deltaY * 0.0012), ...ptr(e));
    },
    { passive: false },
  );
  const fingers = new Map();
  cloud.onpointerdown = (e) => {
    cloud.setPointerCapture(e.pointerId);
    fingers.set(e.pointerId, ptr(e));
    const [x, y] = ptr(e);
    gesture = { x, y, pan: e.button !== 0 || e.shiftKey, moved: fingers.size > 1 };
    stage.classList.add("dragging");
  };
  cloud.onpointermove = (e) => {
    if (!fingers.has(e.pointerId) || !gesture) return;
    const a = fingers.get(e.pointerId),
      p = ptr(e);
    fingers.set(e.pointerId, p);
    let dx = p[0] - a[0],
      dy = p[1] - a[1];
    if (Math.hypot(gesture.x - p[0], gesture.y - p[1]) > 3) gesture.moved = true;
    if (fingers.size === 2) {
      const b = [...fingers.values()].find((q) => q !== p);
      const old = Math.hypot(a[0] - b[0], a[1] - b[1]);
      const now = Math.hypot(p[0] - b[0], p[1] - b[1]);
      if (old > 0 && now > 0) zoom(now / old, ...b);
      return;
    }
    if (gesture.pan) {
      center = add(add(center, right, -dx / scale), up, dy / scale);
    } else {
      yaw -= dx * 0.008;
      tilt = Math.min(Math.PI / 2, Math.max(-Math.PI / 2, tilt + dy * 0.008));
      document.querySelectorAll("#view button").forEach((b) => setPressed(b, false));
    }
    render();
  };
  cloud.onpointerup = cloud.onpointercancel = (e) => {
    if (gesture && !gesture.moved && e.type === "pointerup") {
      const [x, y] = ptr(e);
      const hit = pins.find((k) => Math.hypot(x - k.x, y - k.y) <= 15);
      if (hit) focus(hit.i);
    }
    fingers.delete(e.pointerId);
    if (!fingers.size) {
      gesture = null;
      stage.classList.remove("dragging");
    }
  };
  new ResizeObserver(resize).observe(stage);
}

async function init() {
  if (!gl || !window.DecompressionStream)
    throw new Error("需要支持 WebGL 2 和解压流的浏览器，请用新版 Chrome 打开。");
  $("title").textContent = scene.title;
  $("origin").textContent = scene.private ? "本地场地" : "公开样例";
  $("lc").textContent = fmt(scene.lidarCount);
  $("vc").textContent = fmt(scene.visualCount);
  $("sample").textContent = stats.check_count + " 个核验点";
  $("rmse").textContent = cm(stats.check_rmse_cm);
  $("worst").textContent = cm(stats.check_max_cm);
  $("note").textContent = scene.private
    ? "只显示合格帧的深度抽样。核验点偏差只反映局部对齐质量。"
    : "同排隔断的近地面核验结果，不能外推到整间办公室或导航定位。";
  for (const [i, a] of anchors.entries()) {
    const b = document.createElement("button");
    const style = a.inlier === false ? "outlier" : a.role;
    for (const [role, str] of [
      ["tag " + style, i + 1],
      ["name", a.name],
      ["type " + style, a.inlier === false ? "剔除" : a.role === "check" ? "核验" : "拟合"],
      ["number", cm(a.error_cm) + " cm"],
    ]) {
      const span = document.createElement("span");
      span.className = role;
      span.textContent = str;
      b.append(span);
    }
    b.onclick = () => focus(i);
    $("list").append(b);
  }
  const [coords, colors] = await Promise.all([decompress(scene.xyz), decompress(scene.rgb)]);
  const xyz = new Float32Array(new Int32Array(coords));
  const lo = [Infinity, Infinity, Infinity],
    hi = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < xyz.length; i++) {
    const v = xyz[i] / 1000,
      k = i % 3;
    lo[k] = Math.min(lo[k], v);
    hi[k] = Math.max(hi[k], v);
  }
  extent = { center: mean([lo, hi]), radius: dist(lo, hi) / 2 };
  ceiling = trajectory.map((p) => p[2]).sort((a, b) => a - b)[Math.floor(trajectory.length / 2)] + 0.95;
  program = makeProgram();
  layers = {
    lidar: buffer(xyz.subarray(0, 3 * scene.lidarCount)),
    visual: buffer(xyz.subarray(3 * scene.lidarCount), new Uint8Array(colors)),
  };
  resize();
  preset();
  events();
  updateFrame();
  $("state").hidden = true;
  document.body.dataset.ready = "true";
}
init().catch((e) => {
  $("state").textContent = e.message;
  console.error(e);
});
