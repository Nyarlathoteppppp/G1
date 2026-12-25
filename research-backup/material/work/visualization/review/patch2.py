p='/home/user/G1/realtime/visualization/viewer.html'; s=open(p).read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a); s=s.replace(a,b)
rep("""let hello = null, pose = null, status = null, connected = false, lastPose = 0, everConnected = false;
""","""let hello = null, pose = null, status = null, connected = false, lastPose = 0, everConnected = false;
let clock = 0, delay = 0;     // performance.now() - host clock [s]; time from the update on the robot to the arrival of the pose [s]
""")
rep("""  const k = chunkOf(x, y, z), id = localKey(x, y, z), old = k.blocks.get(id);
  if (!old) return;
""","""  const k = chunks.get([x, y, z].map(v => Math.floor(v / CHUNK_BLOCKS)).join()), id = localKey(x, y, z), old = k && k.blocks.get(id);
  if (!old) return;
""")
rep("""  const place = [f[0], f[1], f[2], f[3]], base = f[4], ground = u[2];
""","""  const place = [f[0], f[1], f[2], f[3]], base = f[4], ground = u[2], session = hello;
""")
rep("""  if (g && g.seq > seq) return;
""","""  if (hello !== session || (g && g.seq > seq)) return;
""")
rep("""    pose = new Float32Array(buf, 16); lastPose = performance.now(); foot = pose[2];
    ages.push([lastPose, pose[7]]);
""","""    pose = new Float32Array(buf, 16, 8); lastPose = performance.now(); foot = pose[2];
    // Both clocks run at the same rate; the fastest message seen so far defines the offset.
    const host = v.getFloat64(48, true);
    clock = Math.min(clock, lastPose / 1000 - host); delay = lastPose / 1000 - host - clock;
    ages.push([lastPose, pose[7] + delay]);
""")
rep("""      hello = d; robot =""","""      if (!hello || hello.session !== d.session) { pose = null; ages.length = 0; }     // another run: its map has another origin
      clock = performance.now() / 1000 - d.clock;
      hello = d; robot =""")
rep("""// Age as reported by the robot. Poses arrive every 100 ms; only a longer gap counts as ageing.
""","""// Age as reported by the robot plus the time on the way. Poses arrive every 100 ms; only a longer gap counts as ageing.
""")
rep("const ageNow = () => pose ? aged(pose[7], (performance.now() - lastPose) / 1000) : Infinity;","const ageNow = () => pose ? aged(pose[7] + delay, (performance.now() - lastPose) / 1000) : Infinity;")
rep("""  else if (stale) text = `数据已过期 ${seconds(age)} 秒`;
""","""  else if (stale) text = `数据已过期 ${seconds(age)} 秒`;
  else if (status && status.errors) text = '可视化程序出错，部分内容可能没有更新，见机器人端日志';
""")
# top view: dragging pans and stays in the top view
rep("""const cam = {mode: 'follow', target""","""const cam = {mode: 'follow', follow: true, target""")
rep("""  cam.mode = m;
""","""  cam.mode = m; cam.follow = m !== 'free';
""")
rep("""  if (cam.mode === 'follow') setMode('free');
  if (cam.mode === 'top') setMode('free');
""","""  if (cam.mode === 'follow') setMode('free');
  cam.follow = false;           // the top view stays a top view, its button centres the robot again
""")
rep("if (pose && cam.mode !== 'free') {","if (pose && cam.follow) {")
rep("""const pointers = new Map();
""","""const pointers = new Map();
let slide = 0;                  // movement of two fingers together [px]
""")
rep("""pointers.set(e.pointerId, [e.clientX, e.clientY]); canvas.classList""","""pointers.set(e.pointerId, [e.clientX, e.clientY]); slide = 0; canvas.classList""")
rep("""    zoom(Math.hypot(p[0] - o[0], p[1] - o[1]) / Math.max(1, Math.hypot(q[0] - o[0], q[1] - o[1])));
    pan(dx / 2, dy / 2);
""","""    zoom(Math.hypot(p[0] - o[0], p[1] - o[1]) / Math.max(1, Math.hypot(q[0] - o[0], q[1] - o[1])));
    // Pinching moves the fingers against each other. It must not end the follow mode, moving both fingers does.
    slide = [slide[0] + dx / 2 || dx / 2, slide[1] + dy / 2 || dy / 2];
    if (!cam.follow || Math.hypot(...slide) > 30) pan(dx / 2, dy / 2);
""")
rep("slide = 0; canvas.classList","slide = [0, 0]; canvas.classList")
rep("let slide = 0; ","let slide = [0, 0]; ")
rep("slide = [slide[0] + dx / 2 || dx / 2, slide[1] + dy / 2 || dy / 2];","slide = [slide[0] + dx / 2, slide[1] + dy / 2];")
rep("if (show.trajectory) polyline(o, trajectory, 3, PALE, 2.5 * dpr, 0.04);","""if (show.trajectory) {
    polyline(o, trajectory, 3, PALE, 2.5 * dpr, 0.04);
    const e = trajectory.length - 3;       // the trajectory is sent less often than the pose
    if (pose && e >= 0) o.push(trajectory[e], trajectory[e + 1], trajectory[e + 2] + 0.04, pose[0], pose[1], pose[2] + 0.04, ...PALE, 2.5 * dpr);
  }""")
open(p,'w').write(s)

p='/home/user/G1/realtime/visualization/demo.py'; s=open(p).read()
rep("""    def work() -> None:
        for x in items:
            q.put(x)
        q.put(None)

    threading.Thread(target=work, daemon=True).start()
    while (x := q.get()) is not None:
        yield x
""","""    def work() -> None:
        try:
            for x in items:
                q.put(x)
            q.put(None)
        except Exception as e:             # otherwise the replay would wait for ever
            q.put(e)

    threading.Thread(target=work, daemon=True).start()
    while (x := q.get()) is not None:
        if isinstance(x, Exception):
            raise x
        yield x
""")
rep("""    view.ended = True
    end = time.perf_counter() + 10.0
""","""    view.ended = True
    view.budget = max(view.budget, 0.05)       # the core is idle now
    end = time.perf_counter() + 60.0
""")
rep("""        pace.wait(t)
        j = int""","""        pace.wait(t)
        arrived = time.perf_counter()
        j = int""")
rep("""        # Age as on a live system: the scan has just been processed.
        view.update(t + 0.02)
""","""        # The age on the page is the measured processing time of this scan. The lag of the replay is not part of it.
        view.update(t + time.perf_counter() - arrived)
""")
open(p,'w').write(s)
