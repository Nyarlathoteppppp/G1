import re
p='/home/user/G1/realtime/visualization/live.py'; s=open(p).read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a); s=s.replace(a,b)
rep('''* every client has a set of block keys it has not received yet and one slot per other message type, so a slow
  client skips intermediate versions and its memory is bounded by the number of blocks of the map;
* clients acknowledge messages, at most WINDOW bytes are on the way to each of them.
''','''* every client has a set of block keys it has not received yet and one slot per other message type, so a slow
  client skips intermediate versions and its memory is bounded by the number of blocks of the map;
* clients acknowledge messages. At most WINDOW bytes are on the way to each of them, less on a slow link, because
  the next pose has to wait behind everything that is on the way.
''')
rep('''WINDOW = 1 << 20           # unacknowledged bytes per client
''','''WINDOW = 1 << 20           # unacknowledged bytes per client, upper limit
SLOW_ACK = 0.4             # the window shrinks when an acknowledgement takes longer than this [s]
''')
# trajectory
a=s.index('class Trajectory:'); b=s.index('class Client:'); c=s.index('class LiveView:')
s=s[:a]+'''class Trajectory:
    """Past positions, owned by keyframes like the voxels of the map, so a loop closure bends both in the same way.

    It is always sent as a whole, so its length is limited: when it is full every second point is dropped."""

    def __init__(self, spacing: float = 0.15, capacity: int = 3000):
        self.spacing, self.capacity = spacing, capacity
        self.owner = np.zeros(capacity, np.int64)
        self.odom = np.zeros((capacity, 3))
        self._map = np.zeros((capacity, 3), np.float32)
        self.n = 0
        self._T = np.eye(4)

    @property
    def xyz(self) -> np.ndarray:
        """Positions in the map frame (N, 3), a view."""
        return self._map[:self.n]

    def add(self, backend, p_odom: np.ndarray) -> bool:
        """Returns whether the trajectory has changed."""
        T_mo, frames = backend.T_map_odom, backend.keyframes
        moved = not np.array_equal(self._T, T_mo)
        if moved:
            self._T = T_mo.copy()
            ids, which = np.unique(self.owner[:self.n], return_inverse=True)
            if len(ids):
                C = np.stack([frames[k].T_map_imu @ inv(frames[k].T_odom_imu) if k < len(frames) else T_mo for k in ids])[which]
                self._map[:self.n] = np.einsum("nij,nj->ni", C[:, :3, :3], self.odom[:self.n]) + C[:, :3, 3]
        p = T_mo[:3, :3] @ p_odom + T_mo[:3, 3]
        if self.n and np.linalg.norm(p - self._map[self.n - 1]) < self.spacing:
            return moved
        if self.n == self.capacity:
            keep = (self.n + 1) // 2
            for a in (self.owner, self.odom, self._map):
                a[:keep] = a[:self.n:2].copy()
            self.n, self.spacing = keep, 2 * self.spacing
        self.owner[self.n], self.odom[self.n], self._map[self.n] = backend.current_id, p_odom, p
        self.n += 1
        return True


class Client:
    def __init__(self, ws, keys, kinds):
        self.ws = ws
        # Insertion order = sending order. New changes are near the robot and must not queue behind the rest of a large map.
        self.changed: dict[int, None] = {}
        self.missing: dict[int, None] = dict.fromkeys(keys)
        self.turn = 0
        self.kinds = set(kinds)
        self.wake = asyncio.Event()
        self.acked = asyncio.Event()
        self.flight: deque[tuple[int, int, float]] = deque()
        self.in_flight = 0
        self.window = WINDOW // 4
        self._shrunk = 0.0
        self.seq = 0

    def pop(self) -> int | None:
        """Next block key. Every fourth message continues the initial transfer even if the changes never end."""
        a, b = (self.changed, self.missing) if self.turn % 4 else (self.missing, self.changed)
        a = a or b
        if not a:
            return None
        k = next(iter(a))
        self.changed.pop(k, None)
        self.missing.pop(k, None)
        return k

    def sent(self, size: int) -> None:
        self.flight.append((self.seq, size, time.monotonic()))
        self.in_flight += size

    def on_ack(self, seq: int) -> None:
        if not self.flight or not self.flight[0][0] <= seq <= self.flight[-1][0]:
            return
        now = time.monotonic()
        while self.flight and self.flight[0][0] <= seq:
            _, size, at = self.flight.popleft()
            self.in_flight -= size
            if now - at > SLOW_ACK:
                if at > self._shrunk:          # once per round trip
                    self.window, self._shrunk = max(CHUNK, self.window // 2), now
            elif now - at < SLOW_ACK / 2:
                self.window = min(WINDOW, self.window + size)
        self.acked.set()


'''+s[c:]
rep('''        self._version = 0
        self._due''','''        self._version = 0
        self._color = core.color
        self._mode: tuple = ()
        self._bent = False             # the trajectory has changed since it was sent
        self._due''')
rep('''        self.latest: dict[Type, bytes] = {Type.HELLO: bytes(pr.encode_json(Type.HELLO, 0.0, {
            "session": secrets.token_hex(4), "source": source, "robot": robot, "voxel": core.color.config.voxel, "block": core.color.block_size,
            "lidar_timeout": core.safety.cfg.lidar_timeout}))}
''','''        self.hello = {"session": secrets.token_hex(4), "source": source, "robot": robot, "voxel": core.color.config.voxel,
                      "block": core.color.block_size, "lidar_timeout": core.safety.cfg.lidar_timeout}
        self.latest: dict[Type, bytes] = {}
''')
rep('''        self._stages: dict[str, dict] = {}
''','')
rep('''        return f"http://{'127.0.0.1' if self.host in ('0.0.0.0', '::') else self.host}:{self.port}/"''','''        host = "127.0.0.1" if self.host in ("0.0.0.0", "::") else self.host
        return f"http://{f'[{host}]' if ':' in host else host}:{self.port}/"''')
# update
a=s.index('        start = time.perf_counter()\n        try:\n            self._update'); b=s.index('    def _is_due')
s=s[:a]+'''        start = time.perf_counter()
        out: dict[Type, tuple] = {}
        # One part must not take the others down: a page that shows a fresh map needs a fresh pose, and the reverse.
        for part in (self._robot, self._map, self._state):
            try:
                part(now, start + self.budget - RESERVE, out)
            except Exception:
                self._report("live view update failed")
        try:
            with self._lock:
                self._inbox.update(out)
                wake, self._scheduled = not self._scheduled, True
            if wake:
                self._loop.call_soon_threadsafe(self._ingest)
        except RuntimeError:           # the server has stopped
            self._report("live view server is not running")
        self.core.lat.add("live_view", (time.perf_counter() - start) * 1e3)

    def _report(self, text: str) -> None:
        """The viewer is an accessory: its errors must not reach the mapping thread. The page shows that something is missing."""
        if not self.errors:
            log.exception(text)
        self.errors += 1
        self.core.lat.count("live_view_error")

'''+s[b:]
rep('''        self._failed = False
''','''        self.errors = 0
''')
a=s.index('    def _update(self'); b=s.index('    def _scene(self')
s=s[:a]+'''    def _robot(self, now: float, deadline: float, out: dict) -> None:
        core = self.core
        scan = core.last_scan
        pose = core.body_pose(scan.t) if scan is not None and scan.lio.levelled else None
        if pose is None:
            return
        T_mo = core.backend.T_map_odom
        T_mb = T_mo @ pose[0]
        self._position = position = T_mb[:3, 3].copy()
        out[Type.POSE] = (now, T_mb, pose[1], now - scan.t, time.monotonic())
        self._bent |= self.trajectory.add(core.backend, pose[0][:3, 3])
        if self._bent and self._is_due("trajectory", now, 0.5):
            self._bent = False
            out[Type.TRAJECTORY] = (now, self.trajectory.xyz.copy())
        if self._is_due("local", now, 0.4):
            lm = core.local
            out[Type.LOCAL_GRID] = (now, lm.state, lm.ground, np.array(lm.grid_origin), lm.config.cell, T_mo.copy(), float(position[2]))
        if core.grid.version != self._grid_version and self._is_due("global", now, 2.0):
            g = core.grid
            out[Type.GLOBAL_GRID] = (now, g.state.copy(), None, np.array(g.origin), g.cell, np.eye(4), float(position[2]))
            self._grid_version = g.version
        if self._is_due("scene", now, 0.2):
            out[Type.SCENE] = (now, *self._scene(T_mo, pose[0][2, 3]))

    def _state(self, now: float, deadline: float, out: dict) -> None:
        # A stop must be visible at once, the counters can wait.
        safety = self.core.last_safety
        mode = (self.core.nav.mode, None if safety is None else (safety.state, tuple(safety.reasons)))
        if self._is_due("status", now, 1.0) or mode != self._mode:
            out[Type.STATUS] = (now, self._status(now))
            self._mode = mode

    def _map(self, now: float, deadline: float, out: dict) -> None:
        color, table = self.core.color, self.table
        if color is not self._color:                      # another map was loaded
            self._color, self._version = color, 0
            self._hand_over("delete", table.retain(np.zeros(0, np.uint64)))
        # Comparing versions touches every block, about 25 us per 1000 blocks when they are not in the cache. On large maps
        # it is done in every few updates only, otherwise nothing would be left of the budget for the extraction.
        if color.version != self._version and self._is_due("changes", now, len(table) * 3e-6):
            version = color.version
            table.touch(color.changed_blocks(self._version), now)
            self._version = version
        # changed_blocks does not consume anything, it compares versions. It never reports deleted blocks; those show up as a
        # difference between the number of known and of existing blocks. The table must be up to date for that.
        if color.version == self._version and len(table) > color.blocks and self._is_due("deleted", now, max(0.5, len(table) * 2e-5)):
            self._hand_over("delete", table.retain(color.changed_blocks(0)))
        if self._batches >= MAX_BATCHES:                  # only grows in this thread
            self.core.lat.count("live_view_behind")
            return
        order = table.select(self._position, now, 1024)
        if not len(order):
            return
        keys, extracts = table.keys[order], []
        for k in keys.tolist():
            extracts.append(color.extract_block(k, self.min_hits))
            if time.perf_counter() > deadline:
                break
        n = len(extracts)
        self._hand_over("blocks", now, keys[:n], extracts)
        table.extracted(order[:n], now)
        table.backlog -= n

    def _hand_over(self, what: str, *x) -> None:
        with self._lock:
            self._work.append((what, *x))
            self._batches += what == "blocks"

'''+s[b:]
rep('''             "backlog": self.table.backlog, "cleared": core.cleared_voxels}''','''             "backlog": self.table.backlog, "cleared": core.cleared_voxels, "errors": self.errors}''')
rep('''            s.update(command=[round(float(v), 3) for v in nav.command], observation_age=round(float(nav.observation_age), 3), note=nav.note)
''','''            finite = lambda v: round(float(v), 3) if np.isfinite(v) else None         # JSON has no NaN
            s.update(command=[finite(v) for v in nav.command], observation_age=finite(nav.observation_age), note=nav.note)
''')
# server
rep('''            async with serve(self._serve_client, self.host, self.port, process_request=self._http, compression=None, max_size=64,
                             max_queue=64, write_limit=CHUNK, ping_interval=10, ping_timeout=30) as server:
                self.port = server.sockets[0].getsockname()[1]
                ready.set()
                await self._stop.wait()
''','''            server = await serve(self._serve_client, self.host, self.port, process_request=self._http, compression=None, max_size=64,
                                 max_queue=64, write_limit=CHUNK, ping_interval=10, ping_timeout=30)
            self.port = server.sockets[0].getsockname()[1]
            ready.set()
            await self._stop.wait()
            server.close()
            try:
                # A browser keeps idle connections open that would delay the end by ten seconds.
                await asyncio.wait_for(server.wait_closed(), 1.0)
            except TimeoutError:
                pass
''')
rep('''        c = Client(ws, keys[np.argsort(d)].tolist(), self.latest)
''','''        c = Client(ws, keys[np.argsort(d)].tolist(), [Type.HELLO, *self.latest])
''')
rep('''                while c.kinds or c.blocks:
                    while c.in_flight >= WINDOW:
''','''                while c.kinds or c.changed or c.missing:
                    while c.in_flight >= c.window:
''')
rep('''                        c.flight.append((c.seq, len(m)))
                        c.in_flight += len(m)
                        c.bytes += len(m)
''','''                        c.sent(len(m))
''')
rep('''        except ConnectionClosed:
            pass

    def _compose''','''        except ConnectionClosed:
            pass
        except Exception:
            self._report("live view client failed")
            await c.ws.close(1011)     # the page reconnects and starts from the beginning

    def _compose''')
rep('''                c.kinds.discard(kind)
                return''','''                c.kinds.discard(kind)
                if kind is Type.HELLO:          # the clock lets the page tell how old the messages are that it receives
                    return [(kind, pr.encode_json(kind, 0.0, {**self.hello, "clock": time.monotonic()}))]
                return''')
rep('''        while c.blocks and size < CHUNK:
            k = next(iter(c.blocks))
            del c.blocks[k]
''','''        c.turn += 1
        while size < CHUNK and (k := c.pop()) is not None:
''')
a=s.index('        changed: list[int] = []\n'); b=s.index('    def _put(')
s=s[:a]+'''        changed: list[int] = []
        encoded = []
        for what, *x in work:
            try:
                if what == "delete":
                    changed += [k for k in x[0].tolist() if self._put(k, None)]
                else:
                    self._now, keys, extracts = x
                    changed += self._accept(keys, pr.quantize(keys, extracts, self.table.size))
            except Exception:
                self._report("live view could not encode map blocks")
        for kind, x in inbox.items():
            try:
                self._now = x[0]
                self.latest[kind] = bytes(self._encode(kind, x))
                encoded.append(kind)
            except Exception:
                self._report(f"live view could not encode {kind.name}")
        for c in self.clients:
            c.kinds.update(encoded)
            c.changed.update(dict.fromkeys(changed))
            c.wake.set()

'''+s[b:]
rep('round(sum(b.nbytes for b in self.store.values()) / 1e6, 2)','round(sum(b.nbytes for b in list(self.store.values())) / 1e6, 2)')
open(p,'w').write(s)

p='/home/user/G1/realtime/visualization/protocol.py'; s=open(p).read()
rep('''    HELLO = 1         # JSON: session, source, voxel, block size
''','''    HELLO = 1         # JSON: session, source, voxel, block size, host clock at the moment of sending
''')
rep('''    POSE = 4          # robot pose, velocity, pose age
''','''    POSE = 4          # robot pose, velocity, pose age, host time of the update
''')
rep('''def encode_pose(t: float, T_map_body: np.ndarray, velocity: np.ndarray, age: float) -> bytearray:
    """float32: x y z yaw, vx vy wz (body frame), age of the newest scan."""
''','''def encode_pose(t: float, T_map_body: np.ndarray, velocity: np.ndarray, age: float, host: float) -> bytearray:
    """float32: x y z yaw, vx vy wz (body frame), age of the newest scan at the time of the update.
    float64: time.monotonic() of the update; the clock in the header may be simulated or recorded."""
''')
rep('''    return header(Type.POSE, t) + np.asarray(v, "<f4").tobytes()
''','''    return header(Type.POSE, t) + np.asarray(v, "<f4").tobytes() + struct.pack("<d", host)
''')
open(p,'w').write(s)
