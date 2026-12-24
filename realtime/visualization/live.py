"""Streams the growing map, the pose and the navigation state of a RealtimeCore to browsers.

`update` is called by the thread that owns the coloured map. It only copies data, within a time budget; encoding,
compression and sending happen in a separate thread. A viewer can therefore never slow the caller down:

* the extraction of map blocks is resumable, blocks near the robot go first;
* every client has a set of block keys it has not received yet and one slot per other message type, so a slow
  client skips intermediate versions and its memory is bounded by the number of blocks of the map;
* clients acknowledge messages. At most WINDOW bytes are on the way to each of them, less on a slow link, because
  the next pose has to wait behind everything that is on the way.

The server is read-only: nothing a client sends has any effect except on the flow control of that client.
"""
from __future__ import annotations

import asyncio
import logging
import secrets
import struct
import threading
import time
from collections import deque
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np

from realtime.geometry import inv, transform
from realtime.visualization import protocol as pr
from realtime.visualization.protocol import Type

log = logging.getLogger(__name__)

PAGE = Path(__file__).with_name("viewer.html")
WINDOW = 1 << 20           # unacknowledged bytes per client, upper limit
SLOW_ACK = 0.4             # the window shrinks when an acknowledgement takes longer than this [s]
CHUNK = 64 << 10           # size of a block message, small enough to let a pose overtake the map
MAX_BATCHES = 4            # extracted batches waiting for the network thread
RESERVE = 0.3e-3           # part of the budget that is left for the hand-over after the last block [s]
MIN_BLOCKS = 48            # extracted even without time left, about 0.4 ms. The budget is wall time: on a busy computer it is
                           # often used up by other processes, and the map on the page would stand still.
LOOPBACK = ("127.0.0.1", "localhost", "::1")
PRIORITY = (Type.HELLO, Type.POSE, Type.SCENE, Type.STATUS, Type.LOCAL_GRID, Type.TRAJECTORY, Type.GLOBAL_GRID)
CSP = "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src data:; frame-ancestors 'none'"


class BlockTable:
    """Which map blocks exist and which of them have changed since they were extracted. Sorted arrays, no Python loops."""

    AGING = 2.0            # a waiting block gains this much distance per second [m/s]
    MAX_AGING = 10.0       # but not more than this, otherwise an overloaded viewer fills the map far away first [m]
    FIRST = 10.0           # advantage of a block that was never sent [m]
    WINDOW = 8192          # blocks that are ranked at once

    def __init__(self, block_size: float):
        self.size = block_size
        self.keys = np.zeros(0, np.uint64)
        self.center = np.zeros((0, 3), np.float32)
        self.dirty = np.zeros(0)       # time of the oldest change that was not extracted, inf = up to date
        self.sent = np.zeros(0)        # time of the last extraction, -inf = never
        self.count = np.zeros(0, np.int32)
        self.backlog = 0               # blocks that were due in the last `select`

    def __len__(self) -> int:
        return len(self.keys)

    @property
    def pending(self) -> int:
        return int(np.isfinite(self.dirty).sum())

    def touch(self, keys: np.ndarray, now: float) -> None:
        keys = np.sort(keys)
        at = np.searchsorted(self.keys, keys)
        known = np.zeros(len(keys), bool)
        inside = at < len(self.keys)
        known[inside] = self.keys[at[inside]] == keys[inside]
        self.dirty[at[known]] = np.minimum(self.dirty[at[known]], now)
        if known.all():
            return
        new, at = keys[~known], at[~known]
        self.keys = np.insert(self.keys, at, new)
        self.center = np.insert(self.center, at, ((pr.unpack_keys(new) + 0.5) * self.size).astype(np.float32), axis=0)
        self.dirty = np.insert(self.dirty, at, now)
        self.sent = np.insert(self.sent, at, -np.inf)
        self.count = np.insert(self.count, at, 0)

    def select(self, position: np.ndarray, now: float, limit: int) -> np.ndarray:
        """Indices of the blocks to extract next. Blocks that keep changing are repeated less and less often."""
        i = np.flatnonzero(self.dirty < np.inf)
        total = len(i)
        if total > self.WINDOW:
            # After a loop closure of a large map ranking everything would use up the time budget. The keys are sorted
            # by x first, so a window around the position still holds the nearest blocks of a slice of the map.
            here = np.searchsorted(self.keys[i], pr.pack_key(np.floor(position / self.size).astype(int)))
            i = i[max(0, min(here - self.WINDOW // 2, total - self.WINDOW)):][:self.WINDOW]
        d = np.linalg.norm(self.center[i] - position, axis=1)
        wait = now - self.sent[i] >= np.minimum(0.4 * 1.5 ** np.minimum(self.count[i], 8), 1.0 + d / 4)
        i, d = i[wait], d[wait]
        self.backlog = max(len(i), total - self.WINDOW)
        score = d - np.minimum(self.AGING * (now - self.dirty[i]), self.MAX_AGING) - self.FIRST * (self.count[i] == 0)
        if len(i) > limit:
            m = np.argpartition(score, limit)[:limit]
            i, score = i[m], score[m]
        return i[np.argsort(score)]

    def extracted(self, i: np.ndarray, now: float) -> None:
        self.dirty[i], self.sent[i] = np.inf, now
        self.count[i] += 1

    def retain(self, alive: np.ndarray) -> np.ndarray:
        """Drops all blocks that are not in `alive` and returns their keys."""
        gone = np.ones(len(self.keys), bool)
        gone[np.searchsorted(self.keys, np.sort(alive))] = False      # every living block is in the table
        keys, m = self.keys[gone], ~gone
        self.keys, self.center, self.dirty, self.sent, self.count = (a[m] for a in (self.keys, self.center, self.dirty, self.sent, self.count))
        return keys


class Trajectory:
    """Past positions, owned by keyframes like the voxels of the map, so a loop closure bends both in the same way.

    It is always sent as a whole, so its length is limited: when it is full every second point is dropped."""

    def __init__(self, spacing: float = 0.15, capacity: int = 3000):
        self.spacing, self.capacity = spacing, capacity
        self.owner = np.zeros(capacity, np.int64)
        self.odom = np.zeros((capacity, 3))
        self._map = np.zeros((capacity, 3), np.float32)
        self.n = 0
        self._T = np.eye(4)
        self._backend = None

    @property
    def xyz(self) -> np.ndarray:
        """Positions in the map frame (N, 3), a view."""
        return self._map[:self.n]

    def add(self, backend, p_odom: np.ndarray) -> bool:
        """Returns whether the trajectory has changed."""
        if backend is not self._backend:             # another map: the old keyframes are gone
            self._backend, self.n = backend, 0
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


class LiveView:
    def __init__(self, core, host: str = "127.0.0.1", port: int = 8765, budget_ms: float = 3.0, source: str = "", min_hits: int = 2,
                 robot: str = "g1"):
        self.core, self.host, self.port, self.budget = core, host, port, budget_ms * 1e-3
        self.source, self.min_hits = source, min_hits
        # Caller side.
        self.table = BlockTable(core.color.block_size)
        self.trajectory = Trajectory()
        self._version = 0
        self._color = core.color
        self._mode: tuple = ()
        self._bent = False             # the trajectory has changed since it was sent
        self._due: dict[str, float] = {}
        self._grid_version = -1
        self.errors = 0
        # Hand-over, guarded by _lock and bounded.
        self._lock = threading.Lock()
        self._work: list[tuple] = []              # ("delete", keys) and ("blocks", now, keys, extracts), in order
        self._batches = 0
        self._inbox: dict[Type, tuple] = {}
        self._scheduled = False
        # Network side, only touched by the event loop.
        self.store: dict[int, pr.Block] = {}
        self.hello = {"session": secrets.token_hex(4), "source": source, "robot": robot, "voxel": core.color.config.voxel,
                      "block": core.color.block_size, "lidar_timeout": core.safety.cfg.lidar_timeout}
        self.latest: dict[Type, bytes] = {}
        self.clients: set[Client] = set()
        self.sent_bytes: dict[str, int] = {}
        self.points = self.colored = self.skipped = 0
        self._rate = (time.perf_counter(), 0, 0.0)
        self._now = 0.0
        self.ended = False             # set by a replay after its last message
        self._position = np.zeros(3)
        self._loop: asyncio.AbstractEventLoop | None = None
        self._stop: asyncio.Event | None = None
        self._error: BaseException | None = None
        ready = threading.Event()
        self._thread = threading.Thread(target=self._run, args=(ready,), name="live-view", daemon=True)
        self._thread.start()
        ready.wait()
        if self._error is not None:
            raise RuntimeError(f"viewer could not listen on {host}:{port}") from self._error

    @property
    def url(self) -> str:
        host = "127.0.0.1" if self.host in ("0.0.0.0", "::") else self.host
        return f"http://{f'[{host}]' if ':' in host else host}:{self.port}/"

    def close(self) -> None:
        if self._thread.is_alive():
            self._loop.call_soon_threadsafe(self._stop.set)
            self._thread.join(5.0)

    # ---- caller side --------------------------------------------------------------------------
    def update(self, now: float) -> None:
        """Copies what has changed. Call it about every 100 ms from the thread that owns `core.color`."""
        start = time.perf_counter()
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

    def _is_due(self, name: str, now: float, period: float) -> bool:
        last = self._due.get(name, -np.inf)
        if last <= now < last + period - 1e-6:
            return False
        self._due[name] = now
        return True

    def _robot(self, now: float, deadline: float, out: dict) -> None:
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
            if len(extracts) >= MIN_BLOCKS and time.perf_counter() > deadline:
                break
        n = len(extracts)
        self._hand_over("blocks", now, keys[:n], extracts)
        table.extracted(order[:n], now)
        table.backlog -= n

    def _hand_over(self, what: str, *x) -> None:
        with self._lock:
            self._work.append((what, *x))
            self._batches += what == "blocks"

    def _scene(self, T_mo: np.ndarray, foot: float) -> tuple:
        core, nav = self.core, self.core.last_nav
        lm, grid = core.local, core.grid
        z_map = float(T_mo[2, 3] + foot)

        def on_ground(p, ground, origin, cell, default):
            i = np.floor((p - origin) / cell).astype(int)
            z = np.full(len(p), default, np.float32)
            ok = (i >= 0).all(1) & (i[:, 0] < ground.shape[1]) & (i[:, 1] < ground.shape[0])
            g = ground[i[ok, 1], i[ok, 0]]
            z[ok] = np.where(np.isfinite(g), g, default)
            return np.column_stack([p, z])

        def in_map(p):
            p = np.asarray(p, float).reshape(-1, np.shape(p)[-1] if len(p) else 2)[:, :2]
            return on_ground(p, grid.ground, grid.origin, grid.cell, z_map)

        empty = np.zeros((0, 3))
        goal = core.nav.goal
        path = local = suggested = empty
        if nav is not None and goal is not None and nav.global_path is not None and len(nav.global_path):
            path = in_map(nav.global_path)

        def from_odom(p):
            return empty if p is None or not len(p) else transform(T_mo, on_ground(np.asarray(p)[:, :2], lm.ground, np.asarray(lm.grid_origin), lm.config.cell, foot))
        if nav is not None and goal is not None:
            local, suggested = from_odom(nav.local_path), from_odom(None if nav.prior is None else nav.prior.path)
        frontiers = in_map([f.point for f in core.nav.frontiers]) if goal is not None and goal.position is None else empty
        target = in_map([goal.position]) if goal is not None and goal.position is not None else empty
        tracks = [[*(T_mo[:3, :3] @ [*t.position, t.z_min] + T_mo[:3, 3]), *(T_mo[:2, :2] @ t.velocity), t.radius, t.z_max - t.z_min, t.id]
                  for t in lm.tracks]
        return path, local, suggested, frontiers, target, np.array(tracks, np.float32).reshape(-1, 8)

    def _status(self, now: float) -> dict:
        core = self.core
        nav, safety = core.last_nav, core.last_safety
        s = {"mode": core.nav.mode.value, "safety": None if safety is None else safety.state.value, "reasons": list(safety.reasons) if safety is not None else [],
             "scans": core.scan_count, "keyframes": len(core.backend.keyframes), "voxels": len(core.color), "blocks": core.color.blocks,
             "backlog": self.table.backlog, "cleared": core.cleared_voxels, "errors": self.errors, "adapter": getattr(core, "adapter", None), "near": getattr(core, "near_field", None),
             "model": getattr(core, "model", None)}
        if self.ended:
            s["ended"] = True
        if core.nav.goal is not None and core.nav.goal.label:
            s["goal"] = core.nav.goal.label
        server = getattr(core, "map", None)
        if server is not None:
            s["localised"] = server.joined
            if closed := server.no_go.areas():
                s["no_go"] = [{"name": a.name, "points": [[*np.round(p, 2).tolist(), round(server.ground(), 2)] for p in a.points]} for a in closed]
            if server.waiting_areas:
                s["no_go_waiting"] = server.waiting_areas
            if server.search is not None:
                s["search"] = server.search.status()
        if nav is not None:
            finite = lambda v: round(float(v), 3) if np.isfinite(v) else None         # JSON has no NaN
            s.update(command=[finite(v) for v in nav.command], observation_age=finite(nav.observation_age), note=nav.note)
        return s

    # ---- network side -------------------------------------------------------------------------
    def _run(self, ready: threading.Event) -> None:
        async def main():
            from websockets.asyncio.server import serve

            self._loop, self._stop = asyncio.get_running_loop(), asyncio.Event()
            # Compression costs more CPU than it saves on quantized points; grids are compressed one by one.
            server = await serve(self._serve_client, self.host, self.port, process_request=self._http, compression=None, max_size=64,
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

        try:
            asyncio.run(main())
        except BaseException as e:
            self._error = e
            if ready.is_set():
                log.exception("live view server stopped")
        finally:
            ready.set()

    def _http(self, connection, request):
        """Serves the page and refuses WebSocket connections that a foreign web page has opened in the user's browser."""
        host = request.headers.get("Host", "")
        name = urlsplit("//" + host).hostname
        if self.host in LOOPBACK and name not in LOOPBACK:
            return connection.respond(403, "unexpected host name\n")
        path = request.path.split("?")[0]
        if path == "/ws":
            origin = request.headers.get("Origin")
            return connection.respond(403, "foreign origin\n") if origin and urlsplit(origin).netloc != host else None
        if path != "/":
            return connection.respond(404, "not found\n")
        r = connection.respond(200, PAGE.read_text("utf-8"))
        del r.headers["Content-Type"]
        r.headers["Content-Type"] = "text/html; charset=utf-8"
        r.headers["Content-Security-Policy"] = CSP
        r.headers["Cache-Control"] = "no-store"
        return r

    async def _serve_client(self, ws) -> None:
        from websockets.exceptions import ConnectionClosed

        keys = np.fromiter(self.store, np.uint64, len(self.store))
        d = np.linalg.norm((pr.unpack_keys(keys) + 0.5) * self.table.size - self._position, axis=1)
        c = Client(ws, keys[np.argsort(d)].tolist(), [Type.HELLO, *self.latest])
        c.wake.set()
        self.clients.add(c)
        sender = asyncio.create_task(self._send(c))
        try:
            async for m in ws:
                if isinstance(m, bytes) and len(m) == 4:
                    c.on_ack(struct.unpack("<I", m)[0])
        except ConnectionClosed:
            pass
        finally:
            self.clients.discard(c)
            sender.cancel()

    async def _send(self, c: Client) -> None:
        from websockets.exceptions import ConnectionClosed

        try:
            while True:
                await c.wake.wait()
                c.wake.clear()
                while c.kinds or c.changed or c.missing:
                    while c.in_flight >= c.window:
                        c.acked.clear()
                        await c.acked.wait()
                    # Composed only now, so that the client gets the newest version.
                    for kind, m in self._compose(c):
                        c.seq = c.seq % 0xFFFFFFFF + 1
                        pr.stamp(m, c.seq)
                        c.sent(len(m))
                        self.sent_bytes[kind.name] = self.sent_bytes.get(kind.name, 0) + len(m)
                        await c.ws.send(m)
        except ConnectionClosed:
            pass
        except Exception:
            self._report("live view client failed")
            await c.ws.close(1011)     # the page reconnects and starts from the beginning

    def _compose(self, c: Client) -> list[tuple[Type, bytearray]]:
        for kind in PRIORITY:
            if kind in c.kinds:
                c.kinds.discard(kind)
                if kind is Type.HELLO:          # the clock lets the page tell how old the messages are that it receives
                    return [(kind, pr.encode_json(kind, 0.0, {**self.hello, "clock": time.monotonic()}))]
                return [(kind, bytearray(self.latest[kind]))]
        keys, blocks, gone, size = [], [], [], 0
        c.turn += 1
        while size < CHUNK and (k := c.pop()) is not None:
            b = self.store.get(k)
            if b is None:
                gone.append(k)
                size += 12
            else:
                keys.append(k)
                blocks.append(b)
                size += b.nbytes
        t = self._now
        out = [(Type.DELETE, pr.encode_delete(t, gone))] if gone else []
        return out + ([(Type.BLOCKS, pr.encode_blocks(t, keys, blocks))] if keys else [])

    def _ingest(self) -> None:
        with self._lock:
            work, self._work, self._batches = self._work, [], 0
            inbox, self._inbox = self._inbox, {}
            self._scheduled = False
        changed: list[int] = []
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

    def _put(self, key: int, b: pr.Block | None) -> bool:
        """Stores or removes (None) a block. Returns whether clients have to be told."""
        old = self.store.pop(key, None) if b is None else self.store.get(key)
        if old is not None:
            self.points -= old.n
            self.colored -= old.colored
        if b is None:
            return old is not None
        self.store[key] = b
        self.points += b.n
        self.colored += b.colored
        return True

    def _accept(self, keys: np.ndarray, blocks: list[pr.Block]) -> list[int]:
        """Stores new versions and drops those that look the same: most blocks in view change by less than a few millimetres."""
        pairs = [(k, b, self.store.get(k)) for k, b in zip(keys.tolist(), blocks)]
        same = [(k, b, o) for k, b, o in pairs if o is not None and b.n and o.n == b.n and o.colored == b.colored]
        skip = set()
        if same:
            start = np.concatenate([[0], np.cumsum([b.n for _, b, _ in same])[:-1]])
            new, old = (np.frombuffer(b"".join([x[i].xyz for x in same]), np.int16).reshape(-1, 3).astype(np.int32) for i in (1, 2))
            move = np.maximum.reduceat(np.abs(new - old).max(1), start)
            new, old = (np.frombuffer(b"".join([x[i].rgba for x in same]), np.uint8).reshape(-1, 4)[:, :3].astype(np.int16) for i in (1, 2))
            tint = np.maximum.reduceat(np.abs(new - old).max(1), start)
            skip = {same[i][0] for i in np.flatnonzero((move <= 6) & (tint <= 8))}
            self.skipped += len(skip)
        return [k for k, b, _ in pairs if k not in skip and self._put(k, b if b.n else None)]

    def _encode(self, kind: Type, x: tuple) -> bytearray:
        if kind is Type.POSE:
            return pr.encode_pose(*x)
        if kind is Type.TRAJECTORY:
            return pr.encode_trajectory(*x)
        if kind is Type.SCENE:
            return pr.encode_scene(*x)
        if kind in (Type.LOCAL_GRID, Type.GLOBAL_GRID):
            return pr.encode_grid(kind, *x)
        t, s = x
        total, clock = sum(self.sent_bytes.values()), time.perf_counter()
        t0, b0, rate = self._rate
        if clock - t0 > 0.5:
            rate = (total - b0) / (clock - t0)
            self._rate = (clock, total, rate)
        s.update(points=self.points, colored=self.colored, clients=len(self.clients), sent_mb=round(total / 1e6, 2), sent_rate=round(rate),
                 latency=self._latency())
        return pr.encode_json(kind, t, s)

    def _latency(self) -> dict:
        """Percentiles per stage. LatencyRecorder.summary holds the lock of the control threads while it sorts, so the
        buffers are copied one by one and evaluated outside of the lock."""
        rec, out = self.core.lat, {}
        for name in list(rec._data):
            with rec._lock:
                buf, n, peak = rec._data[name]
                v = buf[max(0, n - 2000):n].copy() if n <= len(buf) else buf[np.arange(n - 2000, n) % len(buf)]
            p = np.percentile(v, [50, 95])
            out[name] = [round(float(p[0]), 2), round(float(p[1]), 2), round(float(peak), 2), n]
        return out

    def stats(self) -> dict:
        """Counters for benchmarks: bytes per message type, block versions that were not worth sending."""
        return {"sent_bytes": dict(self.sent_bytes), "blocks": len(self.store), "points": self.points, "colored": self.colored,
                "skipped": self.skipped, "pending": self.table.pending, "clients": len(self.clients),
                "store_mb": round(sum(b.nbytes for b in list(self.store.values())) / 1e6, 2)}
