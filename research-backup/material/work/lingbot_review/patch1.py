import re
P="/home/user/G1/realtime/vision/lingbot_local.py"; s=open(P).read()
def sub(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a); s=s.replace(a,b)
sub('''    w, h = size
    K = np.asarray(cam.K, float)
    corners''','''    w, h = size
    image, cam = _reduced(image, cam, K_view)
    K = np.asarray(cam.K, float)
    corners''')
sub('''def virtual_view(image''','''def _reduced(image: np.ndarray, cam: CameraModel, K_view: np.ndarray) -> tuple[np.ndarray, CameraModel]:
    """Averages pixels when the camera has at least twice the resolution of the view; plain interpolation would alias."""
    n = int(cam.K[0][0] / K_view[0, 0])
    if n < 2:
        return image, cam
    w, h = cam.width // n, cam.height // n
    small = cv2.resize(image[:h * n, :w * n], (w, h), interpolation=cv2.INTER_AREA)
    K = np.array(cam.K, float)
    K[:2, :2] /= n
    K[:2, 2] = (K[:2, 2] + 0.5) / n - 0.5
    return small, replace(cam, width=w, height=h, K=K)


def virtual_view(image''')
sub("from dataclasses import dataclass, field\n","from dataclasses import dataclass, field, replace\n")
sub('''        if goal_id != self.goal_id or self.history.stale''','''        if not (math.isfinite(t) and np.isfinite(T_ob).all() and np.isfinite(T_oc).all()):
            raise ValueError("observation time and pose have to be finite")
        if goal_id != self.goal_id or self.history.stale''')
sub('''        t3 = clock()

        e =''','''        t3 = clock()
        if not (np.isfinite(xyz).all() and np.isfinite(logits).all() and np.isfinite(arrival).all()):
            self.reset()    # an FP16 overflow in one cached feature would spoil every later prediction
            raise ValueError("the network returned non-finite values")

        e =''')
# OpenVINO backend moves next to the others, so that the worker can use it
B="/home/user/G1/realtime/benchmarks/lingbot_local.py"; b=open(B).read()
i=b.index("class OpenVinoBackend"); j=b.index("class LazyBackend"); ov=b[i:j]; b=b[:i]+b[j:]
b=b.replace("return OpenVinoBackend(","return L.OpenVinoBackend(").replace('"""Points seen within 6 s before and 4 s after t,','"""Points seen within 4 s before and 6 s after t,')
b=b.replace("np.abs(self.stamp - t - 1) < 5)]","np.abs(self.stamp - t - 1) < 5)]")
open(B,"w").write(b)
ov=ov.replace("L.","")
ov=ov.replace("class OpenVinoBackend(OnnxBackend)","class OpenVinoBackend")
sub("# ---- planner ----",ov+"# ---- planner ----")
sub('''    def head(self, route: np.ndarray, features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        n, total = len(metadata), MAX_IMAGES * len(features[0])
        x, m, pad = np.zeros((1, total, VISION_WIDTH), features[0].dtype), np.zeros((1, total, 6), np.float32), np.ones((1, total), bool)
        x[0, :n], m[0, :n], pad[0, :n] = np.concatenate(features), metadata, False
''','''    def head(self, route: np.ndarray, features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        x, m, pad = _slots(features, metadata)
''')
sub('self._as(s, 1, x.astype(np.float32))','self._as(s, 1, x)')
sub('''        n, total = len(metadata), MAX_IMAGES * len(features[0])
        x, m, pad = np.zeros((1, total, VISION_WIDTH), np.float32), np.zeros((1, total, 6), np.float32), np.ones((1, total), bool)
        x[0, :n], m[0, :n], pad[0, :n] = np.concatenate(features), metadata, False
''','''        x, m, pad = _slots(features, metadata)
''')
sub('''class OnnxBackend:''','''def _slots(features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Visual tokens, metadata and padding mask for the fixed number of image slots of the exported head."""
    n, total = len(metadata), MAX_IMAGES * len(features[0])
    x, m, pad = np.zeros((1, total, VISION_WIDTH), np.float32), np.zeros((1, total, 6), np.float32), np.ones((1, total), bool)
    x[0, :n], m[0, :n], pad[0, :n] = np.concatenate(features), metadata, False
    return x, m, pad


class OnnxBackend:''')
sub('''        kind = backend.pop("kind", "onnx")
        make_backend = {"onnx": OnnxBackend, "torch": TorchBackend}[kind]
        self.planner = LingBotLocalPlanner(make_backend(**backend), cam,''','''        options = {k: v for k, v in backend.items() if k != "kind"}
        make_backend = {"onnx": OnnxBackend, "openvino": OpenVinoBackend, "torch": TorchBackend}[backend.get("kind", "onnx")]
        self.planner = LingBotLocalPlanner(make_backend(**options), cam,''')
open(P,"w").write(s)
W="/home/user/G1/realtime/vision/worker.py"; s=open(W).read()
sub('''        slots = [SharedLatest(base + s, n, True) for s, n in (("_in", c.input_bytes), ("_out", c.output_bytes), ("_status", 16))]
        spec =''','''        slots = []
        spec =''')
sub('''        try:
            self._proc = subprocess.Popen([c''','''        self._proc = None
        try:
            for s, n in (("_in", c.input_bytes), ("_out", c.output_bytes), ("_status", 16)):
                slots.append(SharedLatest(base + s, n, True))
            self._proc = subprocess.Popen([c''')
sub('''        except OSError as e:
            for s in slots:
                s.close()
            self._proc = None
            self.last_error = str(e)
            return''','''        except (OSError, ValueError) as e:      # no such interpreter, or /dev/shm is full: the watchdog has to survive and retry
            for s in slots:
                s.close()
            self.last_error = str(e)
            return''')
sub('''            return "could not be started"''','''            return f"could not be started ({self.last_error})"''')
sub('''        if s is None:
            if now''','''        if s is None:
            if self.state == "ready":
                return None                     # the reader was overtaken by the writer, look again
            if now''')
open(W,"w").write(s)
M="/home/user/G1/realtime/semantic_memory/memory.py"; s=open(M).read()
sub("                self._last[k] = t       # the voxel","                self._last[k] = max(self._last[k], t)       # the voxel")
sub('''            self._count[k] += 1
            self._last[k] = t
''','''            self._count[k] += 1
            self._last[k] = max(self._last[k], t)           # features may arrive out of order
''')
open(M,"w").write(s)
