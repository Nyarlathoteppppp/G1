```bash
bash realtime/run.sh bench calibration_grandtour basin <mission> --cache <dir> --out basin.jsonl
bash realtime/run.sh bench lingbot_local prepare <mission> --out scene.npz
bash realtime/run.sh bench lingbot_local latency <mission> --scene scene.npz
bash realtime/run.sh bench lingbot_local latency <mission> --scene scene.npz --backend torch:bf16 --threads 2 --save ref.npz
bash realtime/run.sh bench lingbot_local latency <mission> --scene scene.npz --backend onnx:fp32 --onnx DIR --threads 2 --reference ref.npz
```
