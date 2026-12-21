import pathlib

import pycolmap as p

db = "office.db"
if not pathlib.Path(db).exists():
    p.extract_features(
        db,
        "frames",
        camera_mode=p.CameraMode.SINGLE,
        reader_options=p.ImageReaderOptions(camera_model="SIMPLE_RADIAL"),
        device=p.Device.cpu,
    )
p.match_sequential(db, device=p.Device.cpu)
pathlib.Path("sparse").mkdir(exist_ok=True)
models = p.incremental_mapping(db, "frames", "sparse")
for i, m in models.items():
    print(i, m.summary(), sorted(x.name for x in m.images.values()))
    m.export_PLY(f"model{i}.ply")
    m.write_text(f"sparse/{i}")
