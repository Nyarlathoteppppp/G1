# 本机工作台协议

GET `/api/site` 返回以下对象。帧号从 1 开始。图片按实际原图宽高使用像素坐标，左上角像素中心为 (0,0)。米制俯视图左上 (xmin,ymax)，右下 (xmax,ymin)，图上无边距。地图用 GET `/map.png`，照片 GET `/frame/181.jpg`。

```json
{"site":"clip01","title":"示例展厅","map_id":"g1-mobile-01","width":512,"height":288,"bounds":[-20,-10,14,8],"frames":[{"frame":181,"region":"茶水区","eligible":true,"support":0.8,"camera":[3,2,1]}],"initial_frame":181}
```

GET `/api/objects` 返回 `{"objects":[…]}`，每项是可编辑对象，结构如下。新建时 id 为空字符串，后端生成。正式档案仅写入本地，复核也不产生导航目标。候选不能参与拟合。以下为虚拟示例。

```json
{"id":"poi1","name":"饮水机","region":"茶水区","aliases":["饮水器"],"feature":"按键","status":"draft","views":[{"frame":181,"uv":[221,115],"source":"manual","state":"accepted"},{"frame":183,"uv":[230,113],"source":"projection","state":"pending","gap_cm":2.32,"baseline_m":0.17,"region":"茶水区"}],"fit":{"xyz":[1.2,1.5,1.1],"lidar_row":135,"scans":7,"used":2,"median_px":1.2,"gap_cm":3.7,"baseline_m":0.17,"warnings":["视角集中"],"residuals":[{"frame":181,"px":2.3,"gap_cm":2.4}]},"navigation_goal":null}
```

- 所有 POST 使用 JSON 并设置 Content-Type 为 application/json，非 2xx 错误均为 `{"error":"中文原因"}`。视角仅接受原图范围内坐标。state 有 pending、accepted、rejected。source 有 manual、projection、corrected、imported。修改建议点设置 corrected 和 accepted。每个物体每帧最多一个点。
- POST `/api/suggest` 发 `{"views":[…]}`，可选 `"frames":[2,5]` 限定搜索帧。根据已接受点生成新建议，返回 `{"suggestions":[…],"fit":{…}}`。只返回输入列表中没有的帧，不改变原列表。建议点均为 pending。遇到没有候选也能手工换帧补点。首个人工点直接 accepted。
- POST `/api/fit` 发 `{"views":[…]}`，返回 `{"fit":{…}}`。只拟合已接受的手选点和人工修正点，缺少时 fit 为 null。直接接受投影点和模型建议只保留辅助记录。不能接受 eligible 为 false 的帧。
- POST `/api/save` 发完整对象，status 有 draft、reviewed、archived。服务端重新计算 fit，忽略客户端提交的坐标和 fit。reviewed 至少两帧不同、至少两处人工选点或修正（来源 manual 或 corrected，不靠接受同一投影自证），无 pending，名称非空。draft 可有 pending 和仅一个点。返回 `{"object":{…}}`，同 ID 更新。archived 退出后续检索，代替删除。
- GET `/api/catalog.json` 返回最新完整档案，浏览器可直接下载。GET `/api/lookup?q=饮水机` 按名称、别名或区域和名称匹配已复核项，返回 `{"matches":[…],"navigation_goal":null}`。
- 主界面路径 `/`，GET `/style.css`、`/app.js`。联调用户手动确认新物体，测试请只在测试后端操作。

当视频里的物体后来被搬走，原位置可能找不到雷达表面。草稿与归档可保留照片标记，`fit` 和 `surface_xyz_m` 为空，`fit_error` 记录原因。此时不能标成已复核。

用 `workbench.py <site.json> import-proposals <候选.json>` 导入外部选点。文件包含 site、map_id、image_wh 和 candidates 数组。每项包含 id、name、region、feature、aliases 和 views。每个视角只读 frame 和 uv，空点跳过，统一记为 imported 和 pending。导入后刷新工作台。导出完整档案会含草稿，交给只读查询端请用 `sitefusion/poi.py export`。
