# 可选的 DeepSeek 地标预标注

一次指定一件物体及一个可重复辨认的细节，例如微波炉正面右侧上方的旋钮中心。模型只返回每张照片里的二维候选点，现场人员在工作台逐张核对。

**默认只在本机预览。** 预览不读取 API 密钥，不发送图片，不写入地标目录。工作台可以完全离线使用。

## 先核对选图与裁剪

在仓库的 `fusion/` 目录运行，先按[现场手册](现场手册.md)完成依赖准备与单段配准。下面的操作示例应换成自己的场地配置、帧号和裁剪范围。

```sh
bash run.sh deepseek_labels.py field/fit/site.json \
  --frames 181 182 185 --crop 20 86 220 154 \
  --id microwave-01 --name 微波炉 \
  --feature 正面右侧上方的圆形旋钮中心 \
  --region 茶水区 --alias 微波加热炉 \
  --out field/labels-preview
```

- 本地预览只需 Python 3.11 或更高版本和 Pillow。场地配置使用工作台的 `site`、`map_id`、`frames`，照片目录相对于配置文件，帧号从 1 开始，文件名形如 `0181.jpg`。预览不加载雷达或深度文件。
- `--crop` 按原图整像素依次填左、上、右、下。右、下边界不含。示例得到 200×68 的局部图。省略时使用所选整帧。此范围应用于每张所选照片。调整参数后重新核对所有图片。
- `--id` 用于区分同名物体，省略时使用名称。`--alias` 可重复填写。区域、别名和编号只在本地使用。
- 打开输出目录中的 `crop_*.jpg` 和 `request_summary.json` 查看选片、裁剪范围和提示词。图像模糊或无法确认同一细节时可排除该帧。每次任务建议用新输出目录，避免把此前留下的候选文件当成本次结果。

## 只有明确允许外发时才启用

确认可以把选定画面与物体描述发送给 DeepSeek 后，在本机配置 `DEEPSEEK_API_KEY` 环境变量，用相同参数重新运行并显式追加 `--send-to-deepseek`。脚本在发送时从指定的源照片重新裁剪，预览后应保持源照片和参数不变。发送内容包括所选裁剪 JPEG、图号、物体名称、选点细节与固定提示词。调用可能计费。

[deepseek_points.py](../deepseek_points.py) 使用 Python 标准库提交请求，默认模型为 `deepseek-flash`，请求地址为 `https://api.deepseek.com/chat/completions`。使用前核对[官方视觉接口文档](https://api-docs.deepseek.com/zh-cn/guides/vision/)和账号权限。`uv` 的 `--offline` 只限制依赖获取，图片是否外发由脚本参数控制。

## 在独立目录复核

只有发送成功且返回格式可解析时才写入 `proposals.json`。模型坐标以所见裁剪图左上像素中心为 (0, 0)，右下为 (1000, 1000)，脚本按有效宽高和裁剪偏移换回原图像素。缺失或为 null 的点跳过，全部为空时输出空候选列表。无效坐标会报错。不会采纳模型给出的名称、状态、坐标系或三维目标。

下例将候选导入独立测试档案。两次命令应使用同一配置和同一 `--out`。

```sh
bash run.sh workbench.py field/fit/site.json --out field/labels-review \
  import-proposals field/labels-preview/proposals.json
bash run.sh workbench.py field/fit/site.json --out field/labels-review serve --open
```

导入后状态为 `draft`，每个模型点为 `imported / pending`。直接接受模型点仅保留辅助记录。要参与拟合，应在至少两帧上手工选点或修正同一细节，再处理完其余建议并复核。导入不生成导航目标，也不发送运动指令。

## 离线测试

```sh
bash run.sh -m unittest discover -s tests -p 'test_deepseek_labels.py' -v
```

测试使用合成照片和模拟响应，验证裁剪、像素还原、空候选、错误输入和导入后的人工复核约束。办公室样例只验证了本地预览，未实测官方在线识别的准确率、延迟或费用。
