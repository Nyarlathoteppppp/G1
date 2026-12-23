"""DeepSeek 官方图像选点。只接收外部指定的照片局部、图号和文字说明。"""

import base64
import json
import os
import urllib.error
import urllib.request

URL = "https://api.deepseek.com/chat/completions"
MODEL = "deepseek-flash"


def payload(crops, prompt):
    content = [{"type": "text", "text": prompt}]
    for frame, data in crops.items():
        content.append({"type": "text", "text": f"图号 {frame}"})
        url = "data:image/jpeg;base64," + base64.b64encode(data).decode()
        content.append({"type": "image_url", "image_url": {"url": url}})
    return {
        "model": MODEL,
        "messages": [{"role": "user", "content": content}],
        "thinking": {"type": "disabled"},
        "response_format": {"type": "json_object"},
        "max_tokens": 1800,
        "temperature": 0,
        "stream": False,
    }


def request(body):
    key = os.environ.get("DEEPSEEK_API_KEY")
    if not key:
        raise ValueError("未设置 DEEPSEEK_API_KEY，未发送网络请求。")
    req = urllib.request.Request(
        URL,
        data=json.dumps(body).encode(),
        headers={"Content-Type": "application/json", "Authorization": "Bearer " + key},
    )
    try:
        with urllib.request.urlopen(req, timeout=120) as resp:
            received = json.load(resp)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f"DeepSeek 官方请求返回 HTTP {exc.code}") from None
    choice = received["choices"][0]
    text = choice["message"]["content"]
    if not text or not text.strip():
        raise ValueError(f"DeepSeek 未返回可解析选点，结束原因 {choice.get('finish_reason')}")
    return {
        "model": received["model"],
        "usage": received.get("usage"),
        "finish_reason": choice.get("finish_reason"),
        "reply": json.loads(text),
    }
