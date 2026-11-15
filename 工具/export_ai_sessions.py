#!/usr/bin/env python3
"""把 DSH（DeepSeek Harness）的会话记录导出成可读的 Markdown。

用途：把"AI 调试过程"从 ~/.dsh/sessions 里的 zstd 二进制，变成能进 Git、
能 diff、换台机器也能看的文本记录。

用法：
    python 工具/export_ai_sessions.py                  # 导出当前工程的全部会话
    python 工具/export_ai_sessions.py --out docs/调试记录/原始
    python 工具/export_ai_sessions.py --reasoning      # 连思考过程一起导出
    python 工具/export_ai_sessions.py --tool-output    # 连工具输出一起导出
    python 工具/export_ai_sessions.py --list           # 只列出，不写文件

依赖：Python 3.14+（标准库 compression.zstd）。低版本可 pip install zstandard。
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import re
import sys
import unicodedata
from datetime import datetime, timezone, timedelta

TZ = timezone(timedelta(hours=8))  # 输出统一用北京时间


# ---------------------------------------------------------------- zstd 读取

def _read_zstd(path: pathlib.Path) -> bytes:
    try:
        from compression import zstd  # Python 3.14+
        with zstd.ZstdFile(path, "rb") as f:  # ZstdFile 支持多帧拼接
            return f.read()
    except ImportError:
        pass
    try:
        import zstandard  # type: ignore
        d = zstandard.ZstdDecompressor()
        with open(path, "rb") as f:
            return d.stream_reader(f).read()
    except ImportError:
        sys.exit("需要 Python 3.14+ 或 `pip install zstandard` 才能解压 .zstd")


# ---------------------------------------------------------------- 会话扫描

def load_session(path: pathlib.Path) -> tuple[dict, list[dict]] | None:
    """返回 (头部元信息, 事件列表)。"""
    raw = _read_zstd(path)
    head, events = None, []
    for line in raw.split(b"\n"):
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        if obj.get("type") == "session" and head is None:
            head = obj
        else:
            events.append(obj)
    if head is None:
        return None
    return head, events


def _norm(p: str) -> str:
    return os.path.normcase(os.path.normpath(p)).replace("\\", "/").rstrip("/")


def find_sessions(dsh_home: pathlib.Path, cwd: str) -> list[dict]:
    root = dsh_home / "sessions"
    if not root.is_dir():
        sys.exit(f"找不到会话目录：{root}")
    want = _norm(cwd)
    found = []
    for f in root.glob("*/session-*/session.v*.jsonl.zstd"):
        try:
            got = load_session(f)
        except Exception as e:  # 损坏的会话不该毁掉整次导出
            print(f"  跳过 {f.parent.name}: {e}", file=sys.stderr)
            continue
        if not got:
            continue
        head, events = got
        if _norm(head.get("cwd", "")) != want:
            continue
        found.append({"file": f, "head": head, "events": events})
    found.sort(key=lambda s: s["head"].get("createdAt", 0))
    return found


# ---------------------------------------------------------------- 渲染

# 会话里注入的系统提示，属于"环境噪音"，不属于调试记录
_NOISE = re.compile(
    r"<system-reminder>.*?</system-reminder>"
    r"|<available_skills>.*?</available_skills>"
    r"|<skill_content>.*?</skill_content>",
    re.S,
)


def _clean(text: str) -> str:
    return _NOISE.sub("", text).strip()


def _texts(content, *, clean: bool = False) -> list[str]:
    if isinstance(content, str):
        items = [content]
    else:
        items = [i.get("text", "") for i in (content or [])
                 if isinstance(i, dict) and i.get("type") == "text"]
    out = []
    for t in items:
        t = _clean(t) if clean else t.strip()
        if t:
            out.append(t)
    return out


def _reasonings(content) -> list[str]:
    out = []
    for item in content or []:
        if isinstance(item, dict) and item.get("type") == "reasoning":
            t = item.get("text", "").strip()
            if t:
                out.append(t)
    return out


def _ts(ms) -> str:
    if not ms:
        return ""
    return datetime.fromtimestamp(ms / 1000, TZ).strftime("%Y-%m-%d %H:%M")


def _arg_summary(name: str, args_raw: str) -> str:
    """从工具参数里抽一行最有信息量的摘要。"""
    keys = ("description", "command", "file_path", "path", "pattern", "query",
            "skill", "url", "agent", "objective", "content")
    try:
        args = json.loads(args_raw) if isinstance(args_raw, str) else (args_raw or {})
    except json.JSONDecodeError:
        args = {}
    if not isinstance(args, dict):
        args = {}
    for k in keys:
        v = args.get(k)
        if isinstance(v, str) and v.strip():
            v = " ".join(v.split())
            return v[:150] + ("…" if len(v) > 150 else "")
    return ""


def render(sess: dict, *, with_reasoning: bool, with_tool_output: bool) -> str:
    head, events = sess["head"], sess["events"]
    title = next((e["data"].get("title") for e in events
                  if e.get("type") == "session/title"), "") or "(无标题)"
    lines = [
        f"# {title}",
        "",
        f"- 会话 ID：`{head.get('id', '')}`",
        f"- 开始时间：{_ts(head.get('createdAt'))}",
        f"- 工程目录：`{head.get('cwd', '')}`",
        f"- 轮数：{max((e['data'].get('turn', 0) for e in events if e.get('type') == 'turn/start'), default=0)}",
        "",
        "---",
        "",
    ]
    turn = 0
    for ev in events:
        t, data = ev.get("type"), ev.get("data") or {}

        if t == "turn/start":
            turn = data.get("turn", turn + 1)
            lines += [f"## 第 {turn} 轮", ""]

        elif t == "user/message":
            if (data.get("source") or {}).get("kind") not in (None, "user"):
                continue
            body = "\n\n".join(_texts(data.get("content"), clean=True))
            if body:
                if lines and lines[-1] != "":
                    lines.append("")
                quoted = "\n".join("> " + ln if ln.strip() else ">" for ln in body.splitlines())
                lines += [f"**我** · {_ts(ev.get('time'))}", "", quoted, ""]

        elif t == "assistant/message":
            msg = data.get("message") or {}
            content = msg.get("content")
            if with_reasoning:
                for r in _reasonings(content):
                    if lines and lines[-1] != "":
                        lines.append("")
                    lines += ["<details><summary>思考过程</summary>", "", r, "", "</details>", ""]
            for txt in _texts(content):
                if lines and lines[-1] != "":
                    lines.append("")
                lines += [f"**AI** · {_ts(ev.get('time'))}", "", txt, ""]

        elif t == "tool/call":
            name = data.get("name", "?")
            summary = _arg_summary(name, data.get("arguments", ""))
            lines.append(f"- `{name}` {summary}")
            if not summary:
                lines.append("")

        elif t == "tool/result" and with_tool_output:
            body = "\n".join(_texts((data.get("message") or {}).get("content")))
            if body:
                lines += ["", "<details><summary>工具输出</summary>", "", "```",
                          body[:4000], "```", "", "</details>", ""]

        elif t == "turn/end":
            lines += ["", f"*{_ts(ev.get('time'))} 结束*", ""]

    # 收拾连续空行
    text = "\n".join(lines)
    return re.sub(r"\n{3,}", "\n\n", text).strip() + "\n"


def slug(s: str, limit: int = 40) -> str:
    s = unicodedata.normalize("NFKC", s)
    s = re.sub(r"[\\/:*?\"<>|\r\n\t]", "", s)
    s = re.sub(r"\s+", "-", s.strip())
    return (s[:limit] or "会话").strip("-")


# ---------------------------------------------------------------- 主流程

def main() -> int:
    ap = argparse.ArgumentParser(description="导出 DSH 会话记录为 Markdown")
    ap.add_argument("--cwd", default=os.getcwd(), help="要导出的工程目录（默认当前目录）")
    ap.add_argument("--dsh-home", default=os.environ.get("DSH_HOME", str(pathlib.Path.home() / ".dsh")))
    ap.add_argument("--out", default="docs/调试记录/原始", help="输出目录（相对工程根）")
    ap.add_argument("--reasoning", action="store_true", help="包含 AI 思考过程")
    ap.add_argument("--tool-output", action="store_true", help="包含工具输出")
    ap.add_argument("--list", action="store_true", help="只列出会话")
    args = ap.parse_args()

    cwd = pathlib.Path(args.cwd).resolve()
    dsh_home = pathlib.Path(args.dsh_home).expanduser()
    sessions = find_sessions(dsh_home, str(cwd))

    if not sessions:
        print(f"没有找到 {cwd} 的会话记录（DSH_HOME={dsh_home}）")
        return 1

    print(f"工程：{cwd}")
    print(f"找到 {len(sessions)} 个会话：")
    for s in sessions:
        title = next((e["data"].get("title") for e in s["events"]
                      if e.get("type") == "session/title"), "(无标题)")
        print(f"  {_ts(s['head'].get('createdAt'))}  {title[:50]}  [{s['file'].parent.name[:20]}]")
    if args.list:
        return 0

    out_dir = (cwd / args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    total = 0
    for s in sessions:
        title = next((e["data"].get("title") for e in s["events"]
                      if e.get("type") == "session/title"), "会话")
        md = render(s, with_reasoning=args.reasoning, with_tool_output=args.tool_output)
        day = datetime.fromtimestamp(s["head"].get("createdAt", 0) / 1000, TZ).strftime("%Y-%m-%d")
        sid = (s["head"].get("id", "") or "").replace("session-", "")[:8]
        name = f"{day}-{slug(title)}-{sid}.md"
        (out_dir / name).write_text(md, encoding="utf-8", newline="\n")
        total += len(md.encode("utf-8"))
        print(f"  写出 {name}  ({len(md) / 1024:.0f} KB)")

    print(f"\n共 {total / 1024:.0f} KB → {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
