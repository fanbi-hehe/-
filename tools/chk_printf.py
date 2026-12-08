# -*- coding: utf-8 -*-
"""chk_printf.py -- 离线检查 printf 格式串与参数个数是否一致
(语法检查覆盖不到 cpu0_main.c —— 它 include 了 Infineon 头文件, 所以单独做这一项)
"""
import io
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")


def split_top(s):
    out, depth, cur = [], 0, ""
    for ch in s:
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
        if ch == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += ch
    if cur.strip():
        out.append(cur)
    return out


def check(path):
    t = io.open(path, encoding="gbk", newline="").read()
    bad = 0
    for m in re.finditer(r"\bprintf\s*\(", t):
        i = m.end()
        depth = 1
        j = i
        while j < len(t) and depth:
            if t[j] == "(":
                depth += 1
            elif t[j] == ")":
                depth -= 1
            elif t[j] == '"':
                j += 1
                while j < len(t) and t[j] != '"':
                    if t[j] == "\\":
                        j += 1
                    j += 1
            j += 1
        call = t[i:j - 1]
        # 格式串(可能被拆成多段字面量, 拼起来)
        lits = re.findall(r'"((?:[^"\\]|\\.)*)"', call)
        fmt = "".join(lits)
        nspec = len([1 for k in range(len(fmt)) if fmt[k] == "%" and fmt[k + 1:k + 2] != "%"])
        nostr = re.sub(chr(34)+r"(?:[^"+chr(34)+r"\\]|\\.)*"+chr(34), chr(34)+chr(34), call)
        args = split_top(nostr)
        nargs = len(args) - 1
        line = t[:m.start()].count("\n") + 1
        if nspec != nargs:
            print("%s:%d  spec=%d args=%d  %s" % (path, line, nspec, nargs, call.strip()[:90].replace("\n", " ")))
            bad += 1
    print("%s: %d printf, %d mismatched" % (path, len(re.findall(r"\bprintf\s*\(", t)), bad))


for p in ("user/cpu0_main.c", "code/control.c", "code/track_view.c", "code/link_wifi.c"):
    try:
        check(p)
    except Exception as e:
        print("%s: %s" % (p, e))
