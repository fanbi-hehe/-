import io
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")
t = io.open("code/track.c", encoding="gbk", newline="").read()
pat = re.compile(r"^(?:static\s+)?(?:void|int8|int16|int32|uint8|uint16|uint32|float|int|char)\s+(\w+)\s*\(", re.M)
for m in pat.finditer(t):
    ln = t[: m.start()].count("\n") + 1
    print("%5d  %s" % (ln, m.group(1)))
