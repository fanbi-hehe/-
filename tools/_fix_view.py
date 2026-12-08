import io

p = "code/track_view.c"
t = io.open(p, encoding="gbk", newline="").read()
old = '    sprintf(line, "TRD%4d LA%3u A%u L%u ", (int)track_trend,\r\n' \
      '            (unsigned)track_lookahead_row, (unsigned)control_get_auto_lookahead(),\r\n' \
      '            (unsigned)control_get_limit_reason());'
new = '    sprintf(line, "TRD%4d LA%3u F%u L%u ", (int)track_trend,\r\n' \
      '            (unsigned)track_lookahead_row, (unsigned)track_fit_ok,\r\n' \
      '            (unsigned)control_get_limit_reason());'
assert t.count(old) == 1, t.count(old)
io.open(p, "w", encoding="gbk", newline="").write(t.replace(old, new))
print("ok track_view")
