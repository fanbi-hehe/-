# -*- coding: utf-8 -*-
"""patch_precross_fix.py -- 按实测数据修正 PRE_CROSS 判据.

扫描结果(10:47 / 10:51 两次跑, 11+6 个白区):
    la_src == BOTH_MEASURED : 只亮 1/11、0/6  -> 这条件等于把功能关死
    la_src != INVALID       : 亮 8/11、4/6, 提前 0.30~0.44 s
    open_rows 阈值 8/10/12/16/20 之间差异不大, 取 12 兼顾提前量与误触发
根因: 进十字前车还在弯里, 外侧边线出画 -> la_src 恒为 2(单边估计), 不是 1.
另加两条收窄条件:
    0 == present                   (近端还没进白区, 这才是"远处看到")
    track_open_near < 近端门槛     (同上, 更直接)
"""
import io

H = r'code\element.h'
C = r'code\element.c'


def rd(p):
    return io.open(p, 'r', encoding='gbk', newline='').read().replace('\r\n', '\n')


def wr(p, s):
    io.open(p, 'w', encoding='gbk', newline='').write(s.replace('\n', '\r\n'))


def main():
    h = rd(H)
    old = '/* 远处白带张开行数达此值 -> 认为十字在前面 */'
    h = h.replace('#define ELEMENT_PRECROSS_OPEN_ROWS      (18U)   ' + old,
                  '#define ELEMENT_PRECROSS_OPEN_ROWS      (12U)   ' + old +
                  '\n                                        /* 18 -> 12: 扫 17 个白区, 18 只亮 1 个, 12 亮 12 个 */')
    if '(12U)' not in h:
        raise SystemExit('宏没改到, 先看 element.h')
    wr(H, h)
    print('element.h: OPEN_ROWS 18 -> 12')

    c = rd(C)
    old_want = '''    want = (uint8)((track_open_rows >= (uint8)ELEMENT_PRECROSS_OPEN_ROWS) &&
                   (TRACK_MID_BOTH_MEASURED == track_debug_la_src));'''
    new_want = '''    /* [V5.41] 判据按实测修正:
     *   la_src 不能用 BOTH_MEASURED —— 进十字前车还在弯里, 外侧边线出画, la_src 恒为 2,
     *     用 "==1" 实测只亮 1/11 个白区(等于关死); 改成 "!= INVALID" 后亮 12/17, 提前 0.30~0.44 s.
     *   open_rows 阈值 12: 扫 8/10/12/16/20, 提前量 0.44/0.40/0.36/0.28/0.16 s, 取中间.
     *   再加 "近端还没进白区" 两条, 避免普通弯里乱亮. */
    want = (uint8)((track_open_rows >= (uint8)ELEMENT_PRECROSS_OPEN_ROWS) &&
                   (TRACK_MID_INVALID != track_debug_la_src) &&
                   (0 == present) &&
                   (track_open_near < (uint8)ELEMENT_OPEN_NEAR_ROWS));'''
    if new_want in c:
        print('element.c: 判据已改, 跳过')
    else:
        if old_want not in c:
            raise SystemExit('element.c 找不到 want 判据')
        c = c.replace(old_want, new_want, 1)
        wr(C, c)
        print('element.c: 判据已修正')
    print('done')


if __name__ == '__main__':
    main()
