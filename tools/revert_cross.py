# -*- coding: utf-8 -*-
"""revert_cross.py -- 把 [V5.41]/[V5.42] 的十字改动(元素层那两个功能)整段撤回.

撤回范围(只碰这条线的痕迹):
  element.h : ELEMENT_STATE_PRECROSS、PRE_CROSS 宏块、CROSS_HOLD/EXIT 宏块
  element.c : #include control.h、PRE_CROSS 全部函数/静态量/调用/发布、
              十字专用出口判据、锁存转向
  control.c : bias 闸门(十字放行) -> 恢复成原来的 #if CTRL_ELEMENT_BIAS_EN
  cpu0_main.c: 删掉 precross= 那条诊断
保留不动: track.c / track.h 的空档补线、precross 之前的其它改动.
"""
import io

H = r'code\element.h'
C = r'code\element.c'
T = r'code\control.c'
M = r'user\cpu0_main.c'


def rd(p):
    return io.open(p, 'r', encoding='gbk', newline='').read().replace('\r\n', '\n')


def wr(p, s):
    io.open(p, 'w', encoding='gbk', newline='').write(s.replace('\n', '\r\n'))


def drop_if_blocks(lines, opener):
    """删掉所有 `#if (X > 0)` ... 对应 #endif 的整块(支持嵌套)."""
    out = []
    i = 0
    n = 0
    while i < len(lines):
        if lines[i].strip() == opener:
            depth = 1
            i += 1
            while i < len(lines) and depth > 0:
                t = lines[i].strip()
                if t.startswith('#if'):
                    depth += 1
                elif t == '#endif':
                    depth -= 1
                i += 1
            n += 1
            continue
        out.append(lines[i])
        i += 1
    print('   %s: 删 %d 块' % (opener, n))
    return out


def main():
    # ---------------------------------------------------------------- element.h
    print('-- element.h')
    h = rd(H)
    lines = h.split('\n')
    out = []
    skip_until = None
    for i, ln in enumerate(lines):
        if 'ELEMENT_STATE_PRECROSS' in ln:
            continue
        if '[V5.41] 十字前置' in ln and ln.lstrip().startswith('/*'):
            skip_until = 'ELEMENT_CROSS_EXIT_CONFIRM'
            continue
        if skip_until is not None:
            if skip_until in ln:
                skip_until = None
            continue
        out.append(ln)
    # 顺手去掉块删除后留下的连续空行(最多留 1 个)
    cleaned = []
    for ln in out:
        if ln.strip() == '' and cleaned and cleaned[-1].strip() == '':
            continue
        cleaned.append(ln)
    wr(H, '\n'.join(cleaned))
    print('   element.h 清理完')

    # ---------------------------------------------------------------- element.c
    print('-- element.c')
    c = rd(C)
    lines = c.split('\n')
    lines = [ln for ln in lines if 'code/control.h' not in ln or 'V5.42' not in ln]
    lines = drop_if_blocks(lines, '#if (ELEMENT_PRECROSS_EN > 0)')
    lines = drop_if_blocks(lines, '#if (ELEMENT_CROSS_EXIT_EN > 0)')
    cleaned = []
    for ln in lines:
        if ln.strip() == '' and cleaned and cleaned[-1].strip() == '':
            continue
        cleaned.append(ln)
    wr(C, '\n'.join(cleaned))
    print('   element.c 清理完')

    # ---------------------------------------------------------------- control.c
    print('-- control.c')
    t = rd(T)
    new_gate = '''#if (CTRL_ELEMENT_BIAS_EN > 0)
            if(0 != element_guidance.steer_bias)
#else
            /* [V5.41] 只放十字: 环岛的 +-100 阶段偏置继续被 CTRL_ELEMENT_BIAS_EN=0 挡着
             * (用户明确不要"拐得那么狠"), 十字这条是 element.c 的 PRE_CROSS 按 dev
             * 比例给的, 幅度小、跟着 dev 走、只在十字前 0.3~0.6 s 和进白区后 0.55 s 内存在。 */
            if((ELEMENT_TYPE_CROSS == element_guidance.type) &&
               (0 != element_guidance.steer_bias))
#endif
            {
                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;
            }'''
    old_gate = '''#if (CTRL_ELEMENT_BIAS_EN > 0)
            if(0 != element_guidance.steer_bias)
            {
                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;
            }
#endif'''
    if new_gate in t:
        t = t.replace(new_gate, old_gate, 1)
        wr(T, t)
        print('   bias 闸门已恢复')
    else:
        print('   闸门没找到(可能已被别的线改过), 请人工核对 control.c')

    # ---------------------------------------------------------------- cpu0_main.c
    print('-- cpu0_main.c')
    m = rd(M)
    lines = m.split('\n')
    out = []
    i = 0
    removed = 0
    while i < len(lines):
        if 'precross=%u bias=%d dev=%d' in lines[i]:
            i += 1
            while i < len(lines) and ('ELEMENT_STATE_PRECROSS' in lines[i] or
                                      'element_guidance.steer_bias' in lines[i]):
                i += 1
            removed += 1
            continue
        out.append(lines[i])
        i += 1
    wr(M, '\n'.join(out))
    print('   删 %d 条 printf' % removed)
    print('done')


if __name__ == '__main__':
    main()
