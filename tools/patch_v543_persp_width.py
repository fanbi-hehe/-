"""V5.4.3: per-row perspective half width in track_complete().

Reads track.c/track.h as gb18030, splices by 1-based line numbers verified by
assertions, writes back as gb18030 with LF only, and verifies the round trip.
"""

import re
import sys
from pathlib import Path

ROOT = Path(".")
TRACK_C = ROOT / "code" / "track.c"
TRACK_H = ROOT / "code" / "track.h"

PERSP = [
    320, 367, 416, 466, 518, 571, 626, 682, 740, 800,
    862, 925, 990, 1058, 1128, 1200, 1274, 1352, 1431, 1514,
    1599, 1688, 1780, 1876, 1975, 2078, 2186, 2298, 2414, 2536,
    2631,
]

TABLE_BLOCK = """\
//-------------------------------------------------------------------------------------------------------------------
// 函数名       track_persp_at
// 返回参数     uint16   该行的透视宽度系数（Q10 定点，行 50 归一为 1024）
// 备注信息     V5.4.3 新增。像素宽度正比于 1/距离，而距离随行号单调变化，
//              所以"每行一个宽度"必须按透视换算，不能全图共用一个数。
//              系数由实测标定反推: T[y] = tan(俯角 + atan((y-59.5)/f)),
//              行 50 归一化, 每 4 行一个表项, 表内线性插值。
//              实测几何: h=177mm, 俯角 31.3°, f=147px（见 data/20261128_20cm标定）。
//-------------------------------------------------------------------------------------------------------------------
static const uint16 track_persp_q10[TRACK_PERSP_N] =
{
    320,   367,   416,   466,   518,   571,   626,   682,   740,   800,
    862,   925,   990,  1058,  1128,  1200,  1274,  1352,  1431,  1514,
    1599,  1688,  1780,  1876,  1975,  2078,  2186,  2298,  2414,  2536,
    2631
};

static uint16 track_persp_at (uint8 y)
{
    uint8  i;
    uint8  y0;
    uint8  y1;
    uint16 q0;
    uint16 q1;

    if(y >= 119u)
    {
        return track_persp_q10[TRACK_PERSP_N - 1];
    }

    if(y >= 116u)
    {
        i  = 29u;
        y0 = 116u;
        y1 = 119u;
    }
    else
    {
        i  = (uint8)(y >> 2);
        y0 = (uint8)(i << 2);
        y1 = (uint8)(y0 + 4u);
    }

    q0 = track_persp_q10[i];
    q1 = track_persp_q10[i + 1u];

    return (uint16)(q0 + ((((uint32)(q1 - q0)) * (uint8)(y - y0)) / (uint8)(y1 - y0)));
}


"""

ESTIMATOR_BLOCK = """\
    // V5.4.3: 宽度参考行锚定在赛道中段, 不再取"全图最宽行"。
    // 像素宽度随行号单调变化（越近越宽）, 取最大值必然命中近场最下面那一行,
    // 超过 TRACK_MAX_WIDTH 后被夹死, 于是 w_est 长期饱和在 150。
    // 改为从 TRACK_WIDTH_ROW 向两侧由近及远找第一个可信双边缘行。
    for(d = 0; (d <= TRACK_WIDTH_SEARCH) && (0 == w_est); d ++)
    {
        for(k = 0; k < 2u; k ++)
        {
            uint8 cand;
            uint8 w;

            if((0 == d) && (1u == k))
            {
                continue;
            }

            cand = (uint8)((1u == k) ? (TRACK_WIDTH_ROW - d) : (TRACK_WIDTH_ROW + d));
            if((cand < TRACK_ROI_TOP) || (cand >= TRACK_H))
            {
                continue;
            }
            if(TRACK_MID_BOTH_MEASURED != track_mid_src[cand])
            {
                continue;
            }

            w = (uint8)(track_right[cand] - track_left[cand]);
            if((w >= TRACK_MIN_WIDTH) && (w <= TRACK_MAX_WIDTH))
            {
                w_est = w;
                w_row = cand;
                break;
            }
        }
    }
    if(0 == w_est)
    {
        w_est = TRACK_W / 2;
        w_row = TRACK_WIDTH_ROW;
    }
    q_ref = track_persp_at(w_row);

"""


def load(p: Path) -> str:
    raw = p.read_bytes()
    if b"\r" in raw:
        sys.exit(f"{p}: contains CR, refusing to patch")
    return raw.decode("gb18030")


def save(p: Path, text: str) -> None:
    data = text.encode("gb18030")
    p.write_bytes(data)


def main() -> None:
    src = load(TRACK_C)
    lines = src.split("\n")

    def at(n):
        return lines[n - 1]

    # ---- verify anchors (1-based, as printed by the dump) --------------
    assert at(468) == "static void track_complete (void)", at(468)
    assert at(470) == "    int16 y;", at(470)
    assert at(471) == "    uint8 w_est = 0;", at(471)
    assert at(473).startswith("    // Width reference comes only from rows"), at(473)
    assert at(474) == "    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)", at(474)
    assert at(491) == "    }", at(491)
    assert at(492).startswith("    track_debug_w_est = w_est;"), at(492)
    assert at(499) == "        track_half_width[y] = (uint8)(w_est >> 1);", at(499)

    # ---- 499: per-row half width -------------------------------------
    lines[499 - 1] = (
        "        {\n"
        "            uint16 q_y  = track_persp_at((uint8)y);\n"
        "            uint16 half = (uint16)((((uint32)w_est * (uint32)q_y) / (uint32)q_ref) >> 1);\n"
        "\n"
        "            if(half < 4u)                    { half = 4u; }\n"
        "            if(half > (uint16)(TRACK_W / 2)) { half = (uint16)(TRACK_W / 2); }\n"
        "            track_half_width[y] = (uint8)half;\n"
        "        }"
    )

    # ---- 492: debug value = width at the lookahead row ----------------
    lines[492 - 1] = (
        "    track_debug_w_est = (uint8)((((uint32)w_est * "
        "(uint32)track_persp_at((uint8)track_lookahead_row)) / (uint32)q_ref));"
        "    // V5.4.3 前瞻行处的像素宽度"
    )

    # ---- 473..491: estimator ------------------------------------------
    lines[473 - 1:491] = (ESTIMATOR_BLOCK.rstrip("\n") + "\n").split("\n")

    # ---- declarations --------------------------------------------------
    assert lines[470 - 1 + (0)] is not None
    idx = 471 - 1
    assert lines[idx] == "    uint8 w_est = 0;", lines[idx]
    lines[idx] = (
        "    int16  d;\n"
        "    uint8  k;\n"
        "    uint8  w_est = 0;\n"
        "    uint8  w_row = TRACK_WIDTH_ROW;\n"
        "    uint16 q_ref;"
    )

    # ---- table + helper before track_complete --------------------------
    pos = 460 - 1
    assert lines[pos].startswith("//-----------------------"), lines[pos]
    lines[pos:pos] = (TABLE_BLOCK.rstrip("\n") + "\n\n").split("\n")

    out = "\n".join(lines)
    save(TRACK_C, out)

    # ---- header --------------------------------------------------------
    hsrc = load(TRACK_H)
    if "TRACK_WIDTH_ROW" in hsrc:
        sys.exit("track.h already patched")

    pat = re.compile(r"^(#define TRACK_MAX_WIDTH\s+\(150\)[^\n]*)$", re.M)
    m = pat.search(hsrc)
    assert m, "TRACK_MAX_WIDTH not found in track.h"
    add = (
        "\n"
        "// V5.4.3: 宽度参考行与透视表。像素宽度正比于 1/距离, 每行宽度必须按透视换算。\n"
        "#define TRACK_WIDTH_ROW         (50)                    // 宽度参考行（锚定在中段，不是近场）\n"
        "#define TRACK_WIDTH_SEARCH      (40)                    // 从参考行向两侧搜索可信行的半径\n"
        "#define TRACK_PERSP_N           (31)                    // 透视表项数（行 0..116 每 4 行，再去掉重复的 119）\n"
    )
    hsrc = hsrc[:m.end()] + add + hsrc[m.end():]
    save(TRACK_H, hsrc)

    # ---- verify --------------------------------------------------------
    for p in (TRACK_C, TRACK_H):
        txt = p.read_bytes().decode("gb18030")
        assert "\r" not in txt
        txt.encode("gb18030")
    print("patched OK")
    print("track.c lines:", len(load(TRACK_C).split(chr(10))))
    print("track.h lines:", len(load(TRACK_H).split(chr(10))))


if __name__ == "__main__":
    main()
