"""
gen_vga_text.py - generates rtl/vga_text.v (on-screen text for the VGA UI)

ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller

Why a generator: the screen text is ~600 characters of fixed layout plus a
1,500-entry font table. Typing that into Verilog by hand is error-prone, so
this script writes it. Edit the LAYOUT section below and re-run:
    python python/gen_vga_text.py      (writes rtl/vga_text.v)

Font: GNU Unifont 8x16 (Unifont is dual-licensed GPLv2+ with font exception
and SIL OFL 1.1). Rasterized from unifont.otf at exactly 16 px, so every
glyph is pixel-exact.

How live numbers work: a template character >= 0x80 is a placeholder:
    0x80 | field << 3 | pos      field 0..9, pos 0..4 (pos 0 = ten-thousands)
vga_text.v swaps it for the digit (or a blank, for leading zeros) at draw time.
"""
import os
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/opentype/unifont/unifont.otf"
OUT = os.path.join(os.path.dirname(__file__), "..", "rtl", "vga_text.v")

# ---------------- colors (3-bit index -> RGB) ----------------
COLORS = {
    "white": (0, 0xE8ECF4), "green": (1, 0x20FF60), "amber": (2, 0xFFC000), "cyan": (3, 0x40D8FF),
    "dim": (4, 0x7C8AA4), "lime": (5, 0xA0FF80), "pink": (6, 0xFF7090), "label": (7, 0x5A78B4),
}

# ---------------- number fields ----------------
FIELDS = ["rpm", "set", "duty", "kp", "ki", "kd", "rise", "os", "settle", "err"]
GAIN_FIELDS = {"kp", "ki", "kd"}          # shown as ddd.dd (value is gain x 100)


def num(field, width):
    """Placeholder for the rightmost `width` digits of a field."""
    f = FIELDS.index(field)
    return [0x80 | (f << 3) | p for p in range(5 - width, 5)]


def gain(field):
    f = FIELDS.index(field)
    d = [0x80 | (f << 3) | p for p in range(5)]
    return d[0:3] + [ord(".")] + d[3:5]          # ddd.dd


def T(*parts):
    """Build a template: parts are (text_or_codes, color) pairs."""
    codes, cols = [], []
    for item, color in parts:
        seq = [ord(c) for c in item] if isinstance(item, str) else item
        codes += seq
        cols += [COLORS[color][0]] * len(seq)
    return codes, cols


BAR = 0x7F                                 # custom glyph: thick legend bar

# ---------------- LAYOUT ----------------
# Panel rows are 16 px tall, 80 columns of 8 px. Rows 1-2 are one row of
# 2x-size text (40 columns of 16 px). Each line: list of (start_col, template).
LINES = {}
LINES["labels"] = [(2, T(("Measured speed (RPM)", "label"))),
                   (28, T(("Setpoint (RPM)", "label"))),
                   (56, T(("Fan duty", "label")))]
LINES["big"] = [(1, T((num("rpm", 4), "green"))),
                (14, T((num("set", 4), "amber"))),
                (28, T((num("duty", 3), "cyan"), ("%", "cyan")))]
LINES["big_manual"] = [(1, T((num("rpm", 4), "green"))),
                       (14, T((" off", "dim"))),
                       (28, T((num("duty", 3), "cyan"), ("%", "cyan")))]
GAINS = (48, T(("Kp ", "dim"), (gain("kp"), "white"), ("  Ki ", "dim"), (gain("ki"), "white"),
               ("  Kd ", "dim"), (gain("kd"), "white")))
LINES["mode0"] = [(2, T(("Mode: ", "dim"), ("MANUAL", "white"))), GAINS]
LINES["mode1"] = [(2, T(("Mode: ", "dim"), ("CLOSED LOOP (PID)", "lime"))), GAINS]
LINES["mode2"] = [(2, T(("Mode: ", "dim"), ("STEP TEST", "cyan"))), GAINS]
LINES["mode3"] = [(2, T(("Mode: ", "dim"), ("AUTOTUNE", "pink"))), GAINS]
LEGEND = (58, T(([BAR, BAR], "green"), (" RPM   ", "dim"), ([BAR, BAR], "amber"), (" setpoint", "dim")))
LINES["st_manual"] = [(2, T(("SW[6:0] = duty %    KEY1 = next mode", "dim"))), LEGEND]
LINES["st_default"] = [(2, T(("Setpoint = SW x 20   gains: ", "dim"), ("default", "white"))), LEGEND]
LINES["st_tuned"] = [(2, T(("Setpoint = SW x 20   gains: ", "dim"), ("auto-tuned", "lime"))), LEGEND]
LINES["st_steprun"] = [(2, T(("Step test: 800 -> 1400 RPM, measuring...", "cyan"))), LEGEND]
LINES["st_stepdone"] = [(2, T(("Rise ", "dim"), (num("rise", 4), "white"), (" ms  Overshoot ", "dim"),
                              (num("os", 3), "white"), ("%  Settle ", "dim"), (num("settle", 4), "white"),
                              (" ms  Err ", "dim"), (num("err", 3), "white"))), LEGEND]
LINES["st_tune"] = [(2, T(("Autotune: relay test around 1000 RPM...", "pink"))), LEGEND]
# bottom time axis (graph: 20 samples/s, newest at x = 639, grid every 100 px = 5 s)
LINES["bottom"] = [(15, T(("-25s", "label"))), (27, T(("-20s", "label"))), (40, T(("-15s", "label"))),
                   (52, T(("-10s", "label"))), (65, T(("-5s", "label"))), (76, T(("now", "label")))]
# left axis labels: 0, 200, ... 1800 RPM, right-aligned in 4 columns
for k in range(10):
    s = str(200 * k).rjust(4)
    LINES[f"axis{k}"] = [(0, T((s, "label")))]

LINE_IDS = {name: i for i, name in enumerate(LINES)}


def flatten(line):
    """-> dict col -> (code, color)"""
    out = {}
    for start, (codes, cols) in LINES[line]:
        for i, (c, k) in enumerate(zip(codes, cols)):
            out[start + i] = (c, k)
    width = 40 if line.startswith("big") else 80
    assert max(out) < width, f"{line} too long ({max(out)})"
    return out


# ---------------- font ----------------
def font_rows():
    f = ImageFont.truetype(FONT, 16)
    rows = {}
    for c in range(32, 127):
        im = Image.new("L", (8, 16), 0)
        ImageDraw.Draw(im).text((0, 0), chr(c), font=f, fill=255)
        a = (np.array(im) > 127).astype(int)
        rows[c] = [int("".join(map(str, r)), 2) for r in a]
    rows[BAR] = [0] * 6 + [0xFF] * 4 + [0] * 6        # legend bar
    return rows


def main():
    font = font_rows()
    v = []
    w = v.append
    w("`timescale 1ns/1ps")
    w("// " + "=" * 76)
    w("// vga_text.v - on-screen text for the VGA UI  (GENERATED - do not edit)")
    w("// ECE 287 Final Project - Self-Tuning FPGA Wind Tunnel Controller")
    w("// Made by python/gen_vga_text.py. Change the layout there and re-run.")
    w("//")
    w("// Draws: top panel (big live RPM / setpoint / duty, mode, gains, status or")
    w("// step-test results, legend), RPM labels on the left axis, time labels on")
    w("// the bottom axis. Font: GNU Unifont 8x16 (GPLv2+ w/ font exception, OFL 1.1).")
    w("//")
    w("// Live numbers: on each 'latch' pulse (4 Hz) the 10 values are copied and")
    w("// converted to decimal one at a time by a shift-and-add-3 (double dabble)")
    w("// FSM, 16 clocks per value. Leading zeros become blanks.")
    w("//")
    w("// Pipeline (advances on pix_en), lined up with stripchart.v:")
    w("//   S0 x,y in -> S1 which text line / column / glyph row")
    w("//   -> S2 character code (template + live digits) -> S3 font pixel")
    w("// Outputs are stage-3 registers: text_on, text_rgb, panel (= top panel area).")
    w("// " + "=" * 76)
    w("module vga_text (")
    w("\tinput             clk,")
    w("\tinput             rst,          // active-low")
    w("\tinput             pix_en,")
    w("\tinput      [9:0]  x,            // stage 0, from vga_timing")
    w("\tinput      [9:0]  y,")
    w("\tinput             latch,        // 1-clk pulse: grab new values (4 Hz)")
    for f in FIELDS:
        w(f"\tinput      [15:0] v_{f},")
    w("\tinput      [1:0]  mode,         // 0 MANUAL, 1 CLOSED LOOP, 2 STEP TEST, 3 AUTOTUNE")
    w("\tinput             step_done,")
    w("\tinput             tune_ok,")
    w("\toutput reg        text_on,      // stage 3: 1 = draw a text pixel here")
    w("\toutput reg [23:0] text_rgb,")
    w("\toutput reg        panel         // stage 3: 1 = inside the top panel")
    w(");")
    w("")
    w("parameter Y_ZERO = 465;           // graph 0 RPM row (axis labels line up with it)")
    w("parameter PANEL_H = 82;           // top panel height in rows")
    w("")
    w("/* ---------------- 1. latch values + binary -> decimal ---------------- */")
    w(f"localparam NF = {len(FIELDS)};")
    w("reg [15:0] val [0:NF-1];")
    w("reg [7:0]  chr [0:NF*5-1];        // ASCII digit or blank, 5 per field")
    w("reg [3:0]  fidx;")
    w("reg [4:0]  step;")
    w("reg [35:0] dd;                    // {bcd[19:0], bin[15:0]}")
    w("reg        busy;")
    w("wire [19:0] bcd_now = dd[35:16];")
    w("")
    w("/* add 3 to any BCD digit >= 5, then shift left */")
    w("function [35:0] dd_step(input [35:0] d);")
    w("\treg [35:0] t;")
    w("\tinteger i;")
    w("\tbegin")
    w("\t\tt = d;")
    w("\t\tfor (i = 0; i < 5; i = i + 1)")
    w("\t\t\tif (t[16+4*i +: 4] >= 4'd5)")
    w("\t\t\t\tt[16+4*i +: 4] = t[16+4*i +: 4] + 4'd3;")
    w("\t\tdd_step = t << 1;")
    w("\tend")
    w("endfunction")
    w("")
    gain_ids = [FIELDS.index(f) for f in GAIN_FIELDS]
    w(f"wire is_gain = " + " || ".join(f"(fidx == 4'd{i})" for i in sorted(gain_ids)) + ";")
    w("")
    w("integer n;")
    w("always @(posedge clk or negedge rst)")
    w("begin")
    w("\tif (rst == 1'b0)")
    w("\tbegin")
    w("\t\tbusy <= 1'b0; fidx <= 4'd0; step <= 5'd0; dd <= 36'd0;")
    w("\t\tfor (n = 0; n < NF; n = n + 1) val[n] <= 16'd0;")
    w("\t\tfor (n = 0; n < NF*5; n = n + 1) chr[n] <= 8'h20;")
    w("\tend")
    w("\telse if (latch == 1'b1 && busy == 1'b0)")
    w("\tbegin")
    for i, f in enumerate(FIELDS):
        w(f"\t\tval[{i}] <= v_{f};")
    w("\t\tfidx <= 4'd0; step <= 5'd0; busy <= 1'b1;")
    w(f"\t\tdd <= {{20'd0, v_{FIELDS[0]}}};")
    w("\tend")
    w("\telse if (busy == 1'b1)")
    w("\tbegin")
    w("\t\tif (step != 5'd16)")
    w("\t\tbegin")
    w("\t\t\tdd   <= dd_step(dd);")
    w("\t\t\tstep <= step + 5'd1;")
    w("\t\tend")
    w("\t\telse")
    w("\t\tbegin")
    w("\t\t\t/* store 5 characters; blank leading zeros (gains: keep d2.d1d0) */")
    w("\t\t\tchr[fidx*5+0] <= (bcd_now[19:16] == 4'd0)                         ? 8'h20 : {4'h3, bcd_now[19:16]};")
    w("\t\t\tchr[fidx*5+1] <= (bcd_now[19:12] == 8'd0)                         ? 8'h20 : {4'h3, bcd_now[15:12]};")
    w("\t\t\tchr[fidx*5+2] <= (bcd_now[19:8]  == 12'd0 && !is_gain)            ? 8'h20 : {4'h3, bcd_now[11:8]};")
    w("\t\t\tchr[fidx*5+3] <= (bcd_now[19:4]  == 16'd0 && !is_gain)            ? 8'h20 : {4'h3, bcd_now[7:4]};")
    w("\t\t\tchr[fidx*5+4] <= {4'h3, bcd_now[3:0]};")
    w("\t\t\tif (fidx == NF - 1)")
    w("\t\t\t\tbusy <= 1'b0;")
    w("\t\t\telse")
    w("\t\t\tbegin")
    w("\t\t\t\tfidx <= fidx + 4'd1;")
    w("\t\t\t\tstep <= 5'd0;")
    w("\t\t\t\tdd   <= {20'd0, val[fidx + 4'd1]};")
    w("\t\t\tend")
    w("\t\tend")
    w("\tend")
    w("end")
    w("")
    # ---- S0 -> S1 decode
    w("/* ---------------- 2. stage 0 -> 1: which line / column / glyph row ---------------- */")
    w("localparam [4:0] " + ",\n                 ".join(f"L_{k.upper()} = 5'd{i}" for k, i in LINE_IDS.items()) + ";")
    w("localparam [4:0] L_NONE = 5'd31;")
    w("")
    w("reg [4:0] line_s0;")
    w("reg [6:0] col_s0;")
    w("reg [3:0] grow_s0;")
    w("reg [2:0] gcol_s0;")
    w("always @(*)")
    w("begin")
    w("\tline_s0 = L_NONE;")
    w("\tcol_s0  = x[9:3];")
    w("\tgrow_s0 = y[3:0];")
    w("\tgcol_s0 = x[2:0];")
    w("\tif (y < 10'd16)")
    w("\t\tline_s0 = L_LABELS;")
    w("\telse if (y < 10'd48)")
    w("\tbegin                                        // 2x text: 16 x 32 cells")
    w("\t\tline_s0 = (mode == 2'd0) ? L_BIG_MANUAL : L_BIG;")
    w("\t\tcol_s0  = {1'b0, x[9:4]};")
    w("\t\tgrow_s0 = y[4:1] - 4'd8;                    // (y - 16) / 2")
    w("\t\tgcol_s0 = x[3:1];")
    w("\tend")
    w("\telse if (y < 10'd64)")
    w("\t\tline_s0 = (mode == 2'd0) ? L_MODE0 : (mode == 2'd1) ? L_MODE1 : (mode == 2'd2) ? L_MODE2 : L_MODE3;")
    w("\telse if (y < 10'd80)")
    w("\t\tline_s0 = (mode == 2'd0) ? L_ST_MANUAL :")
    w("\t\t          (mode == 2'd1) ? (tune_ok ? L_ST_TUNED : L_ST_DEFAULT) :")
    w("\t\t          (mode == 2'd2) ? (step_done ? L_ST_STEPDONE : L_ST_STEPRUN) : L_ST_TUNE;")
    w("\telse if (x < 10'd40)")
    w("\tbegin                                        // left axis: label k centered on row Y_ZERO - 40k")
    for k in range(9, -1, -1):
        top = 465 - 40 * k - 9
        w(f"\t\t{'if' if k == 9 else 'else if'} (y >= 10'd{top} && y < 10'd{top + 16}) begin line_s0 = L_AXIS{k}; grow_s0 = y - 10'd{top}; end")
    w("\tend")
    w("\telse if (y >= 10'd464)")
    w("\tbegin")
    w("\t\tline_s0 = L_BOTTOM;")
    w("\t\tgrow_s0 = y - 10'd464;")
    w("\tend")
    w("end")
    w("")
    w("reg [4:0] line_s1;  reg [6:0] col_s1;  reg [3:0] grow_s1;  reg [2:0] gcol_s1;  reg panel_s1;")
    w("always @(posedge clk or negedge rst)")
    w("begin")
    w("\tif (rst == 1'b0)")
    w("\tbegin")
    w("\t\tline_s1 <= L_NONE; col_s1 <= 7'd0; grow_s1 <= 4'd0; gcol_s1 <= 3'd0; panel_s1 <= 1'b0;")
    w("\tend")
    w("\telse if (pix_en == 1'b1)")
    w("\tbegin")
    w("\t\tline_s1 <= line_s0; col_s1 <= col_s0; grow_s1 <= grow_s0; gcol_s1 <= gcol_s0;")
    w("\t\tpanel_s1 <= (y < PANEL_H);")
    w("\tend")
    w("end")
    w("")
    # ---- S1 -> S2 char lookup
    w("/* ---------------- 3. stage 1 -> 2: character code + color ---------------- */")
    w("reg [10:0] tc;      // {color[2:0], code[7:0]}")
    w("always @(*)")
    w("begin")
    w("\tcase ({line_s1, col_s1})")
    total = 0
    for name, i in LINE_IDS.items():
        for col, (code, color) in sorted(flatten(name).items()):
            if code == 0x20:
                continue
            w(f"\t\t{{5'd{i}, 7'd{col}}}: tc = {{3'd{color}, 8'h{code:02X}}};")
            total += 1
    w("\t\tdefault: tc = {3'd0, 8'h20};")
    w("\tendcase")
    w("end")
    w(f"// ({total} non-blank characters)")
    w("")
    w("/* live digit: code = 1 fffff ppp -> chr[field*5 + pos] */")
    w("wire [6:0] digit_idx = tc[6:3] * 3'd5 + tc[2:0];")
    w("wire [7:0] code_s1   = tc[7] ? chr[digit_idx] : tc[7:0];")
    w("")
    w("reg [7:0] code_s2;  reg [2:0] color_s2;  reg [3:0] grow_s2;  reg [2:0] gcol_s2;  reg panel_s2;")
    w("always @(posedge clk or negedge rst)")
    w("begin")
    w("\tif (rst == 1'b0)")
    w("\tbegin")
    w("\t\tcode_s2 <= 8'h20; color_s2 <= 3'd0; grow_s2 <= 4'd0; gcol_s2 <= 3'd0; panel_s2 <= 1'b0;")
    w("\tend")
    w("\telse if (pix_en == 1'b1)")
    w("\tbegin")
    w("\t\tcode_s2  <= code_s1;  color_s2 <= tc[10:8];")
    w("\t\tgrow_s2  <= grow_s1;  gcol_s2  <= gcol_s1;  panel_s2 <= panel_s1;")
    w("\tend")
    w("end")
    w("")
    # ---- font
    w("/* ---------------- 4. stage 2 -> 3: font lookup ---------------- */")
    w("reg [7:0] font_row;")
    w("always @(*)")
    w("begin")
    w("\tcase ({code_s2[6:0], grow_s2})")
    nz = 0
    for c in sorted(font):
        for r, bits in enumerate(font[c]):
            if bits:
                w(f"\t\t{{7'h{c:02X}, 4'd{r}}}: font_row = 8'h{bits:02X};")
                nz += 1
    w("\t\tdefault: font_row = 8'h00;")
    w("\tendcase")
    w("end")
    w("")
    w("reg [23:0] pal;")
    w("always @(*)")
    w("begin")
    w("\tcase (color_s2)")
    for name, (i, rgb) in sorted(COLORS.items(), key=lambda kv: kv[1][0]):
        w(f"\t\t3'd{i}: pal = 24'h{rgb:06X};   // {name}")
    w("\tendcase")
    w("end")
    w("")
    w("always @(posedge clk or negedge rst)")
    w("begin")
    w("\tif (rst == 1'b0)")
    w("\tbegin")
    w("\t\ttext_on <= 1'b0; text_rgb <= 24'd0; panel <= 1'b0;")
    w("\tend")
    w("\telse if (pix_en == 1'b1)")
    w("\tbegin")
    w("\t\ttext_on  <= font_row[3'd7 - gcol_s2];")
    w("\t\ttext_rgb <= pal;")
    w("\t\tpanel    <= panel_s2;")
    w("\tend")
    w("end")
    w("")
    w("endmodule")
    open(OUT, "w").write("\n".join(v) + "\n")
    print(f"wrote {os.path.normpath(OUT)}: {len(LINES)} lines, {total} chars, {nz} font rows")


if __name__ == "__main__":
    main()
