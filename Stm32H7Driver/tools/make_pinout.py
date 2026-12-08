"""Generate the NUCLEO-H753ZI gimbal pinout page (static SVG + small filter script).

Connector data: ST UM2407 Rev 6, Figure 16 and Tables 18-22 (MB1364).
"""
import html
import sys

# (pin, label, mcu) exactly as UM2407 Tables 18-21.
CN7 = [(1, 'D16', 'PC6'), (2, 'D15', 'PB8'), (3, 'D17', 'PB15'), (4, 'D14', 'PB9'), (5, 'D18', 'PB13'),
       (6, 'VREFP', ''), (7, 'D19', 'PB12'), (8, 'GND', ''), (9, 'D20', 'PA15'), (10, 'D13', 'PA5'),
       (11, 'D21', 'PC7'), (12, 'D12', 'PA6'), (13, 'D22', 'PB5'), (14, 'D11', 'PB5'), (15, 'D23', 'PB3'),
       (16, 'D10', 'PD14'), (17, 'D24', 'PA4'), (18, 'D9', 'PD15'), (19, 'D25', 'PB4'), (20, 'D8', 'PF3')]
CN8 = [(1, 'NC', ''), (2, 'D43', 'PC8'), (3, 'IOREF', ''), (4, 'D44', 'PC9'), (5, 'NRST', ''), (6, 'D45', 'PC10'),
       (7, '3V3', ''), (8, 'D46', 'PC11'), (9, '5V', ''), (10, 'D47', 'PC12'), (11, 'GND', ''), (12, 'D48', 'PD2'),
       (13, 'GND', ''), (14, 'D49', 'PG2'), (15, 'VIN', ''), (16, 'D50', 'PG3')]
CN9 = [(1, 'A0', 'PA3'), (2, 'D51', 'PD7'), (3, 'A1', 'PC0'), (4, 'D52', 'PD6'), (5, 'A2', 'PC3'), (6, 'D53', 'PD5'),
       (7, 'A3', 'PB1'), (8, 'D54', 'PD4'), (9, 'A4', 'PC2'), (10, 'D55', 'PD3'), (11, 'A5', 'PF10'), (12, 'GND', ''),
       (13, 'D72', 'PB2'), (14, 'D56', 'PE2'), (15, 'D71', 'PE9'), (16, 'D57', 'PE4'), (17, 'D70', 'PF2'),
       (18, 'D58', 'PE5'), (19, 'D69', 'PF1'), (20, 'D59', 'PE6'), (21, 'D68', 'PF0'), (22, 'D60', 'PE3'),
       (23, 'GND', ''), (24, 'D61', 'PF8'), (25, 'D67', 'PD0'), (26, 'D62', 'PF7'), (27, 'D66', 'PD1'),
       (28, 'D63', 'PF9'), (29, 'D65', 'PG0'), (30, 'D64', 'PG1')]
CN10 = [(1, 'AVDD', ''), (2, 'D7', 'PG12'), (3, 'AGND', ''), (4, 'D6', 'PE9'), (5, 'GND', ''), (6, 'D5', 'PE11'),
        (7, 'A6', 'PF4'), (8, 'D4', 'PE14'), (9, 'A7', 'PF5'), (10, 'D3', 'PE13'), (11, 'A8', 'PF6'), (12, 'D2', 'PG14'),
        (13, 'D26', 'PG6'), (14, 'D1', 'PB6'), (15, 'D27', 'PB2'), (16, 'D0', 'PB7'), (17, 'GND', ''), (18, 'D42', 'PE8'),
        (19, 'D28', 'PD13'), (20, 'D41', 'PE7'), (21, 'D29', 'PD12'), (22, 'GND', ''), (23, 'D30', 'PD11'),
        (24, 'D40', 'PE10'), (25, 'D31', 'PE2'), (26, 'D39', 'PE12'), (27, 'GND', ''), (28, 'D38', 'PE6'),
        (29, 'D32', 'PA0'), (30, 'D37', 'PE15'), (31, 'D33', 'PB0'), (32, 'D36', 'PB10'), (33, 'D34', 'PE0'),
        (34, 'D35', 'PB11')]

# Used pins: connector pin -> (group, pill text). Groups: a1, a2, a3, pwr, gnd.
USED = {
    'CN10-4': ('a1', 'IN1'), 'CN10-6': ('a1', 'IN2'), 'CN10-10': ('a1', 'IN3'), 'CN8-14': ('a1', 'EN'),
    'CN7-4': ('a1', 'SDA'), 'CN7-2': ('a1', 'SCL'),
    'CN7-1': ('a2', 'IN1'), 'CN7-11': ('a2', 'IN2'), 'CN8-2': ('a2', 'IN3'), 'CN8-16': ('a2', 'EN'),
    'CN7-9': ('a2', 'PWM in'),
    'CN10-21': ('a3', 'IN1'), 'CN10-19': ('a3', 'IN2'), 'CN7-16': ('a3', 'IN3'), 'CN9-8': ('a3', 'EN'),
    'CN8-4': ('a3', 'SDA'),
    'CN8-7': ('pwr', 'enc 1+3'), 'CN8-9': ('pwr', 'enc 2'),
    'CN8-11': ('gnd', 'axis 1'), 'CN8-13': ('gnd', 'axis 2'), 'CN7-8': ('gnd', 'axis 3'),
}
GROUP_NAME = {'a1': 'Axis 1', 'a2': 'Axis 2', 'a3': 'Axis 3', 'pwr': 'Power', 'gnd': 'Ground'}
WARN = {'CN9-15': 'same pin as axis 1 IN1 (PE9) — leave free'}

PITCH = 22
CHAR = 6.62      # IBM Plex Mono advance at 11px
PILL_CHAR = 6.0  # at 10px
W, H = 900, 930
LEFT_OUT, LEFT_IN = 214, 236    # odd column outer on the left headers
RIGHT_IN, RIGHT_OUT = 664, 686  # odd column inner on the right headers
TOP_Y, BOTTOM_Y = 170, 470


def esc(s):
    return html.escape(s, quote=True)


def text_label(label, mcu):
    return f'{label} {mcu}' if mcu else label


def pin_svg(conn, pin, label, mcu, x, y, side):
    """One pin: pad, label text and, when used, a role pill. side: 'left' text grows left."""
    key = f'{conn}-{pin}'
    group, role = USED.get(key, (None, None))
    cls = f'pin {group}' if group else 'pin unused'
    if key in WARN:
        cls += ' warn'
    pad = (f'<rect x="{x - 6}" y="{y - 6}" width="12" height="12" rx="1.5" class="pad"/>' if pin == 1
           else f'<circle cx="{x}" cy="{y}" r="6" class="pad"/>')
    if group:
        pad += (f'<rect x="{x - 8}" y="{y - 8}" width="16" height="16" rx="3" class="ring"/>' if pin == 1 else
                f'<circle cx="{x}" cy="{y}" r="8.5" class="ring"/>')
    txt = text_label(label, mcu)
    tw = len(txt) * CHAR
    gap = 13
    parts = []
    if side == 'left':
        tx = x - gap
        parts.append(f'<text x="{tx}" y="{y + 4}" text-anchor="end" class="lbl">{esc(txt)}</text>')
        if group:
            pw = len(role) * PILL_CHAR + 12
            px = tx - tw - 8 - pw
            parts.append(f'<rect x="{px:.1f}" y="{y - 8}" width="{pw:.1f}" height="16" rx="8" class="pill"/>'
                         f'<text x="{px + pw / 2:.1f}" y="{y + 3.5}" text-anchor="middle" class="pilltxt">{esc(role)}</text>')
    else:
        tx = x + gap
        parts.append(f'<text x="{tx}" y="{y + 4}" class="lbl">{esc(txt)}</text>')
        if group:
            pw = len(role) * PILL_CHAR + 12
            px = tx + tw + 8
            parts.append(f'<rect x="{px:.1f}" y="{y - 8}" width="{pw:.1f}" height="16" rx="8" class="pill"/>'
                         f'<text x="{px + pw / 2:.1f}" y="{y + 3.5}" text-anchor="middle" class="pilltxt">{esc(role)}</text>')
    if key in WARN:
        wx = (x - gap - tw - 20) if side == 'left' else (x + gap + tw + 12)
        parts.append(f'<text x="{wx:.1f}" y="{y + 4}" class="warnmark">⚠</text>')
    title = f'{conn} pin {pin}: {txt}' + (f' — {GROUP_NAME[group]} {role}' if group else '') + (
        f' — {WARN[key]}' if key in WARN else '')
    data_group = group or 'none'
    return (f'<g class="{cls}" data-group="{data_group}" id="p-{key}"><title>{esc(title)}</title>'
            f'{pad}{"".join(parts)}</g>')


def header_svg(conn, pins, top, odd_x, even_x, odd_side, even_side, name_x, name_anchor):
    rows = (len(pins) + 1) // 2
    x0, x1 = min(odd_x, even_x) - 11, max(odd_x, even_x) + 11
    out = [f'<rect x="{x0}" y="{top - 11}" width="{x1 - x0}" height="{rows * PITCH}" rx="3" class="hdr"/>',
           f'<text x="{name_x}" y="{top - 22}" text-anchor="{name_anchor}" class="cn">{conn}</text>']
    for pin, label, mcu in pins:
        row = (pin - 1) // 2
        y = top + row * PITCH
        odd = pin % 2 == 1
        out.append(pin_svg(conn, pin, label, mcu, odd_x if odd else even_x, y, odd_side if odd else even_side))
    return '\n'.join(out)


def board_svg():
    parts = [f'<svg viewBox="0 0 {W} {H}" role="img" aria-labelledby="svgtitle" class="board">',
             '<title id="svgtitle">NUCLEO-H753ZI top view: ST Zio headers with the gimbal pins highlighted</title>',
             f'<rect x="12" y="12" width="{W - 24}" height="{H - 24}" rx="18" class="pcb"/>',
             # ST-LINK USB at the top edge, USB OTG and Ethernet at the bottom edge (UM2407 Figure 16).
             f'<rect x="402" y="4" width="96" height="44" rx="4" class="port"/>',
             f'<text x="450" y="66" text-anchor="middle" class="silk">ST-LINK USB · console</text>',
             f'<rect x="300" y="{H - 48}" width="70" height="40" rx="4" class="port"/>',
             f'<text x="335" y="{H - 58}" text-anchor="middle" class="silk">USB OTG</text>',
             f'<rect x="520" y="{H - 64}" width="92" height="56" rx="4" class="port"/>',
             f'<text x="566" y="{H - 74}" text-anchor="middle" class="silk">Ethernet</text>',
             f'<text x="450" y="112" text-anchor="middle" class="boardname">NUCLEO-H753ZI · MB1364 · top view</text>',
             f'<text x="450" y="130" text-anchor="middle" class="silk">ST Zio female headers · pin 1 has a square pad</text>']
    parts.append(header_svg('CN8', CN8, TOP_Y, LEFT_OUT, LEFT_IN, 'left', 'right', LEFT_OUT - 11, 'start'))
    parts.append(header_svg('CN7', CN7, TOP_Y, RIGHT_IN, RIGHT_OUT, 'left', 'right', RIGHT_OUT + 11, 'end'))
    parts.append(header_svg('CN9', CN9, BOTTOM_Y, LEFT_OUT, LEFT_IN, 'left', 'right', LEFT_OUT - 11, 'start'))
    parts.append(header_svg('CN10', CN10, BOTTOM_Y, RIGHT_IN, RIGHT_OUT, 'left', 'right', RIGHT_OUT + 11, 'end'))
    # Morpho CN12 pin 23 (PA8) has no Zio position; mark it as a callout on the right edge.
    y = 405
    parts.append(f'<g class="pin a3" data-group="a3" id="p-CN12-23"><title>CN12 pin 23: PA8 — Axis 3 SCL (male ST morpho header)</title>'
                 f'<rect x="{W - 40}" y="{y - 26}" width="20" height="52" rx="3" class="hdr"/>'
                 f'<circle cx="{W - 30}" cy="{y}" r="6" class="pad"/><circle cx="{W - 30}" cy="{y}" r="8.5" class="ring"/>'
                 f'<text x="{W - 50}" y="{y - 6}" text-anchor="end" class="lbl">CN12-23 PA8</text>'
                 f'<rect x="{W - 50 - 56}" y="{y + 2}" width="56" height="16" rx="8" class="pill"/>'
                 f'<text x="{W - 50 - 28}" y="{y + 13.5}" text-anchor="middle" class="pilltxt">SCL</text>'
                 f'<text x="{W - 50}" y="{y + 34}" text-anchor="end" class="silk">male morpho header, right edge</text></g>')
    parts.append('</svg>')
    return '\n'.join(parts)


ROWS = {
    'a1': ('Axis 1', 'DFRobot FIT1036 4015 · AS5600 over I2C', [
        ('Mini #1 IN1', 'D6', 'PE9 · TIM1_CH1', 'CN10-4'),
        ('Mini #1 IN2', 'D5', 'PE11 · TIM1_CH2', 'CN10-6'),
        ('Mini #1 IN3', 'D3', 'PE13 · TIM1_CH3', 'CN10-10'),
        ('Mini #1 EN', 'D49', 'PG2', 'CN8-14'),
        ('AS5600 SDA', 'D14', 'PB9 · I2C1', 'CN7-4'),
        ('AS5600 SCL', 'D15', 'PB8 · I2C1', 'CN7-2'),
        ('AS5600 VCC', '3V3', '3.3 V rail', 'CN8-7'),
        ('AS5600 + Mini #1 GND', 'GND', 'ground', 'CN8-11'),
    ]),
    'a2': ('Axis 2', 'iFlight GM5208-12 · AS5048A PWM lead', [
        ('Mini #2 IN1', 'D16', 'PC6 · TIM3_CH1', 'CN7-1'),
        ('Mini #2 IN2', 'D21', 'PC7 · TIM3_CH2', 'CN7-11'),
        ('Mini #2 IN3', 'D43', 'PC8 · TIM3_CH3', 'CN8-2'),
        ('Mini #2 EN', 'D50', 'PG3', 'CN8-16'),
        ('Encoder white (PWM)', 'D20', 'PA15 · TIM2_CH1', 'CN7-9'),
        ('Encoder red', '5V', '5 V rail', 'CN8-9'),
        ('Encoder black + Mini #2 GND', 'GND', 'ground', 'CN8-13'),
    ]),
    'a3': ('Axis 3', 'second FIT1036 · AS5600 over I2C (not wired yet)', [
        ('Mini #3 IN1', 'D29', 'PD12 · TIM4_CH1', 'CN10-21'),
        ('Mini #3 IN2', 'D28', 'PD13 · TIM4_CH2', 'CN10-19'),
        ('Mini #3 IN3', 'D10', 'PD14 · TIM4_CH3', 'CN7-16'),
        ('Mini #3 EN', 'D54', 'PD4', 'CN9-8'),
        ('AS5600 SDA', 'D44', 'PC9 · I2C3', 'CN8-4'),
        ('AS5600 SCL', '—', 'PA8 · I2C3', 'CN12-23 (morpho)'),
        ('AS5600 VCC', '3V3', 'shared with axis 1', 'CN8-7'),
        ('AS5600 + Mini #3 GND', 'GND', 'ground', 'CN7-8'),
    ]),
}


def tables_html():
    out = []
    for group, (title, sub, rows) in ROWS.items():
        body = ''.join(
            f'<tr data-pin="{esc(pin.split(" ")[0])}"><td>{esc(sig)}</td><td class="mono">{esc(lab)}</td>'
            f'<td class="mono">{esc(mcu)}</td><td class="mono">{esc(pin)}</td></tr>' for sig, lab, mcu, pin in rows)
        out.append(f'''<section class="axis {group}" data-group="{group}">
  <h3><span class="swatch"></span>{title}</h3>
  <p class="sub">{esc(sub)}</p>
  <div class="tablewrap"><table>
    <thead><tr><th>Wire</th><th>Label</th><th>MCU</th><th>Header pin</th></tr></thead>
    <tbody>{body}</tbody>
  </table></div>
</section>''')
    return '\n'.join(out)


PAGE = '''<title>H753 Gimbal Pinout</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;600&family=IBM+Plex+Sans+Condensed:wght@500;600&family=IBM+Plex+Sans:wght@400;500;600&display=swap">
<style>
/* Layout: one bench sheet. Board drawing first (the thing you hold next to the Nucleo), per-axis wiring tables under it. */
:root {
  --bg: #eef1f0; --fg: #1b2227; --muted: #5d6970; --line: #cfd6d6; --card: #ffffff;
  --pcb: #fbfcfa; --pcb-edge: #c9d0cf; --silk: #6b767c; --hdr: #24282d; --pad: #c9a43f;
  --lbl: #2c353b; --lbl-muted: #9aa4a8;
  --a1: #2563c7; --a2: #d0621f; --a3: #1f8a63; --pwr: #c0392b; --gnd: #4b5560;
  --pill-fg: #ffffff; --warn: #b7791f;
  --font-body: "IBM Plex Sans", "Segoe UI", system-ui, sans-serif;
  --font-head: "IBM Plex Sans Condensed", "Arial Narrow", "IBM Plex Sans", sans-serif;
  --font-mono: "IBM Plex Mono", ui-monospace, Consolas, monospace;
}
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) {
  --bg: #111619; --fg: #e3e9eb; --muted: #95a2a8; --line: #2c3539; --card: #182024;
  --pcb: #1b2226; --pcb-edge: #33403f; --silk: #8b989e; --hdr: #050607; --pad: #d9b552;
  --lbl: #d7e0e3; --lbl-muted: #5f6c72;
  --a1: #5b93f0; --a2: #f0884a; --a3: #3fbf8c; --pwr: #ef6b5d; --gnd: #8d99a3;
  --pill-fg: #0d1214; --warn: #e0a83a; color-scheme: dark } }
:root[data-theme="dark"] {
  --bg: #111619; --fg: #e3e9eb; --muted: #95a2a8; --line: #2c3539; --card: #182024;
  --pcb: #1b2226; --pcb-edge: #33403f; --silk: #8b989e; --hdr: #050607; --pad: #d9b552;
  --lbl: #d7e0e3; --lbl-muted: #5f6c72;
  --a1: #5b93f0; --a2: #f0884a; --a3: #3fbf8c; --pwr: #ef6b5d; --gnd: #8d99a3;
  --pill-fg: #0d1214; --warn: #e0a83a; color-scheme: dark }
body { background: var(--bg); color: var(--fg); font-family: var(--font-body); font-size: 15px; line-height: 1.5; }
.wrap { max-width: 1120px; margin: 0 auto; padding-block: 28px 48px;
  padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px));
  display: grid; gap: 22px; }
header h1 { font-family: var(--font-head); font-weight: 600; font-size: clamp(1.6rem, 3.4vw, 2.2rem); margin: 0; letter-spacing: .01em; text-wrap: balance; }
header p { margin: 6px 0 0; color: var(--muted); max-width: 70ch; }
.mono { font-family: var(--font-mono); font-size: .9em; }
.controls { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
.controls span { color: var(--muted); font-size: .85rem; margin-right: 4px; text-transform: uppercase; letter-spacing: .06em; }
.chip { font: 500 .9rem var(--font-body); border: 1px solid var(--line); background: var(--card); color: var(--fg);
  border-radius: 999px; padding: 5px 14px 5px 10px; cursor: pointer; display: inline-flex; align-items: center; gap: 8px; }
.chip i { width: 10px; height: 10px; border-radius: 50%; background: var(--fg); display: inline-block; }
.chip[data-group="a1"] i { background: var(--a1); } .chip[data-group="a2"] i { background: var(--a2); }
.chip[data-group="a3"] i { background: var(--a3); } .chip[data-group="all"] i { background: conic-gradient(var(--a1) 0 33%, var(--a2) 0 66%, var(--a3) 0); }
.chip[aria-pressed="true"] { border-color: var(--fg); box-shadow: inset 0 0 0 1px var(--fg); }
.chip:focus-visible { outline: 2px solid var(--a1); outline-offset: 2px; }
.diagram { overflow-x: auto; border-radius: 14px; }
.diagram svg { display: block; width: 100%; min-width: 700px; height: auto; }
.pcb { fill: var(--pcb); stroke: var(--pcb-edge); stroke-width: 1.5; }
.port { fill: var(--pcb-edge); stroke: var(--silk); stroke-width: 1; }
.silk { fill: var(--silk); font: 11px var(--font-body); }
.boardname { fill: var(--lbl); font: 600 15px var(--font-head); letter-spacing: .03em; }
.cn { fill: var(--lbl); font: 600 14px var(--font-head); letter-spacing: .04em; }
.hdr { fill: var(--hdr); }
.pad { fill: var(--pad); }
.lbl { fill: var(--lbl-muted); font: 11px var(--font-mono); }
.pin:not(.unused) .lbl { fill: var(--lbl); font-weight: 600; }
.ring { fill: none; stroke-width: 2.5; }
.pill { stroke: none; }
.pilltxt { fill: var(--pill-fg); font: 600 10px var(--font-mono); }
.warnmark { fill: var(--warn); font: 600 13px var(--font-body); }
.pin.warn .lbl { fill: var(--warn); }
.a1 .ring { stroke: var(--a1); } .a1 .pill { fill: var(--a1); }
.a2 .ring { stroke: var(--a2); } .a2 .pill { fill: var(--a2); }
.a3 .ring { stroke: var(--a3); } .a3 .pill { fill: var(--a3); }
.pwr .ring { stroke: var(--pwr); } .pwr .pill { fill: var(--pwr); }
.gnd .ring { stroke: var(--gnd); } .gnd .pill { fill: var(--gnd); }
.pin { transition: opacity .15s; }
svg.filtered .pin:not(.on) { opacity: .16; }
.pin.hot .ring { stroke-width: 5; }
@media (prefers-reduced-motion: reduce) { .pin { transition: none; } }
.legend { display: flex; flex-wrap: wrap; gap: 6px 18px; font-size: .88rem; color: var(--muted); }
.legend b { display: inline-block; width: 12px; height: 12px; border-radius: 50%; vertical-align: -1px; margin-right: 6px; }
.tables { display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 16px; }
.axis { background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 16px 16px 10px; min-width: 0; }
.axis h3 { margin: 0; font: 600 1.15rem var(--font-head); display: flex; align-items: center; gap: 8px; }
.swatch { width: 12px; height: 12px; border-radius: 50%; display: inline-block; }
.axis.a1 .swatch { background: var(--a1); } .axis.a2 .swatch { background: var(--a2); } .axis.a3 .swatch { background: var(--a3); }
.sub { margin: 2px 0 10px; color: var(--muted); font-size: .88rem; }
.tablewrap { overflow-x: auto; }
table { border-collapse: collapse; width: 100%; font-size: .86rem; }
th { text-align: left; font-weight: 600; color: var(--muted); font-size: .72rem; text-transform: uppercase; letter-spacing: .06em; padding: 4px 6px; border-bottom: 1px solid var(--line); }
td { padding: 5px 6px; border-bottom: 1px solid var(--line); vertical-align: top; }
tr:last-child td { border-bottom: 0; }
tbody tr { cursor: default; }
tbody tr:hover td, tbody tr.hot td { background: color-mix(in srgb, var(--fg) 6%, transparent); }
.notes { background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 14px 18px; }
.notes h2 { margin: 0 0 6px; font: 600 1.05rem var(--font-head); }
.notes ul { margin: 0; padding-left: 1.2em; display: grid; gap: 4px; max-width: 80ch; }
.notes .warnli::marker { color: var(--warn); }
footer { color: var(--muted); font-size: .82rem; }
</style>

<div class="wrap">
  <header>
    <h1>NUCLEO-H753ZI gimbal pinout</h1>
    <p>Firmware 13 pins on the ST Zio headers, laid out like Figure 16 of ST UM2407 (board seen from the top, ST-LINK USB at the top edge). Coloured rings and tags mark the pins to wire; hover a pin or a table row for details.</p>
  </header>

  <div class="controls" role="group" aria-label="Highlight one axis">
    <span>Show</span>
    <button class="chip" data-group="all" aria-pressed="true"><i></i>All</button>
    <button class="chip" data-group="a1" aria-pressed="false"><i></i>Axis 1 · FIT1036</button>
    <button class="chip" data-group="a2" aria-pressed="false"><i></i>Axis 2 · GM5208</button>
    <button class="chip" data-group="a3" aria-pressed="false"><i></i>Axis 3</button>
  </div>

  <div class="diagram">
__SVG__
  </div>

  <div class="legend">
    <span><b style="background:var(--a1)"></b>Axis 1</span>
    <span><b style="background:var(--a2)"></b>Axis 2</span>
    <span><b style="background:var(--a3)"></b>Axis 3 (planned)</span>
    <span><b style="background:var(--pwr)"></b>Encoder supply</span>
    <span><b style="background:var(--gnd)"></b>Ground</span>
    <span><b style="background:var(--pad)"></b>Unused pin</span>
  </div>

  <div class="tables">
__TABLES__
  </div>

  <section class="notes">
    <h2>Before powering up</h2>
    <ul>
      <li>Each Mini's power input goes to the 12 V motor supply, never to the Nucleo. Motor phases go to that Mini's three outputs.</li>
      <li>Fit a 10 kΩ pull-down from each Mini EN to GND so the drivers stay off during reset.</li>
      <li>Tie every Mini ground and encoder ground to the Nucleo GND. Any GND pin works; the tags show a convenient one per axis.</li>
      <li>The AS5600 encoders run on 3V3. The GM5208's AS5048A runs on 5 V; its PWM pin PA15 is 5 V tolerant.</li>
      <li class="warnli">CN9-15 (D71) is wired to PE9, the same pin as axis 1 IN1 on CN10-4. Leave it unconnected.</li>
      <li>Axis 3's SCL (PA8) is only on the male ST morpho header CN12, pin 23, on the right board edge.</li>
    </ul>
  </section>

  <footer>Pin positions and names: ST UM2407 Rev 6 (STM32H7 Nucleo-144, MB1364), Figure 16 and Tables 18–22. Pin functions per axis: <span class="mono">include/board_config.h</span> and <span class="mono">WIRING.md</span>.</footer>
</div>

<script>
(() => {
  const svg = document.querySelector('.diagram svg');
  const chips = [...document.querySelectorAll('.chip')];
  const pins = [...svg.querySelectorAll('.pin')];
  function show(group) {
    chips.forEach(c => c.setAttribute('aria-pressed', String(c.dataset.group === group)));
    svg.classList.toggle('filtered', group !== 'all');
    pins.forEach(p => p.classList.toggle('on', group === 'all' || p.dataset.group === group ||
      (p.dataset.group === 'pwr' || p.dataset.group === 'gnd')));
    document.querySelectorAll('.axis').forEach(s => s.style.opacity = group === 'all' || s.dataset.group === group ? '' : '.45');
  }
  chips.forEach(c => c.addEventListener('click', () => show(c.dataset.group)));
  document.querySelectorAll('tbody tr').forEach(tr => {
    const pin = document.getElementById('p-' + tr.dataset.pin);
    if (!pin) return;
    tr.addEventListener('mouseenter', () => pin.classList.add('hot'));
    tr.addEventListener('mouseleave', () => pin.classList.remove('hot'));
  });
})();
</script>
'''

out = PAGE.replace('__SVG__', board_svg()).replace('__TABLES__', tables_html())
with open(sys.argv[1], 'w', encoding='utf-8') as f:
    f.write(out)
print('wrote', sys.argv[1], len(out), 'bytes')
