"""Generate docs/teensy41-wiring.html: Teensy 4.1 pinout and three-Mini harness.

Pins match include/board_config.h (Teensy rig). Teensy 4.1 edge layout, USB at
the top: left GND,0..12,3.3V,24..32; right VIN,GND,3.3V,23..13,GND,41..33
(PJRC pinout card). Pins 0-23 sit where they do on a Teensy 4.0.
Usage: python tools/make_teensy_wiring.py docs/teensy41-wiring.html
"""
import html
import sys

LEFT = [('GND', 'gnd', 'GND rail'), ('0', None, ''), ('1', None, ''),
        ('2', 'a1', 'Mini 1 IN1'), ('3', 'a1', 'Mini 1 IN2'), ('4', 'a1', 'Mini 1 IN3'),
        ('5', 'a2', 'Mini 2 IN1'), ('6', 'a2', 'Mini 2 IN2'), ('7', 'a3', 'Mini 3 IN1'),
        ('8', 'a3', 'Mini 3 IN2'), ('9', 'a2', 'Mini 2 IN3'), ('10', 'a1', 'Mini 1 EN'),
        ('11', 'a2', 'Mini 2 EN'), ('12', 'a3', 'Mini 3 EN'), ('3.3V', 'pwr', '2nd 3.3 V')] + [(str(n), None, '') for n in range(24, 33)]
RIGHT = [('VIN', 'warn', 'leave open'), ('GND', 'gnd', 'GND rail'), ('3.3V', 'pwr', '3.3 V rail'),
         ('23', None, ''), ('22', 'a3', 'Mini 3 IN3'), ('21', None, ''), ('20', None, ''),
         ('19', 'a3', 'AS5600 SCL'), ('18', 'a3', 'AS5600 SDA'), ('17', None, ''), ('16', None, ''),
         ('15', 'a2', 'Joint GM5208 white'), ('14', 'a1', 'Base GM5208 white'), ('13', None, ''),
         ('GND', 'gnd', '3rd GND')] + [(str(n), None, '') for n in range(41, 32, -1)]

AXES = [
    ('a1', 'Axis 1 · base · Mini 1 → GM5208-12', 'AS5048A encoder, PWM lead', [
        ('Mini 1 IN1', 'pin 2', 'FlexPWM4_2 A'), ('Mini 1 IN2', 'pin 3', 'FlexPWM4_2 B'),
        ('Mini 1 IN3', 'pin 4', 'FlexPWM2_0 A'), ('Mini 1 EN', 'pin 10', '+ 10 kΩ to GND'),
        ('Mini 1 GND (signal header)', 'GND rail', ''),
        ('Mini 1 + / −', '20 V supply + / −', ''), ('Mini 1 M1 M2 M3', 'base GM5208 phases', 'any order'),
        ('Encoder red', '3.3 V rail', 'not 5 V'), ('Encoder black', 'GND rail', ''),
        ('Encoder white (PWM)', 'pin 14', 'GPIO interrupt')]),
    ('a2', 'Axis 2 · first joint · Mini 2 → GM5208-12', 'AS5048A encoder, PWM lead', [
        ('Mini 2 IN1', 'pin 5', 'FlexPWM2_1 A'), ('Mini 2 IN2', 'pin 6', 'FlexPWM2_2 A'),
        ('Mini 2 IN3', 'pin 9', 'FlexPWM2_2 B'), ('Mini 2 EN', 'pin 11', '+ 10 kΩ to GND'),
        ('Mini 2 GND (signal header)', 'GND rail', ''),
        ('Mini 2 + / −', '20 V supply + / −', ''), ('Mini 2 M1 M2 M3', 'joint GM5208 phases', 'any order'),
        ('Encoder red', '3.3 V rail', 'not 5 V'), ('Encoder black', 'GND rail', ''),
        ('Encoder white (PWM)', 'pin 15', 'GPIO interrupt')]),
    ('a3', 'Axis 3 · second joint · Mini 3 → FIT1036', 'AS5600 encoder over I2C (Wire)', [
        ('Mini 3 IN1', 'pin 7', 'FlexPWM1_3 B'), ('Mini 3 IN2', 'pin 8', 'FlexPWM1_3 A'),
        ('Mini 3 IN3', 'pin 22', 'FlexPWM4_0 A'), ('Mini 3 EN', 'pin 12', '+ 10 kΩ to GND'),
        ('Mini 3 GND (signal header)', 'GND rail', ''),
        ('Mini 3 + / −', '20 V supply + / −', ''), ('Mini 3 M1 M2 M3', 'FIT1036 phase wires', 'any order'),
        ('AS5600 VCC', '3.3 V rail', ''), ('AS5600 GND', 'GND rail', ''),
        ('AS5600 SDA', 'pin 18', 'Wire SDA'), ('AS5600 SCL', 'pin 19', 'Wire SCL')]),
]

PITCH, TOP = 30, 112
LX, RX = 322, 478
CH = 6.4  # mono advance at 11px


def esc(s):
    return html.escape(s, quote=True)


def pin(col, i, name, group, dest):
    x = LX if col == 'L' else RX
    y = TOP + i * PITCH
    sq = name in ('GND',) and i == 0
    pad = (f'<rect x="{x - 7}" y="{y - 7}" width="14" height="14" rx="2" class="pad"/>' if sq
           else f'<circle cx="{x}" cy="{y}" r="7" class="pad"/>')
    cls = f'pin {group}' if group else 'pin free'
    ring = f'<circle cx="{x}" cy="{y}" r="10" class="ring"/>' if group and group != 'warn' else ''
    if col == 'L':
        num = f'<text x="{x + 16}" y="{y + 4}" class="num">{esc(name)}</text>'
        tagx2 = 288
        tag = ''
        if dest:
            w = len(dest) * CH + 16
            tag = (f'<rect x="{tagx2 - w:.1f}" y="{y - 10}" width="{w:.1f}" height="20" rx="10" class="tag"/>'
                   f'<text x="{tagx2 - w / 2:.1f}" y="{y + 4}" text-anchor="middle" class="tagtxt">{esc(dest)}</text>')
    else:
        num = f'<text x="{x - 16}" y="{y + 4}" text-anchor="end" class="num">{esc(name)}</text>'
        tagx = 512
        tag = ''
        if dest:
            w = len(dest) * CH + 16
            tag = (f'<rect x="{tagx:.1f}" y="{y - 10}" width="{w:.1f}" height="20" rx="10" class="tag"/>'
                   f'<text x="{tagx + w / 2:.1f}" y="{y + 4}" text-anchor="middle" class="tagtxt">{esc(dest)}</text>')
    return f'<g class="{cls}" data-group="{group or "none"}"><title>{esc(name + (" → " + dest if dest else ""))}</title>{pad}{ring}{num}{tag}</g>'


def teensy_svg():
    w, h = 800, 900
    rows = len(LEFT)
    parts = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="Teensy 4.0 top view with the pin assignments for three SimpleFOC Minis">',
             f'<rect x="300" y="62" width="200" height="{TOP + (rows - 1) * PITCH - 40}" rx="10" class="pcb"/>',
             '<rect x="368" y="42" width="64" height="40" rx="5" class="usb"/>',
             '<text x="400" y="30" text-anchor="middle" class="silk">USB to laptop (power + console)</text>',
             '<rect x="360" y="250" width="80" height="80" rx="4" class="mcu"/>',
             '<text x="400" y="294" text-anchor="middle" class="mcutxt">i.MX RT1062</text>',
             f'<path d="M302,{TOP + 13.5 * PITCH} H498" class="cut"/>',
             f'<text x="400" y="{TOP + rows * PITCH + 26}" text-anchor="middle" class="boardname">Teensy 4.1 · top view · USB end up</text>']
    for i, (name, group, dest) in enumerate(LEFT):
        parts.append(pin('L', i, name, group, dest))
    for i, (name, group, dest) in enumerate(RIGHT):
        parts.append(pin('R', i, name, group, dest))
    parts.append('</svg>')
    return '\n'.join(parts)


def harness_svg():
    # Columns: Teensy | Minis | motors+encoders; supply on top, rails at the bottom.
    def box(x, y, w, h, cls, title, sub=''):
        s = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" class="{cls}"/>'
        s += f'<text x="{x + w / 2}" y="{y + (h / 2 if not sub else h / 2 - 6)}" text-anchor="middle" class="btitle">{esc(title)}</text>'
        if sub:
            s += f'<text x="{x + w / 2}" y="{y + h / 2 + 12}" text-anchor="middle" class="bsub">{esc(sub)}</text>'
        return s

    def line(x1, y1, x2, y2, cls, label='', lx=None, ly=None):
        s = f'<path d="M{x1},{y1} L{x2},{y2}" class="wire {cls}"/>'
        if label:
            s += f'<text x="{lx if lx is not None else (x1 + x2) / 2}" y="{ly if ly is not None else (y1 + y2) / 2 - 6}" text-anchor="middle" class="wlabel">{esc(label)}</text>'
        return s

    rows = [('a1', 'Mini 1 · base', 'GM5208 (base)', 'AS5048A · PWM'), ('a2', 'Mini 2 · joint 1', 'GM5208 (joint 1)', 'AS5048A · PWM'),
            ('a3', 'Mini 3 · joint 2', 'FIT1036 (joint 2)', 'AS5600 · I2C')]
    out = ['<svg viewBox="0 0 900 560" role="img" aria-label="Harness: Teensy signals to three Minis, Minis to motors, encoders back to the Teensy, 20 V supply to the Minis, shared ground">',
           box(330, 14, 240, 44, 'supply', '20 V motor supply', '+ and − to every Mini')]
    out.append(box(24, 150, 150, 170, 'teensy', 'Teensy 4.1', 'USB from laptop'))
    for i, (g, mini, motor, enc) in enumerate(rows):
        y = 92 + i * 116
        out.append(box(330, y, 160, 64, f'mini {g}', mini, 'SimpleFOC Mini v1'))
        out.append(box(640, y - 6, 150, 46, f'motor {g}', motor))
        out.append(box(640, y + 44, 150, 30, f'enc {g}', enc))
        out.append(line(174, 190 + i * 22, 330, y + 32, g, 'IN1–3 · EN · GND' if i == 0 else ''))
        out.append(line(490, y + 20, 640, y + 17, g, 'M1 M2 M3' if i == 0 else ''))
        ch = 412 + i * 9
        out.append(f'<path d="M640,{y + 59} H{612 - i * 9} V{ch} H{200 + i * 9} V{262 + i * 16} H174" class="wire {g} dash"/>')
        out.append(f'<path d="M316,{y + 50} H330" class="wire power"/>')
    out.append('<path d="M330,36 H316 V374" class="wire power"/>')
    out.append('<text x="306" y="80" class="wlabel" text-anchor="end">20 V +/−</text>')
    out.append('<text x="420" y="448" class="wlabel" text-anchor="middle">encoder returns (dashed)</text>')
    out.append(box(24, 480, 250, 44, 'rail', '3.3 V rail', 'all three encoders'))
    out.append(box(300, 480, 290, 44, 'rail', 'GND rail', 'Minis, encoders, supply −'))
    out.append(line(70, 320, 70, 480, 'pwr-wire'))
    out.append(f'<path d="M140,320 V462 H445 V480" class="wire gnd-wire"/>')
    out.append('</svg>')
    return '\n'.join(out)


def tables():
    out = []
    for g, title, sub, rows in AXES:
        body = ''.join(f'<tr><td>{esc(a)}</td><td>{esc(b)}</td><td class="note">{esc(c)}</td></tr>' for a, b, c in rows)
        out.append(f'<section class="card {g}"><h3><i></i>{esc(title)}</h3><p class="sub">{esc(sub)}</p>'
                   f'<table class="stack"><thead><tr><th>From</th><th>To</th><th>Note</th></tr></thead><tbody>{body}</tbody></table></section>')
    return '\n'.join(out)


PAGE = '''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Teensy Gimbal Wiring</title>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@500;600&family=IBM+Plex+Sans+Condensed:wght@600&family=IBM+Plex+Sans:wght@400;500;600&display=swap">
<style>
/* VOICE: bench sheet, calm and exact. IDEA: a harness drawing taped beside the board.
   PICTURE: Teensy 4.0 top view with a tag on every wired pin, then the harness.
   COLOUR and TYPE: one colour per axis on a neutral ground; Plex Sans, Plex Mono for pin tags.
   LAYOUT: board first, harness second, wire lists last, notes at the end. */
:root{color-scheme:light dark;
 --bg:light-dark(#eef1f0,#111619);--ink:light-dark(#1b2227,#e3e9eb);--muted:light-dark(#5b676d,#98a5aa);
 --line:light-dark(#cdd5d5,#2c3539);--card:light-dark(#fff,#182024);
 --pcb:light-dark(#1f5f3a,#1b4a30);--pcbedge:light-dark(#164a2c,#0f2f1e);--pad:#d4b04a;--silk:light-dark(#4f5b61,#8b989e);
 --a1:light-dark(#2563c7,#5b93f0);--a2:light-dark(#d0621f,#f0884a);--a3:light-dark(#1f8a63,#3fbf8c);
 --pwr:light-dark(#c0392b,#ef6b5d);--gnd:light-dark(#4b5560,#8d99a3);--warn:light-dark(#9a6a10,#e0a83a);--tagink:light-dark(#fff,#0d1214)}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 "IBM Plex Sans",system-ui,sans-serif;overflow-x:clip}
.wrap{max-width:1180px;margin:0 auto;padding:28px max(16px,4vw) 56px;display:grid;gap:22px}
h1{font:600 clamp(30px,4vw,44px)/1.05 "IBM Plex Sans Condensed","IBM Plex Sans",sans-serif;margin:0;text-wrap:balance}
h2{font:600 22px/1.2 "IBM Plex Sans Condensed","IBM Plex Sans",sans-serif;margin:0 0 6px}
.lede{margin:8px 0 0;color:var(--muted);max-width:70ch}
.scroll{overflow-x:auto}
.fig svg{display:block;width:100%;min-width:680px;height:auto}
.pcb{fill:var(--pcb);stroke:var(--pcbedge);stroke-width:2}.usb{fill:#b9c0c4;stroke:#7d868b}
.mcu{fill:#1d1f22;stroke:#3a3e43}.mcutxt{fill:#9aa3a8;font:500 11px "IBM Plex Mono",monospace}
.silk{fill:var(--silk);font:12px "IBM Plex Sans",sans-serif}.boardname{fill:var(--ink);font:600 15px "IBM Plex Sans Condensed",sans-serif}
.cut{stroke:#a9c4b3;stroke-width:1.5;stroke-dasharray:5 4;fill:none}.pad{fill:var(--pad)}.num{fill:#f4f7f5;font:600 13px "IBM Plex Mono",monospace}.free .num{fill:#a9c4b3;font-weight:500}
.ring{fill:none;stroke-width:3}.tag{stroke:none}.tagtxt{fill:var(--tagink);font:600 11px "IBM Plex Mono",monospace}
.a1 .ring{stroke:var(--a1)}.a1 .tag{fill:var(--a1)}.a2 .ring{stroke:var(--a2)}.a2 .tag{fill:var(--a2)}
.a3 .ring{stroke:var(--a3)}.a3 .tag{fill:var(--a3)}.pwr .ring{stroke:var(--pwr)}.pwr .tag{fill:var(--pwr)}
.gnd .ring{stroke:var(--gnd)}.gnd .tag{fill:var(--gnd)}.warn .tag{fill:none;stroke:var(--warn);stroke-width:1.5}.warn .tagtxt{fill:var(--warn)}
.btitle{fill:var(--ink);font:600 14px "IBM Plex Sans Condensed",sans-serif}.bsub{fill:var(--muted);font:12px "IBM Plex Sans",sans-serif}
.supply,.teensy,.rail{fill:var(--card);stroke:var(--line);stroke-width:1.5}
.mini,.motor,.enc{fill:var(--card);stroke-width:2}
.mini.a1,.motor.a1,.enc.a1{stroke:var(--a1)}.mini.a2,.motor.a2,.enc.a2{stroke:var(--a2)}.mini.a3,.motor.a3,.enc.a3{stroke:var(--a3)}
.wire{fill:none;stroke-width:2.5}.wire.a1{stroke:var(--a1)}.wire.a2{stroke:var(--a2)}.wire.a3{stroke:var(--a3)}
.wire.dash{stroke-dasharray:6 5;stroke-width:2}.wire.power{stroke:var(--pwr);stroke-width:2}
.wire.pwr-wire{stroke:var(--pwr)}.wire.gnd-wire{stroke:var(--gnd)}
.wlabel{fill:var(--muted);font:500 12px "IBM Plex Sans",sans-serif}
.legend{display:flex;flex-wrap:wrap;gap:6px 18px;color:var(--muted);font-size:14px}
.legend b{display:inline-block;width:12px;height:12px;border-radius:50%;margin-right:6px;vertical-align:-1px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,330px),1fr));gap:16px;align-items:start}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px}
.card h3{margin:0;font:600 17px/1.25 "IBM Plex Sans Condensed",sans-serif;display:flex;gap:8px;align-items:center}
.card h3 i{width:12px;height:12px;border-radius:50%;flex:none}
.card.a1 h3 i{background:var(--a1)}.card.a2 h3 i{background:var(--a2)}.card.a3 h3 i{background:var(--a3)}
.sub{margin:2px 0 10px;color:var(--muted);font-size:14px}
table{border-collapse:collapse;width:100%;font-size:14px}
th{text-align:left;color:var(--muted);font-weight:600;font-size:13px;padding:4px 6px;border-bottom:1px solid var(--line)}
td{padding:5px 6px;border-bottom:1px solid var(--line);vertical-align:top}tr:last-child td{border-bottom:0}
td:nth-child(2){font-family:"IBM Plex Mono",monospace;font-size:13px;white-space:nowrap}
.note{color:var(--muted);font-size:13px}
.notes{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px 20px}
.notes ul{margin:0;padding-left:1.2em;display:grid;gap:6px;max-width:82ch}
.notes .hot{color:var(--pwr);font-weight:600}
footer{color:var(--muted);font-size:13px}
@media(max-width:600px){table{font-size:13px}.stack thead{display:none}.stack tr{display:grid;padding-block:10px}.stack td{display:flow-root;border:0;padding:3px 0;padding-inline-start:5.5em;text-align:start;white-space:normal}.stack td::before{content:attr(data-l);float:inline-start;width:5em;margin-inline-start:-5.5em;color:var(--muted)}.stack td:empty{display:none}}
</style></head><body>
<div class="wrap">
<header>
<h1>Teensy 4.1 three-axis gimbal wiring</h1>
<p class="lede">Three SimpleFOC Mini v1 drivers: Mini 1 runs the base GM5208-12 and Mini 2 the first-joint GM5208-12, whose AS5048A encoders send a PWM pulse to a Teensy GPIO; Mini 3 runs the second-joint DFRobot FIT1036 with its AS5600 on I2C. Every wired pin carries a tag naming where its wire goes. The dashed line marks where a Teensy 4.0 ends; pins 0–23 sit in the same places on both boards.</p>
</header>
<div class="legend"><span><b style="background:var(--a1)"></b>Axis 1 · base · GM5208</span><span><b style="background:var(--a2)"></b>Axis 2 · first joint · GM5208</span><span><b style="background:var(--a3)"></b>Axis 3 · second joint · FIT1036</span><span><b style="background:var(--pwr)"></b>3.3 V</span><span><b style="background:var(--gnd)"></b>Ground</span><span><b style="background:var(--pad)"></b>Unused</span></div>
<div class="scroll fig">__TEENSY__</div>
<section><h2>Harness</h2><p class="sub">Signals go from the Teensy to each Mini, phases from each Mini to its motor, and each encoder back to the Teensy (dashed). The 20 V supply feeds only the Minis.</p>
<div class="scroll fig">__HARNESS__</div></section>
<section><h2>Wire lists</h2><div class="cards">__TABLES__</div></section>
<section class="notes"><h2>Before powering up</h2><ul>
<li class="hot">Teensy 4.1 pins are 3.3 V only. Power both GM5208 encoders (red) from 3.3 V, not 5 V: their PWM output swings to their supply, and 5 V on pin 14 or 15 can damage the Teensy.</li>
<li>Tie every Mini's signal-header GND to the Teensy GND rail. Without it the Minis cannot read IN or EN, and the motors don't move.</li>
<li>Leave each Mini's 3.3 V pin unconnected: it is the driver chip's own regulator output.</li>
<li>Fit a 10 kΩ pull-down from each Mini EN to GND so the motors stay off while the Teensy boots or reprograms.</li>
<li>The Teensy 4.1 has two 3.3 V pins (right side near the top, left side just below pin 12) and three GNDs (two near the top, one on the right just below pin 13). Use them or a breadboard rail; the three encoders draw about 40 mA in total.</li>
<li>Leave VIN open; the Teensy runs from USB. Never feed the 20 V motor supply to the Teensy.</li>
<li>Phase order does not matter; calibrate each axis after wiring (it sweeps the rotor about ±50° on a GM5208, ±33° on the FIT1036).</li>
<li>Free pins: 0, 1, 13 (LED), 16, 17, 20, 21, 23 and 24–41.</li>
</ul></section>
<footer>Pins: include/board_config.h (Teensy section, shared by the 4.0 and 4.1). FlexPWM channels from the Teensy core pwm.c table; each axis uses its own timer submodules for synchronized center-aligned PWM. Regenerate with tools/make_teensy_wiring.py.</footer>
</div>
<script>new MutationObserver(()=>{for(const c of document.querySelectorAll('.stack td:not([data-l])')){let i=0,p=c;while(p=p.previousElementSibling)i+=p.colSpan;c.dataset.l=c.closest('table').rows[0].cells[i]?.textContent||''}}).observe(document,{childList:true,subtree:true})</script>
</body></html>
'''

out = PAGE.replace('__TEENSY__', teensy_svg()).replace('__HARNESS__', harness_svg()).replace('__TABLES__', tables())
with open(sys.argv[1], 'w', encoding='utf-8') as f:
    f.write(out)
print('wrote', sys.argv[1], len(out))
