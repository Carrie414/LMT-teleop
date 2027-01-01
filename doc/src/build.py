"""由 HTML 源生成两份 PDF。正文在 plan_v7.html、guide_v6.html，样式在 style.css，可以直接编辑。

  python3 doc/src/build.py            # 需要 Chrome 或 Chromium，以及 Noto Sans CJK SC 字体

{{map}}、{{routes}}、{{order}} 由程序里的地图和推荐规则算出，不手写；界面截图在 doc/media。
有一页放不下时会报错退出，不会悄悄裁掉内容。
"""
import html
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'src/tactile_explorer'))
from tactile_explorer.maps import MATERIAL_CELL, MATERIAL_WORD, load_board  # noqa: E402
from tactile_explorer.route_planner import RoutePlanner  # noqa: E402
from tactile_explorer.session import fmt  # noqa: E402

DOCS = {'plan_v7.html': ('LMT_项目方案_精简版_v7.pdf', '项目执行方案'), 'guide_v6.html': ('LMT_项目说明_v6.pdf', '项目说明')}
DATE = '2027.01.02 修订'
FILL = {'H': '#b9dfc4', 'M': '#f7cf9a', 'S': '#e79a92'}
STYLE = (('#0b57d0', 'circle'), ('#8036b0', 'rect'), ('#c05a10', 'tri'))
S = 40


def grid(cells, route=None, style=None, target=None, labels=True, width='58mm'):
    """cells：{格子: (底色, 文字)}。"""
    out = [f'<svg viewBox="-22 -20 {5 * S + 26} {5 * S + 24}" style="width:{width}" font-family="Noto Sans CJK SC">']
    for i in range(5):
        out.append(f'<text x="{i * S + S / 2}" y="-6" font-size="11" text-anchor="middle" fill="#536577">{"ABCDE"[i]}</text>'
                   f'<text x="-11" y="{i * S + S / 2 + 4}" font-size="11" text-anchor="middle" fill="#536577">{i + 1}</text>')
    for r in range(5):
        for c in range(5):
            fill, text = cells.get((r, c), ('#e8eff1', ''))
            out.append(f'<rect x="{c * S + 1}" y="{r * S + 1}" width="{S - 2}" height="{S - 2}" fill="{fill}"/>')
            if labels and text:
                out.append(f'<text x="{c * S + S / 2}" y="{r * S + S / 2 + 5}" font-size="14" font-weight="700" '
                           f'text-anchor="middle" fill="#17324d">{text}</text>')
    if route:
        color, shape = style
        points = [(c * S + S / 2, r * S + S / 2) for r, c in route]
        out.append(f'<polyline points="{" ".join(f"{x},{y}" for x, y in points)}" fill="none" stroke="{color}" stroke-width="2.5"/>')
        for x, y in points:
            out.append({'circle': f'<circle cx="{x}" cy="{y}" r="5.5" fill="{color}"/>',
                        'rect': f'<rect x="{x - 5}" y="{y - 5}" width="10" height="10" fill="{color}"/>',
                        'tri': f'<path d="M{x} {y - 7}l7 12h-14z" fill="{color}"/>'}[shape])
    if target:
        out.append(f'<rect x="{target[1] * S + 2}" y="{target[0] * S + 2}" width="{S - 4}" height="{S - 4}" fill="none" '
                   f'stroke="#0b57d0" stroke-width="3"/>')
    return ''.join(out) + '</svg>'


def figures():
    board = load_board(2)
    cells = {(r, c): (FILL[board.material((r, c))], board.material((r, c))) for r in range(5) for c in range(5)}
    cells[board.start], cells[board.goal] = (FILL['H'], 'H 起'), (FILL['H'], 'H 终')
    planner, known, probe = RoutePlanner(board.start, board.goal), {board.start: (FILL['H'], '')}, board.start
    counts, order, routes, clock = [planner.stats().remaining], [], '', 0.0
    while not planner.hard_path():
        options = planner.options(probe)
        if len(order) == 2:
            parts = []
            for i, (o, style, name) in enumerate(zip(options, STYLE, ('圆点', '方块', '三角'))):
                parts.append(f'<div><b style="color:{style[0]}">0{i + 1} {name} / 先按 {fmt(o.cell)}</b>'
                             f'<div class="note">待测 {o.unknown} 格 · {o.steps} 步 · 约 {o.seconds:.0f} 秒</div>'
                             f'{grid(dict(known), o.route, style, o.cell, False, "54mm")}</div>')
            routes = f'<div class="row">{"".join(parts)}</div>'
        cell = options[0].cell
        material = board.material(cell)
        clock += ((cell[0] - probe[0]) ** 2 + (cell[1] - probe[1]) ** 2) ** .5 * .8 + 4
        planner.cells[cell], known[cell], probe = MATERIAL_CELL[material], (FILL[material], ''), cell
        order.append(f'{fmt(cell)} {MATERIAL_WORD[material]}')
        if planner.stats().remaining != counts[-1]:
            counts.append(planner.stats().remaining)
    return {'map': grid(cells), 'routes': routes, 'order': '、'.join(order), 'presses': str(len(order)),
            'counts': ' → '.join(map(str, counts)), 'final': ' → '.join(fmt(c) for c in planner.hard_path()),
            'materials': ' / '.join(board.materials)}


def build(source, target, title, values, chrome):
    body = (HERE / source).read_text(encoding='utf-8')
    for k, v in values.items():
        body = body.replace('{{' + k + '}}', v)
    lost = re.findall(r'{{\w+}}', body)
    if lost:
        raise SystemExit(f'{source} 里有没有替换的占位：{lost}')
    pages = body.split('<!-- page -->')[1:]
    out = []
    for i, page in enumerate(pages, 1):
        out.append(f'<section class="page"><div class="top"><b>LMT &nbsp;/&nbsp; TACTILE INTERNET LAB</b><span>{title} &nbsp;/&nbsp; '
                   f'{DATE}</span></div><div class="body">{page}</div><div class="foot"><span>P-F 双边遥操作 &nbsp;/&nbsp; '
                   f'Carrie414/LMT-teleop &nbsp;·&nbsp; feature/step-press</span><b>{i:02d} / {len(pages):02d}</b></div></section>')
    check = ('<script>document.title=[...document.querySelectorAll(".page")].map((p,i)=>{const b=p.querySelector(".body").'
             'getBoundingClientRect().bottom,f=p.querySelector(".foot").getBoundingClientRect().top;'
             'return b>f-4?"OVER"+(i+1)+":"+Math.round(b-f):""}).join(" ").trim()||"OK"</script>')
    page = (f'<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><title>{html.escape(target[:-4])}</title>'
            f'<style>{(HERE / "style.css").read_text(encoding="utf-8")}</style></head><body>{"".join(out)}@CHECK@</body></html>')
    with tempfile.NamedTemporaryFile('w', suffix='.html', dir=HERE, delete=False, encoding='utf-8') as f:
        f.write(page.replace("@CHECK@", check))
    temp = Path(f.name)
    try:
        args = [chrome, '--headless', '--no-sandbox', '--disable-gpu']
        dom = subprocess.run([*args, '--virtual-time-budget=5000', '--dump-dom', temp.as_uri()], capture_output=True, text=True).stdout
        state = re.search(r'<title>(.*?)</title>', dom)
        if not state or state[1] != 'OK':
            raise SystemExit(f'{source} 有页面放不下：{state and state[1]}')
        temp.write_text(page.replace("@CHECK@", ""), encoding='utf-8')
        subprocess.run([*args, '--no-pdf-header-footer', f'--print-to-pdf={HERE.parent / target}', temp.as_uri()], check=True,
                       capture_output=True)
    finally:
        temp.unlink()
    print(f'{target}：{len(pages)} 页')


if __name__ == '__main__':
    browser = next(filter(None, map(shutil.which, ('google-chrome', 'chromium', 'chromium-browser', 'chrome'))), None)
    if not browser:
        raise SystemExit('找不到 Chrome 或 Chromium')
    found = figures()
    for name, (pdf, heading) in DOCS.items():
        build(name, pdf, heading, found, browser)
