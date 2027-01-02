"""RViz 里的棋盘、小车和信息栏。只负责显示，单独一个进程：画图再慢也不影响探索节点的计时和测量。

RViz 三维文字不能有空格、只能居中，排不整齐。这里把棋盘和信息栏画成图片，贴在三维场景里。画面上的文字一律用英文。
  订阅：/explore/state（整局快照，结束之前不含真值）、/explore/text（当前提示）、/explore/markers（只取板的位置）
  发布：/explore/board
"""
import functools
import io
import json
import math
import os

from PIL import Image, ImageDraw, ImageFont

from .geometry import BoardFrame
from .view import ROUTE_STYLE, STATE_COLOR
from .planner import Cell

FONTS = ('/usr/share/fonts/opentype/noto/NotoSansCJK-{}.ttc', '/usr/share/fonts/truetype/noto/NotoSansCJK-{}.ttc')
INK, MUTED, LINE, PAPER = (23, 50, 77), (92, 110, 128), (221, 226, 232), (255, 255, 255)
BLUE, GREEN, ORANGE, RED, GRAY = (24, 90, 219), (11, 122, 75), (217, 119, 6), (190, 38, 30), (90, 104, 120)
ROUTES = [tuple(round(255 * v) for v in c) for c in ROUTE_STYLE]
WORD = {'HARD': 'HARD', 'MEDIUM': 'MED', 'SOFT': 'SOFT', 'PENDING': 'CHECK'}
FAILED = {'no_path': 'No passable route', 'stuck': 'Car entered a blocked cell', 'false_pass': 'Crossed a blocked cell',
          'cut_off': 'Route back is cut off', 'timeout': 'Time limit exceeded', 'fault': 'Robot stop: check the robot'}
TRUTH = {'H': (46, 150, 84), 'M': (247, 158, 33), 'S': (230, 77, 64)}
CAR, CAR_BAD = (1.0, 0.80, 0.05), (0.80, 0.10, 0.10)
PX = 200                 # 棋盘图片每格的像素
EDGE = 0.08              # 棋盘四周的边，以格宽为单位
PANEL = (900, 1032)      # 信息栏图片；高度与棋盘相同
GAP = 0.25               # 棋盘与信息栏的间隔（格宽）


@functools.lru_cache(maxsize=None)
def font(size, bold=False):
    for path in FONTS:
        try:
            return ImageFont.truetype(path.format('Bold' if bold else 'Regular'), size, index=2)     # 2 = 简体
        except OSError:
            continue
    return ImageFont.load_default(size)


def rgb(color):
    return tuple(round(255 * v) for v in color)


# ---------------- 棋盘 ----------------
def board_key(v):
    """棋盘图片由哪些内容决定：不变就不重画。"""
    return json.dumps([v['cells'], [(o['rank'], o['route']) for o in v['options']], v['confirmed_route'], v['car_trail'],
                       v['finished'], (v['final'] or {}).get('truth')], ensure_ascii=False)


def draw_board(v):
    """俯视的棋盘，第 1 行在上、A 列在左。先画两倍大再缩小，线条更平滑。"""
    n, k = v['n'], PX * 2
    size = round((n + 2 * EDGE) * k)
    img = Image.new('RGB', (size, size), (52, 64, 78))
    d = ImageDraw.Draw(img, 'RGBA')

    def at(row, col):        # 格心
        return (EDGE + col + 0.5) * k, (EDGE + row + 0.5) * k

    for c in v['cells']:
        x, y = at(*c['cell'])
        h = 0.475 * k
        d.rounded_rectangle((x - h, y - h, x + h, y + h), 0.07 * k, fill=rgb(c['color']))
        if c['pending']:     # 待确认：斜线
            for s in (-0.5, 0.0, 0.5):
                a, b = max(-h, s * k - h), min(h, s * k + h)
                d.line((x + a, y + a - s * k, x + b, y + b - s * k), fill=(110, 80, 0, 150), width=round(0.025 * k))
    if v['confirmed_route']:
        path(d, [at(*c) for c in v['confirmed_route']], (11, 90, 56, 170), 0.20 * k)
    elif not v['finished']:
        for o in reversed(v['options']):        # 首选粗而实，备选细而淡；错开画
            i = o['rank'] - 1
            s = (0, -0.11, 0.11)[i] * k
            points = [(x + s, y + s) for x, y in (at(*c) for c in o['route'])]
            path(d, points, (*ROUTES[i], 255 if i == 0 else 165), (0.055 if i == 0 else 0.028) * k)
            for p in points[1:]:
                mark(d, i, p, (0.065 if i == 0 else 0.05) * k)
    for a, b in zip(v['car_trail'], v['car_trail'][1:]):       # 走过的路：白底橙箭头
        arrow(d, at(*a), at(*b), k)
    for c in v['cells']:
        x, y = at(*c['cell'])
        if c['recommended'] and not v['finished']:
            h = 0.465 * k
            d.rounded_rectangle((x - h, y - h, x + h, y + h), 0.07 * k, outline=(255, 255, 255), width=round(0.085 * k))
            d.rounded_rectangle((x - h, y - h, x + h, y + h), 0.07 * k, outline=BLUE, width=round(0.06 * k))
        ink = (255, 255, 255) if sum(c['color']) < 1.9 and c['state'] != 'UNKNOWN' else INK
        d.text((x - 0.42 * k, y - 0.42 * k), c['name'], ink, font(round(0.19 * k), True))
        if c['state'] in WORD:
            d.text((x + 0.42 * k, y - 0.39 * k), WORD[c['state']], ink, font(round(0.105 * k), True), anchor='ra')
        if c['text'] != '--':
            d.text((x - 0.42 * k, y + 0.43 * k), c['text'].replace('>=', '≥'), ink, font(round(0.20 * k), True), anchor='ld')
        if c['count'] > 1:
            d.text((x + 0.42 * k, y + 0.43 * k), f"x{c['count']}", ink, font(round(0.14 * k)), anchor='rd')
        for cell, word, color in ((v['start'], 'START', GRAY), (v['goal'], 'GOAL', RED)):
            if tuple(cell) == tuple(c['cell']):
                f = font(round(0.11 * k), True)
                left = x + 0.07 * k
                d.rounded_rectangle((left, y + 0.21 * k, left + 0.36 * k, y + 0.42 * k), 0.05 * k, fill=color)
                d.text((left + 0.18 * k, y + 0.315 * k), word, (255, 255, 255), f, anchor='mm')
    truth = (v['final'] or {}).get('truth') if v['finished'] else None
    if truth:                # 结束后才公布：右侧小方块
        for r, row in enumerate(truth):
            for c, m in enumerate(row):
                x, y = at(r, c)
                d.rounded_rectangle((x + 0.24 * k, y - 0.10 * k, x + 0.42 * k, y + 0.08 * k), 0.03 * k,
                                    fill=TRUTH.get(m, GRAY), outline=(255, 255, 255), width=round(0.02 * k))
    return img.resize((size // 2, size // 2), Image.LANCZOS)


def path(d, points, color, width):
    if len(points) > 1:
        d.line(points, fill=color, width=round(width), joint='curve')


def mark(d, i, p, r):
    """01 圆点，02 方块，03 三角，与游戏窗口相同。"""
    x, y = p
    if i == 0:
        d.ellipse((x - r, y - r, x + r, y + r), fill=ROUTES[i], outline=(255, 255, 255), width=max(1, round(r / 5)))
    elif i == 1:
        d.rectangle((x - r, y - r, x + r, y + r), fill=ROUTES[i])
    else:
        d.polygon(((x, y - 1.2 * r), (x - 1.1 * r, y + 0.9 * r), (x + 1.1 * r, y + 0.9 * r)), fill=ROUTES[i])


def arrow(d, a, b, k):
    dx, dy = (b[0] - a[0]) / k, (b[1] - a[1]) / k
    tip, tail = (b[0] - 0.30 * k * dx, b[1] - 0.30 * k * dy), (a[0] + 0.25 * k * dx, a[1] + 0.25 * k * dy)
    for color, w, g in (((255, 255, 255), 0.085, 0.13), (ORANGE, 0.05, 0.10)):
        d.line((*tail, *tip), fill=color, width=round(w * k))
        d.polygon([(tip[0] + k * (u * dx - s * dy), tip[1] + k * (u * dy + s * dx))
                   for u, s in ((g, 0), (-g * 0.5, g), (-g * 0.5, -g))], fill=color)


# ---------------- 信息栏 ----------------
def headline(v, hint):
    """(大字, 颜色, 小字)。hint 是探索节点的当前提示（/explore/text）。"""
    info = v['info']
    if v['finished']:
        f = v['final'] or {}
        if v['outcome'] == 'done':
            score = f.get('score')
            note = 'Not scored' if score is None else f'Score {score:.1f}'
            if score is not None and 'effective_probes' in f:
                note += f" / {f['effective_probes']} probes / {f['probe_moves']} cells"
            return 'GOAL REACHED', GREEN, note
        return 'GAME OVER', RED, FAILED.get(v['outcome'], v['outcome'])
    if v['paused']:
        return 'PAUSED', RED, 'Lift the handle to continue; the clock keeps running'
    if '请抬起' in hint:         # 提示来自 /explore/text，是中文
        return 'LIFT', ORANGE, 'Press aborted, lift the handle' if '中止' in hint else 'Measurement done, lift the handle'
    if info['loading_level'] != '--':
        level, target = info['loading_level'].split(' -> ')
        return 'MEASURING', BLUE, f'Hold still: level {level}, target {target}'
    if v['confirmed_route'] and not v['options']:
        return 'ROUTE OPEN', GREEN, 'Car is driving to the goal'
    target = next((c['name'] for c in v['cells'] if c['recommended']), None)
    if target:
        others = ' or '.join(o['name'] for o in v['options'][1:] if o['name'] != target)
        return f'PRESS {target}', BLUE, f'Alternatives: {others}' if others else 'Cell with the blue frame'
    return 'DRIVING', GREEN, 'Please wait'


def num(v, unit):
    return '--' if v is None else f'{v + 0.0:.1f} {unit}'.replace('-0.0', '0.0')


def panel_view(v, hint):
    """信息栏显示什么。与画图分开：内容不变就不重画。"""
    i = v['info']
    rows = [('Presses', f"{i['press_count']}" + (f" ({i['invalid_presses']} invalid)" if i['invalid_presses'] else '')),
            ('Car position', 'ABCDEFGH'[v['car'][1]] + str(v['car'][0] + 1)),
            ('Routes left', f"{i['remaining_routes']} / {i['total_routes']}"),
            ('Contact force', num(i['contact_force'], 'N')), ('Indentation', num(i['indentation'], 'mm'))]
    if 'effective_probes' in i:
        rows[0] = ('Scored probes', f"{i['effective_probes']} / {i['probe_moves']} cells moved")
    options = [] if v['finished'] or v['confirmed_route'] else [
        (o['rank'], o['name'], str(o['unknown']), str(o['steps']), f"{o['seconds']:.0f} s") for o in v['options']]
    return dict(head=headline(v, hint), time=(int(i['elapsed']), int(i['time_limit'] or 0)), rows=rows, options=options,
                note='Small squares: true material' if v['finished'] and (v['final'] or {}).get('truth') else '')


def draw_panel(p):
    w, h = PANEL
    img = Image.new('RGB', PANEL, PAPER)
    d = ImageDraw.Draw(img)
    (title, color, note), (used, limit) = p['head'], p['time']
    d.rectangle((0, 0, w, 190), fill=color)
    d.text((40, 72), title, PAPER, fit(title, 84, w - 80), anchor='lm')
    d.text((40, 150), note, PAPER, fit(note, 36, w - 80, False), anchor='lm')
    d.text((40, 236), 'Time', MUTED, font(40), anchor='lm')
    d.text((w - 40, 236), f'{used} / {limit} s' if limit else f'{used} s', INK, font(46, True), anchor='rm')
    share = min(1.0, used / limit) if limit else 0.0
    d.rounded_rectangle((40, 270, w - 40, 286), 8, fill=LINE)
    if share > 0:             # 至少比圆角宽，否则 PIL 会报错
        d.rounded_rectangle((40, 270, 40 + max(24, (w - 80) * share), 286), 8, fill=RED if share > 0.85 else BLUE)
    y = 330
    for label, value in p['rows']:
        d.text((40, y), label, MUTED, font(40), anchor='lm')
        d.text((w - 40, y), value, INK, font(46, True), anchor='rm')
        d.line((40, y + 33, w - 40, y + 33), fill=LINE, width=2)
        y += 66
    y = 690
    columns = (370, 540, 690, w - 40)
    if p['options']:
        for x, text in zip((40, *columns), ('Route', 'Next', 'To test', 'Steps', 'Time')):
            d.text((x, y), text, MUTED, font(34), anchor='lm' if x == 40 else 'rm')
        for rank, *values in p['options']:
            y += 66
            i = rank - 1
            if i == 0:
                d.rounded_rectangle((24, y - 31, w - 24, y + 31), 12, fill=(229, 238, 255))
            mark(d, i, (62, y), 15)
            d.text((98, y), 'Best' if i == 0 else f'Option {i + 1}', INK, font(40, i == 0), anchor='lm')
            for x, text in zip(columns, values):
                d.text((x, y), text, INK, font(42, i == 0), anchor='rm')
    d.text((40, y), p['note'], MUTED, font(36), anchor='lm') if p['note'] else None
    y = h - 52
    d.line((40, y - 42, w - 40, y - 42), fill=LINE, width=2)
    x = 40
    for state, text in ((Cell.HARD, 'Hard'), (Cell.MEDIUM, 'Medium'), (Cell.SOFT, 'Soft'), (None, 'Untested'), (Cell.PENDING, 'Check')):
        d.rounded_rectangle((x, y - 17, x + 34, y + 17), 6, fill=rgb(STATE_COLOR.get(state, (.93, .93, .94))), outline=(190, 197, 205))
        d.text((x + 44, y), text, INK, font(32), anchor='lm')
        x += 44 + round(d.textlength(text, font(32))) + 24
    assert x - 24 <= w - 20, '图例超出信息栏'
    d.rectangle((0, 0, w - 1, h - 1), outline=(190, 197, 205), width=3)
    return img


def fit(text, size, width, bold=True):
    """一行放不下就缩小字号。"""
    while size > 20 and font(size, bold).getlength(text) > width:
        size -= 2
    return font(size, bold)


# ---------------- 小车 ----------------
def heading(v):
    """车头方向（板坐标，弧度）：沿最近一步；还没走时朝向首选路线的下一格。"""
    trail = v['car_trail']
    route = v['confirmed_route'] or (v['options'][0]['route'] if v['options'] else [])
    for step in (trail[-2:], route[:2]):
        if len(step) == 2:
            (r0, c0), (r1, c1) = step
            return math.atan2(r0 - r1, c1 - c0)
    return 0.0


def car_parts(bad=False):
    """车身各部分：(形状, 颜色, 尺寸, 位置)，以格宽为单位；x 向前、y 向左、z 向上。"""
    dark, light = (0.10, 0.12, 0.16), (1.0, 1.0, 0.85)
    parts = [('box', CAR_BAD if bad else CAR, (0.60, 0.32, 0.12), (0, 0, 0.13)),
             ('box', (0.20, 0.45, 0.75), (0.30, 0.27, 0.11), (-0.04, 0, 0.245)),
             ('box', CAR_BAD if bad else CAR, (0.24, 0.25, 0.02), (-0.04, 0, 0.31))]
    parts += [('wheel', dark, (0.15, 0.15, 0.06), (x, y, 0.075)) for x in (-0.18, 0.18) for y in (-0.17, 0.17)]
    return parts + [('box', light, (0.02, 0.07, 0.05), (0.30, y, 0.14)) for y in (-0.10, 0.10)]


def main():
    import rclpy
    from geometry_msgs.msg import Point, Pose
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import ColorRGBA, String
    from visualization_msgs.msg import Marker, MarkerArray, UVCoordinate

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class RvizBoard(Node):
        def __init__(self):
            super().__init__('rviz_board')
            self.raw = self.frame = self.place = self.key = self.panel = self.car = None
            self.frame_id, self.cell, self.hint, self.serial, self.shown = '', 0.0, '', 0, {}
            self.out = self.create_publisher(MarkerArray, '/explore/board', latched)
            self.create_subscription(String, '/explore/state', lambda m: setattr(self, 'raw', m.data), latched)
            self.create_subscription(String, '/explore/text', lambda m: setattr(self, 'hint', m.data), latched)
            self.place_sub = None
            self.look()
            self.create_timer(5.0, self.look)
            self.create_timer(0.25, self.draw)
            self.viewers = self.ticks = 0

        def look(self):
            """看一眼板的位置。标记消息很大、每秒多条，一直订阅会拖慢仿真：收到一条就退订，5 s 后再看。"""
            if self.place_sub is None:
                self.place_sub = self.create_subscription(MarkerArray, '/explore/markers', self.on_markers, latched)

        def on_markers(self, msg):
            cells = [m for m in msg.markers if m.ns == 'cells' and m.action == Marker.ADD]
            if len(cells) < 2:
                return
            self.destroy_subscription(self.place_sub)
            self.place_sub = None
            a, b = cells[0].pose.position, cells[-1].pose.position
            q = cells[0].pose.orientation
            place = tuple(round(v, 5) for v in ((a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2, q.x, q.y, q.z, q.w))
            if place != self.place or cells[0].header.frame_id != self.frame_id:     # 板动了：全部重画
                self.place = place
                self.key = self.panel = self.car = None
                self.frame, self.frame_id = BoardFrame.from_pose(place[:3], place[3:]), cells[0].header.frame_id
                self.cell = cells[0].scale.x / 0.94

        def marker(self, ns, mid, kind, color=(1, 1, 1), scale=(1, 1, 1)):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type, m.action = self.frame_id, ns, mid, kind, Marker.ADD
            m.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=1.0)
            m.scale.x, m.scale.y, m.scale.z = (float(s) for s in scale)
            m.pose.orientation.w = 1.0
            return m

        def picture(self, ns, img, left, right, top, bottom, height):
            """把图片贴成板坐标里的一个矩形（单位为格宽）。"""
            # RViz 给同一个标记换图时，新旧两张会叠乘在一起（发黑、重影）：每次用新编号，同一条消息里删掉旧的
            self.serial += 1
            m = self.marker(ns, self.serial, Marker.TRIANGLE_LIST)
            corners = {(u, w): [float(x) for x in self.frame.to_base((self.cell * x, self.cell * y, height))]
                       for u, x in ((0.0, left), (1.0, right)) for w, y in ((0.0, top), (1.0, bottom))}
            for key in ((0., 1.), (1., 1.), (1., 0.), (0., 1.), (1., 0.), (0., 0.)):
                x, y, z = corners[key]
                m.points.append(Point(x=x, y=y, z=z))
                m.uv_coordinates.append(UVCoordinate(u=key[0], v=key[1]))
                m.colors.append(ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0))      # 逐点颜色：RViz 关闭光照，颜色不发暗
            data = io.BytesIO()
            img.save(data, 'PNG', compress_level=1)
            m.texture_resource = f'embedded://{ns}_{self.serial}'
            m.texture.format, m.texture.data = 'png', data.getvalue()
            old = self.marker(ns, self.shown.get(ns, 0), Marker.TRIANGLE_LIST)
            old.action = Marker.DELETE
            self.shown[ns] = self.serial
            return [old, m]

        def draw(self):
            self.ticks += 1
            if self.raw is None or self.frame is None:
                return
            viewers, before = self.out.get_subscription_count(), self.viewers
            self.viewers = viewers
            if viewers > before:         # RViz 刚连上：每次只发变化的部分，所以要补发全部
                self.key = self.panel = self.car = None
            v, arr = json.loads(self.raw), MarkerArray()
            half = v['n'] / 2 + EDGE
            if (key := board_key(v)) != self.key:
                self.key = key
                arr.markers.extend(self.picture('board', draw_board(v), -half, half, half, -half, 0.003))
            panel, old = panel_view(v, self.hint), self.panel
            urgent = old is None or panel['head'] != old['head'] or panel['options'] != old['options']
            if panel != old and (urgent or self.ticks % 4 == 0):      # 提示变了马上画，跳动的数字每秒一次
                self.panel = panel
                left = half + GAP
                small = draw_panel(panel).resize((PANEL[0] * 3 // 4, PANEL[1] * 3 // 4), Image.LANCZOS)
                arr.markers.extend(self.picture('panel', small, left, left + 2 * half * PANEL[0] / PANEL[1],
                                                half, -half, 0.003))
            bad = v['finished'] and v['outcome'] != 'done'
            if (car := (v['car'], heading(v), bad)) != self.car:
                self.car = car
                self.draw_car(arr, v, *car)
            if arr.markers:
                self.out.publish(arr)

        def draw_car(self, arr, v, cell, yaw, bad):
            k, n = self.cell, v['n']
            x, y = (cell[1] - (n - 1) / 2) * k, ((n - 1) / 2 - cell[0]) * k
            here = BoardFrame(self.frame.to_base((x, y, 0.004)),
                              self.frame.rotation @ BoardFrame.from_yaw((0, 0, 0), math.degrees(yaw)).rotation)
            side = BoardFrame(here.origin, here.rotation @ [[1, 0, 0], [0, 0, -1], [0, 1, 0]])      # 轮轴横放
            for i, (shape, color, size, at) in enumerate(car_parts(bad)):
                m = self.marker('car', i, Marker.CUBE if shape == 'box' else Marker.CYLINDER, color, [k * s for s in size])
                px, py, pz = (float(c) for c in here.to_base([k * c for c in at]))
                q = (side if shape == 'wheel' else here).quat()
                m.pose = Pose(position=Point(x=px, y=py, z=pz))
                o = m.pose.orientation
                o.x, o.y, o.z, o.w = (float(c) for c in q)
                arr.markers.append(m)

    os.nice(10)              # 处理器紧张时先让给仿真和探索节点
    rclpy.init()
    node = RvizBoard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
