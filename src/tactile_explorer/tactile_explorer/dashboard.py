"""游戏窗口：刚度热力图、推荐路线、信息栏、力–位移曲线和结束画面。

独立进程，只接收快照（view.snapshot），不参与测量和控制，画得慢也不会影响它们：
  ros2 run tactile_explorer dashboard                  # 订阅 /explore/state
  python3 -m tactile_explorer.mock_game play --window  # 不用 ROS，由 mock_game 启动
"""
import json
import multiprocessing
import queue
import threading

import matplotlib
from matplotlib import font_manager
from matplotlib.patches import Polygon, Rectangle

from .view import ROUTE_STYLE

TRUTH = {'H': '#b9dfc4', 'M': '#f7cf9a', 'S': '#e79a92', '0': '#b9dfc4', '1': '#e79a92'}
REFRESH = 0.2            # 最多每秒刷新 5 次 (s)
MARKERS, LINES = ('o', 's', '^'), ('-', '--', ':')
CJK_FONTS = ('Noto Sans CJK SC', 'Noto Sans CJK JP', 'Microsoft YaHei', 'WenQuanYi Micro Hei', 'WenQuanYi Zen Hei',
             'Droid Sans Fallback', 'SimHei')
INFO = (('remaining_routes', 'Remaining Routes', '剩余候选路线'), ('eliminated_routes', 'Eliminated Routes', '已排除路线'),
        ('confirmed_hard', 'Confirmed Hard', '已确认硬格（可通行）'),
        ('confirmed_medium', 'Confirmed Medium', '已确认中等格（不可通行）'), ('confirmed_soft', 'Confirmed Soft', '已确认软格（不可通行）'),
        ('unknown', 'Unknown', '未知格'), ('pending', 'Pending', '待确认格'),
        ('contact_force', 'Contact Force (N)', '接触力'), ('indentation', 'Indentation (mm)', '压入深度'),
        ('stiffness', 'Stiffness (N/mm)', '本次实测刚度 k'), ('press_count', 'Press Count', '按压次数'),
        ('invalid_presses', 'Invalid Presses', '无效按压'), ('elapsed', 'Elapsed Time (s)', '已用时间'),
        ('loading_level', 'Loading Level', '当前加载级别'), ('linked', 'Hard Cells Linked', '硬格连通时间'),
        ('quality', 'Measurement Quality', '测量质量'))
FINAL = (('optimal_time', '理想完成时间', ' s'), ('linked', '硬格最终连通', ' s'),
         ('actual_time', '实际完成时间（小车到达）', ' s'), ('extra_time', '额外耗时', ' s'),
         ('optimal_path_length', '真实最短路径长度', ' 步'), ('car_steps', '小车实际移动', ' 步'),
         ('optimal_presses', '理想按压次数', ' 次'), ('actual_presses', '实际按压次数', ' 次'),
         ('invalid_presses', '无效按压次数', ' 次'))


def use_chinese_font():
    known = {f.name for f in font_manager.fontManager.ttflist}
    matplotlib.rcParams['font.sans-serif'] = [f for f in CJK_FONTS if f in known] + ['DejaVu Sans']
    matplotlib.rcParams['axes.unicode_minus'] = False


class Dashboard:
    """render(快照) 重画需要更新的部分。fig 由调用者创建，可以用无界面的后端。"""

    def __init__(self, fig):
        self.fig = fig
        grid = fig.add_gridspec(2, 2, width_ratios=(1.12, 1), height_ratios=(0.85, 1.15), left=0.03, right=0.98, top=0.89,
                                bottom=0.06, wspace=0.09, hspace=0.24)
        self.board = fig.add_subplot(grid[:, 0])
        self.upper, self.lower = fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, 1])
        self.title = fig.suptitle('', x=0.03, y=0.975, ha='left', fontsize=14, fontweight='bold')
        self._drawn, self._view, self.chosen = {}, None, None
        self.note = fig.text(0.03, 0.012, '', fontsize=9, color='#536577', va='bottom')
        fig.canvas.mpl_connect('button_press_event', self._click)

    def _changed(self, part, value):
        """内容没变就不重画。"""
        key = json.dumps(value)
        if self._drawn.get(part) == key:
            return False
        self._drawn[part] = key
        return True

    def render(self, v):
        final, b = v['final'], v['bounds']
        self._view = v
        self.note.set_text(f"数据来源：{v['source']}。　格内数字：本次实测等效刚度 k (N/mm)，已扣除 C0 = {b['c0']:g} mm/N；"
                           f"软 ≤ {b['k_soft_max']:g}，中 {b['k_medium_min']:g}–{b['k_medium_max']:g}，硬 ≥ {b['k_hard_min']:g}")
        self.title.set_text(('[已暂停] ' if v['paused'] and not v['finished'] and '已暂停' not in v['text'] else '') + v['text'])
        self.title.set_color('#b3261e' if v['paused'] or (v['finished'] and v['outcome'] != 'done') else '#17324d')
        if self._changed('board', [v['cells'], v['options'], v['confirmed_route'], v['car_trail'], v['finished'],
                                   v['info']['remaining_routes']]):
            self._draw_board(v)
        if final and final['truth']:
            if self._changed('upper', ['truth', final]):
                self._draw_truth(v, final)
        elif self._changed('upper', v['curve']):
            self._draw_curve(v['curve'])
        detail = self._detail(v)
        if self._changed('lower', final or [v['info'], detail]):
            self._draw_final(final) if final else self._draw_info(v['info'], detail)

    # ---------------- 左：地图 ----------------
    @staticmethod
    def _grid_axes(ax, n, below=0.0):
        ax.clear()
        ax.set_xlim(-0.55, n - 0.45)
        ax.set_ylim(n - 0.45 + below, -0.75)
        ax.set_aspect('equal')
        ax.axis('off')
        for i in range(n):
            ax.text(i, -0.6, 'ABCDE'[i], ha='center', va='center', color='#536577')
            ax.text(-0.53, i, str(i + 1), ha='right', va='center', color='#536577')

    def _draw_board(self, v):
        ax = self.board
        self._grid_axes(ax, v['n'], below=1.0)
        for c in v['cells']:
            r, k = c['cell']
            ax.add_patch(Rectangle((k - 0.47, r - 0.47), 0.94, 0.94, facecolor=c['color'], edgecolor='white',
                                   hatch='///' if c['pending'] else None, zorder=1))
            dark = sum(c['color']) < 1.35
            ink = 'white' if dark else '#17324d'
            ends = {tuple(v['start']): ' 起', tuple(v['goal']): ' 终'}
            ax.text(k - 0.43, r - 0.33, c['name'] + ends.get((r, k), ''), color=ink, fontsize=9, zorder=6, va='center')
            ax.text(k + 0.43, r + 0.36, f"×{c['count']}", color=ink, fontsize=9, zorder=6, ha='right', va='center')
            ax.text(k - 0.43, r + 0.36, c['text'].replace('>=', '≥'), color=ink, fontsize=10.5, fontweight='bold', zorder=6,
                    va='center')
            ax.text(k + 0.43, r - 0.33, c['word'], color=ink, fontsize=10, zorder=6, ha='right', va='center')
            if c['recommended'] and not v['finished']:
                ax.add_patch(Rectangle((k - 0.45, r - 0.45), 0.9, 0.9, fill=False, edgecolor=ROUTE_STYLE[0], lw=3.5,
                                       zorder=5))
        if not v['finished'] and not v['confirmed_route']:
            for o in reversed(v['options']):      # 重叠的路线错开一点画
                i = o['rank'] - 1
                shift = (i - 1) * 0.09
                xs, ys = [c[1] + shift for c in o['route']], [c[0] + shift for c in o['route']]
                ax.plot(xs, ys, LINES[i], color=ROUTE_STYLE[i], lw=2, marker=MARKERS[i], ms=7, zorder=3, alpha=0.9)
        trail = v['car_trail']
        self._trail(ax, trail)
        if v['confirmed_route']:
            ax.plot([c[1] for c in v['confirmed_route']], [c[0] for c in v['confirmed_route']], '-', color='#0b7a4b',
                    lw=7, alpha=0.55, zorder=3, solid_capstyle='round')
        r, k = v['car']
        bad = v['finished'] and v['outcome'] != 'done'
        ax.add_patch(Rectangle((k - 0.16, r - 0.12), 0.32, 0.24, facecolor='#b3261e' if bad else '#f08c1a',
                               edgecolor='black', lw=1.2, zorder=8))
        y = v['n'] - 0.28
        if v['finished'] or v['confirmed_route']:
            ax.text(-0.47, y, f"粗绿线：{'最终通行' if v['outcome'] == 'done' else '已确认'}路线　　橙色带箭头：小车实际轨迹", fontsize=10, va='center')
        else:
            for o in v['options']:
                i = o['rank'] - 1
                ax.plot([-0.4], [y], MARKERS[i], color=ROUTE_STYLE[i], ms=9, clip_on=False)
                ax.text(-0.22, y, f"{o['rank']:02d} {'首选' if i == 0 else '备选'}　下一格 {o['name']}　待测 {o['unknown']} 格"
                                  f"　{o['steps']} 步　若不再遇到不可通行格约 {o['seconds']:.0f} s", color=ROUTE_STYLE[i],
                        fontsize=10, va='center')
                y += 0.27
        i = v['info']
        ax.set_title(f"剩余候选路线 {i['remaining_routes']} / {i['total_routes']}　最近一次按压排除 "
                     f"{i['newly_eliminated_routes']}" + (f"，恢复 {i['restored_routes']}" if i['restored_routes'] else ''),
                     fontsize=11, loc='left')

    @staticmethod
    def _trail(ax, trail, color='#f08c1a'):
        """小车实际轨迹，折返的每一步都画箭头；往返稍微错开。"""
        for a, b in zip(trail, trail[1:]):
            dy, dx = b[0] - a[0], b[1] - a[1]
            ox, oy = -dy * 0.1, dx * 0.1
            ax.annotate('', (b[1] + ox, b[0] + oy), (a[1] + ox, a[0] + oy), zorder=7,
                        arrowprops=dict(arrowstyle='->', color=color, lw=2))

    # ---------------- 右上：曲线 / 真实地图 ----------------
    def _draw_curve(self, c):
        ax = self.upper
        ax.clear()
        ax.set_aspect('auto')
        ax.axis('on')
        ax.set_title(f"力–位移曲线　{c['name']}", fontsize=11, loc='left')
        ax.set_xlabel('Indentation 压入深度 (mm)')
        ax.set_ylabel('Contact Force 接触力 (N)')
        ax.grid(alpha=0.3)
        for line, style, label in ((c['loading'], dict(color='#0b57d0', lw=1.4), '加载'),
                                   (c['unloading'], dict(color='#8a97a3', lw=1.6, ls='--'), '卸载')):
            if line:
                ax.plot([p[0] for p in line], [p[1] for p in line], label=label, **style)
        if c['levels']:
            ax.plot([p[0] for p in c['levels']], [p[1] for p in c['levels']], 'o', color='#b3261e', ms=7, label='各级稳定点')
            for i, (d, f) in enumerate(c['levels']):
                ax.annotate(f'{i + 1}', (d, f), textcoords='offset points', xytext=(7, -11), color='#b3261e')
        points = [*c['loading'], *c['unloading'], *c['levels']]
        ax.set_xlim(min([-0.1, *(p[0] for p in points)]) * 1.05, max([1.0, *(p[0] for p in points)]) * 1.08)
        ax.set_ylim(0, max([5.5, *(p[1] for p in points)]) * 1.05)
        if points:
            ax.legend(loc='lower right', fontsize=9)

    def _draw_truth(self, v, f):
        ax = self.upper
        self._grid_axes(ax, v['n'])
        ax.set_title('真实地图：绿 = 硬（可通行），橙 = 中，红 = 软', fontsize=11, loc='left')
        for r, row in enumerate(f['truth']):
            for k, material in enumerate(row):
                ax.add_patch(Rectangle((k - 0.47, r - 0.47), 0.94, 0.94, facecolor=TRUTH[material], edgecolor='white'))
                ax.text(k + 0.40, r - 0.36, material if material in 'HMS' else '', fontsize=8, color='#17324d', ha='right',
                        va='center')
        path = f['optimal_path']
        ax.plot([c[1] - 0.12 for c in path], [c[0] - 0.12 for c in path], '--', color='#17324d', lw=2.5, marker='.',
                label='真实最短路线')
        self._trail(ax, v['car_trail'])
        ax.plot([], [], '-', color='#f08c1a', lw=2, label='小车实际轨迹')
        ax.legend(loc='center left', bbox_to_anchor=(1.02, 0.5), fontsize=10)

    # ---------------- 右下：信息栏 / 结束画面 ----------------
    def _panel(self):
        ax = self.lower
        ax.clear()
        ax.axis('off')
        ax.set_xlim(0, 1)
        ax.set_ylim(1, 0)
        return ax

    def select(self, cell):
        """点选一格，信息栏最后一行显示它的历史；None = 跟随最近一次按压。"""
        self.chosen = cell
        if self._view and not self._view['final']:
            self._drawn.pop('lower', None)
            self.render(self._view)

    def _click(self, event):
        if event.inaxes is self.board and event.xdata is not None:
            cell = round(event.ydata), round(event.xdata)
            self.select(cell if all(0 <= v < 5 for v in cell) else None)

    def _detail(self, v):
        """一格的本次读数和历史。下限读数不进入中位数，只列次数。"""
        cell = self.chosen or v['last']
        if cell is None:
            return '点一个格子可以查看它的历史读数'
        c = next(c for c in v['cells'] if tuple(c['cell']) == tuple(cell))
        h = c['history']
        text = f"{c['name']} {c['word'] or '未确认'}：本次 {c['text'].replace('>=', '≥')} N/mm，有效 {h['valid']} 次 / 按过 {c['count']} 次"
        if h['median'] is not None:
            text += f"，中位 {h['median']:.2f}（{h['low']:.2f}–{h['high']:.2f}）"
        return text + (f"，只有下限 {h['capped']} 次" if h['capped'] else '')

    def _draw_info(self, info, detail=''):
        ax = self._panel()
        for n, (key, english, chinese) in enumerate(INFO):
            col, row = divmod(n, 8)
            x, y = col * 0.5, 0.03 + row * 0.108
            ax.text(x, y, f'{english}\n{chinese}', fontsize=8.5, color='#536577', va='center')
            value = info[key]
            if key == 'elapsed':
                value = f"{value:.1f} / {info['time_limit']:.0f}"
            text = '--' if value is None else str(value)
            ax.text(x + 0.45, y, text, fontsize=11 if len(text) < 14 else 8, fontweight='bold', color='#17324d',
                    va='center', ha='right')
        ax.text(0, 0.905, f"最近一次按压：{info['reason']}" if info['reason'] else '', fontsize=10, color='#536577', va='center')
        ax.text(0, 0.965, detail, fontsize=10, color='#17324d', va='center')

    def _draw_final(self, f):
        ax = self._panel()
        good = f['score'] is not None
        ax.add_patch(Polygon([(0, 0), (0.36, 0), (0.36, 0.96), (0, 0.96)], facecolor='#057d6c' if good else '#b3261e'))
        if good:
            ax.text(0.18, 0.34, f"{f['score']:.1f}", fontsize=38, fontweight='bold', color='white', ha='center', va='center')
            ax.text(0.18, 0.64, '最终得分', fontsize=13, color='white', ha='center', va='center')
        else:
            ax.text(0.18, 0.2, '到达终点' if f['reached'] else '本轮失败', fontsize=20, fontweight='bold', color='white',
                    ha='center', va='center')
            reason = f['reason']
            ax.text(0.18, 0.5, '\n'.join(reason[i:i + 9] for i in range(0, len(reason), 9)), fontsize=12, color='white',
                    ha='center', va='center')
            ax.text(0.18, 0.84, '不计成绩', fontsize=12, color='white', ha='center', va='center')
        for n, (key, name, unit) in enumerate(FINAL):
            y = 0.05 + n * 0.112
            value = f[key]
            text = '--' if value is None else f'{value:.1f}{unit}' if isinstance(value, float) else f'{value}{unit}'
            if key == 'actual_time' and not f['reached']:
                name = '本局用时'
            ax.text(0.42, y, name, fontsize=11, color='#536577', va='center')
            ax.text(0.98, y, text, fontsize=12, fontweight='bold', color='#17324d', va='center', ha='right')


def show(latest, stopped, title='LMT 触觉探索', page=Dashboard):
    """打开窗口，直到用户关闭或 stopped()。latest()：返回最新快照，没有新的返回 None。必须在主线程运行。"""
    import matplotlib.pyplot as plt
    use_chinese_font()
    if plt.get_backend().lower() == 'agg':       # matplotlib 找不到图形界面时会悄悄退到这里
        print('打不开游戏窗口：没有图形界面，或没有安装 python3-tk（sudo apt install python3-tk）', flush=True)
        return
    fig = plt.figure(title, figsize=(14.5, 8.2))
    board = page(fig)
    plt.show(block=False)
    while plt.fignum_exists(fig.number) and not stopped():
        view = latest()
        if view is not None:
            board.render(view)
            fig.canvas.draw_idle()
        plt.pause(REFRESH)


class WindowProcess:
    """不用 ROS 时在另一个进程里显示。send() 不等待：窗口来不及画就丢掉旧快照。"""

    def __init__(self):
        context = multiprocessing.get_context('spawn')
        self._queue = context.Queue(maxsize=2)
        self._process = context.Process(target=_window, args=(self._queue,), daemon=True)
        self._process.start()

    def send(self, view):
        if not self._process.is_alive():
            return
        try:
            if view['final']:
                self._queue.put(view, timeout=5)   # 结束画面不能丢
            else:
                self._queue.put_nowait(view)
        except queue.Full:
            pass

    def wait(self):
        """等用户关闭窗口。"""
        self._process.join()


def _window(inbox):
    def latest():
        view = None
        while True:
            try:
                view = inbox.get_nowait()
            except queue.Empty:
                return view
    show(latest, lambda: False)


def main():
    run_window('/explore/state', 'LMT 触觉探索', Dashboard)


def run_window(topic, title, page):
    """订阅一个 JSON 快照话题并显示，直到关闭窗口。"""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    rclpy.init()
    node, box = Node('dashboard' if page is Dashboard else 'calibration_page'), {}
    node.create_subscription(String, topic, lambda m: box.update(view=m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def spin():
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass

    threading.Thread(target=spin, daemon=True).start()

    def latest():
        data = box.pop('view', None)
        return json.loads(data) if data else None
    try:
        show(latest, lambda: not rclpy.ok(), title, page)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
