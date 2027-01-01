"""标定页面：逐格参考图、力–位移分级数据、C0、各材料实测范围和类别边界。

它显示材料真值，只在标定或授权复核时打开。正式局的窗口是 dashboard.py，两者不共用入口。
  ros2 run tactile_explorer calibration_page     # 订阅 /calibration/state
"""
from matplotlib.patches import Rectangle

FILL = {'hard': '#b9dfc4', 'medium': '#f7cf9a', 'soft': '#e79a92'}
INK, MUTED = '#17324d', '#536577'


def _n(v, digits=2):
    return '—' if v is None else f'{v:.{digits}f}'


class CalibrationPage:
    def __init__(self, fig):
        self.fig = fig
        grid = fig.add_gridspec(2, 2, width_ratios=(1.05, 1), height_ratios=(0.8, 1), left=0.04, right=0.98, top=0.88,
                                bottom=0.07, wspace=0.10, hspace=0.28)
        self.board, self.curve, self.table = (fig.add_subplot(g) for g in (grid[:, 0], grid[0, 1], grid[1, 1]))

    def render(self, v):
        m = v['meta']
        self.fig.suptitle(f"标定与复核　板号 {m['board_id']}　{m['purpose']}　数据来源 {m['backend']}", x=0.04, y=0.96, ha='left',
                          fontsize=14, fontweight='bold', color=INK)
        self._draw_board(v)
        self._draw_curve(v['curve'])
        self._draw_table(v)

    def _draw_board(self, v):
        ax, n = self.board, v['n']
        ax.clear()
        ax.set_xlim(-0.6, n - 0.45)
        ax.set_ylim(n - 0.2, -0.85)
        ax.set_aspect('equal')
        ax.axis('off')
        ax.set_title(f"逐格参考刚度中位数（{v['unit']}，已扣除 C0）。空白 = 没有采集", fontsize=11, loc='left')
        found = {tuple(c['cell']): c for c in v['cells']}
        for i in range(n):
            ax.text(i, -0.6, 'ABCDE'[i], ha='center', va='center', color=MUTED)
            ax.text(-0.53, i, str(i + 1), ha='right', va='center', color=MUTED)
        for r in range(n):
            for k in range(n):
                c = found.get((r, k))
                ax.add_patch(Rectangle((k - 0.47, r - 0.47), 0.94, 0.94, facecolor=FILL[c['label']] if c else 'white',
                                       edgecolor='#c5cdd5'))
                if not c:
                    continue
                text = _n(c['median']) if c['median'] is not None else '只有下限' if c['capped'] else '无有效值'
                ax.text(k, r - 0.10, text, ha='center', va='center', fontsize=13 if c['median'] is not None else 9,
                        fontweight='bold', color=INK)
                if c['median'] is not None:
                    ax.text(k, r + 0.14, f"{_n(c['low'])}–{_n(c['high'])}", ha='center', va='center', fontsize=8, color=INK)
                ax.text(k, r + 0.34, f"有效 {c['n']}/{c['tries']}" + (f"，≥ {c['capped']} 次" if c['capped'] else ''),
                        ha='center', va='center', fontsize=8, color=MUTED)
        ax.text(-0.47, n - 0.3, '底色是搭板登记的材料：绿 硬，橙 中，红 软。本页含真值，正式局不打开', fontsize=9, color=MUTED, va='center')

    def _draw_curve(self, c):
        ax = self.curve
        ax.clear()
        ax.set_xlabel('压入深度 (mm)，相对 1 N 零点')
        ax.set_ylabel('法向力 (N)')
        ax.grid(alpha=0.3)
        ax.set_title('逐级数据' + (f"　{c['title']}" + ('' if c['usable'] else '（无效，不参与拟合）') if c else ''), fontsize=11, loc='left')
        if c and c['levels']:
            ax.plot([p[0] for p in c['levels']], [p[1] for p in c['levels']], 'o-', color='#0b57d0' if c['usable'] else '#8a97a3')
            ax.set_xlim(-0.1, max(1.0, *(p[0] for p in c['levels'])) * 1.1)
        else:
            ax.text(0.5, 0.5, '板档案只存统计值，逐级数据在原始记录里', transform=ax.transAxes, ha='center', color=MUTED)
        ax.set_ylim(0, 5.5)

    def _draw_table(self, v):
        ax = self.table
        ax.clear()
        ax.axis('off')
        ax.set_xlim(0, 1)
        ax.set_ylim(1, 0)
        columns = (0, 0.14, 0.34, 0.56, 0.82)
        for x, text in zip(columns, ('材料', '有效/尝试', '中位数', '实测范围', '只有下限')):
            ax.text(x, 0.03, text, fontsize=10, color=MUTED, va='center')
        for i, m in enumerate(v['materials']):
            y = 0.12 + 0.085 * i
            ax.add_patch(Rectangle((-0.01, y - 0.038), 1.0, 0.076, facecolor=FILL[m['label']], alpha=0.45, lw=0))
            for x, text in zip(columns, (m['name'], f"{m['valid']}/{m['tries']}", _n(m['median']),
                                         f"{_n(m['low'])}–{_n(m['high'])}", f"{m['capped']} 次")):
                ax.text(x, y, text, fontsize=11, color=INK, va='center')
        b, m, s = v['bounds'], v['meta'], v['steel']
        lines = [f"C0 = {_n(v['c0'], 4)} mm/N（厚钢块有效 {s['valid']}/{s['tries']} 次）" if v['c0'] is not None else
                 f"C0 未得到（{v['c0_text']}），暂用 {v['c0_used']} mm/N"]
        if b:
            lines += [f"软 ≤ {b['k_soft_max']:.2f}　中 {b['k_medium_min']:.2f}–{b['k_medium_max']:.2f}　硬 ≥ {b['k_hard_min']:.2f} N/mm",
                      '落在两类之间的空隙：不确定，要求复测']
        else:
            text = '类别边界未给出：' + v['bounds_text']
            lines += [text[i:i + 42] for i in range(0, min(len(text), 168), 42)]
        lines += [f"参数版本：{m['version']}", f"时间：{m['time']}　记录：{m['source'][:60]}"]
        if m.get('steel'):
            lines.append('当前样品：厚钢块')
        if m.get('limits'):
            text = '不能用于真机：' + '；'.join(m['limits'])
            lines += [text[i:i + 42] for i in range(0, min(len(text), 84), 42)]
        for i, text in enumerate(lines):
            ax.text(0, 0.44 + 0.07 * i, text, fontsize=10.5 if i < 3 else 9.5, color=INK if i < 3 else MUTED, va='center')


def open_page(view, png=None):
    """画一页：写成图片，或打开窗口直到关闭。"""
    from matplotlib.figure import Figure

    from .dashboard import use_chinese_font
    use_chinese_font()
    if png:
        fig = Figure(figsize=(14.5, 8.2))
        CalibrationPage(fig).render(view)
        fig.savefig(png, dpi=130)
        print(f'已写入 {png}')
        return
    import matplotlib.pyplot as plt
    fig = plt.figure('LMT 标定与复核', figsize=(14.5, 8.2))
    CalibrationPage(fig).render(view)
    plt.show()


def main():
    from .dashboard import run_window
    run_window('/calibration/state', 'LMT 标定与复核', CalibrationPage)


if __name__ == '__main__':
    main()
