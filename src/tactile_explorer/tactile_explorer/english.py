"""游戏窗口和标定页面里会变的中文提示对应的英文。只用于显示：快照和记录里仍是中文原文，核验程序要按原文比较。"""
import re

from .press import ABORT_STOPS, FAULT_STOPS, HOLD_REASONS, INVALID_STOPS, MEASURE_STOPS, AssistState, Stop
from .session import Outcome
from .view import FAILURE, SOURCES

WORDS = {'硬': 'HARD', '中': 'MED', '软': 'SOFT', '待确认': 'CHECK', '': ''}
_TEXT = {
    INVALID_STOPS[Stop.OPERATOR_LIFT]: 'lifted or released the clutch too early',
    INVALID_STOPS[Stop.LOST_CONTACT]: 'lost contact while loading',
    ABORT_STOPS[Stop.FORCE_ABORT]: 'force over the limit, unloaded',
    FAULT_STOPS[Stop.FORCE_INVALID]: 'force signal lost',
    FAULT_STOPS[Stop.COMM_LOST]: 'leader connection lost',
    FAULT_STOPS[Stop.UNLOAD_FAILED]: 'unloading did not complete',
    MEASURE_STOPS[Stop.DEPTH_REVERSED]: 'probe moved backwards, check position sensing',
    MEASURE_STOPS[Stop.OVER_CORRECTED]: 'negative depth after C0 correction, check C0',
    MEASURE_STOPS[Stop.BAD_DATA]: 'bad force or position data',
    HOLD_REASONS[AssistState.HOLD_SENSOR]: 'force or position data lost',
    '硬': 'hard', '中': 'medium', '软': 'soft',
    '临界：刚度在两类之间，或各级不一致': 'Borderline: between two classes, or levels disagree',
    '接触一直不稳定': 'contact never settled', '加载超时': 'loading timed out', '没有停止原因': 'no stop reason',
    '有效的加力级数不够': 'too few valid load levels', '按压时横向滑动过大': 'probe slid sideways', '按压过快': 'pressed too fast',
    '按压时显示端断线，不能确定按的是哪一格': 'display lost connection, cell unknown',
    '没有按到目标力或目标深度就抬起': 'lifted before reaching target force or depth',
    '压入太浅，位移证据不足': 'indentation too shallow',
    '硬（压入很浅，按刚度下限判断）': 'hard (very shallow, judged by lower bound)',
    FAILURE[Outcome.NO_PATH]: 'No route available', FAILURE[Outcome.STUCK]: 'Car stuck on a misjudged cell',
    FAILURE[Outcome.FALSE_PASS]: 'False pass: a driven cell was retested as blocked',
    FAILURE[Outcome.CUT_OFF]: 'Cut off: a driven cell cannot be confirmed',
    FAILURE[Outcome.TIMEOUT]: 'Time limit reached', FAILURE[Outcome.FAULT]: 'Robot collision stop or E-stop',
    '缺少计分探测记录，无法复算': 'Scoring records missing', '核验未通过：小车走过实际不能通行的格子': 'Check failed: car crossed a blocked cell',
    '没有对应的真值地图，只保存数据，不评分': 'No truth map: data saved, not scored',
    SOURCES['mock_follower']: 'simulated board (not real hardware)', SOURCES['gazebo']: 'Gazebo simulation (not real hardware)',
    SOURCES['panda']: 'real Panda presses; the car and its time are simulated',
    '尚未连通': 'not linked',
    '结束：没有找到可走的路线': 'Game over: no route found', '结束：超过时间限制': 'Game over: time limit reached',
    '本轮失败：小车走过的格子不能确认，退路断开，也没有通往终点的路': 'Failed: a driven cell cannot be confirmed and no route is left',
    '本轮终止：机械臂触发碰撞保护或急停。请人工检查并解除后，再重新开局':
        'Stopped: robot collision stop or E-stop. Inspect and release it before restarting',
    '路线已打通，小车正在前往终点': 'Route open, the car is driving to the goal',
}
_PREFIX = {'设备故障：': 'Device fault: ', '测量无效：': 'Invalid: ', '本次无效：': 'Invalid: ', '无效：': 'Invalid: ',
           '不确定：': 'Uncertain: ', '低质量：': 'Low quality: '}
_CELLS = r'([A-E]\d(?:、[A-E]\d)*)'
_PATTERN = [(re.compile(p), t) for p, t in (
    (r'请按压 ([A-E]\d)(（复测）)?(?:，也可以选 ' + _CELLS + ')?', None),
    (r'已暂停（(.*)）：抬起手柄，离合松开了就重新按住 B0；恢复正常后可以继续，计时不停', None),
    (r'到达终点：按压 (\d+) 次，小车走了 (\d+) 步', r'Goal reached: \1 presses, \2 car steps'),
    (r'陷车：([A-E]\d) 其实不能通行，本轮失败', r'Failed: car stuck, \1 is blocked'),
    (r'本轮失败：小车走过的 ' + _CELLS + ' 经复测确认不能通行（误通行）', r'Failed (false pass): driven over \1, retested as blocked'),
    (r'测量无效：只有 (\d+) 个采样点，请放慢再按', r'Invalid: only \1 samples, press more slowly'),
    (r'来源未注明（(.*)）', r'not stated (\1)'),
    (r'首次 ([\d.]+) s(?:，断开 (\d+) 次)?(?:，(现在断开))?(?:，最终 ([\d.]+) s)?', None))]
_NO_FIT = '（未拟合刚度，按终点力和深度分类）'


def en(text):
    """没有对应英文时返回空字符串，窗口里就只有中文。"""
    if text in _TEXT:
        return _TEXT[text]
    if text.endswith(_NO_FIT):
        inner = en(text[:-len(_NO_FIT)])
        return inner and f'{inner} (by final force and depth)'
    for pattern, template in _PATTERN:
        m = pattern.fullmatch(text)
        if m is None:
            continue
        if template:
            return m.expand(template).replace('、', ', ')
        if text.startswith('请按压'):
            return f'Press {m[1]}' + (' (retest)' if m[2] else '') + (f", or {m[3].replace('、', ', ')}" if m[3] else '')
        if text.startswith('已暂停'):
            return (f'Paused ({en(m[1])}): ' if en(m[1]) else 'Paused: ') + \
                'lift the handle, hold B0 again if released; the clock keeps running'
        return f'first {m[1]} s' + (f', broken {m[2]}x' if m[2] else '') + (', now broken' if m[3] else '') + \
            (f', final {m[4]} s' if m[4] else '')
    for head, english in _PREFIX.items():
        if text.startswith(head):
            rest = en(text[len(head):])
            return rest and english + rest
    return ''


# ---------------- 标定页面 ----------------
MATERIALS = {'硬': 'Hard', '中': 'Medium', '软': 'Soft', '钢块': 'Steel'}
_CALIB = {
    '标定拟合': 'Fit', '独立核对': 'Independent check', '已冻结的板档案': 'Frozen board record', '采集中，尚未冻结': 'collecting, not frozen',
    '来源不明': 'unknown', '刚度必须 > 0，请检查力的符号和单位': 'stiffness must be > 0, check force sign and units',
    '标定时没有钢块数据，c0 按 0 处理': 'no steel data, C0 taken as 0', '用 --simulation 生成': 'made with --simulation',
    '换更硬的 EVA 或更软的海绵，或检查两种样品的厚度和固定方式': 'use harder EVA or softer sponge, or check sample thickness and mounting',
    '换更软或更厚的 EVA，检查木块是否松动、探头大小和 c0': 'use softer or thicker EVA; check for loose wood, probe size and C0',
}
_NAME = '(钢块|硬|中|软)'
_CALIB_PATTERN = [(re.compile(p), t) for p, t in (
    (r'有效次数不够：(.*)', 'too few valid presses: {0}'),
    (r'厚钢块的柔度为 (\S+) mm/N，明显为负：请检查位移测量和坐标方向',
     'steel compliance {0} mm/N is clearly negative, check position sensing and axis direction'),
    (r'第 (\d+) 行：扣除 c0 后柔度为 (\S+) mm/N，明显为负：请检查 c0 和坐标方向',
     'row {0}: compliance {1} mm/N after C0 is clearly negative, check C0 and axis direction'),
    (_NAME + '、' + _NAME + r'两类重叠或相差不到 (\S+)，分不开：(?:软|中)最大 (\S+) N/mm，(?:中|硬)最小 (\S+) N/mm。'
     r'实测范围 \(N/mm\)：(.*)。建议：(.*)；不要为此加大按压力',
     '{0} and {1} overlap or differ by less than {2}: {0} max {3} N/mm, {1} min {4} N/mm. Measured (N/mm): {5}. '
     'Advice: {6}. Do not press harder for this'),
    (r'(\S+) 没有 run\.json，不能证明数据从哪里来、用的什么参数', '{0} has no run.json, data source and parameters unproven'),
    (r'(\S+) 来自 (\S+)，不是真机数据', '{0} is from {1}, not the real robot'),
    (r'(\S+) 第 (\d+) 次，' + _NAME, '{0} press {1}, {2}'))]


def calib_en(text):
    """标定页面的文字。没有对应英文时返回空字符串。"""
    if text in _CALIB:
        return _CALIB[text]
    for pattern, template in _CALIB_PATTERN:
        m = pattern.fullmatch(text)
        if m:
            # 参数里可能是建议、材料名，或“硬 1–2（n = 3），中 …”这样的列表
            values = [_CALIB.get(v) or re.sub(_NAME + r'(?= |$)', lambda n: MATERIALS[n[1]], v) for v in m.groups()]
            table = str.maketrans({'，': ', ', '（': ' (', '）': ')'})
            return template.format(*(v.translate(table) for v in values))
    return ''
