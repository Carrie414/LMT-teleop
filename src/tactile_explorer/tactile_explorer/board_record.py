"""一块实体板的标定档案：按板号保存、检查和换用，不用改源代码。

  python3 -m tactile_explorer.board_record build --id LMT-B01 logs/calib/<run>/presses.csv --params press.yaml --out boards
  python3 -m tactile_explorer.board_record list boards
  python3 -m tactile_explorer.board_record show boards/LMT-B01.json --png board.png     # 不加 --png 则打开窗口

探索节点用 board_record:=<文件> 换用，它只读取 C0 和类别边界，不读取逐格参考值（那是真值，正式局不显示）。
导出就是复制这个 JSON；导入时核对格式、单位和指纹。没有采集的格子不写，也不用同类平均值补。
"""
import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

import yaml

from .calib_session import page_view
from .calibration import RECORD_FORMAT, read_labeled, read_sources
from .press import BOUNDS, PressParams

FORMAT = 1


def params_version(params):
    """同一组生效参数总是得到同一个版本号。从端配置里的 assist_param_version 也用它。"""
    return hashlib.sha256(json.dumps(params.to_dict(), sort_keys=True).encode()).hexdigest()[:12]


def _seal(data):
    return hashlib.sha256(json.dumps({k: v for k, v in data.items() if k != 'sha256'}, sort_keys=True,
                                     ensure_ascii=False).encode()).hexdigest()


def build(board_id, tables, params_file):
    """由带标签的按压表和冻结的参数生成档案。"""
    params = PressParams.from_dict(yaml.safe_load(Path(params_file).read_text(encoding='utf-8')))
    record = Path(params_file).with_suffix('.calib.json')
    calib = json.loads(record.read_text(encoding='utf-8')) if record.is_file() else None
    if calib is None or calib.get('format') != RECORD_FORMAT or calib['params'] != params.to_dict():
        raise ValueError(f'{params_file} 没有对应的标定记录，或标定之后改过：请先运行 experiment calibrate')
    presses, sources = [], {}
    for t in tables:
        found = read_labeled(t)
        presses += found
        sources.update(read_sources(found, t))
    if len({p.key for p in presses}) != len(presses):
        raise ValueError('同一次按压出现在两张表里')
    view = page_view(presses, params, {})
    if view['c0'] is not None and abs(view['c0'] - params.c0) > 0.02:
        raise ValueError(f"这些数据算出的 C0 = {view['c0']}，与参数里的 {params.c0} 不符：不是同一次标定")
    data = {'format': FORMAT, 'board_id': board_id, 'created': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'units': {'stiffness': 'N/mm', 'compliance': 'mm/N', 'force': 'N', 'length': 'mm'},
            'releasable': calib['releasable'], 'limits': calib['limits'], 'params': params.to_dict(),
            'params_version': params_version(params), 'sources': sources,
            'steel': view['steel'], 'materials': view['materials'], 'cells': view['cells']}
    data = json.loads(json.dumps(data))      # 元组变成列表，指纹才与读回来的一致
    return {**data, 'sha256': _seal(data)}


def load(path):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('format') != FORMAT or data.get('units', {}).get('stiffness') != 'N/mm':
        raise ValueError(f'{path} 的格式或单位不对，刚度必须是 N/mm')
    if data.get('sha256') != _seal(data):
        raise ValueError(f'{path} 的内容与指纹不符，可能被改过')
    PressParams.from_dict(data['params'])
    return data


def press_params(data, base=None):
    """换用档案里的 C0 和类别边界，其余参数沿用 base；标定时的其余参数与 base 不同就拒绝。"""
    base = (base or PressParams()).to_dict()
    other = [k for k in base if k not in (*BOUNDS, 'c0') and base[k] != data['params'].get(k)]
    if other:
        raise ValueError(f"板 {data['board_id']} 标定时的 {'、'.join(other)} 与现在的配置不同，不能直接换用")
    return PressParams.from_dict(data['params'])


def to_view(data):
    """档案 -> 标定页面。"""
    p = data['params']
    return dict(n=5, unit='N/mm', c0=p['c0'], c0_text='', c0_used=p['c0'], steel=data['steel'], materials=data['materials'],
                bounds={k: p[k] for k in BOUNDS}, bounds_text='', cells=data['cells'], curve=None,
                meta=dict(board_id=data['board_id'], purpose='已冻结的板档案', time=data['created'][:16].replace('T', ' '),
                          backend='、'.join(sorted({(s or {}).get('backend') or '来源不明' for s in data['sources'].values()})),
                          source='、'.join(data['sources']), version=data['params_version'], steel=False,
                          limits=data['limits']))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    b = sub.add_parser('build')
    b.add_argument('tables', nargs='+', help='标定用的 presses.csv')
    b.add_argument('--id', required=True)
    b.add_argument('--params', required=True)
    b.add_argument('--out', default='boards')
    sub.add_parser('list').add_argument('folder')
    s = sub.add_parser('show')
    s.add_argument('file')
    s.add_argument('--png')
    a = ap.parse_args(argv)
    try:
        if a.cmd == 'build':
            data, out = build(a.id, a.tables, a.params), Path(a.out)
            out.mkdir(parents=True, exist_ok=True)
            path = out / f'{a.id}.json'
            if path.exists():
                raise ValueError(f'{path} 已经存在：重新标定请用新的板号或版本名，不覆盖旧档案')
            path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
            print(f"已写入 {path}：{len(data['cells'])} 格有数据，其余留空；参数版本 {data['params_version']}")
            if data['limits']:
                print('不能用于真机：' + '；'.join(data['limits']))
        elif a.cmd == 'list':
            for f in sorted(Path(a.folder).glob('*.json')):
                d = load(f)
                print(f"{d['board_id']}  {d['created'][:16]}  参数 {d['params_version']}  {len(d['cells'])} 格  "
                      + ('可用于真机核对' if d['releasable'] else '只能用于仿真'))
        else:
            from .calib_page import open_page
            open_page(to_view(load(a.file)), a.png)
    except (KeyError, ValueError, OSError) as e:
        print(f'✗ {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
