"""实验名单：哪些局算正式数据，由名单决定，不由文件夹里有什么决定。只用标准库。

CSV，表头至少有 run_id 和 kind，可以另加 participant、note 等列：
  run_id   目录全名；或目录名里日期时间之前的部分（计划名，例如 SIM_P01_S06_R01）
  kind     formal（正式首测）/ retake（补测）/ trial（试录、练习）
计划名对应多个目录（重复录制）时不替你选，必须改写成目录全名。
"""
import csv
import re

KINDS = ('formal', 'retake', 'trial')
_STAMP = re.compile(r'_\d{8}_\d{6}(_\d+)?$')


def read_roster(path):
    """返回 {run_id: kind}，保持名单里的顺序。"""
    out = {}
    with open(path, encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if not {'run_id', 'kind'} <= set(reader.fieldnames or ()):
            raise ValueError(f'{path} 需要 run_id 和 kind 两列')
        for line, row in enumerate(reader, start=2):
            name, kind = (row['run_id'] or '').strip(), (row['kind'] or '').strip()
            if not name or kind not in KINDS:
                raise ValueError(f'{path} 第 {line} 行：run_id 不能为空，kind 必须是 {KINDS}')
            if name in out:
                raise ValueError(f'{path} 第 {line} 行：{name} 重复')
            out[name] = kind
    if not out:
        raise ValueError(f'{path} 是空的')
    return out


def match(roster, names):
    """把名单对到实际目录。返回 ({名单里的名字: 目录名或 None}, 问题列表, 不在名单里的目录)。"""
    names, found, problems = list(names), {}, []
    for want in roster:
        hits = [n for n in names if n == want] or [n for n in names if _STAMP.sub('', n) == want]
        if len(hits) > 1:
            problems.append(f'{want} 对应多个目录：{"、".join(hits)}。请在名单里写目录全名')
        elif not hits:
            problems.append(f'{want} 在名单里，但没有记录')
        found[want] = hits[0] if len(hits) == 1 else None
    used = [n for n in found.values() if n]
    for n in {n for n in used if used.count(n) > 1}:
        problems.append(f'{n} 被名单里的多行同时引用')
    return found, problems, [n for n in names if n not in used]
