#!/usr/bin/env python3
"""时延扫描汇总：把 run_delay_sweep.sh 的所有运行汇总成“时延–误差曲线”和“时延–主观体验表”

用法：
    python3 sweep_summary.py <sweep_dir> [--follower_root DIR] [--skip_s 2]
                             [--osc_threshold_mm 0.5] [--min_engaged_pct 50] [--include_invalid]

<sweep_dir> 下每个 delay_XXXms_runN[_redoK]/ 是一次 Leader 运行（含 run_meta.json）。
Follower 日志默认在 <sweep_dir>/follower/（session_*），也可以用 --follower_root 指定。

和整改后的阶段 1 对齐：每次运行先由 analyze_run.py 判断有效性——从未接合、接合比例太低、
控制循环卡顿（> stall_ms，离合被强制松开）、Leader 非 0 退出的运行默认不进入按档位的统计和曲线，
在 summary.md 里单独列出（--include_invalid 可以强制计入）。COMM_LOST（Leader 看门狗）事件
单独成列，不和振荡指标混在一起。

输出到 <sweep_dir>/summary/：
    runs.csv            每次运行一行（所有指标 + valid / invalid_reasons）
    by_delay.csv        按延迟档位聚合（均值 ± 标准差，只用有效运行）+ 主观记录
    summary.md          可直接贴进报告的表格 + “开始不稳定的延迟档位”判断 + 无效运行清单
    delay_vs_*.png      曲线
"""
import argparse
import json
import os
import re
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_run import analyze, _clean  # noqa: E402


def g(d, *path):
    for p in path:
        if d is None:
            return None
        d = d.get(p) if isinstance(d, dict) else None
    return d


def flatten(r, run_name):
    meta = r.get('meta') or {}
    m = re.search(r'delay_(\d+)ms_run(\d+)', run_name)
    reasons = g(r, 'validity', 'reasons') or []
    row = dict(
        run=run_name,
        delay_ms=meta.get('delay_ms', int(m.group(1)) if m else None),
        rep=meta.get('run', int(m.group(2)) if m else None),
        jitter_ms=meta.get('jitter_ms'), loss_set_pct=meta.get('loss_pct'),
        valid=bool(g(r, 'validity', 'valid') if g(r, 'validity', 'valid') is not None else True),
        invalid_reasons=';'.join(reasons),
        warnings=';'.join(g(r, 'validity', 'warnings') or []),
        rtt_mean_ms=g(r, 'net_state_dir', 'rtt_ms', 'mean'),
        rtt_std_ms=g(r, 'net_state_dir', 'rtt_ms', 'std'),
        rtt_p95_ms=g(r, 'net_state_dir', 'rtt_ms', 'p95'),
        rtt_max_ms=g(r, 'net_state_dir', 'rtt_ms', 'max'),
        one_way_ms=g(r, 'net_state_dir', 'one_way_ms_est'),
        rate_state_hz=g(r, 'net_state_dir', 'rate_hz'),
        rate_cmd_hz=g(r, 'net_cmd_dir', 'rate_hz'),
        kbit_state=g(r, 'net_state_dir', 'throughput_kbit_s'),
        kbit_cmd=g(r, 'net_cmd_dir', 'throughput_kbit_s'),
        loss_state_pct=g(r, 'net_state_dir', 'loss_pct'),
        loss_cmd_pct=g(r, 'net_cmd_dir', 'loss_pct'),
        ooo_state=g(r, 'net_state_dir', 'out_of_order'),
        ooo_cmd=g(r, 'net_cmd_dir', 'out_of_order'),
        sessions_state=g(r, 'net_state_dir', 'sessions'),
        sessions_cmd=g(r, 'net_cmd_dir', 'sessions'),
        max_gap_state_ms=g(r, 'net_state_dir', 'max_gap_ms'),
        e2e_rms_mm=g(r, 'tracking_end_to_end', 'rms_mm'),
        e2e_max_mm=g(r, 'tracking_end_to_end', 'max_mm'),
        e2e_lag_ms=g(r, 'tracking_end_to_end', 'lag_ms'),
        fol_rms_mm=g(r, 'tracking_follower', 'rms_mm'),
        fol_max_mm=g(r, 'tracking_follower', 'max_mm'),
        fol_lag_ms=g(r, 'tracking_follower', 'lag_ms'),
        osc_mm=g(r, 'tracking_end_to_end', 'oscillation_mm'),
        force_mean_N=g(r, 'force', 'norm_N', 'mean'),
        force_max_N=g(r, 'force', 'norm_N', 'max'),
        force_max_ever_N=g(r, 'force', 'max_ever_N'),
        force_osc_N=g(r, 'force', 'oscillation_N'),
        force_sat_pct=g(r, 'force', 'saturated_pct'),
        loop_rate_hz=g(r, 'leader_loop', 'rate_hz'),
        loop_overruns=g(r, 'leader_loop', 'overruns'),
        loop_stalls=g(r, 'leader_loop', 'stalls'),
        loop_stalls_whole_run=g(r, 'leader_loop', 'stalls_whole_run'),
        max_loop_dt_ms=g(r, 'leader_loop', 'max_loop_dt_ms_whole_run'),
        engaged_pct=g(r, 'leader_loop', 'engaged_pct'),
        comm_lost_events=g(r, 'leader_loop', 'comm_lost_events'),
        comm_lost_pct=g(r, 'leader_loop', 'comm_lost_pct'),
        follower_watchdog_pct=g(r, 'follower_status_flags', 'watchdog_pct'),
        follower_found=bool(r.get('follower_session')),
        follower_sessions=len(r.get('follower_sessions') or []),
        leader_exit_code=g(r, 'run_result', 'exit_code'),
    )
    return row


def mean_std(df, col):
    v = pd.to_numeric(df[col], errors='coerce')
    return v.mean(), v.std(ddof=1) if v.notna().sum() > 1 else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sweep_dir')
    ap.add_argument('--follower_root', default=None)
    ap.add_argument('--skip_s', type=float, default=2.0)
    ap.add_argument('--osc_threshold_mm', type=float, default=0.5,
                    help='high-pass (>3 Hz) RMS of follower motion above which a run counts as oscillating')
    ap.add_argument('--min_engaged_pct', type=float, default=50.0,
                    help='runs engaged for less than this share of the analysis window are invalid')
    ap.add_argument('--include_invalid', action='store_true',
                    help='also aggregate runs marked invalid (stall / never engaged / leader failed)')
    ap.add_argument('--no_plots', action='store_true')
    a = ap.parse_args()

    sweep = os.path.abspath(a.sweep_dir)
    froot = a.follower_root or (os.path.join(sweep, 'follower') if os.path.isdir(os.path.join(sweep, 'follower')) else None)
    runs = sorted(d for d in os.listdir(sweep)
                  if os.path.isdir(os.path.join(sweep, d)) and os.path.exists(os.path.join(sweep, d, 'leader_net.csv')))
    if not runs:
        raise SystemExit(f'no runs (folders with leader_net.csv) in {sweep}')

    rows = []
    for rn in runs:
        print(f'[sweep] analyzing {rn} ...', flush=True)
        r = _clean(analyze(os.path.join(sweep, rn), froot, a.skip_s, min_engaged_pct=a.min_engaged_pct))
        os.makedirs(os.path.join(sweep, rn, 'analysis'), exist_ok=True)
        with open(os.path.join(sweep, rn, 'analysis', 'summary.json'), 'w') as fh:
            json.dump(r, fh, indent=2, ensure_ascii=False)
        rows.append(flatten(r, rn))
    df = pd.DataFrame(rows).sort_values(['delay_ms', 'rep', 'run'])
    out = os.path.join(sweep, 'summary')
    os.makedirs(out, exist_ok=True)
    df.to_csv(os.path.join(out, 'runs.csv'), index=False)

    invalid = df[~df['valid']]
    use = df if a.include_invalid else df[df['valid']]
    if use.empty:
        print('[sweep] WARNING: no valid runs to aggregate (see runs.csv / invalid_reasons)', file=sys.stderr)

    # ---- 主观记录（有 tag 列时只取参与统计的运行；重做前那次无效运行的感受不混进来） ----
    notes_path = os.path.join(sweep, 'subjective_notes.csv')
    notes = pd.read_csv(notes_path) if os.path.exists(notes_path) and os.path.getsize(notes_path) > 0 else None
    if notes is not None and 'tag' in notes.columns and not a.include_invalid:
        notes = notes[notes['tag'].isin(set(use['run']))]

    # ---- 按档位聚合 ----
    cols = ['rtt_mean_ms', 'rtt_std_ms', 'rtt_max_ms', 'one_way_ms', 'rate_state_hz', 'rate_cmd_hz',
            'loss_state_pct', 'loss_cmd_pct', 'e2e_rms_mm', 'e2e_max_mm', 'e2e_lag_ms', 'fol_rms_mm',
            'osc_mm', 'force_mean_N', 'force_max_N', 'force_osc_N', 'loop_rate_hz', 'max_loop_dt_ms']
    agg = []
    for d, grp_all in df.groupby('delay_ms'):
        grp = grp_all if a.include_invalid else grp_all[grp_all['valid']]
        row = dict(delay_ms=d, runs=len(grp_all), valid_runs=int(grp_all['valid'].sum()))
        for c in cols:
            m, s = mean_std(grp, c) if len(grp) else (np.nan, np.nan)
            row[c] = m
            row[c + '_std'] = s
        row['oscillating_runs'] = int((pd.to_numeric(grp['osc_mm'], errors='coerce') > a.osc_threshold_mm).sum())
        row['comm_lost_events'] = int(pd.to_numeric(grp['comm_lost_events'], errors='coerce').fillna(0).sum())
        row['stalls_all_runs'] = int(pd.to_numeric(grp_all['loop_stalls_whole_run'], errors='coerce').fillna(0).sum())
        if notes is not None and len(notes):
            nd = notes[notes['delay_ms'] == d]
            if len(nd):
                row['drag_mean'] = pd.to_numeric(nd['drag_1to5'], errors='coerce').mean()
                row['osc_reported'] = int(nd['oscillation_yes_no'].astype(str).str.lower().str.startswith('y').sum())
                row['notes'] = ' | '.join(str(x) for x in nd['notes'].dropna() if str(x).strip() and str(x) != 'nan')
        agg.append(row)
    by = pd.DataFrame(agg).sort_values('delay_ms')
    by.to_csv(os.path.join(out, 'by_delay.csv'), index=False)

    # ---- 不稳定档位判断（客观 + 主观，取最早出现者；只看有效运行） ----
    unstable_obj = by.loc[by['oscillating_runs'] > 0, 'delay_ms']
    unstable_sub = by.loc[by['osc_reported'].fillna(0) > 0, 'delay_ms'] if 'osc_reported' in by else pd.Series(dtype=float)
    first_obj = int(unstable_obj.min()) if len(unstable_obj) else None
    first_sub = int(unstable_sub.min()) if len(unstable_sub) else None
    first_cl = by.loc[by['comm_lost_events'] > 0, 'delay_ms']
    first_cl = int(first_cl.min()) if len(first_cl) else None

    # ---- summary.md ----
    def f(v, nd=2):
        return '-' if v is None or (isinstance(v, float) and not np.isfinite(v)) else f'{v:.{nd}f}'
    L = [f'# 时延实验汇总：{os.path.basename(sweep)}', '',
         f'运行数 {len(df)}（有效 {int(df["valid"].sum())}），延迟档位 {", ".join(str(int(x)) for x in by["delay_ms"])} ms'
         '（单向，netem 两端对称）。'
         + ('' if a.include_invalid else '下面的统计只用有效运行。'), '',
         '## 网络', '',
         '| 设定单向延迟 (ms) | 有效/总运行 | RTT 均值 ± 标准差 (ms) | RTT 最大 (ms) | 估计单向 (ms) | 状态包速率 (Hz) | 命令包速率 (Hz) | 丢包 F→L / L→F (%) |',
         '|---|---|---|---|---|---|---|---|']
    for _, r in by.iterrows():
        L.append(f"| {int(r.delay_ms)} | {int(r.valid_runs)}/{int(r.runs)} | {f(r.rtt_mean_ms)} ± {f(r.rtt_mean_ms_std)} | "
                 f"{f(r.rtt_max_ms)} | {f(r.one_way_ms)} | "
                 f"{f(r.rate_state_hz, 0)} | {f(r.rate_cmd_hz, 0)} | {f(r.loss_state_pct, 3)} / {f(r.loss_cmd_pct, 3)} |")
    L += ['', '## 控制表现', '',
          '| 设定单向延迟 (ms) | 端到端误差 RMS (mm) | 端到端误差最大 (mm) | 滞后 (ms) | Follower 侧误差 RMS (mm) | 振荡指标 (mm) | |F| 均值 / 最大 (N) | COMM_LOST 次数 | 拖拽感 (1-5) | 报告发抖次数 |',
          '|---|---|---|---|---|---|---|---|---|---|']
    for _, r in by.iterrows():
        L.append(f"| {int(r.delay_ms)} | {f(r.e2e_rms_mm)} ± {f(r.e2e_rms_mm_std)} | {f(r.e2e_max_mm)} | {f(r.e2e_lag_ms, 0)} | "
                 f"{f(r.fol_rms_mm)} | {f(r.osc_mm, 3)} | {f(r.force_mean_N)} / {f(r.force_max_N)} | "
                 f"{int(r.comm_lost_events)} | "
                 f"{f(r.get('drag_mean'), 1)} | {int(r['osc_reported']) if pd.notna(r.get('osc_reported', np.nan)) else '-'} |")
    L += ['', '## Leader 循环健康度', '',
          '| 设定单向延迟 (ms) | 循环频率 (Hz) | 最大周期间隔 (ms) | 卡顿次数（全部运行） |',
          '|---|---|---|---|']
    for _, r in by.iterrows():
        L.append(f"| {int(r.delay_ms)} | {f(r.loop_rate_hz, 1)} | {f(r.max_loop_dt_ms, 1)} | {int(r.stalls_all_runs)} |")
    L += ['', '## 结论（自动判断，需结合视频和主观记录复核）', '',
          f'- 振荡指标（Follower 运动 > 3 Hz 分量 RMS）首次超过 {a.osc_threshold_mm} mm 的档位：'
          + (f'**{first_obj} ms**' if first_obj is not None else '**未出现**'),
          f'- 操作者首次报告发抖 / 弹跳的档位：**{first_sub if first_sub is not None else "未记录 / 未出现"}** ms',
          f'- 首次出现 COMM_LOST（Leader 看门狗断流）的档位：**{first_cl if first_cl is not None else "未出现"}**'
          + (' ms' if first_cl is not None else '')
          + '。恒定延迟不会触发看门狗；出现时多半是丢包 / 抖动 / 断流，和控制振荡分开解释。',
          '- 振荡档位就是阶段 4 TDPA 的对照基线。', '',
          '说明：端到端误差 = Leader 发出的目标与 Leader 收到的实际位置之差，包含两段网络时延，对应操作者的感受；'
          'Follower 侧误差 = 同一台机器、同一时钟下目标与实际之差，只反映控制器本身。'
          'Gazebo 实时因子 < 1 时会表现为额外的“时延”，报告里要同时给出实验时的实时因子。']
    if len(invalid):
        L += ['', '## 无效运行（未计入上面的统计）' if not a.include_invalid else '## 被标为无效的运行（已用 --include_invalid 计入）',
              '', '| 运行 | 原因 | 卡顿 | 最大周期间隔 (ms) | 接合比例 (%) | Leader 退出码 |', '|---|---|---|---|---|---|']
        for _, r in invalid.iterrows():
            L.append(f"| {r.run} | {r.invalid_reasons} | {int(r.loop_stalls) if pd.notna(r.loop_stalls) else '-'} | "
                     f"{f(r.max_loop_dt_ms, 1)} | {f(r.engaged_pct, 1)} | "
                     f"{int(r.leader_exit_code) if pd.notna(r.leader_exit_code) else '-'} |")
        L.append('')
        L.append('原因说明：never_engaged = 整次没有接合；engaged_only_X = 接合时间不足；stalls = 控制循环卡顿 '
                 '（> stall_ms，离合被强制松开）；leader_exit_code = Leader 异常退出（端口被占、设备打不开等）。')
    warned = df[df['warnings'].astype(str).str.len() > 0]
    if len(warned):
        L += ['', '## 警告（已计入统计，但条件和 1 kHz 设计不同，报告里要写明）', '',
              '| 运行 | 警告 | 循环频率 (Hz) |', '|---|---|---|']
        for _, r in warned.iterrows():
            L.append(f"| {r.run} | {r.warnings} | {f(r.loop_rate_hz, 1)} |")
    with open(os.path.join(out, 'summary.md'), 'w') as fh:
        fh.write('\n'.join(L) + '\n')
    print('\n'.join(L))

    # ---- 曲线（只画有效运行聚合出来的点） ----
    if not a.no_plots and len(by):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        x = by['delay_ms'].to_numpy(dtype=float)

        def errplot(ax, col, label, color):
            y = by[col].to_numpy(dtype=float)
            e = by[col + '_std'].fillna(0).to_numpy(dtype=float)
            ax.errorbar(x, y, yerr=e, marker='o', capsize=3, color=color, label=label)

        fig, ax = plt.subplots(figsize=(6.5, 4))
        errplot(ax, 'rtt_mean_ms', 'measured RTT', '#2a6fdb')
        base = by['rtt_mean_ms'].iloc[0] if len(by) else 0
        ax.plot(x, 2 * x + (base if np.isfinite(base) else 0), ls='--', color='0.5', label='2 x set delay + baseline')
        ax.set_xlabel('set one-way delay [ms]'), ax.set_ylabel('RTT [ms]'), ax.grid(alpha=0.3), ax.legend()
        ax.set_title('Latency')
        fig.tight_layout(), fig.savefig(os.path.join(out, 'delay_vs_rtt.png'), dpi=140), plt.close(fig)

        fig, ax = plt.subplots(figsize=(6.5, 4))
        errplot(ax, 'e2e_rms_mm', 'end-to-end RMS error', '#d9534f')
        if by['fol_rms_mm'].notna().any():
            errplot(ax, 'fol_rms_mm', 'follower-side RMS error', '#5cb85c')
        if first_obj is not None:
            ax.axvline(first_obj, color='k', ls=':', label=f'oscillation from {first_obj} ms')
        ax.set_xlabel('set one-way delay [ms]'), ax.set_ylabel('tracking error RMS [mm]'), ax.grid(alpha=0.3)
        ax.legend(), ax.set_title('Delay vs tracking error')
        fig.tight_layout(), fig.savefig(os.path.join(out, 'delay_vs_tracking_error.png'), dpi=140), plt.close(fig)

        fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
        errplot(ax[0], 'rate_state_hz', 'state pkts (F->L)', '#2a6fdb')
        if by['rate_cmd_hz'].notna().any():
            errplot(ax[0], 'rate_cmd_hz', 'cmd pkts (L->F)', '#f0ad4e')
        ax[0].axhline(1000, color='0.5', ls='--', lw=0.8)
        ax[0].set_xlabel('set one-way delay [ms]'), ax[0].set_ylabel('packets / s'), ax[0].legend(), ax[0].grid(alpha=0.3)
        ax[0].set_title('Throughput')
        errplot(ax[1], 'loss_state_pct', 'F->L', '#2a6fdb')
        if by['loss_cmd_pct'].notna().any():
            errplot(ax[1], 'loss_cmd_pct', 'L->F', '#f0ad4e')
        ax[1].set_xlabel('set one-way delay [ms]'), ax[1].set_ylabel('loss [%]'), ax[1].legend(), ax[1].grid(alpha=0.3)
        ax[1].set_title('Packet loss')
        fig.tight_layout(), fig.savefig(os.path.join(out, 'delay_vs_network.png'), dpi=140), plt.close(fig)

        fig, ax = plt.subplots(figsize=(6.5, 4))
        errplot(ax, 'osc_mm', 'follower oscillation (>3 Hz RMS)', '#5c3d99')
        ax.axhline(a.osc_threshold_mm, color='k', ls=':', lw=0.8, label='threshold')
        ax.set_xlabel('set one-way delay [ms]'), ax.set_ylabel('[mm]'), ax.grid(alpha=0.3), ax.legend()
        ax.set_title('Oscillation index')
        fig.tight_layout(), fig.savefig(os.path.join(out, 'delay_vs_oscillation.png'), dpi=140), plt.close(fig)
        print(f'\n[sweep] plots + tables in {out}')


if __name__ == '__main__':
    main()
