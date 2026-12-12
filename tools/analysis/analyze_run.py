#!/usr/bin/env python3
"""单次运行分析：方案“评测指标”里的五项（时延、吞吐量、丢包率、位置跟踪误差、力）+ 循环健康度 + 有效性判断

用法：
    python3 analyze_run.py <leader_run_dir> [--follower_root DIR] [--skip_s 2] [--min_engaged_pct 50] [--no_plots]

<leader_run_dir>   Leader 的一次运行目录（含 leader_control.csv、leader_net.csv），
                   或 udp_baseline 的输出目录（只有 leader_net.csv）
--follower_root    Follower 侧日志根目录（桥接节点 / mock_follower 的 <log_dir>/<tag>，里面是 session_*）。
                   脚本按时间重叠自动找到对应会话。不给则只在 run_dir 及其上级的 follower/ 下找。

和整改后的阶段 1 对齐：
  * leader_control.csv 末尾新增的 t_mono_ns / loop_dt_ms / stalled 三列：循环频率按单调时钟算，
    统计卡顿（> stall_ms）次数和最大周期间隔。旧日志没有这三列时自动退回旧算法。
  * 丢包统计和 SeqTracker 一致：收包间隔 > 0.5 s 或序号大幅倒退就切成新“会话”，每个会话内分别统计缺失，
    再求和（= totalLost）；同时给出会话数。以前只看最后一个会话，前面的数据被丢掉。
  * Leader 卡顿 > 0.5 s 时桥接节点会把日志切成多个 session_*，这里把同一次运行重叠的会话合并。
  * 有效性：从未接合、接合比例太低、窗口内有卡顿、Leader 非 0 退出的运行标为无效（valid = false），
    sweep_summary.py 默认不把它们计入时延–误差统计。COMM_LOST（看门狗）事件单独计数，不当成振荡。

输出：<run_dir>/analysis/summary.json、summary.txt、*.png
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np
import pandas as pd

PHASE_WAIT, PHASE_RELEASED, PHASE_ENGAGED, PHASE_COMM_LOST = 0, 1, 2, 3
RESET_GAP_S = 0.5     # = SeqTracker 默认 reset_gap（net_stats.hpp）
BIG_JUMP = 30000      # = SeqTracker::kBigJump：序号倒退超过它视为对端重启


# ----------------------------------------------------------------------------- 读取
def _read_csv(path):
    if not path or not os.path.exists(path) or os.path.getsize(path) == 0:
        return None
    df = pd.read_csv(path)
    return df if len(df) else None


def _read_json(path):
    if not os.path.exists(path):
        return None
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def _session_span(path):
    trk = os.path.join(path, 'follower_track.csv')
    if not os.path.exists(trk) or os.path.getsize(trk) == 0:
        return None
    try:
        t = pd.read_csv(trk, usecols=['t_ns'])['t_ns']
    except Exception:
        return None
    return None if t.empty else (int(t.iloc[0]), int(t.iloc[-1]))


def find_follower_sessions(run_dir, leader_t0_ns, leader_t1_ns, follower_root=None):
    """找与 Leader 运行时间重叠的 session_* 目录。

    先取重叠最多的一个；Leader 中途卡顿 > 0.5 s 时桥接节点会把同一次运行切成几个会话，
    所以再把“自身一半以上落在 Leader 时间窗内”的其他会话也并进来
    （两台机器时钟有偏差时，这个条件能避免把相邻那次运行的会话拉进来）。
    返回 (按时间排序的会话列表, 总重叠秒数)。
    """
    candidates = []
    roots = [follower_root] if follower_root else []
    roots += [run_dir, os.path.join(run_dir, 'follower'), os.path.join(os.path.dirname(run_dir), 'follower')]
    for root in roots:
        if not root or not os.path.isdir(root):
            continue
        # run_dir 里直接有 follower_track.csv（例如手动拷过来的）
        if os.path.exists(os.path.join(root, 'follower_track.csv')):
            candidates.append(root)
        candidates += glob.glob(os.path.join(root, '**', 'session_*'), recursive=True)
    spans = {}
    for c in sorted(set(candidates)):
        s = _session_span(c)
        if s:
            spans[c] = s
    if not spans:
        return [], 0.0

    def overlap(s):
        return min(s[1], leader_t1_ns) - max(s[0], leader_t0_ns)

    best = max(spans, key=lambda c: overlap(spans[c]))
    if overlap(spans[best]) <= 0:
        return [], 0.0
    chosen = [best]
    for c, s in spans.items():
        if c == best:
            continue
        dur = max(s[1] - s[0], 1)
        if overlap(s) > 0.5 * dur:
            chosen.append(c)
    chosen.sort(key=lambda c: spans[c][0])
    return chosen, sum(max(overlap(spans[c]), 0) for c in chosen) * 1e-9


def _concat_sessions(sessions, name):
    dfs = [d for d in (_read_csv(os.path.join(s, name)) for s in sessions) if d is not None]
    if not dfs:
        return None
    df = pd.concat(dfs, ignore_index=True)
    key = 't_rx_ns' if 't_rx_ns' in df.columns else 't_ns'
    return df.sort_values(key, kind='stable').reset_index(drop=True)


# ----------------------------------------------------------------------------- 指标
def stats(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return dict(n=0, mean=None, std=None, min=None, p50=None, p95=None, p99=None, max=None)
    return dict(n=int(x.size), mean=float(x.mean()), std=float(x.std(ddof=1)) if x.size > 1 else 0.0,
                min=float(x.min()), p50=float(np.percentile(x, 50)), p95=float(np.percentile(x, 95)),
                p99=float(np.percentile(x, 99)), max=float(x.max()))


def session_ids(seq, t_s):
    """和 SeqTracker 相同的会话切分：间隔 > RESET_GAP_S 或序号倒退 > BIG_JUMP 开始新会话"""
    brk = np.zeros(len(seq), dtype=bool)
    if len(seq) > 1:
        brk[1:] = (np.diff(t_s) > RESET_GAP_S) | (np.diff(seq) < -BIG_JUMP)
    return np.cumsum(brk)


def net_metrics(net, nominal_hz=1000.0, gap_flag_ms=50.0):
    """丢包 / 乱序 / 重复 / 吞吐量 / RTT（RTT 只对 Leader 侧日志有意义）

    丢包、乱序、重复按会话分别统计再求和（= SeqTracker 的 totalLost 口径）。
    """
    if net is None or len(net) == 0:
        return None
    seq_all = net['seq'].to_numpy(dtype=np.int64)
    t = net['t_rx_ns'].to_numpy(dtype=np.float64) * 1e-9
    sid = session_ids(seq_all, t)
    expected = lost = dup = ooo = 0
    for k in np.unique(sid):
        seq = seq_all[sid == k]
        uniq = np.unique(seq)
        e = int(seq.max() - seq.min() + 1)
        d = int(seq.size - uniq.size)
        running_max = np.maximum.accumulate(seq)
        expected += e
        lost += e - uniq.size
        dup += d
        ooo += max(int(np.sum(seq[1:] < running_max[:-1]) - d), 0)
    T = t[-1] - t[0] if t.size > 1 else float('nan')
    rate = (len(net) - 1) / T if T and T > 0 else float('nan')
    kbit = net['bytes'].sum() * 8 / T / 1e3 if T and T > 0 else float('nan')
    rtt = net.loc[(net['rtt_ns'] >= 0) & (net['accepted'] == 1), 'rtt_ns'].to_numpy(dtype=float) * 1e-6
    # 包间隔（到达抖动）
    gaps = np.diff(t) * 1e3
    return dict(
        duration_s=float(T), packets=int(len(net)), expected=int(expected), lost=int(lost),
        loss_pct=100.0 * lost / expected if expected else 0.0, out_of_order=int(ooo), duplicates=int(dup),
        sessions=int(sid.max() + 1) if sid.size else 0,
        rate_hz=float(rate), rate_vs_nominal_pct=100.0 * rate / nominal_hz if nominal_hz else None,
        throughput_kbit_s=float(kbit),
        rtt_ms=stats(rtt), one_way_ms_est=(float(np.mean(rtt)) / 2 if rtt.size else None),
        interarrival_ms=stats(gaps), max_gap_ms=float(gaps.max()) if gaps.size else None,
        gaps_over_flag=int(np.sum(gaps > gap_flag_ms)) if gaps.size else 0, gap_flag_ms=gap_flag_ms,
    )


def estimate_lag_ms(t_s, a, b, max_lag_s=1.0):
    """b 相对 a 的滞后（互相关峰值），用于看“实际位置比目标落后多少”"""
    if len(t_s) < 200:
        return None
    dt = np.median(np.diff(t_s))
    if not np.isfinite(dt) or dt <= 0:
        return None
    grid = np.arange(t_s[0], t_s[-1], dt)
    ai = np.interp(grid, t_s, a) - np.mean(a)
    bi = np.interp(grid, t_s, b) - np.mean(b)
    if np.std(ai) < 1e-6:
        return None
    n = len(grid)
    max_k = min(int(max_lag_s / dt), n - 1)
    best_k, best_c = 0, -np.inf
    for k in range(0, max_k + 1, max(1, max_k // 400)):
        c = np.dot(ai[:n - k], bi[k:]) / (n - k)
        if c > best_c:
            best_c, best_k = c, k
    return float(best_k * dt * 1e3)


def oscillation_index(t_s, x, f_hp=3.0):
    """高通（> f_hp Hz）分量的 RMS：系统发抖时明显变大。标准动作是 0.25-0.5 Hz 的慢速往返。"""
    if len(t_s) < 200:
        return None
    dt = np.median(np.diff(t_s))
    if not np.isfinite(dt) or dt <= 0:
        return None
    grid = np.arange(t_s[0], t_s[-1], dt)
    xi = np.interp(grid, t_s, x)
    X = np.fft.rfft(xi - xi.mean())
    f = np.fft.rfftfreq(len(xi), dt)
    X[f < f_hp] = 0
    return float(np.sqrt(np.mean(np.fft.irfft(X, len(xi)) ** 2)))


def tracking_metrics(t_ns, pt, pa, mask):
    """|p_target - p_actual| 的 RMS / 最大值（3D 范数，单位 mm）+ 各轴 RMS + 滞后"""
    if mask.sum() < 10:
        return None
    t = t_ns[mask] * 1e-9
    e = pt[mask] - pa[mask]
    en = np.linalg.norm(e, axis=1) * 1e3
    axis = int(np.argmax(np.std(pt[mask], axis=0)))  # 运动幅度最大的轴
    return dict(
        samples=int(mask.sum()),
        rms_mm=float(np.sqrt(np.mean(en ** 2))), max_mm=float(en.max()), mean_mm=float(en.mean()),
        rms_axis_mm=[float(np.sqrt(np.mean(e[:, i] ** 2)) * 1e3) for i in range(3)],
        dominant_axis='xyz'[axis],
        lag_ms=estimate_lag_ms(t, pt[mask][:, axis], pa[mask][:, axis]),
        oscillation_mm=(lambda v: v * 1e3 if v is not None else None)(oscillation_index(t, pa[mask][:, axis])),
    )


def loop_metrics(w, full):
    """Leader 循环健康度。w = 分析窗口内的行，full = 整个运行"""
    has_mono = 't_mono_ns' in w.columns and 'loop_dt_ms' in w.columns and 'stalled' in w.columns
    if has_mono:
        # 单调时钟：不受系统时间调整影响；loop_dt_ms 第一行是 0（没有上一周期）
        dts = w['loop_dt_ms'].to_numpy(dtype=float)
        dts = dts[dts > 0]
        stalls_w = int(w['stalled'].sum())
        stalls_all = int(full['stalled'].sum())
        ldt_all = full['loop_dt_ms'].to_numpy(dtype=float)
        max_dt_all = float(ldt_all.max()) if ldt_all.size else None
        span = (full['t_mono_ns'].iloc[-1] - full['t_mono_ns'].iloc[0]) * 1e-9 if len(full) > 1 else None
    else:
        # 旧日志：只能用系统时钟 t_ns 差分，没有卡顿标记
        dts = np.diff(w['t_ns'].to_numpy(dtype=np.float64)) * 1e-6
        stalls_w = stalls_all = None
        d_all = np.diff(full['t_ns'].to_numpy(dtype=np.float64)) * 1e-6
        max_dt_all = float(d_all.max()) if d_all.size else None
        span = (full['t_ns'].iloc[-1] - full['t_ns'].iloc[0]) * 1e-9 if len(full) > 1 else None
    phase = w['phase'].to_numpy()
    cl = phase == PHASE_COMM_LOST
    cl_events = int(np.sum(cl[1:] & ~cl[:-1]) + (1 if cl.size and cl[0] else 0))
    return dict(
        clock='monotonic' if has_mono else 'system (old log)',
        rate_hz=float(1e3 / np.mean(dts)) if dts.size else None, period_ms=stats(dts),
        overruns=int(w['overrun'].sum()),
        engaged_pct=float(100 * (phase == PHASE_ENGAGED).mean()) if len(w) else 0.0,
        comm_lost_pct=float(100 * cl.mean()) if len(w) else 0.0, comm_lost_events=cl_events,
        stalls=stalls_w, stalls_whole_run=stalls_all, max_loop_dt_ms_whole_run=max_dt_all,
        run_span_s=float(span) if span is not None else None,
    )


def analyze(run_dir, follower_root=None, skip_s=2.0, nominal_hz=1000.0, min_engaged_pct=50.0):
    run_dir = os.path.abspath(run_dir)
    out = dict(run_dir=run_dir)
    lnet = _read_csv(os.path.join(run_dir, 'leader_net.csv'))
    lctl = _read_csv(os.path.join(run_dir, 'leader_control.csv'))
    if lnet is None and lctl is None:
        raise SystemExit(f'no leader_net.csv / leader_control.csv in {run_dir}')

    # ---- 时间窗：第一次 ENGAGED 之后 skip_s 秒起 ----
    t_start = t_end = None
    ever_engaged = False
    if lctl is not None:
        eng = lctl[lctl['phase'] == PHASE_ENGAGED]
        ever_engaged = len(eng) > 0
        if ever_engaged:
            t_start = int(eng['t_ns'].iloc[0] + skip_s * 1e9)
        t_end = int(lctl['t_ns'].iloc[-1])
    if t_start is None and lnet is not None:
        t_start = int(lnet['t_rx_ns'].iloc[0] + skip_s * 1e9)
        t_end = int(lnet['t_rx_ns'].iloc[-1])
    if t_start is None:  # 只有控制日志、且从未接合
        t_start = int(lctl['t_ns'].iloc[0])
    out['window_s'] = (t_end - t_start) * 1e-9
    if lnet is not None:
        lnet = lnet[(lnet['t_rx_ns'] >= t_start) & (lnet['t_rx_ns'] <= t_end)]

    # ---- 1-3：时延、吞吐量、丢包（Follower -> Leader 方向） ----
    out['net_state_dir'] = net_metrics(lnet, nominal_hz)

    # ---- Leader 控制日志 ----
    if lctl is not None:
        w = lctl[(lctl['t_ns'] >= t_start) & (lctl['t_ns'] <= t_end)]
        t_ns = w['t_ns'].to_numpy(dtype=np.float64)
        pt = w[['pt_x', 'pt_y', 'pt_z']].to_numpy()
        ps = w[['ps_x', 'ps_y', 'ps_z']].to_numpy()
        f = w[['f_x', 'f_y', 'f_z']].to_numpy()
        engaged = (w['phase'] == PHASE_ENGAGED).to_numpy()
        fn = np.linalg.norm(f, axis=1)
        out['leader_loop'] = loop_metrics(w, lctl)
        # 端到端误差：Leader 发出的目标 vs Leader 看到的 Follower 位置（含两段网络时延，操作者感受到的）
        out['tracking_end_to_end'] = tracking_metrics(t_ns, pt, ps, engaged)
        fn_all = np.linalg.norm(lctl[['f_x', 'f_y', 'f_z']].to_numpy(), axis=1)
        out['force'] = dict(
            norm_N=stats(fn[engaged]) if engaged.any() else stats([]),
            saturated_pct=float(100 * w['saturated'][engaged].mean()) if engaged.any() else 0.0,
            oscillation_N=(oscillation_index(t_ns[engaged] * 1e-9, fn[engaged]) if engaged.sum() > 200 else None),
            max_ever_N=float(fn_all.max()) if fn_all.size else 0.0,
        )
        t0, t1 = int(lctl['t_ns'].iloc[0]), int(lctl['t_ns'].iloc[-1])
    else:
        t0, t1 = t_start, t_end

    # ---- Follower 侧：命令方向的网络 + 控制器本身的跟踪误差（同一时钟下对齐） ----
    sessions, overlap = find_follower_sessions(run_dir, t0, t1, follower_root)
    out['follower_session'] = sessions[0] if sessions else None
    out['follower_sessions'] = sessions
    if sessions:
        out['follower_overlap_s'] = overlap
        fnet = _concat_sessions(sessions, 'follower_net.csv')
        ftrk = _concat_sessions(sessions, 'follower_track.csv')
        # 两台机器时钟可能有偏差：Follower 侧按“它自己的”时间窗截取，起点同样跳过 skip_s
        if fnet is not None:
            fnet = fnet.iloc[int(min(len(fnet) - 1, skip_s * nominal_hz)):]
            out['net_cmd_dir'] = net_metrics(fnet, nominal_hz)
            out['net_cmd_dir'].pop('rtt_ms', None)
            out['net_cmd_dir'].pop('one_way_ms_est', None)
        if ftrk is not None:
            eng = ftrk[ftrk['clutch'] == 1]
            if len(eng):
                ftrk = ftrk[ftrk['t_ns'] >= eng['t_ns'].iloc[0] + skip_s * 1e9]
            out['tracking_follower'] = tracking_metrics(
                ftrk['t_ns'].to_numpy(dtype=np.float64), ftrk[['pt_x', 'pt_y', 'pt_z']].to_numpy(),
                ftrk[['pa_x', 'pa_y', 'pa_z']].to_numpy(), (ftrk['clutch'] == 1).to_numpy())
            if len(ftrk):
                out['follower_status_flags'] = {
                    'watchdog_pct': float(100 * ((ftrk['status'] & 2) > 0).mean()),
                    'clipped_pct': float(100 * ((ftrk['status'] & 4) > 0).mean()),
                    'rate_limited_pct': float(100 * ((ftrk['status'] & 8) > 0).mean()),
                }

    # 运行元数据（run_delay_sweep.sh 写的）
    meta = _read_json(os.path.join(run_dir, 'run_meta.json'))
    if meta is not None:
        out['meta'] = meta
    result = _read_json(os.path.join(run_dir, 'run_result.json'))
    if result is not None:
        out['run_result'] = result

    # ---- 有效性 ----
    reasons = []
    if result is not None and result.get('exit_code', 0) != 0:
        reasons.append(f"leader_exit_code={result.get('exit_code')}")
    if lctl is not None:
        lp = out['leader_loop']
        if not ever_engaged:
            reasons.append('never_engaged')
        elif lp['engaged_pct'] < min_engaged_pct:
            reasons.append(f"engaged_only_{lp['engaged_pct']:.0f}pct")
        if lp['stalls']:
            reasons.append(f"stalls={lp['stalls']}")
    elif lnet is None or len(lnet) == 0:
        reasons.append('no_data_in_window')
    # 警告（不判无效，但要在报告里写明）：阶段 1 真实 Falcon 实测循环只有约 205 Hz（设定 1000 Hz），
    # 这样的运行和 1 kHz 设计不是同一条件，不能直接和其他档位比较
    warnings = []
    if lctl is not None:
        rate = out['leader_loop']['rate_hz']
        if rate is not None and nominal_hz and rate < 0.9 * nominal_hz:
            warnings.append(f'loop_rate_{rate:.0f}Hz')
    out['validity'] = dict(valid=not reasons, reasons=reasons, warnings=warnings, min_engaged_pct=min_engaged_pct)
    return out


# ----------------------------------------------------------------------------- 输出
def _fmt(v, nd=3):
    return '-' if v is None or (isinstance(v, float) and not math.isfinite(v)) else f'{v:.{nd}f}'


def summary_text(r):
    v = r.get('validity') or {}
    L = [f"run: {r['run_dir']}", f"window: {_fmt(r.get('window_s'), 1)} s",
         'valid: ' + ('yes' if v.get('valid', True) else 'NO (' + ', '.join(v.get('reasons', [])) + ')')
         + (f"  warnings: {', '.join(v['warnings'])}" if v.get('warnings') else '')]
    n = r.get('net_state_dir')
    if n:
        rt = n['rtt_ms']
        L += ['', '[1] 时延 (RTT, 纯网络往返, Leader 时钟)',
              f"    mean {_fmt(rt['mean'])}  std {_fmt(rt['std'])}  p95 {_fmt(rt['p95'])}  max {_fmt(rt['max'])} ms"
              f"   -> 单向 ≈ {_fmt(n['one_way_ms_est'])} ms",
              '[2] 吞吐量',
              f"    Follower->Leader: {_fmt(n['rate_hz'], 1)} pkt/s ({_fmt(n['rate_vs_nominal_pct'], 1)} % of nominal), "
              f"{_fmt(n['throughput_kbit_s'], 1)} kbit/s"]
        c = r.get('net_cmd_dir')
        if c:
            L.append(f"    Leader->Follower: {_fmt(c['rate_hz'], 1)} pkt/s, {_fmt(c['throughput_kbit_s'], 1)} kbit/s")
        L += ['[3] 丢包（各会话求和；会话数 > 1 = 中途断流或卡顿 > 0.5 s）',
              f"    Follower->Leader: loss {_fmt(n['loss_pct'])} %  ooo {n['out_of_order']}  dup {n['duplicates']}  "
              f"sessions {n['sessions']}  max gap {_fmt(n['max_gap_ms'], 1)} ms  "
              f"gaps>{_fmt(n['gap_flag_ms'], 0)}ms {n['gaps_over_flag']}"]
        if c:
            L.append(f"    Leader->Follower: loss {_fmt(c['loss_pct'])} %  ooo {c['out_of_order']}  dup {c['duplicates']}  "
                     f"sessions {c['sessions']}  max gap {_fmt(c['max_gap_ms'], 1)} ms")
    for key, title in (('tracking_follower', '[4a] 跟踪误差 Follower 侧（控制器本身，同一时钟）'),
                       ('tracking_end_to_end', '[4b] 跟踪误差 端到端（Leader 目标 vs Leader 看到的实际，含网络时延）')):
        t = r.get(key)
        if t:
            L += [title, f"    RMS {_fmt(t['rms_mm'], 2)} mm  max {_fmt(t['max_mm'], 2)} mm  "
                         f"(axis RMS {', '.join(_fmt(v, 2) for v in t['rms_axis_mm'])})  "
                         f"lag {_fmt(t['lag_ms'], 1)} ms on {t['dominant_axis']}  osc {_fmt(t['oscillation_mm'], 3)} mm"]
    f = r.get('force')
    if f and f['norm_N']['n']:
        L += ['[5] 力 (P-P，阶段 3 起才有力误差)',
              f"    |F| mean {_fmt(f['norm_N']['mean'], 2)}  max {_fmt(f['norm_N']['max'], 2)} N  "
              f"saturated {_fmt(f['saturated_pct'], 2)} %  osc {_fmt(f['oscillation_N'], 3)} N  "
              f"(max ever {_fmt(f['max_ever_N'], 2)} N, must be <= 10)"]
    lp = r.get('leader_loop')
    if lp:
        stalls = '-' if lp['stalls'] is None else lp['stalls']
        stalls_all = '-' if lp['stalls_whole_run'] is None else lp['stalls_whole_run']
        L += [f"[loop] Leader ({lp['clock']} clock)",
              f"    {_fmt(lp['rate_hz'], 1)} Hz, period max {_fmt(lp['period_ms']['max'], 3)} ms, "
              f"overruns {lp['overruns']}, engaged {_fmt(lp['engaged_pct'], 1)} %",
              f"    stalls {stalls} in window / {stalls_all} whole run, "
              f"max loop dt {_fmt(lp['max_loop_dt_ms_whole_run'], 1)} ms, "
              f"COMM_LOST events {lp['comm_lost_events']} ({_fmt(lp['comm_lost_pct'], 2)} % of window)"]
    if r.get('follower_sessions'):
        L.append(f"[follower sessions] {len(r['follower_sessions'])}: {', '.join(r['follower_sessions'])} "
                 f"(overlap {_fmt(r.get('follower_overlap_s'), 1)} s)")
    else:
        L.append('[follower session] not found (pass --follower_root to include follower-side metrics)')
    return '\n'.join(L)


def make_plots(r, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    run_dir = r['run_dir']
    lnet = _read_csv(os.path.join(run_dir, 'leader_net.csv'))
    if lnet is not None:
        v = lnet[(lnet['rtt_ns'] >= 0) & (lnet['accepted'] == 1)]
        if len(v):
            t = (v['t_rx_ns'] - v['t_rx_ns'].iloc[0]) * 1e-9
            fig, ax = plt.subplots(1, 2, figsize=(11, 3.5), gridspec_kw=dict(width_ratios=[3, 1]))
            ax[0].plot(t, v['rtt_ns'] * 1e-6, lw=0.5, color='#2a6fdb')
            ax[0].set_xlabel('time [s]'), ax[0].set_ylabel('RTT [ms]'), ax[0].set_title('Round-trip time')
            ax[0].grid(alpha=0.3)
            ax[1].hist(v['rtt_ns'] * 1e-6, bins=80, color='#2a6fdb')
            ax[1].set_xlabel('RTT [ms]'), ax[1].set_title('Histogram')
            fig.tight_layout()
            fig.savefig(os.path.join(out_dir, 'rtt.png'), dpi=130)
            plt.close(fig)

    lctl = _read_csv(os.path.join(run_dir, 'leader_control.csv'))
    if lctl is not None:
        lctl = lctl[lctl['phase'] != PHASE_WAIT].reset_index(drop=True)  # 去掉等待第一个状态包的行（位置全 0）
    if lctl is not None and len(lctl) and (lctl['phase'] == PHASE_ENGAGED).any():
        t = (lctl['t_ns'] - lctl['t_ns'].iloc[0]) * 1e-9
        axis = (r.get('tracking_end_to_end') or {}).get('dominant_axis', 'y')
        fig, ax = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True)
        ax[0].plot(t, lctl[f'pt_{axis}'], lw=0.8, label='target (leader)')
        ax[0].plot(t, lctl[f'ps_{axis}'], lw=0.8, label='actual (as seen by leader)')
        sessions = r.get('follower_sessions') or []
        ftrk = _concat_sessions(sessions, 'follower_track.csv') if sessions else None
        if ftrk is not None:
            ftrk = ftrk[(ftrk['t_ns'] >= lctl['t_ns'].iloc[0]) & (ftrk['t_ns'] <= lctl['t_ns'].iloc[-1])]
            tf = (ftrk['t_ns'] - lctl['t_ns'].iloc[0]) * 1e-9  # 不同机器时钟偏差会让它略微错位
            ax[0].plot(tf, ftrk[f'pa_{axis}'], lw=0.6, ls='--', label='actual (follower clock)')
        ax[0].set_ylabel(f'{axis} [m]'), ax[0].legend(loc='upper right', fontsize=8), ax[0].grid(alpha=0.3)
        e = np.linalg.norm(lctl[['pt_x', 'pt_y', 'pt_z']].to_numpy() - lctl[['ps_x', 'ps_y', 'ps_z']].to_numpy(), axis=1)
        ax[1].plot(t, e * 1e3, lw=0.6, color='#d9534f')
        ax[1].set_ylabel('|e| e2e [mm]'), ax[1].grid(alpha=0.3)
        fn = np.linalg.norm(lctl[['f_x', 'f_y', 'f_z']].to_numpy(), axis=1)
        ax[2].plot(t, fn, lw=0.6, color='#5c3d99', label='|F| to Falcon')
        ax[2].axhline(10, color='k', ls=':', lw=0.8, label='10 N hard limit')
        ax[2].set_ylabel('|F| [N]'), ax[2].set_xlabel('time [s]'), ax[2].grid(alpha=0.3)
        rel = (lctl['phase'] == PHASE_RELEASED).to_numpy()
        lost = (lctl['phase'] == PHASE_COMM_LOST).to_numpy()
        stall_t = t[lctl['stalled'].to_numpy() > 0] if 'stalled' in lctl.columns else []
        for a in ax:  # 灰底 = 离合松开；橙底 = COMM_LOST；红竖线 = 循环卡顿
            a.fill_between(t, 0, 1, where=rel, transform=a.get_xaxis_transform(), color='0.9', zorder=0)
            a.fill_between(t, 0, 1, where=lost, transform=a.get_xaxis_transform(), color='#f7d9a8', zorder=0)
            for ts in stall_t:
                a.axvline(ts, color='r', lw=0.8, alpha=0.7)
        if len(stall_t):
            ax[2].plot([], [], color='r', lw=0.8, label='loop stall')
        ax[2].legend(fontsize=8)
        fig.suptitle(os.path.basename(run_dir))
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, 'tracking_force.png'), dpi=130)
        plt.close(fig)


def _clean(o):
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, list):
        return [_clean(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        o = o.item()
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--follower_root', default=None)
    ap.add_argument('--skip_s', type=float, default=2.0, help='skip this many seconds after first engage')
    ap.add_argument('--nominal_hz', type=float, default=1000.0)
    ap.add_argument('--min_engaged_pct', type=float, default=50.0,
                    help='runs engaged for less than this share of the analysis window are marked invalid')
    ap.add_argument('--no_plots', action='store_true')
    a = ap.parse_args()
    r = _clean(analyze(a.run_dir, a.follower_root, a.skip_s, a.nominal_hz, a.min_engaged_pct))
    out_dir = os.path.join(r['run_dir'], 'analysis')
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'summary.json'), 'w') as fh:
        json.dump(r, fh, indent=2, ensure_ascii=False)
    txt = summary_text(r)
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as fh:
        fh.write(txt + '\n')
    print(txt)
    if not a.no_plots:
        make_plots(r, out_dir)
        print(f'plots: {out_dir}')


if __name__ == '__main__':
    sys.exit(main())
