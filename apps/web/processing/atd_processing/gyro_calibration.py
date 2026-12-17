"""D455 の静止角速度を車体座標で集計。Live と bag で同じ検査を使う。"""
import math

import numpy as np

NS = 1_000_000_000
# 1 秒窓の候補を絞る目安。等速移動や緩い回転は角速度だけでは判定できない。
LIMITS = dict(min_samples=100, gap_ms=30., sd_rad_s=.010, peak_rad_s=.050, mean_span_rad_s=.001)


def samples(data):
    """ns を浮動小数点にせず取り込み、角速度ベクトルを base_link へ回転する。"""
    try:
        r = np.asarray(data['rotation'], dtype=float)
        rows = data['samples']
        stamps = np.array([int(row[0]) for row in rows], dtype=np.int64)
        rates = np.array([row[1:] for row in rows], dtype=float)
        temperatures = [(int(t), float(c)) for t, c in data['temperatures']]
    except (ValueError, TypeError, KeyError, IndexError, OverflowError) as exc:
        raise ValueError('D455 のジャイロ入力形式が不正です') from exc
    if (r.shape != (3, 3) or not np.allclose(r.T @ r, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(r), 1.)):
        raise ValueError('車体への回転行列が不正です')
    if not len(stamps) or stamps[0] <= 0 or np.any(stamps[1:] <= stamps[:-1]):
        raise ValueError('ジャイロが空、または時刻が不正・重複・逆行しています')
    if (rates.shape != (len(stamps), 3) or not np.isfinite(rates).all()
            or np.max(np.abs(rates)) > 1e4 or any(t <= 0 or not math.isfinite(c) for t, c in temperatures)):
        raise ValueError('ジャイロまたは温度の値が不正です')
    return stamps, rates @ r.T, temperatures


def window_stats(series, start, index):
    stamps, rates, temps = series
    end = start + NS
    lo, hi = stamps.searchsorted([start, end])
    ts, values = stamps[lo:hi], rates[lo:hi]
    n = len(ts)
    gaps = np.diff(ts, prepend=start, append=end)
    gap = float(gaps.max()) / 1e6
    mean = values.mean(0) if n else np.zeros(3)
    sd = values.std(0, ddof=1) if n > 1 else np.zeros(3)
    peak = float(np.linalg.norm(values, axis=1).max()) if n else 0.
    temperatures = [(str(t), c) for t, c in temps if start <= t < end]
    issues = []
    if n < LIMITS['min_samples']:
        issues.append('標本不足')
    if gap > LIMITS['gap_ms']:
        issues.append('時刻の空きが大きい')
    if sd.max() > LIMITS['sd_rad_s']:
        issues.append('角速度のばらつきが大きい')
    if peak > LIMITS['peak_rad_s']:
        issues.append('角速度のピークが大きい')
    return dict(index=index, offset_s=index, count=n, mean=mean.tolist(), sd=sd.tolist(),
                start_ns=str(start), end_ns=str(end), leading_ns=int(gaps[0]), trailing_ns=int(gaps[-1]),
                first_ns=str(ts[0]) if n else None, last_ns=str(ts[-1]) if n else None,
                duration_s=float(ts[-1]-ts[0])/NS if n else 0., max_gap_ms=gap, peak_rad_s=peak,
                asic_c=sum(c for _, c in temperatures)/len(temperatures) if temperatures else None,
                temperatures=temperatures, issues=issues)


def combine(windows):
    """窓の平均・不偏分散・件数から、選択された全標本の平均と標本標準偏差を復元する。"""
    if not windows:
        raise ValueError('静止していた区間を選択してください')
    n = np.array([w['count'] for w in windows])
    count = int(n.sum())
    mu = np.array([w['mean'] for w in windows])
    sd = np.array([w['sd'] for w in windows])
    mean = np.average(mu, axis=0, weights=n) if count else np.zeros(3)
    ss = np.maximum(n-1, 0) @ (sd**2) + n @ ((mu-mean)**2)
    issues = list(dict.fromkeys(issue for w in windows for issue in w['issues']))
    if count and np.ptp(mu[n > 0], axis=0).max() > LIMITS['mean_span_rad_s']:
        issues.append('区間ごとの平均値が安定していません')
    gap = max(w['max_gap_ms'] for w in windows)
    # 意図的に外した区間の長さは含めず、隣接する採用窓の境界の欠測は検出。
    for left, right in zip(windows, windows[1:]):
        if right['index'] == left['index']+1:
            gap = max(gap, (left['trailing_ns'] + right['leading_ns']) / 1e6)
    if gap > LIMITS['gap_ms'] and '時刻の空きが大きい' not in issues:
        issues.append('区間の境界に欠測があります')
    temperatures = [c for w in windows for _, c in w['temperatures']]
    return dict(count=count, mean=mean.tolist(), sd=np.sqrt(ss/max(count-1, 1)).tolist(),
                max_gap_ms=gap, duration_s=sum(w['duration_s'] for w in windows),
                peak_rad_s=max(w['peak_rad_s'] for w in windows),
                asic_c=sum(temperatures)/len(temperatures) if temperatures else None, issues=issues)


def measure(data, start, seconds):
    series = samples(data)
    windows = [window_stats(series, start + i*NS, i) for i in range(seconds)]
    return dict(topic=data['topic'], frame=data['frame'], serial=data.get('serial'),
                coordinate_frame='base_link', rotation=data['rotation'], units='rad/s',
                start_ns=str(start), end_ns=str(start+seconds*NS), limits=LIMITS,
                windows=windows, stats=combine(windows))
