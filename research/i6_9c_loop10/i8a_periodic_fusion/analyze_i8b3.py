#!/usr/bin/env python3
"""A/V1H dynamics, update correlations and paired fixed-NDT stress recovery.

No absolute truth is inferred from A or the fixed NDT measurements.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation, Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from analyze_i8b2a import WINDOWS

SEED = 1792252428095245774


def read(path):
    with Path(path).open() as stream:
        return list(csv.DictReader(stream))


def quant(x):
    a = np.asarray(x, dtype=float)
    a = a[np.isfinite(a)]
    return dict(zip(('p50', 'p95', 'p99', 'max'), map(float, np.percentile(a, [50, 95, 99, 100])))) if len(a) else {}


def acf(x, lag):
    return float(np.corrcoef(x[:-lag], x[lag:])[0, 1]) if len(x) > lag+2 and np.std(x) > 0 else None


def load_state(path, mode):
    keys = ['tick_ns', 'base_px', 'base_py', 'base_pz', 'base_vx', 'base_vy', 'base_vz',
            'qx', 'qy', 'qz', 'qw', 'omega_x', 'omega_y', 'omega_z']
    keys += ['P'+str(i*15+i) for i in range(15)]
    rows = []
    with Path(path).open() as stream:
        for row in csv.DictReader(stream):
            if row['mode'] == mode:
                rows.append([(int(row['tick_ns'])-SEED)*1e-9]+[float(row[k]) for k in keys[1:]])
    return np.asarray(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('normal', type=Path)
    ap.add_argument('stress', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--reference', type=Path)
    ap.add_argument('--trace', type=Path)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    velocity = read(args.normal/'V1H.velocity.csv')
    t = np.asarray([(int(r['measurement_stamp_ns'])-SEED)*1e-9 for r in velocity])
    dt = np.diff(t)
    report = {'header_audit': {'samples': len(t), 'negative_steps': int(sum(dt < 0)),
                             'duplicate_steps': int(sum(dt == 0)), 'gap_s': quant(dt)},
              'spectra': [], 'peaks': [], 'updates': [], 'recovery': [], 'covariance': []}
    if args.trace:
        audit = {'count':0, 'nonfinite':0, 'nonincreasing':0, 'gaps_over_1s':0,
                 'not_fused':0, 'invalid_status':0}
        previous = None
        with args.trace.open() as stream:
            for row in csv.DictReader(stream):
                if row['type'] != '3': continue
                stamp = int(row['event_stamp_ns'])
                audit['count'] += 1
                audit['nonfinite'] += int(not all(np.isfinite(float(row['payload'+str(k)])) for k in range(3)))
                audit['not_fused'] += int(row['accepted']=='0' or row['fused']=='0')
                audit['invalid_status'] += int(float(row['payload3']) <= .5)
                if previous is not None:
                    audit['nonincreasing'] += int(stamp <= previous)
                    audit['gaps_over_1s'] += int(stamp-previous > 10**9)
                previous = stamp
        report['full_trace_kistler_audit'] = audit
    fig, axes = plt.subplots(3, 2, figsize=(13, 10))
    spectral_fig, spectral_axes = plt.subplots(2, 1, figsize=(10, 7))
    for wi, (begin, end) in enumerate(WINDOWS):
        # Uniform sample grid is used for spectrum estimation only. It is never
        # submitted to ESKF and does not manufacture new observations.
        grid = np.arange(begin, end-.01, .01)
        mask = (t >= begin) & (t < end)
        tw = t[mask]
        for axis in ('x', 'y'):
            raw = np.asarray([float(r['raw_v'+axis]) for r in velocity])[mask]
            filtered = np.asarray([float(r['filtered_v'+axis]) for r in velocity])[mask]
            dense = np.arange(begin, end-.004, .004)
            x = signal.resample_poly(np.interp(dense, tw, raw), 2, 5, padtype='line')
            y = signal.resample_poly(np.interp(dense, tw, filtered), 2, 5, padtype='line')
            grid = begin+np.arange(len(x))*.01
            f, pxx = signal.welch(x, fs=100, nperseg=min(1024, len(x)), detrend='linear')
            _, pxy = signal.csd(x, y, fs=100, nperseg=min(1024, len(x)), detrend='linear')
            _, coh = signal.coherence(x, y, fs=100, nperseg=min(1024, len(x)), detrend='linear')
            h = pxy/np.maximum(pxx, 1e-20)
            for low, high in ((.2, 1), (1, 3), (3, 8), (8, 20)):
                band = (f >= low) & (f < high)
                # Phase delay describes phase at each frequency, not group delay.
                lag_ms = -np.angle(h[band])/(2*np.pi*f[band])*1000
                trusted = coh[band] >= .6
                report['spectra'].append({'window': begin, 'axis': axis, 'band_hz': [low, high],
                    'gain_median': float(np.median(abs(h[band]))),
                    'coherence_median': float(np.median(coh[band])),
                    'phase_delay_ms_coherent': quant(lag_ms[trusted]),
                    'coherent_bins': int(sum(trusted)), 'bins': int(sum(band))})
            if axis == 'y':
                visible = (f >= .2) & (f <= 20)
                spectral_axes[0].semilogx(f[visible], abs(h[visible]), label=f'{begin:.1f}s')
                spectral_axes[1].semilogx(f[visible], -np.angle(h[visible])/(2*np.pi*f[visible])*1000)
                # Robust envelope suppresses sample quantization noise only in
                # peak identification. Both envelopes get identical processing.
                a = signal.savgol_filter(x, 21, 2)
                b = signal.savgol_filter(y, 21, 2)
                peaks, _ = signal.find_peaks(abs(a-np.median(a)), prominence=.05, distance=50)
                for k in peaks:
                    if k < 30 or k >= len(grid)-30:
                        continue
                    sign = 1 if a[k]-np.median(a) >= 0 else -1
                    local = np.arange(k-25, k+26)
                    q = local[np.argmax(sign*b[local])]
                    report['peaks'].append({'window': begin, 'raw_peak_s': float(grid[k]),
                        'filtered_peak_s': float(grid[q]), 'shift_ms': float((q-k)*10),
                        'raw_vy': float(a[k]), 'filtered_vy': float(b[q]),
                        'search_boundary': bool(q == local[0] or q == local[-1])})
                axes.flat[wi].plot(grid, x, alpha=.5, lw=.6, label='raw vy')
                axes.flat[wi].plot(grid, y, lw=.9, label='filtered vy')
                axes.flat[wi].set_title(f'{begin:.3f}–{end:.3f}s')
                axes.flat[wi].set_ylabel('sensor vy [m/s]')
                axes.flat[wi].legend()
    fig.tight_layout(); fig.savefig(args.out/'vy_windows.png', dpi=160); plt.close(fig)
    spectral_axes[0].set_ylabel('vy empirical gain'); spectral_axes[0].legend(ncol=3)
    spectral_axes[1].set_ylabel('phase delay [ms]'); spectral_axes[1].set_xlabel('frequency [Hz]')
    spectral_axes[1].set_ylim(-50, 100)
    spectral_fig.tight_layout(); spectral_fig.savefig(args.out/'vy_frequency_response.png', dpi=160)
    plt.close(spectral_fig)
    # Steady-state 250Hz model: posterior at sample time, not a future query.
    dt_model = .004
    transition = np.array([[1,dt_model,.5*dt_model**2],[0,1,dt_model],[0,0,1.]])
    process = np.array([[dt_model**5/20,dt_model**4/8,dt_model**3/6],
        [dt_model**4/8,dt_model**3/3,dt_model**2/2],
        [dt_model**3/6,dt_model**2/2,dt_model]])
    response = []
    for label, q in (('V1H_integrated_Q', process),
                     ('original_cpp_integer_division_Q', np.diag([0.,0.,dt_model]))):
        cov = np.eye(3)
        for _ in range(10000):
            prior = transition@cov@transition.T+q
            gain = prior[:,0]/(prior[0,0]+.01**2)
            cov = (np.eye(3)-np.outer(gain,[1,0,0]))@prior
        closed = (np.eye(3)-np.outer(gain,[1,0,0]))@transition
        for f in (.5,1.,2.,3.,5.,10.,20.):
            h = np.linalg.solve(np.eye(3)-closed*np.exp(-2j*np.pi*f*dt_model), gain)[0]
            response.append({'model':label, 'frequency_hz':f, 'gain':float(abs(h)),
                             'phase_delay_ms':float(-np.angle(h)/(2*np.pi*f)*1000)})
    report['constant_dt_model_response'] = response

    normal_states = {}
    for mode in ('A', 'V1H'):
        normal_states[mode] = load_state(args.normal/f'{mode}.states.csv',
                                         'A_REFERENCE' if mode == 'A' else mode)
        data = normal_states[mode]
        for begin, end in WINDOWS:
            chosen = data[(data[:, 0] >= begin) & (data[:, 0] < end)]
            report['covariance'].append({'mode': mode, 'window': begin,
                'P_diagonal_median': np.median(chosen[:, 14:], axis=0).tolist()})
        updates = read(args.normal/f'{mode}.updates.csv')
        for begin, end in WINDOWS:
            for kind in ('KISTLER', 'LIDAR'):
                rows = [r for r in updates if r['mode'] == mode and kind in r['source'] and
                        begin <= (int(r['stamp_ns'])-SEED)*1e-9 < end]
                if not rows: continue
                # NIS is the actual Joseph solve statistic; raw_nis is not
                # populated by the non-robust A path and must not be used.
                innovation = [list(map(float, r['innovation'].split(';'))) for r in rows if r['innovation']]
                width = min(map(len, innovation)) if innovation else 0
                inv = np.asarray([v[:width] for v in innovation])
                report['updates'].append({'mode': mode, 'window': begin, 'source': kind,
                    'count': len(rows), 'accepted': sum(r['accepted']=='1' for r in rows),
                    'nis': quant([r['nis'] for r in rows]),
                    'nis_per_dimension_median': float(np.median([float(r['nis'])/len(r['innovation'].split(';')) for r in rows if r['innovation']])),
                    'innovation_lag1_acf': [acf(inv[:, k], 1) for k in range(width)],
                    'innovation_lag10_acf': [acf(inv[:, k], 10) for k in range(width)],
                    'lateral_update_abs_m': quant([abs(float(r['dp_base_body_y'])) for r in rows])})

    fig, axes = plt.subplots(4, 1, figsize=(11, 11))
    scenarios = [('biased_NDT', 840., 840.3), ('vy_disturbance', 895., 895.2),
                 ('Kistler_outage', 925., 926.2),
                 ('NDT_outage', 1030., 1030.5)]
    recovery_curve = []
    for mode in ('A', 'V1H'):
        stressed = load_state(args.stress/f'{mode}.states.csv', 'A_REFERENCE' if mode=='A' else mode)
        stressed_updates = read(args.stress/f'{mode}.updates.csv')
        normal = normal_states[mode]
        ix = np.searchsorted(normal[:, 0], stressed[:, 0])
        if np.any(ix >= len(normal)) or not np.allclose(normal[ix, 0], stressed[:, 0], atol=1e-8, rtol=0):
            raise RuntimeError('Stress and nominal 100Hz slots do not match')
        control = normal[ix]
        rotations = Rotation.from_quat(control[:, 7:11])
        dp = rotations.inv().apply(stressed[:, 1:4]-control[:, 1:4])
        dv = stressed[:, 4:7]-control[:, 4:7]
        dr = (rotations.inv()*Rotation.from_quat(stressed[:, 7:11])).magnitude()
        for si, (name, start, release) in enumerate(scenarios):
            mask = (stressed[:, 0] >= start) & (stressed[:, 0] < release+8)
            times = stressed[mask, 0]
            lat = abs(dp[mask, 1])
            speed = np.linalg.norm(dv[mask], axis=1)
            at_release = int(np.searchsorted(times, release))
            after = lat[at_release:]
            peak = max(float(np.max(after)), 1e-12)
            # Identical absolute threshold for A/V1H; a larger error must not
            # receive a looser recovery criterion.
            threshold = .005
            settled = None
            # Remain within tolerance for the rest of the recorded horizon,
            # with >=0.5s confirmation; do not mistake an early crossing before
            # a subsequent overshoot for recovery.
            for k in range(at_release, len(times)-50):
                if times[k] >= release and np.max(lat[k:]) <= threshold:
                    settled = float(times[k]-release); break
            recovery_ndt = [r for r in stressed_updates if r['mode']==mode and r['source']=='LIDAR'
                and release <= (int(r['stamp_ns'])-SEED)*1e-9 < release+8]
            report['recovery'].append({'mode': mode, 'scenario': name,
                'release_s': release, 'lateral_peak_m': float(np.max(lat)),
                'post_release_peak_m': peak, 'settling_threshold_m': threshold,
                'settling_s': settled, 'tail_lateral_m': float(np.median(lat[-50:])),
                'tail_velocity_norm_mps': float(np.median(speed[-50:])),
                'tail_attitude_rad': float(np.median(dr[mask][-50:])),
                'recovery_ndt_updates':len(recovery_ndt),
                'recovery_ndt_accepted':sum(r['accepted']=='1' for r in recovery_ndt)})
            recovery_curve.extend([mode, name, float(time), float(lateral), float(v), float(r)]
                for time, lateral, v, r in zip(times, dp[mask,1], speed, dr[mask]))
            axes[si].plot(times-release, dp[mask, 1]*1000, label=mode)
            axes[si].set_title(name); axes[si].set_ylabel('vs own nominal lateral [mm]')
            axes[si].axvline(0, color='black', lw=.6); axes[si].legend()
    fig.tight_layout(); fig.savefig(args.out/'paired_recovery.png', dpi=160); plt.close(fig)
    with (args.out/'paired_recovery.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['mode','scenario','relative_s','lateral_vs_own_nominal_m',
                         'velocity_vs_own_nominal_norm_mps','attitude_vs_own_nominal_rad'])
        writer.writerows(recovery_curve)
    if args.reference:
        # Map datum and antenna1 lever from the archived production config.
        lat0, lon0 = np.deg2rad([24.4710399, 54.605548])
        enu = np.array([[-np.sin(lon0), np.cos(lon0), 0.],
            [-np.sin(lat0)*np.cos(lon0), -np.sin(lat0)*np.sin(lon0), np.cos(lat0)],
            [np.cos(lat0)*np.cos(lon0), np.cos(lat0)*np.sin(lon0), np.sin(lat0)]])
        def ecef(lat, lon):
            lat, lon = np.deg2rad([lat, lon]); e2 = (1/298.257223563)*(2-1/298.257223563)
            n = 6378137/np.sqrt(1-e2*np.sin(lat)**2)
            return np.array([n*np.cos(lat)*np.cos(lon), n*np.cos(lat)*np.sin(lon), n*(1-e2)*np.sin(lat)])
        origin = ecef(24.4710399, 54.605548)
        reference = [r for r in read(args.reference) if r['topic']=='/vectornav/raw/gps']
        reference.sort(key=lambda r: int(r['header_ns']))
        kept = []
        good_since = None
        last_t = None
        for r in reference:
            t = float(r['relative_s'])
            valid = (int(r['fix_or_insmode'])==8 and int(r['numsats'])>=15 and
                int(r['group_fields']) & 544 == 544 and
                0 < float(r['posu_n_or_scalar']) < .1 and 0 < float(r['posu_e']) < .1 and
                abs((int(r['record_ns'])-int(r['header_ns']))*1e-9) < .05)
            if not valid or (last_t is not None and t-last_t > .4): good_since = None
            if valid:
                if good_since is None: good_since = t
                if t-good_since >= 2.: kept.append(r)
            last_t = t
        report['gnss_reference'] = []
        for begin, end in WINDOWS:
            rows = [r for r in kept if begin <= float(r['relative_s']) < end]
            if not rows: continue
            ts = np.array([float(r['relative_s']) for r in rows])
            gps = np.array([enu@(ecef(float(r['lat']), float(r['lon']))-origin) for r in rows])
            for mode in ('A','V1H'):
                data = normal_states[mode]
                w = data[(data[:,0]>=begin)&(data[:,0]<end)]
                valid = (ts>=w[0,0])&(ts<=w[-1,0])
                times, target = ts[valid], gps[valid]
                rot = Slerp(w[:,0], Rotation.from_quat(w[:,7:11]))(times)
                base = np.column_stack([np.interp(times,w[:,0],w[:,k]) for k in (1,2,3)])
                # Compare at the GNSS antenna reference point, with full 3D attitude.
                estimate = base + rot.apply(np.tile([3.247,0.,.583], (len(times),1)))
                error = estimate-target
                error[:,2] = 0.  # GNSS height is not used by production horizontal adapter.
                body = rot.inv().apply(error)
                report['gnss_reference'].append({'mode':mode,'window':begin,'samples':len(times),
                    'xy_error_m':quant(np.linalg.norm(error[:,:2],axis=1)),
                    'lateral_error_abs_m':quant(abs(body[:,1])),
                    'longitudinal_error_abs_m':quant(abs(body[:,0])),
                    'record_minus_header_ms':quant([(int(r['record_ns'])-int(r['header_ns']))*1e-6 for r in rows])})
    (args.out/'I8B3_METRICS.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps({'header': report['header_audit'], 'recovery': report['recovery']}, indent=2))


if __name__ == '__main__':
    main()
