"""Impedance-damped RL and pure-Python GP Bayesian Optimization controller for X5 picking.

Unifies chassis launch/cruise slip adaptation, yaw-coupling compensation, and upper-arm
jaw/stroke bias updates without aggressive parameter jumps. Zero third-party dependencies.
"""
import argparse
import json
import math
import os
from pathlib import Path


PARAM_SPECS = {
    'vr_launch_pos':      {'prior': 0.42,  'bounds': (0.25, 0.70),  'max_step': 0.025},
    'vr_cruise_pos':      {'prior': 0.77,  'bounds': (0.60, 0.92),  'max_step': 0.020},
    'vr_launch_neg':      {'prior': 0.69,  'bounds': (0.50, 0.85),  'max_step': 0.025},
    'vr_cruise_neg':      {'prior': 0.77,  'bounds': (0.60, 0.92),  'max_step': 0.020},
    'yaw_gain':           {'prior': 0.60,  'bounds': (0.00, 1.00),  'max_step': 0.040},
    'jaw_x_bias_m1':      {'prior': 0.00,  'bounds': (-15.0, 20.0), 'max_step': 1.00},
    'jaw_x_bias_m2':      {'prior': 0.00,  'bounds': (-15.0, 20.0), 'max_step': 1.00},
    'stroke_bias_mm':     {'prior': 0.00,  'bounds': (-10.0, 15.0), 'max_step': 1.50},
    'stop_offset_pos_mm': {'prior': 0.0,   'bounds': (-25.0, 25.0), 'max_step': 2.00},
    'stop_offset_neg_mm': {'prior': 0.0,   'bounds': (-25.0, 25.0), 'max_step': 2.00},
}
PARAM_NAMES = tuple(PARAM_SPECS.keys())


def _clip(value, lo, hi):
    return max(lo, min(hi, float(value)))


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _normalize(params):
    return [
        (float(params[name]) - PARAM_SPECS[name]['bounds'][0])
        / (PARAM_SPECS[name]['bounds'][1] - PARAM_SPECS[name]['bounds'][0])
        for name in PARAM_NAMES
    ]


def _denormalize(vec):
    out = {}
    for name, u in zip(PARAM_NAMES, vec):
        lo, hi = PARAM_SPECS[name]['bounds']
        out[name] = _clip(lo + _clip(u, 0.0, 1.0) * (hi - lo), lo, hi)
    return out


def _cholesky_solve(matrix, rhs):
    """Solve symmetric positive-definite linear system Ax = b via Cholesky."""
    n = len(matrix)
    if n == 0:
        return []
    for jitter in (1e-8, 1e-6, 1e-4, 1e-2):
        L = [[0.0] * n for _ in range(n)]
        ok = True
        for i in range(n):
            for j in range(i + 1):
                s = matrix[i][j] - sum(L[i][k] * L[j][k] for k in range(j))
                if i == j:
                    s += jitter
                    if s <= 0.0:
                        ok = False
                        break
                    L[i][j] = math.sqrt(s)
                else:
                    L[i][j] = s / L[j][j]
            if not ok:
                break
        if not ok:
            continue
        y = [0.0] * n
        for i in range(n):
            y[i] = (rhs[i] - sum(L[i][k] * y[k] for k in range(i))) / L[i][i]
        x = [0.0] * n
        for i in range(n - 1, -1, -1):
            x[i] = (y[i] - sum(L[k][i] * x[k] for k in range(i + 1, n))) / L[i][i]
        return x
    return [0.0] * n


class AdaptivePickController:
    """Joint chassis+arm impedance-damped RL and GP-BO parameter adapter."""

    def __init__(self, state_path=None):
        self.state_path = Path(state_path) if state_path else None
        self.params = {name: spec['prior'] for name, spec in PARAM_SPECS.items()}
        self.velocities = {name: 0.0 for name in PARAM_NAMES}
        self.history = []
        self.stats = {'runs': 0, 'success': 0, 'empty': 0, 'mean_reward': 0.0}
        self.bo_last = None
        if self.state_path and self.state_path.is_file():
            self.load(self.state_path)

    def load(self, path=None):
        target = Path(path or self.state_path)
        try:
            data = json.loads(target.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return False
        if not isinstance(data, dict):
            return False
        saved_params = data.get('params') or {}
        for name, spec in PARAM_SPECS.items():
            if _finite(saved_params.get(name)):
                lo, hi = spec['bounds']
                self.params[name] = _clip(saved_params[name], lo, hi)
        saved_vel = data.get('velocities') or {}
        for name, spec in PARAM_SPECS.items():
            if _finite(saved_vel.get(name)):
                self.velocities[name] = _clip(saved_vel[name], -spec['max_step'], spec['max_step'])
        hist = data.get('history')
        if isinstance(hist, list):
            self.history = hist[-80:]
        stats = data.get('stats')
        if isinstance(stats, dict):
            self.stats.update(stats)
        self.bo_last = data.get('bo_last')
        return True

    def save(self, path=None):
        target = Path(path or self.state_path)
        if target is None:
            return None
        target.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'version': 1,
            'params': {k: round(float(self.params[k]), 5) for k in PARAM_NAMES},
            'velocities': {k: round(float(self.velocities[k]), 6) for k in PARAM_NAMES},
            'stats': self.stats,
            'bo_last': self.bo_last,
            'history': self.history[-80:],
        }
        tmp = target.with_suffix('.tmp')
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        os.replace(tmp, target)
        return target

    def prior_view_rate(self, direction, s_mm):
        """Return signed optical x rate (camera_x mm per route mm) with smooth launch-to-cruise blend."""
        s = 0.0 if not _finite(s_mm) else float(s_mm)
        if direction == 1:
            arg = _clip((s - 380.0) / 90.0, -20.0, 20.0)
            w = 1.0 / (1.0 + math.exp(-arg))
            mag = (1.0 - w) * self.params['vr_launch_pos'] + w * self.params['vr_cruise_pos']
        else:
            arg = _clip((s - 550.0) / 120.0, -20.0, 20.0)
            w = 1.0 / (1.0 + math.exp(-arg))
            mag = (1.0 - w) * self.params['vr_launch_neg'] + w * self.params['vr_cruise_neg']
        sign = 1.0 if direction >= 0 else -1.0
        return -mag * sign

    def speed_bounds(self, direction, s_mm):
        """Return (lo_rate, hi_rate) speed filter bounds tolerant of launch slip."""
        s = 0.0 if not _finite(s_mm) else float(s_mm)
        if direction == 1 and s < 450.0:
            return (0.20, 0.98)
        if direction == -1 and s < 600.0:
            return (0.40, 0.98)
        return (0.50, 0.98)

    def compensate_yaw_x(self, camera_x, z_mm, yaw_deg, ref_yaw_deg):
        """Compensate camera_x for transient chassis yaw perturbation."""
        if not (_finite(camera_x) and _finite(z_mm) and _finite(yaw_deg) and _finite(ref_yaw_deg)):
            return camera_x
        dyaw_rad = math.radians(_clip(float(yaw_deg) - float(ref_yaw_deg), -8.0, 8.0))
        shift = _clip(self.params['yaw_gain'] * float(z_mm) * dyaw_rad, -30.0, 30.0)
        return float(camera_x) - shift

    def jaw_x_bias(self, mark):
        if mark == 1:
            return float(self.params['jaw_x_bias_m1'])
        if mark == 2:
            return float(self.params['jaw_x_bias_m2'])
        return 0.0

    def stroke_bias(self):
        return float(self.params['stroke_bias_mm'])

    def stop_offset_mm(self, direction):
        if direction == 1:
            return float(self.params['stop_offset_pos_mm'])
        if direction == -1:
            return float(self.params['stop_offset_neg_mm'])
        return 0.0

    def _extract_run_evidence(self, run_data):
        """Compute RL episode reward and physical residual targets from one completed run."""
        direction = run_data.get('direction')
        if direction not in (-1, 1):
            # Fallback from run coordinates if direction is missing in synthetic reports.
            direction = 1
        attempts = run_data.get('attempts') or []
        if not attempts:
            return {'reward': 0.0, 'targets': {}, 'succ': 0, 'empty': 0, 'has_evidence': False}

        reward = 0.0
        succ = 0
        empty = 0
        vr_buckets = {'vr_launch_pos': [], 'vr_cruise_pos': [], 'vr_launch_neg': [], 'vr_cruise_neg': []}
        jaw_residuals = {1: [], 2: []}
        stroke_residuals = []
        stop_name = 'stop_offset_pos_mm' if direction == 1 else 'stop_offset_neg_mm'
        stop_residuals = []

        for idx, a in enumerate(attempts, 1):
            po = a.get('plan_observation') or {}
            pk = a.get('pick_observation') or {}
            res = a.get('result')
            reason = a.get('result_reason') or a.get('reason') or ''
            mark = a.get('mark')
            req = a.get('required_stroke_mm')

            w_align = 1.5 if idx == 1 else 1.0
            dx = pk.get('dx_jaw_mm')
            if _finite(dx):
                reward -= w_align * min(2.0, (float(dx) / 22.0) ** 2)

            if res == 'success':
                succ += 1
                reward += 1.2
            elif res == 'empty':
                empty += 1
                if _finite(req) and float(req) <= 205.0:
                    reward -= 0.25
            if reason == 'stopped_early_replan':
                reward -= 0.35
                stop_residuals.append(self.params[stop_name] + 10.0)
            elif reason == 'new_frames_not_in_grasp_window':
                reward -= 0.80

            ps = po.get('station_mm')
            pt = po.get('camera_point_mm')
            px = pt[0] if isinstance(pt, (list, tuple)) and len(pt) >= 1 else None
            ks = pk.get('station_mm')
            kx = pk.get('camera_x_mm')
            if _finite(ps) and _finite(px) and _finite(ks) and _finite(kx):
                ds = float(ks) - float(ps)
                if ds > 15.0:
                    eff_vr = abs((float(kx) - float(px)) / ds)
                    if 0.18 <= eff_vr <= 1.15:
                        if direction == 1:
                            bname = 'vr_launch_pos' if float(ps) < 350.0 else 'vr_cruise_pos'
                        else:
                            bname = 'vr_launch_neg' if float(ps) < 600.0 else 'vr_cruise_neg'
                        vr_buckets[bname].append(eff_vr)

            if pk.get('mode') == 'station' and _finite(dx):
                vr_mag = abs(self.prior_view_rate(direction, ks if _finite(ks) else ps))
                corr = _clip((float(dx) / max(0.30, vr_mag)) * (-direction), -25.0, 25.0)
                stop_residuals.append(self.params[stop_name] + 0.65 * corr)

            if res == 'success' and mark in (1, 2) and _finite(dx) and abs(float(dx)) > 5.0:
                # dx = jaw_x - camera_x; nudging jaw_x toward camera_x means reducing by dx.
                jaw_residuals[mark].append(self.params[f'jaw_x_bias_m{mark}'] - 0.5 * float(dx))

            if mark in (1, 2) and _finite(req) and float(req) <= 205.0 and _finite(dx) and abs(float(dx)) <= 12.0:
                if res == 'empty':
                    stroke_residuals.append(self.params['stroke_bias_mm'] + 2.5)
                elif res == 'success':
                    stroke_residuals.append(self.params['stroke_bias_mm'] * 0.9)

        targets = {}
        for name, vals in vr_buckets.items():
            if vals:
                lo, hi = PARAM_SPECS[name]['bounds']
                targets[name] = _clip(sum(vals) / len(vals), lo, hi)
        for mark in (1, 2):
            vals = jaw_residuals[mark]
            if vals:
                name = f'jaw_x_bias_m{mark}'
                lo, hi = PARAM_SPECS[name]['bounds']
                targets[name] = _clip(sum(vals) / len(vals), lo, hi)
        if stroke_residuals:
            lo, hi = PARAM_SPECS['stroke_bias_mm']['bounds']
            targets['stroke_bias_mm'] = _clip(sum(stroke_residuals) / len(stroke_residuals), lo, hi)
        if stop_residuals:
            lo, hi = PARAM_SPECS[stop_name]['bounds']
            targets[stop_name] = _clip(sum(stop_residuals) / len(stop_residuals), lo, hi)

        return {
            'reward': round(reward / max(1, len(attempts)), 4),
            'targets': targets,
            'succ': succ,
            'empty': empty,
            'has_evidence': True,
        }

    def _gp_bo_propose(self):
        """Conservative pure-Python RBF GP + UCB search inside local trust region."""
        samples = [
            (h['u'], float(h['reward']))
            for h in self.history[-40:]
            if isinstance(h.get('u'), list) and len(h['u']) == len(PARAM_NAMES) and _finite(h.get('reward'))
        ]
        if len(samples) < 4:
            return None

        X = [row[0] for row in samples]
        y_raw = [row[1] for row in samples]
        y_mean = sum(y_raw) / len(y_raw)
        y_var = sum((v - y_mean) ** 2 for v in y_raw) / max(1, len(y_raw))
        y_std = math.sqrt(y_var) if y_var > 1e-8 else 1.0
        y = [(v - y_mean) / y_std for v in y_raw]

        ell = 0.35
        inv_2l2 = 1.0 / (2.0 * ell * ell)
        noise = 0.08
        n = len(X)
        K = [[0.0] * n for _ in range(n)]
        for i in range(n):
            for j in range(i, n):
                d2 = sum((X[i][k] - X[j][k]) ** 2 for k in range(len(PARAM_NAMES)))
                val = math.exp(-d2 * inv_2l2)
                if i == j:
                    val += noise
                K[i][j] = val
                K[j][i] = val

        alpha = _cholesky_solve(K, y)
        cur_u = _normalize(self.params)

        def _predict_ucb(u):
            k_star = [
                math.exp(-sum((u[k] - X[i][k]) ** 2 for k in range(len(PARAM_NAMES))) * inv_2l2)
                for i in range(n)
            ]
            mu_norm = sum(k_star[i] * alpha[i] for i in range(n))
            v = _cholesky_solve(K, k_star)
            var_norm = max(0.0, 1.0 - sum(k_star[i] * v[i] for i in range(n)))
            ucb = mu_norm + 0.45 * math.sqrt(var_norm)
            return ucb, y_mean + mu_norm * y_std, math.sqrt(var_norm) * y_std

        best_ucb, best_mu, best_sigma = _predict_ucb(cur_u)
        best_u = list(cur_u)
        radius = 0.15
        for dim in range(len(PARAM_NAMES)):
            for step in (-radius, -0.5 * radius, 0.5 * radius, radius):
                cand = list(cur_u)
                cand[dim] = _clip(cand[dim] + step, 0.0, 1.0)
                ucb, mu, sig = _predict_ucb(cand)
                if ucb > best_ucb:
                    best_ucb, best_mu, best_sigma, best_u = ucb, mu, sig, cand

        self.bo_last = {
            'samples': n,
            'best_ucb': round(best_ucb, 4),
            'pred_reward': round(best_mu, 4),
            'pred_std': round(best_sigma, 4),
        }
        return _denormalize(best_u)

    def update_from_run(self, run_data):
        """Update control parameters using overdamped virtual impedance filter after a run."""
        ev = self._extract_run_evidence(run_data)
        if not ev['has_evidence']:
            return None

        cur_u = _normalize(self.params)
        self.history.append({
            'run_id': run_data.get('run_id') or run_data.get('run'),
            'direction': run_data.get('direction'),
            'reward': ev['reward'],
            'u': [round(v, 5) for v in cur_u],
        })
        if len(self.history) > 80:
            self.history = self.history[-80:]

        bo_prop = self._gp_bo_propose()
        phys = ev['targets']

        # Overdamped 2nd-order virtual impedance filter: M*dv + D*v = Kp*(target - theta) - K_prior*(theta - prior)
        M = 4.0
        D = 2.6
        Kp = 0.55
        K_prior = 0.08
        damping = 1.0 - D / M

        deltas = {}
        for name in PARAM_NAMES:
            spec = PARAM_SPECS[name]
            lo, hi = spec['bounds']
            theta = float(self.params[name])
            has_p = name in phys
            has_b = bo_prop is not None and _finite(bo_prop.get(name))
            if has_p and has_b:
                target = 0.70 * phys[name] + 0.30 * bo_prop[name]
            elif has_p:
                target = phys[name]
            elif has_b:
                target = bo_prop[name]
            else:
                target = theta

            force = Kp * (target - theta) - K_prior * (theta - spec['prior'])
            vel = _clip(damping * self.velocities[name] + force / M, -spec['max_step'], spec['max_step'])
            theta_new = _clip(theta + vel, lo, hi)
            deltas[name] = round(theta_new - theta, 5)
            self.velocities[name] = vel
            self.params[name] = theta_new

        self.stats['runs'] = self.stats.get('runs', 0) + 1
        self.stats['success'] = self.stats.get('success', 0) + ev['succ']
        self.stats['empty'] = self.stats.get('empty', 0) + ev['empty']
        rewards = [h['reward'] for h in self.history if _finite(h.get('reward'))]
        self.stats['mean_reward'] = round(sum(rewards) / len(rewards), 4) if rewards else 0.0

        if self.state_path:
            self.save(self.state_path)

        return {
            'run_id': self.history[-1]['run_id'],
            'reward': ev['reward'],
            'params': {k: round(self.params[k], 4) for k in PARAM_NAMES},
            'deltas': deltas,
            'bo_last': self.bo_last,
        }


def bootstrap_directory(runs_dir, state_path=None):
    """Replay historical run-*.json files in chronological order into adaptive state."""
    runs_dir = Path(runs_dir)
    if state_path is None:
        state_path = runs_dir / 'adaptive_control_state.json'
    state_file = Path(state_path)
    if state_file.exists():
        state_file.unlink()
    ctrl = AdaptivePickController(state_file)
    files = sorted(runs_dir.glob('run-*.json'), key=lambda p: p.stat().st_mtime)
    replayed = 0
    for f in files:
        try:
            data = json.loads(f.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            continue
        if data.get('attempts'):
            ctrl.update_from_run(data)
            replayed += 1
    ctrl.save(state_file)
    return ctrl, replayed


def main(argv=None):
    parser = argparse.ArgumentParser(description='Bootstrap adaptive RL+BO pick controller.')
    parser.add_argument('--bootstrap', type=Path, required=True, help='Directory containing run-*.json')
    parser.add_argument('--state', type=Path, default=None, help='Output state JSON path')
    args = parser.parse_args(argv)
    ctrl, replayed = bootstrap_directory(args.bootstrap, args.state)
    print(json.dumps({
        'replayed_runs': replayed,
        'state_path': str(ctrl.state_path),
        'stats': ctrl.stats,
        'params': {k: round(v, 4) for k, v in ctrl.params.items()},
        'bo_last': ctrl.bo_last,
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
