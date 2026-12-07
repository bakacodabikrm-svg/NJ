"""Reproduce the paired RGB-D measurements for this stationary Y-shaped fixture."""
from pathlib import Path
import csv
import json

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parent
Y, X = np.indices((480, 640), dtype=np.float32)
SLICES = {
    'trunk': (262, 351, 336, 262, -.095, 16),
    'left_branch': (93, 198, 164, 92, 1.14, 13),
    'right_branch': (84, 194, 453, 83, -.72, 12),
}
PLANE_REGIONS = {
    'platform': ((157, 285, 279, 410), (383, 285, 609, 410)),
    'floor': ((175, 228, 225, 269), (387, 218, 627, 269)),
}


def load_json(name, root=ROOT):
    return json.loads((root/name).read_text(encoding='utf-8-sig'))


def unit(vector):
    return vector/np.linalg.norm(vector)


def roi(box):
    x1, y1, x2, y2 = box
    return (X >= x1) & (X < x2) & (Y >= y1) & (Y < y2)


def calibrate(root=ROOT):
    cal = load_json('calibration.json', root)
    rgb = cal['rgb_intrinsic']
    assert (rgb['width'], rgb['height']) == (640, 480) and not cal.get('is_mirrored')
    matrix = np.array([[rgb['fx'], 0, rgb['cx']], [0, rgb['fy'], rgb['cy']], [0, 0, 1.]])
    uv = np.stack((X, Y), axis=-1).reshape(-1, 1, 2)
    uv = cv2.undistortPoints(uv, matrix, np.array(cal['rgb_distortion'])).reshape(480, 640, 2)
    return np.dstack((uv, np.ones_like(X)))


def fit_plane(points, valid, regions):
    retained = valid & (X % 3 == 0) & (Y % 3 == 0)
    samples = points[retained & np.logical_or.reduce([roi(box) for box in regions])].astype(float)
    rng = np.random.default_rng(125)
    best = 0
    selected = None
    for _ in range(150):
        a, b, c = samples[rng.choice(len(samples), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        if np.linalg.norm(normal) < 1e-3:
            continue
        good = abs(np.einsum('ij,j->i', samples-a, unit(normal))) < 7
        if good.sum() > best:
            best, selected = good.sum(), good
    if selected is None or best < .8*len(samples):
        raise ValueError('Insufficient planar support')
    points = samples[selected]
    center = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points-center, full_matrices=False)
    normal = vh[-1] if vh[-1, 1] < 0 else -vh[-1]
    return normal, float(-normal@center), float(np.sqrt(np.mean(((points-center)@normal)**2))), best/len(samples)


def fit_green_axis(points, green, spec):
    y0, y1, x0, origin_y, slope, width = spec
    corridor = abs(X-(x0+slope*(Y-origin_y))) < width
    centers = []
    pixels = []
    for y in range(y0, y1-6, 8):
        band = (Y >= y) & (Y < y+8) & corridor & green
        yy, xx = np.nonzero(band)
        choice = points[band]
        if len(choice) < 30:
            continue
        keep = abs(choice[:, 2]-np.median(choice[:, 2])) <= 24
        if np.count_nonzero(keep) < 30:
            continue
        centers.append(np.median(choice[keep], axis=0))
        pixels.append([np.median(xx[keep]), np.median(yy[keep])])
    centers = np.asarray(centers)
    if len(centers) < 7 or np.linalg.norm(centers[-1]-centers[0]) < 75:
        raise ValueError('Too little visible green structure')
    origin = centers.mean(axis=0)
    _, _, vh = np.linalg.svd(centers-origin, full_matrices=False)
    axis = vh[0] if vh[0, 1] < 0 else -vh[0]
    residual = (centers-origin)-np.outer((centers-origin)@axis, axis)
    return axis, centers, np.asarray(pixels), float(np.sqrt(np.mean(np.square(residual).sum(axis=1))))


def fruit_locations(detections, points, valid):
    trees = [d for d in detections if d['name'] == 'green_tree' and d['score'] >= .5]
    tree = max(trees, key=lambda d: d['score'])
    xmin, ymin, xmax, ymax = tree['box']
    split_x = 333  # The measured trunk corridor in this fixed view.
    left, right = [], []
    for d in detections:
        if d['name'] not in ('yellow_mango', 'green_mango'):
            continue
        x0, y0, x1, y1 = d['box']
        x, y = (x0+x1)/2, (y0+y1)/2
        if xmin <= x < xmax and ymin <= y < ymax:
            (left if x < split_x else right).append((x, y+60, d['name']))
    if len(left) != 2 or len(right) != 1:
        raise ValueError('Expected two fruit detections left of this tree and one right')
    left.sort(key=lambda p: p[1])
    result = {}
    for key, (x, y, name) in zip(('left_upper', 'left_lower', 'right'), (*left, *right)):
        x, y = round(x), round(y)
        region = roi((x-11, y-11, x+12, y+12))
        samples = points[region & valid]
        if not len(samples):
            raise ValueError(f'No valid depth in fruit window {key}')
        samples = samples[abs(samples[:, 2]-np.median(samples[:, 2])) <= 15]
        coverage = len(samples)/529
        if coverage < .60:
            raise ValueError(f'Insufficient fruit surface depth in {key}')
        result[key] = (np.median(samples, axis=0), [x, y], name, coverage)
    return result, [xmin, ymin+60, xmax, ymax+60]


def yaw(delta, forward, right):
    return float(np.degrees(np.arctan2(delta@forward, delta@right)))


def summarize_frame(frame, detections, rays, root=ROOT):
    image = cv2.imread(str(root/frame['rgb']))
    depth = cv2.imread(str(root/frame['depth']), cv2.IMREAD_UNCHANGED)
    if image is None or depth is None or depth.shape != (480, 640) or depth.dtype != np.uint16:
        raise ValueError(f'Bad RGB-D sample {frame}')
    valid = (depth > 0) & (Y >= 60) & (Y < 420)
    pts = rays*depth[:, :, None]
    hue, sat, value = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    green = valid & (hue > 34) & (hue < 69) & (sat > 44) & (value > 70)
    platform, camera_height, platform_residual, platform_inliers = fit_plane(pts, valid, PLANE_REGIONS['platform'])
    floor, _, floor_residual, _ = fit_plane(pts, valid, PLANE_REGIONS['floor'])
    forward = unit(np.array([0., 0., 1.])-platform*platform[2])
    right = np.cross(forward, platform)
    axes = {name: fit_green_axis(pts, green, spec) for name, spec in SLICES.items()}
    trunk = axes['trunk'][0]
    if trunk@platform < 0:
        trunk = -trunk
    branch_normal = unit(np.cross(axes['left_branch'][0], axes['right_branch'][0]))
    branch_cross = unit(np.cross(branch_normal, platform))
    if branch_cross@right < 0:
        branch_cross *= -1
    fruits, tree = fruit_locations(detections, pts, valid)
    left, low, rfruit = [fruits[key][0] for key in ('left_upper', 'left_lower', 'right')]
    across = rfruit-left
    low_across = rfruit-low
    axis_baseline = np.linalg.norm(axes['trunk'][1][-1]-axes['trunk'][1][0])
    row = dict(
        frame=frame['rgb'], pair_skew_ms=1000*abs(frame['rgb_s']-frame['depth_s']),
        left_upper_z_mm=float(left[2]), left_lower_z_mm=float(low[2]), right_z_mm=float(rfruit[2]),
        left_upper_depth_coverage=fruits['left_upper'][3], left_lower_depth_coverage=fruits['left_lower'][3],
        right_depth_coverage=fruits['right'][3], delta_optical_z_mm=float(across[2]),
        delta_ground_right_mm=float(across@right), delta_ground_forward_mm=float(across@forward),
        delta_height_mm=float(across@platform), fruit_angle_deg=yaw(across, forward, right),
        lower_fruit_angle_deg=yaw(low_across, forward, right),
        lower_fruit_delta_optical_z_mm=float(low_across[2]),
        branch_angle_deg=yaw(branch_cross, forward, right),
        trunk_tilt_deg=float(np.degrees(np.arccos(np.clip(trunk@platform, -1, 1)))),
        trunk_right_deg=float(np.degrees(np.arctan2(trunk@right, trunk@platform))),
        trunk_forward_deg=float(np.degrees(np.arctan2(trunk@forward, trunk@platform))),
        trunk_to_outer_floor_deg=float(np.degrees(np.arccos(np.clip(trunk@floor, -1, 1)))),
        floor_plane_normals_delta_deg=float(np.degrees(np.arccos(np.clip(platform@floor, -1, 1)))),
        platform_camera_height_mm=camera_height, platform_inliers=platform_inliers,
        platform_plane_rms_mm=platform_residual, outer_floor_plane_rms_mm=floor_residual,
        trunk_fit_rms_mm=axes['trunk'][3], trunk_span_mm=float(axis_baseline))
    return row, (image, axes, fruits, tree, right, forward)


def plot(row, geometry):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    image, axes, fruits, tree, right, forward = geometry
    fig, (rgb, top) = plt.subplots(1, 2, figsize=(12, 5), layout='constrained',
                                    gridspec_kw={'width_ratios': [1.45, 1]})
    rgb.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
    rgb.set_ylim(420, 60)
    rgb.set_title('Matched RGB-D source and measurement windows')
    x1, y1, x2, y2 = tree
    rgb.add_patch(Rectangle((x1, y1), x2-x1, y2-y1, color='#3ed2d4', fill=False, linewidth=1, alpha=.75))
    colors = {'left_upper': '#ffd54c', 'left_lower': '#ffad66', 'right': '#aff181'}
    for key, (point, (x, y), _, _) in fruits.items():
        rgb.add_patch(Rectangle((x-11, y-11), 22, 22, color=colors[key], fill=False, linewidth=1.7))
        rgb.text(x+16, y+5, f'{point[2]:.0f} mm', fontsize=8, color='white',
                 bbox=dict(fc='#121b25', ec='none', alpha=.8, pad=2))
    for label, (_, xyz, uv, _) in axes.items():
        color = '#47edec' if label == 'trunk' else '#ebdef8'
        rgb.plot(uv[:, 0], uv[:, 1], '.-', linewidth=1.3, color=color)
        top.plot(xyz@right, xyz@forward, '.-', linewidth=1.2,
                 label=label.replace('_', ' '), color={'trunk':'#008d9b','left_branch':'#6750a4',
                                                       'right_branch':'#a16fbd'}[label])
    for box in PLANE_REGIONS['platform']:
        x1, y1, x2, y2 = box
        rgb.add_patch(Rectangle((x1, y1), x2-x1, y2-y1, color='#eceaff', fill=False, linestyle='--', linewidth=1))
    rgb.axis('off')
    a, b = fruits['left_upper'][0], fruits['right'][0]
    top.plot([a@right,b@right],[a@forward,b@forward], 'o-', color='#bb5116', linewidth=1.5,
             label=f"fruit line, {row['fruit_angle_deg']:.1f}°")
    top.set_title('Ground-plane projection')
    top.set_xlabel('Camera right (mm)')
    top.set_ylabel('Horizontal distance forward (mm)')
    top.set_aspect('equal', adjustable='datalim')
    top.grid(alpha=.2)
    top.legend(fontsize=8, loc='upper left')
    fig.savefig(ROOT/'geometry.png', dpi=150)
    plt.close(fig)


def main():
    rays = calibrate()
    detections = load_json('detections.json')
    findings = []
    rejected = {}
    examples = []
    for frame in load_json('frames.json'):
        try:
            row, geometry = summarize_frame(frame, detections[frame['rgb']], rays)
        except ValueError as exc:
            rejected[frame['rgb']] = str(exc)
            continue
        findings.append(row)
        examples.append(geometry)
    if not findings:
        raise RuntimeError(f'No usable analysis frames: {rejected}')
    with (ROOT/'frame_geometry.csv').open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(findings[0]))
        writer.writeheader()
        for row in findings:
            writer.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
    stats = {}
    for key in findings[0]:
        if key == 'frame':
            continue
        values = np.asarray([row[key] for row in findings], dtype=np.float64)
        stats[key] = dict(median=round(float(np.median(values)), 4), min=round(float(values.min()), 4),
                          max=round(float(values.max()), 4))
    report = dict(used=len(findings), rejected=rejected, statistics=stats)
    (ROOT/'geometry_summary.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    typical = min(range(len(findings)), key=lambda i: abs(findings[i]['fruit_angle_deg']-stats['fruit_angle_deg']['median']))
    plot(findings[typical], examples[typical])
    print(json.dumps(report))


if __name__ == '__main__':
    main()
