"""汇总冻结协议实验，按独立场景重采样，输出数值表与论文绘图。"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


METHOD_LABELS = {
    'single_source': 'Single source', 'uniform': 'Uniform fusion', 'depth_gate': 'Depth gate',
    'icp_unchecked': 'ICP without validation', 'icp_validated': 'Validated ICP', 'clean_reference': 'Clean-pose reference',
}
COLORS = {'single_source': '#7A8491', 'uniform': '#B95C3E', 'depth_gate': '#D09241',
          'icp_unchecked': '#7096A4', 'icp_validated': '#167A66', 'clean_reference': '#525493'}
REGIMES = ('clean', 'moderate', 'strong')


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def statistics(values, indexes):
    values = np.asarray(values, dtype=float)
    first, last = np.quantile(values[indexes].mean(1), [.025, .975])
    return dict(mean=float(values.mean()), ci95=[float(first), float(last)], by_scene=values.tolist())


def mean_scene(scene, regimes, value):
    return float(np.mean([value(case) for case in scene['cases'] if case['regime'] in regimes]))


def write_csv(path, rows):
    with path.open('w', encoding='utf-8', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def validate(study, protocol):
    expected = {(noise['name'], seed) for noise in protocol['pose_noise'] for seed in noise['seeds']}
    panels = []
    for scene in protocol['scenes']:
        row = read(study / scene['name'] / 'metrics.json')
        found = {(case['regime'], case['seed']) for case in row['cases']}
        if row['scene'] != scene['name'] or found != expected or len(row['cases']) != len(expected) or not row.get('complete'):
            raise ValueError(f'{scene["name"]} is incomplete or does not match the protocol')
        for case in row['cases']:
            if set(case['metrics']) != set(protocol['methods']):
                raise ValueError(f'{scene["name"]} {case["regime"]} has missing methods')
        panels.append(row)
    return panels


def summarize(panels, protocol):
    methods = protocol['methods']
    primary = protocol['primary_metric']
    test, control = protocol['primary_paired_contrast']
    noise_conditions = protocol['primary_cases']
    rng = np.random.default_rng(protocol['bootstrap']['seed'])
    indices = rng.integers(0, len(panels), (protocol['bootstrap']['replicates'], len(panels)))
    cases = [case for scene in panels for case in scene['cases']]
    rows, scene_rows, by_regime = [], [], {}
    for scene in panels:
        for case in scene['cases']:
            for method, value in case['metrics'].items():
                rows.append(dict(scene=scene['scene'], regime=case['regime'], seed=case['seed'], method=method,
                                 foreground_miou=value[primary], miou=value['heldout_miou'], coverage=value['feature_coverage'],
                                 pixel_accuracy=value['heldout_pixel_accuracy'], feature_cosine=value['feature_cosine_on_covered'],
                                 accepted=case['registration']['accepted'], source_b_raw_rmse_m=case['pose_raw']['camera_center_rmse_m'],
                                 source_b_unchecked_rmse_m=case['pose_icp']['camera_center_rmse_m'],
                                 source_b_validated_rmse_m=case['pose_validated']['camera_center_rmse_m'],
                                 raw_yaw_deg=case['pose_raw']['yaw_abs_deg'], validated_yaw_deg=case['pose_validated']['yaw_abs_deg'],
                                 calibration_seconds=case['calibration_seconds'], full_case_seconds=case['seconds']))
        for regime in REGIMES:
            for method in methods:
                scene_rows.append(dict(scene=scene['scene'], regime=regime, method=method,
                                       foreground_miou=mean_scene(scene, [regime], lambda c: c['metrics'][method][primary])))
    for regime in REGIMES:
        entries = [case for case in cases if case['regime'] == regime]
        by_regime[regime] = dict(
            methods={method: statistics([mean_scene(scene, [regime], lambda c: c['metrics'][method][primary])
                                        for scene in panels], indices) for method in methods},
            paired_gain=statistics([mean_scene(scene, [regime], lambda c: c['metrics'][test][primary] - c['metrics'][control][primary])
                                    for scene in panels], indices),
            accepted=sum(case['registration']['accepted'] for case in entries), total=len(entries),
            pose_rmse_m={stage: statistics([mean_scene(scene, [regime], lambda c: c[f'pose_{stage}']['camera_center_rmse_m'])
                                            for scene in panels], indices) for stage in ('raw', 'icp', 'validated')},
            yaw_abs_deg={stage: float(np.mean([case[f'pose_{stage}']['yaw_abs_deg'] for case in entries]))
                         for stage in ('raw', 'icp', 'validated')},
        )
    primary_values = [mean_scene(scene, noise_conditions, lambda c: c['metrics'][test][primary] - c['metrics'][control][primary])
                      for scene in panels]
    corrupt = [case for case in cases if case['regime'] in noise_conditions]
    gains = [case['metrics'][test][primary] - case['metrics'][control][primary] for case in corrupt]
    result = dict(scenes=[scene['scene'] for scene in panels], cases=len(cases), methods=len(methods),
                  comparisons=len(rows), primary_contrast=[test, control],
                  primary_gain=statistics(primary_values, indices), by_regime=by_regime,
                  positive_corrupted_cases=sum(gain > 0 for gain in gains),
                  tied_corrupted_cases=sum(gain == 0 for gain in gains),
                  negative_corrupted_cases=sum(gain < 0 for gain in gains),
                  median_alignment_seconds=float(np.median([case['calibration_seconds'] for case in cases])),
                  registered_corrupted_cases=sum(c['registration']['accepted'] for c in corrupt))
    return result, rows, scene_rows


def plotting(result, output):
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, axs = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    x = np.arange(len(REGIMES))
    for method in METHOD_LABELS:
        values = [result['by_regime'][regime]['methods'][method]['mean'] * 100 for regime in REGIMES]
        style = '--' if method in ('single_source', 'clean_reference', 'icp_unchecked') else '-'
        axs[0, 0].plot(x, values, style, marker='o', color=COLORS[method], label=METHOD_LABELS[method], lw=2)
    axs[0, 0].set(xticks=x, xticklabels=['Clean', '0.12 m + 4°', '0.30 m + 10°'], ylabel='Held-out foreground mIoU (%)',
                  title='A   Semantic performance under pose drift')
    axs[0, 0].legend(loc='lower left', frameon=False, fontsize=8, ncol=2)

    y = np.arange(len(result['scenes']))
    for regime, offset, marker, color in [('moderate', -.12, 'o', '#51867F'), ('strong', .12, 's', '#BA634A')]:
        gains = np.asarray(result['by_regime'][regime]['paired_gain']['by_scene']) * 100
        axs[0, 1].scatter(gains, y + offset, marker=marker, color=color, label=regime.title(), s=32)
    axs[0, 1].axvline(0, color='#95A0A5', linewidth=1)
    axs[0, 1].set(yticks=y, yticklabels=result['scenes'], xlabel='Validated ICP minus depth gate (percentage points)',
                  title='B   Paired changes in each scene')
    axs[0, 1].legend(frameon=False, fontsize=8)
    axs[0, 1].invert_yaxis()

    for stage, offset, name, color in [('raw', -.24, 'Before', '#B95C3E'), ('icp', 0., 'Unchecked ICP', '#8AA9AE'),
                                       ('validated', .24, 'Validated ICP', '#167A66')]:
        values = [result['by_regime'][regime]['pose_rmse_m'][stage]['mean'] * 100 for regime in REGIMES]
        axs[1, 0].bar(x + offset, values, width=.21, color=color, label=name)
    axs[1, 0].set(xticks=x, xticklabels=[flag.title() for flag in REGIMES], ylabel='Camera-center RMSE (cm)',
                  title='C   Pose error on validation views')
    axs[1, 0].legend(frameon=False, fontsize=8)

    for i, regime in enumerate(REGIMES):
        row = result['by_regime'][regime]
        axs[1, 1].bar(i, row['accepted'] / row['total'] * 100, width=.46, color='#167A66')
        axs[1, 1].annotate(f'{row["accepted"]}/{row["total"]}', (i, 8 + row['accepted'] / row['total'] * 100), ha='center')
    axs[1, 1].set(ylim=(0, 120), xticks=x, xticklabels=[flag.title() for flag in REGIMES],
                  ylabel='Proposed corrections accepted (%)', title='D   Independent validation gate')
    axs[1, 1].set_yticks([0, 25, 50, 75, 100])
    for ax in axs.flat:
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
    fig.suptitle('Collaborative SemGauss  /  Six Replica scenes', fontsize=15, fontweight='bold')
    fig.savefig(output / 'robustness_results.png', dpi=190)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    protocol_file = args.study / 'protocol.json'
    protocol = read(protocol_file)
    frozen_hash = hashlib.sha256(protocol_file.read_bytes()).hexdigest()
    if frozen_hash != (args.study / 'protocol.sha256').read_text().strip():
        raise ValueError('Frozen protocol has changed')
    panels = validate(args.study, protocol)
    result, rows, scene_rows = summarize(panels, protocol)
    result['protocol_sha256'] = frozen_hash
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2))
    write_csv(args.output / 'case_metrics.csv', rows)
    write_csv(args.output / 'scene_means.csv', scene_rows)
    plotting(result, args.output)
    print(json.dumps({key: value for key, value in result.items() if key != 'by_regime'}, indent=2))


if __name__ == '__main__':
    main()
