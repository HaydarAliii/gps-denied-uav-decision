"""Figures of the graduation report and the poster (29.12.2026).

Usage: python tools/report_figures.py <output folder>
Data: data_collection/dataset/features.csv, data_collection/model_np/cv_results.json,
data_collection/model_empirical/cv_results.json (transformer, empirical threshold). The architecture figure is drawn by hand.
"""
import json
import sys
from pathlib import Path

import matplotlib
import matplotlib.font_manager
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
for f in ('/mnt/c/Windows/Fonts/arial.ttf', '/mnt/c/Windows/Fonts/arialbd.ttf'):  # WSL has no Arial
    if Path(f).exists():
        matplotlib.font_manager.fontManager.addfont(f)
plt.rcParams.update({'font.family': 'Arial', 'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False})
COLOUR = {'1.0': '#1b5e20', '0.25': '#558b2f', '0.1': '#c0a000', '0.07': '#e65100', '0.05': '#b71c1c'}
NAME = {'1.0': 'full forest', '0.25': '25% of trees', '0.1': '10%', '0.07': '7%', '0.05': '5%'}


def architecture(out):
    fig, ax = plt.subplots(figsize=(10, 4.2))
    ax.set_xlim(0, 10)
    ax.set_ylim(-0.4, 4.2)
    ax.axis('off')

    def box(x, y, w, h, text, colour):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.05', fc=colour, ec='#333333', lw=1))
        ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=10)

    def arrow(a, b, text='', text_at=None):
        ax.add_patch(FancyArrowPatch(a, b, arrowstyle='-|>', mutation_scale=12, color='#333333', lw=1.1))
        if text:
            ax.text(*text_at, text, ha='center', fontsize=8.5, color='#333333')

    box(0.1, 2.9, 1.9, 1.0, 'Gazebo Harmonic\nx500, 3D LiDAR,\nRGB-D camera, GNSS', '#eceff1')
    box(2.6, 3.0, 2.0, 0.8, 'RTAB-Map\nicp_odometry (LiDAR)', '#e3f2fd')
    box(2.6, 1.9, 2.0, 0.8, 'RTAB-Map\nrgbd_odometry (camera)', '#e3f2fd')
    box(5.2, 2.4, 2.0, 1.0, 'odometry bridge\n(C++): quality gate,\ncamera cross-check', '#fff3e0')
    box(5.2, 0.6, 2.0, 1.0, 'decision node (C++)\nstop, wait 4 s,\ncontinue or land', '#fff3e0')
    box(7.8, 0.6, 2.0, 1.0, 'Edge AI model\nMLP, 8 inputs\n(ONNX, planned)', '#f3e5f5')
    box(7.8, 2.4, 2.0, 1.0, 'PX4 autopilot\nEKF2 + mission\n(unchanged)', '#e8f5e9')
    arrow((2.0, 3.4), (2.6, 3.4))
    arrow((2.0, 3.1), (2.6, 2.3))
    arrow((4.6, 3.4), (5.2, 3.1))
    arrow((4.6, 2.3), (5.2, 2.7))
    arrow((7.2, 2.9), (7.8, 2.9), 'position', (7.5, 3.55))
    arrow((6.2, 2.4), (6.2, 1.6), 'model inputs', (6.75, 1.95))
    arrow((7.8, 1.0), (7.2, 1.0), 'continue / land', (7.5, 0.3))
    arrow((7.2, 1.4), (7.8, 2.4), 'commands', (7.95, 1.85))
    ax.text(0.1, -0.2, 'Rules that the model cannot relax (odometry lost, landing site search) stay in the decision node.',
            fontsize=8.5, color='#555555')
    fig.savefig(out / 'fig_architecture.png', dpi=200, bbox_inches='tight')
    plt.close(fig)


def dataset(out):
    d = pd.read_csv(ROOT / 'data_collection/dataset/features.csv')
    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    for o in ['1.0', '0.25', '0.1', '0.07', '0.05']:
        s = d[d.density.astype(str) == o]
        ax.scatter(s.remaining_path_m, s.to_target_m.clip(lower=0.1), s=16, color=COLOUR[o], label=NAME[o], alpha=0.8,
                   marker='o', edgecolors='none')
        c = s[s.crashed]
        ax.scatter(c.remaining_path_m, c.to_target_m.clip(lower=0.1), s=60, facecolors='none', edgecolors=COLOUR[o], lw=1.2)
    ax.axhline(3.0, color='#333333', ls='--', lw=1)
    ax.text(520, 2.2, 'landing area radius 3 m\n(label "continue" below the line)', fontsize=8.5)
    ax.set_yscale('log')
    ax.set_xlabel('remaining path at GNSS loss [m]')
    ax.set_ylabel('distance from target at touchdown [m]')
    ax.legend(fontsize=8.5, frameon=False, title='tree density (circled: crash)', title_fontsize=8.5)
    fig.savefig(out / 'fig_dataset.png', dpi=200, bbox_inches='tight')
    plt.close(fig)


def cv(out):
    r = json.loads((ROOT / 'data_collection/model_np/cv_results.json').read_text(encoding='utf-8'))['models']
    tr = json.loads((ROOT / 'data_collection/model_empirical/cv_results.json').read_text(encoding='utf-8'))['models']
    names = [('rule (remaining path)', 'distance rule'), ('decision tree (depth 3)', 'decision tree'),
             ('mlp', 'MLP, 45 inputs'), ('monotonic (all inputs)', 'monotone GBT, 45'),
             ('monotonic (few inputs)', 'monotone GBT, 8'), ('mlp (few inputs)', 'MLP, 8 inputs')]
    fig, axs = plt.subplots(1, 2, figsize=(9.5, 3.6), gridspec_kw={'width_ratios': [1.25, 1]})
    y = np.arange(len(names))
    for i, (k, label) in enumerate(names):
        m = r[k]
        lo, hi = m['continue_recall_ci']
        colour = '#4a148c' if k == 'mlp (few inputs)' else '#78909c'
        axs[0].barh(i, m['continue_recall'] * 100, color=colour)
        axs[0].plot([lo * 100, hi * 100], [i, i], color='#212121', lw=1.2)
        axs[0].text(hi * 100 + 1.5, i, f"false continue {m['false_continue'] * 100:.1f}%", va='center', fontsize=8.5)
    axs[0].set_yticks(y, [a[1] for a in names])
    axs[0].set_xlim(0, 100)
    axs[0].set_xlabel('true "continue" decisions [%] (95% bootstrap CI)')
    a = [(label, r[k]['auc'], r[k]['auc_ci']) for k, label in names] + \
        [('transformer*', tr['transformer']['auc'], tr['transformer']['auc_ci'])]
    for i, (label, v, (lo, hi)) in enumerate(a):
        axs[1].errorbar(v, i, xerr=[[v - lo], [hi - v]], fmt='o', color='#4a148c' if 'MLP, 8' in label else '#455a64',
                        capsize=3)
    axs[1].set_yticks(range(len(a)), [x[0] for x in a])
    axs[1].axvline(0.5, color='#999999', ls=':', lw=1)
    axs[1].set_xlim(0.4, 1.0)
    axs[1].set_xlabel('AUC, leave-one-seed-out')
    fig.text(0.99, -0.02, '*transformer evaluated in the earlier run (empirical threshold)', ha='right', fontsize=8)
    fig.tight_layout()
    fig.savefig(out / 'fig_cv.png', dpi=200, bbox_inches='tight')
    plt.close(fig)


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    architecture(out)
    dataset(out)
    cv(out)
    print('done')


if __name__ == '__main__':
    main()
