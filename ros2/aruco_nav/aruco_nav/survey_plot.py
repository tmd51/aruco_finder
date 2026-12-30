"""survey_plot.py - the survey as a picture.   python3 survey_plot.py survey.json"""
import json
import sys


def plot(r, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    k = 1 / 25.4
    w, l = (v * k for v in r['table_mm'])
    wall = np.array([[c == '#' for c in row] for row in r['walls']])
    c = r['cell_mm'] * k
    fig, ax = plt.subplots(figsize=(6.4, 11))
    seen = r.get('seen')
    shade = np.where(wall, 0.25, 1.0)
    if seen:                                # floor the LiDAR never saw: grey
        shade = np.where(np.array([[ch == '?' for ch in row] for row in seen]), 0.8, shade)
    ax.imshow(shade, cmap='gray', vmin=0, vmax=1, origin='lower', interpolation='nearest',
              extent=(0, wall.shape[1] * c, 0, wall.shape[0] * c))
    if r['path']:
        p = np.array(r['path'])
        ax.plot(p[:, 1] * k, p[:, 2] * k, '-', color='#2a78d6', lw=1.5)
        ax.plot(p[0, 1] * k, p[0, 2] * k, 'o', color='#2a78d6', ms=8)
    for e in r['tags']:
        x, y = e['x_in'], e['y_in']
        ax.add_patch(plt.Rectangle((x - 1, y - 1), 2, 2, color='#eb6834'))
        left = x > w * 0.6
        ax.annotate('tag %d\n(%.1f, %.1f)' % (e['id'], x, y), (x, y), xytext=(-9 if left else 9, 0),
                    textcoords='offset points', ha='right' if left else 'left', va='center', fontsize=10,
                    bbox=dict(fc='white', ec='none', alpha=0.8, pad=1))
    ax.set_xlim(0, w)
    ax.set_ylim(0, l)
    ax.set_xticks(range(0, int(w) + 1, 7))
    ax.set_yticks(range(0, int(l) + 1, 7))
    ax.grid(color='#dddddd', lw=0.5)
    ax.set_aspect('equal')
    ax.set_xlabel('inches from the west wall')
    ax.set_ylabel('inches from the south wall')
    more = '' if r.get('searched') is None else ', %.0f %% of the floor searched' % (100 * r['searched'])
    ax.set_title('%s, %.0f s%s' % (r['why'], r['seconds'], more))
    fig.savefig(path, dpi=110, bbox_inches='tight')


if __name__ == '__main__':
    plot(json.load(open(sys.argv[1])), sys.argv[1].replace('.json', '_map.png'))
