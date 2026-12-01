"""Validate and plot the digitized distance response. Run from the project venv."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from tcrt5000_response import DistanceResponse


def main():
    model = DistanceResponse.from_csv()
    x = np.array(model.distances_mm)
    y = np.array(model.responses)
    # Reproduce knots, test linear weights across every interval, and reject
    # unknown distances rather than silently extrapolating or clamping.
    np.testing.assert_array_equal([model(v) for v in x], y)
    checks = 0
    for a, b, fa, fb in zip(x, x[1:], y, y[1:]):
        for fraction in (0.25, 0.5, 0.75):
            actual = model(a + fraction * (b-a))
            np.testing.assert_allclose(actual, fa + fraction * (fb-fa), atol=1e-12)
            assert min(fa, fb)-1e-12 <= actual <= max(fa, fb)+1e-12
            checks += 1
    for invalid in (-1, 0, x[0]-0.001, x[-1]+0.001, float('nan'), float('inf')):
        try:
            model(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError(f'Invalid distance accepted: {invalid}')
    dense = np.linspace(x[0], x[-1], 1500)
    values = np.array([model(d) for d in dense])
    np.testing.assert_allclose(values, np.interp(dense, x, y), atol=1e-12)
    out = Path(__file__).resolve().parent / 'plots'
    out.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(9, 5.5), layout='constrained')
    ax.plot(dense, values, color='#146b8c', lw=2, label='Piecewise-linear interpolation')
    ax.scatter(x, y, color='#cc6537', s=26, zorder=3, label='31 digitized samples')
    peak = int(np.argmax(y))
    ax.annotate(f'Sampled peak: {x[peak]:.2f} mm, {y[peak]:.3f}',
                xy=(x[peak], y[peak]), xytext=(5, 1.08),
                arrowprops={'arrowstyle': '->', 'color': '#444444'})
    ax.set(xlabel='Distance to reflecting surface (mm)',
           ylabel='Relative collector current (dimensionless)',
           title='TCRT5000 datasheet distance-response model',
           xlim=(0, 16), ylim=(0, 1.2))
    ax.grid(alpha=0.2)
    ax.legend(loc='upper right', bbox_to_anchor=(1, 0.88))
    fig.supxlabel('Digitized Figure 9: I_F = 20 mA; V_CE = 10 V. '
                  'Approximate graph readings; no extrapolation.', fontsize=9)
    fig.savefig(out/'tcrt5000-distance-response.png', dpi=180)
    fig.savefig(out/'tcrt5000-distance-response.svg')
    plt.close(fig)
    report = {'passed': True, 'sample_points': len(x), 'segments': len(x)-1,
              'interior_linear_checks': checks, 'invalid_input_checks': 6,
              'numpy_reference_checks': len(dense),
              'domain_mm': [float(x[0]), float(x[-1])],
              'example_8_26_mm': model(8.26),
              'scope': 'Interpolation correctness only; no physical sensor validation.'}
    (out/'interpolation-validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    print('Plot saved to', out/'tcrt5000-distance-response.png')


if __name__ == '__main__':
    main()
