"""LaTeX-typeset labels for the paper figures.

use_latex(fs)        matplotlib renders every text with LaTeX in the fonts of the paper (IEEEtran): Times text,
                     Computer Modern math. The saved PDF is vector.
Labels(fs)           collects the labels of a figure: lab(ax, x, y, r'$E_1$', ...).
"""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def use_latex(fs=18):
    plt.rcParams.update({
        'text.usetex': True, 'font.family': 'serif', 'font.size': fs,
        'text.latex.preamble': r'\usepackage{times}\usepackage{amsmath,amssymb}',
    })


class Labels:
    def __init__(self, fs=18):
        self.fs, self.items = fs, []

    def __call__(self, ax, x, y, s, **kw):
        kw.setdefault('ha', 'center'); kw.setdefault('va', 'center')
        t = ax.text(x, y, s, fontsize=self.fs, zorder=8, **kw)
        self.items.append(t)
        return t

    def title(self, ax, s, color='black'):
        t = ax.set_title(s, fontsize=self.fs, color=color, pad=4)
        self.items.append(t)
        return t
