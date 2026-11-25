"""Common style of the paper figures: 169.3 mm wide (scaled to the column width in the paper), Times New Roman 18 pt
everywhere, 1.5 pt lines, a soft white glow around every text; PNG at 600 dpi and a PDF made from it."""
import matplotlib.pyplot as plt

W_MM = 338.667 / 2            # figure width (mm); scaled to the column width in the paper
W_IN = W_MM / 25.4            # 6.667 in
FS = 18                       # every text in the figure
LW = 1.5                      # every line (pt)
GLOW_PT = 5.                  # width of the white glow round text and links (pt)


def use():
    plt.rcParams.update({
        'font.family': 'Times New Roman', 'font.size': FS,
        'mathtext.fontset': 'custom', 'mathtext.rm': 'Times New Roman',
        'mathtext.it': 'Times New Roman:italic', 'mathtext.bf': 'Times New Roman:bold',
        'axes.titlesize': FS, 'axes.labelsize': FS, 'xtick.labelsize': FS, 'ytick.labelsize': FS,
        'legend.fontsize': FS, 'figure.titlesize': FS,
        # every line 1.5 pt (doc-maker house style): axes, ticks, plot lines, patch outlines; grid half of it
        'axes.linewidth': LW, 'lines.linewidth': LW, 'patch.linewidth': LW, 'hatch.linewidth': LW,
        'xtick.major.width': LW, 'ytick.major.width': LW, 'xtick.minor.width': LW * 0.67,
        'ytick.minor.width': LW * 0.67, 'grid.linewidth': LW * 0.5,
    })


def glow_filter(radius_pt=None, opacity=0.85):
    radius_pt = GLOW_PT if radius_pt is None else radius_pt
    """agg filter: soft white glow around the glyphs, GLOW_PT wide"""
    import numpy as np
    import cv2

    def f(im, dpi):
        r = max(1, int(round(radius_pt * dpi / 72)))
        a = np.pad(im[..., 3], r)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (r + 1, r + 1))
        g = cv2.GaussianBlur(cv2.dilate(a, k), (0, 0), r / 3)
        g = np.clip(g / max(g.max(), 1e-6), 0, 1) * opacity
        rgb = np.pad(im[..., :3], ((r, r), (r, r), (0, 0)))
        ta = a[..., None]
        out = np.empty(a.shape + (4,), np.float32)
        out[..., 3] = ta[..., 0] + g * (1 - ta[..., 0])
        out[..., :3] = (rgb * ta + (1 - ta) * g[..., None]) / np.maximum(out[..., 3:], 1e-6)
        return out, -r, -r
    return f


def glow_all(fig, radius_pt=None):
    """every text of the figure (labels, ticks, legends, titles) gets the 10 pt white glow (agg filter)"""
    from matplotlib.text import Text
    for t in fig.findobj(Text):
        if not t.get_visible() or not t.get_text().strip() or t.get_agg_filter() is not None:
            continue
        t.set_agg_filter(glow_filter(radius_pt)); t.set_rasterized(True)


def write_png_pdf(fig, stem, dpi=600, bbox=None):
    """PNG at dpi, and the PDF made from that PNG (same pixels): the glow filter rasterizes text, and in matplotlib's
    own PDF output rasterized LaTeX / rotated text lands in the wrong place, so the PDF must not be drawn separately"""
    from PIL import Image
    kw = dict(dpi=dpi, facecolor='white')
    if bbox is not None:
        kw['bbox_inches'] = bbox
    fig.savefig(f'{stem}.png', **kw)
    Image.open(f'{stem}.png').convert('RGB').save(f'{stem}.pdf', resolution=dpi)


def save(fig, stem, pad=0.04):
    """save at the full width, but cut empty (white) space above and below the drawn content"""
    import io
    import numpy as np
    from matplotlib.transforms import Bbox
    glow_all(fig)                                  # all text in the figures glows
    W, H = fig.get_size_inches()
    buf = io.BytesIO()
    fig.savefig(buf, format='png', dpi=100, facecolor='white')
    buf.seek(0)
    im = plt.imread(buf)[..., :3]
    rows = np.where((im < 0.97).any(axis=(1, 2)))[0]
    top, bot = rows[0] / 100., (rows[-1] + 1) / 100.            # inches from the top
    y0, y1 = max(H - bot - pad, 0), min(H - top + pad, H)
    from pathlib import Path
    Path(stem).parent.mkdir(parents=True, exist_ok=True)
    write_png_pdf(fig, stem, bbox=Bbox([[0, y0], [W, y1]]))
