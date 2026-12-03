#!/usr/bin/env python3
"""Undo linear motion blur whose direction and length are known.

In the speed camera they are known: the radar gives v, the shutter time T is set by us, and the
camera geometry turns v*T into a pixel displacement (dx, dy) of the plate. The blur is then a
convolution with a line segment from (0, 0) to (dx, dy), which Wiener deconvolution inverts.

    from deblur import motion_psf, wiener
    sharp = wiener(img_bgr, motion_psf(dx, dy), nsr=0.01)
"""
import math

import numpy as np


def motion_psf(dx, dy, oversample=8):
    """Normalised kernel of a straight smear by (dx, dy) px, centred, with sub-pixel accuracy."""
    r = int(math.ceil(max(abs(dx), abs(dy)) / 2)) + 2
    k = np.zeros((2 * r + 1, 2 * r + 1))
    n = max(2, int(math.hypot(dx, dy) * oversample) + 1)
    for t in np.linspace(-0.5, 0.5, n):               # bilinear splat of points along the segment
        x, y = r + t * dx, r + t * dy
        x0, y0 = int(math.floor(x)), int(math.floor(y))
        fx, fy = x - x0, y - y0
        k[y0, x0] += (1 - fx) * (1 - fy)
        k[y0, x0 + 1] += fx * (1 - fy)
        k[y0 + 1, x0] += (1 - fx) * fy
        k[y0 + 1, x0 + 1] += fx * fy
    return k / k.sum()


def wiener(img, psf, nsr=0.01):
    """Wiener deconvolution of an 8-bit image (any number of channels) with a known PSF.
    nsr = noise-to-signal power ratio: larger = less ringing/noise, less sharpening."""
    a = img.astype(np.float64)
    if a.ndim == 2:
        a = a[..., None]
    p = psf.shape[0]
    pad = ((p, p), (p, p), (0, 0))
    a = np.pad(a, pad, mode="reflect")                 # avoid wrap-around artefacts at the borders
    h, w = a.shape[:2]
    kern = np.zeros((h, w))
    kern[:p, :p] = psf
    kern = np.roll(kern, (-(p // 2), -(p // 2)), axis=(0, 1))   # kernel centre at the origin
    H = np.fft.rfft2(kern)
    G = np.conj(H) / (np.abs(H) ** 2 + nsr)
    out = np.stack([np.fft.irfft2(np.fft.rfft2(a[..., c]) * G, s=(h, w)) for c in range(a.shape[2])], -1)
    out = out[p:-p, p:-p]
    out = np.clip(out + 0.5, 0, 255).astype(np.uint8)
    return out[..., 0] if img.ndim == 2 else out
