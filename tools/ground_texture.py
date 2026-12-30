"""Generates a patterned texture and tiled mesh for the forest ground (the optical flow camera cannot measure
velocity over a plain ground).

The texture is made of tileable noise (random phase in Fourier space), its edges match.
The mesh is a single square plane, the texture repeats every REPEAT metres.
Usage: python ground_texture.py <model folder> [size, m]   (forest_ground 300, wide_ground 3000)
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image

PIXELS = 1024
REPEAT = 4.0  # [m] edge of one tile, a pixel is ~4 mm


def noise(rng, smallest, largest):
    """Tileable noise (0-1) with wavelengths between smallest and largest metres."""
    f = np.fft.fftfreq(PIXELS) * PIXELS / REPEAT  # [1/m]
    r = np.hypot(*np.meshgrid(f, f))
    band = (r >= 1 / largest) & (r <= 1 / smallest)
    amplitude = np.where(band, 1 / np.maximum(r, 1e-9), 0.0)
    g = np.real(np.fft.ifft2(amplitude * np.exp(2j * np.pi * rng.random((PIXELS, PIXELS)))))
    return (g - g.min()) / (g.max() - g.min())


def main(folder, size):
    rng = np.random.default_rng(42)
    # Soil and dry pine needle tones: large patches, medium clumps, fine grains
    a = 0.5 * noise(rng, 0.4, 2.0) + 0.35 * noise(rng, 0.08, 0.4) + 0.15 * noise(rng, 0.02, 0.08)
    a = (a - a.min()) / (a.max() - a.min())
    dark, light = np.array([45, 38, 25]), np.array([150, 125, 80])
    green = np.array([60, 85, 40])
    colour = dark + a[..., None] * (light - dark)
    grass = noise(rng, 0.3, 1.5)[..., None] > 0.6
    colour = np.where(grass, 0.5 * colour + 0.5 * green, colour)
    # Small sharp-edged spots (stones, cones, twigs): the flow algorithm tracks corners
    stone = noise(rng, 0.04, 0.25)[..., None]
    colour = np.where(stone > 0.72, np.array([200, 190, 165]), colour)
    colour = np.where(stone < 0.25, np.array([25, 20, 12]), colour)
    k = Path(folder)
    (k / 'materials' / 'textures').mkdir(parents=True, exist_ok=True)
    (k / 'meshes').mkdir(parents=True, exist_ok=True)
    Image.fromarray(colour.astype(np.uint8)).save(k / 'materials' / 'textures' / 'ground.png')

    y, n = size / 2, size / REPEAT
    obj = (f'v {-y} {-y} 0\nv {y} {-y} 0\nv {y} {y} 0\nv {-y} {y} 0\n'
           f'vt 0 0\nvt {n} 0\nvt {n} {n}\nvt 0 {n}\nvn 0 0 1\n'
           'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    (k / 'meshes' / 'ground.obj').write_text(obj, encoding='utf-8', newline='\n')


if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 300.0)
