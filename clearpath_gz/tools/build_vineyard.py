#!/usr/bin/env python3
"""
Generate the vineyard world (worlds/vineyard.sdf + worlds/vineyard_assets).

Source is the original modelled mesh, worlds/3d_vineyard.dae. From it we take
  * one vine row (posts, trunks, leaves, grapes, wire), decimated and instanced,
  * the shape of the soil ridge, kept only where vines grow,
  * the soil texture, made tileable and used for the whole field.
The flat soil collides as a plane and the ridges as a mesh. Do not replace the
plane with the terrain mesh: wheel contacts on a flat triangle mesh make the
Warthog drift sideways by metres when it is told to drive straight.

Change the layout:       python3 tools/build_vineyard.py
Rebuild the vine model:  python3 tools/build_vineyard.py --rebuild-row
Then rebuild the package with colcon.

--rebuild-row needs Blender and the original mesh, 3d_vineyard.dae, which is too
large for git; the README says where to download it. It also refreshes
tools/row_data.npz, the few measurements of the source row that the layout step
works from.
"""
import argparse
import mmap
import os
import shutil
import subprocess
import tempfile

import numpy as np
from PIL import Image
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import gaussian_filter
from scipy.stats import binned_statistic_2d

Image.MAX_IMAGE_PIXELS = None

# ---- Layout (metres, world frame). Edit these to change the vineyard. ------
N_ROWS = 16
ROW_SPACING = 3.0       # row centre to row centre (10 ft, common for tractors)
FIRST_ROW_X = 4.0       # rows run along y; the robot spawns at x = 0
ROWS_CENTRE_Y = 0.0
PLANT_SCALE = 0.68      # the source vines are ~1.5x life size
RIDGE_HEIGHT = 0.12     # height of the soil ridge under the vines
RIDGE_WIDTH = 1.3       # full width of that ridge
TAPER = 1.2             # the ridge fades out over this distance past the vines
FIELD = (-85.0, 115.0, -100.0, 100.0)       # x min/max, y min/max of the terrain
ROUGHNESS = 0.004                           # rms height of the (visual) soil unevenness
CANOPY_WIDTH = 0.4                          # solid core of the canopy
SOIL_TILE = (8.5, 6.0)                      # size of one soil texture tile

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(os.path.dirname(HERE), 'worlds')
ASSETS = os.path.join(WORLDS, 'vineyard_assets')
ROW_DATA = os.path.join(HERE, 'row_data.npz')
ALLEY_Z = -0.365       # source mesh: height of the flat soil
VINES = (-14.6, 57.1)  # source mesh: extent of the vines along y
SOURCE_RIDGE_WIDTH = 3.2
ROW_X = [FIRST_ROW_X + ROW_SPACING * i for i in range(N_ROWS)]
ROW_LENGTH = (VINES[1] - VINES[0]) * PLANT_SCALE

# Triangle groups of the source row centred on x = 0: (group, texture, keep)
PARTS = {
    'leaf_dark': (15, 'Map #4.003.jpg', 0.3),
    'leaf_light': (19, 'Map #4.004.jpg', 0.3),
    'grapes': (16, 'Map #16.jpg', 0.2),
    'shoots': (18, 'Map #4.002.jpg', 0.3),
    'posts': (20, 'Map #4.001.jpg', 1.0),
    'post_mid': (14, 'Map #4.011.jpg', 1.0),
    'trunks': (21, 'Map #4.jpg', 0.3),
}
GROUND_GROUPS = (11, 12, 13, 17)  # group 11 also holds the trellis wire


def load_source(path):
    """Read positions, UVs and triangle groups from the MeshLab COLLADA file."""
    with open(path, 'rb') as f:
        m = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
        pos, arrays, groups = 0, {}, []
        for name in ('positions', 'map'):
            start = m.find(b'<float_array id="shape0-lib-' + name.encode(), pos)
            start = m.find(b'>', start) + 1
            pos = m.find(b'</float_array>', start)
            arrays[name] = np.fromstring(m[start:pos], sep=' ', dtype=np.float32)
        while (tag := m.find(b'<triangles', pos)) >= 0:
            start = m.find(b'<p>', tag) + 3
            pos = m.find(b'</p>', start)
            groups.append(np.fromstring(m[start:pos], sep=' ', dtype=np.int32)
                          .reshape(-1, 3, 3))
    return arrays['positions'].reshape(-1, 3), arrays['map'].reshape(-1, 2), groups


def build_row(points, uvs, groups):
    parts = {}

    def add(name, tris, texture, ratio):
        used, index = np.unique(tris[:, :, 0], return_inverse=True)
        if texture:
            image = Image.open(os.path.join(WORLDS, texture))
            image.thumbnail((2048, 2048), Image.LANCZOS)
            image.save(os.path.join(ASSETS, name + '.jpg'), quality=92)
        parts.update({f'{name}__v': points[used], f'{name}__f': index.reshape(-1, 3),
                      f'{name}__uv': uvs[tris[:, :, 2]], f'{name}__ratio': ratio})

    for name, (group, texture, ratio) in PARTS.items():
        add(name, groups[group], texture, ratio)
    tris = groups[11]
    add('wire', tris[points[tris[:, :, 0]][:, :, 2].min(1) > -0.03], '', 1.0)

    blender = shutil.which('blender') or '/opt/blender/blender-4.4.3-linux-x64/blender'
    with tempfile.TemporaryDirectory() as tmp:
        npz = os.path.join(tmp, 'parts.npz')
        np.savez(npz, **parts)
        subprocess.run([blender, '-b', '--python-exit-code', '1', '-P',
                        os.path.join(HERE, 'decimate_row.py'), '--', npz,
                        os.path.join(ASSETS, 'vine_row.obj')], check=True)
    compact_obj(os.path.join(ASSETS, 'vine_row.obj'))


def compact_obj(path):
    """Round and de-duplicate an OBJ file; GitHub refuses files above 100 MB."""
    decimals = {'v': 4, 'vt': 3, 'vn': 2}
    seen = {k: {} for k in decimals}
    index = {k: [0] for k in decimals}  # old 1-based index -> new index
    with open(path) as src, open(path + '.tmp', 'w') as dst:
        for line in src:
            key, *values = line.split() or ['']
            if key in decimals:
                text = ' '.join(f'{round(float(v), decimals[key]) + 0.0:g}' for v in values)
                if text not in seen[key]:
                    seen[key][text] = len(seen[key]) + 1
                    dst.write(f'{key} {text}\n')
                index[key].append(seen[key][text])
            elif key == 'f':
                corners = [[index[k][int(i)] for k, i in zip(('v', 'vt', 'vn'), c.split('/'))]
                           for c in values]
                if len({c[0] for c in corners}) == 3:  # drop triangles that collapsed
                    dst.write('f ' + ' '.join('%d/%d/%d' % tuple(c) for c in corners) + '\n')
            elif key != 's':
                dst.write(line)
    os.replace(path + '.tmp', path)


def write_row_materials():
    with open(os.path.join(ASSETS, 'vine_row.mtl'), 'w') as f:
        for name in PARTS:
            f.write(f'newmtl {name}\nKa 1 1 1\nKd 1 1 1\nKs 0.05 0.05 0.05\n'
                    f'map_Kd {name}.jpg\n\n')
        f.write('newmtl wire\nKa 0.35 0.35 0.36\nKd 0.35 0.35 0.36\nKs 0.3 0.3 0.3\n')


def measure_row(points, groups):
    """Measure the source row (source units) and save it to ROW_DATA."""
    v = np.unique(np.concatenate([groups[g][:, :, 0].ravel() for g in GROUND_GROUPS]))
    p = points[v]
    p = p[p[:, 2] < -0.03]
    xe, ye = np.arange(-2.6, 2.61, 0.1), np.arange(-20, 64.1, 0.5)
    z = binned_statistic_2d(p[:, 0], p[:, 1], p[:, 2], 'mean', [xe, ye])[0]
    for row in z.T:  # fill the odd empty bin across the ridge
        ok = np.isfinite(row)
        row[~ok] = np.interp(np.flatnonzero(~ok), np.flatnonzero(ok), row[ok])
    xc, yc = (xe[1:] + xe[:-1]) / 2, (ye[1:] + ye[:-1]) / 2
    fade = np.clip((2.4 - abs(xc)) / 0.8, 0, 1)[:, None]
    ridge = np.clip(z - ALLEY_Z, 0, None) * fade

    poles, kinds = [], []
    for group, kind in ((20, 'post'), (14, 'post_mid'), (21, 'trunk')):
        q = points[np.unique(groups[group][:, :, 0])]
        q = q[q[:, 2] < 0.45]
        q = q[np.argsort(q[:, 1])]
        for part in np.split(q, np.flatnonzero(np.diff(q[:, 1]) > 0.3) + 1):
            if kind == 'trunk':
                (x, y), top = np.median(part[:, :2], axis=0), 0.6
            else:
                (x, y), top = (part[:, :2].min(0) + part[:, :2].max(0)) / 2, 2.3
            poles.append((x, y, ALLEY_Z, top))
            kinds.append(kind)
    leaves = np.concatenate([points[np.unique(groups[g][:, :, 0])] for g in (15, 19)])
    canopy = [*np.percentile(leaves[:, 1], [0.1, 99.9]), *np.percentile(leaves[:, 2], [2, 98])]
    np.savez_compressed(ROW_DATA, x=xc, y=yc, ridge=ridge, poles=poles, kinds=kinds,
                        canopy=canopy)


def ridge_sampler(data):
    """Return ridge height as a function of row-local (x, y), and its source height."""
    yc = data['y']
    f = RegularGridInterpolator((data['x'], yc), data['ridge'], bounds_error=False,
                                fill_value=0.0)
    source_height = float(np.mean(f(np.stack([0 * yc, yc], -1))))

    def height(x, y):
        x, y = x * SOURCE_RIDGE_WIDTH / RIDGE_WIDTH, y / PLANT_SCALE
        t = TAPER / PLANT_SCALE
        s = np.clip(np.minimum(y - VINES[0] + t, VINES[1] + t - y) / t, 0, 1)
        return (f(np.stack([x, y], -1)) * RIDGE_HEIGHT / source_height
                * s * s * (3 - 2 * s))
    return height, source_height


def row_pose(i):
    """x, y, yaw of row i. Every second row is turned round for variety."""
    half = sum(VINES) / 2 * PLANT_SCALE
    return ((ROW_X[i], ROWS_CENTRE_Y - half, 0.0) if i % 2 == 0
            else (ROW_X[i], ROWS_CENTRE_Y + half, np.pi))


def build_terrain(ridge):
    x0, x1, y0, y1 = FIELD
    ry = (ROWS_CENTRE_Y - ROW_LENGTH / 2, ROWS_CENTRE_Y + ROW_LENGTH / 2)
    near = (ROW_X[0] - 14, ROW_X[-1] + 14)
    # Fine where the ridges are, half a metre in the alleys, coarse far away.
    xs = np.concatenate(
        [np.arange(x0, near[0], 4), np.arange(near[0], near[1], 0.5), [x1],
         np.arange(near[1], x1, 4)] + [np.arange(r - 0.8, r + 0.81, 0.08) for r in ROW_X])
    ys = np.concatenate([np.arange(y0, ry[0] - 14, 4), np.arange(ry[0] - 14, ry[1] + 14, 0.5),
                         np.arange(ry[1] + 14, y1, 4), [y1]])
    xs, ys = np.unique(xs.round(3)), np.unique(ys.round(3))
    xs = xs[np.r_[True, np.diff(xs) > 0.03]]
    X, Y = np.meshgrid(xs, ys, indexing='ij')

    rng = np.random.default_rng(7)
    noise = gaussian_filter(rng.standard_normal((401, 401)), 1.6, mode='wrap')
    noise *= ROUGHNESS / noise.std()
    bump = RegularGridInterpolator((np.linspace(x0, x1, 401), np.linspace(y0, y1, 401)), noise)
    Z = bump(np.stack([X, Y], -1))
    R = np.zeros_like(Z)
    for i in range(len(ROW_X)):
        px, py, yaw = row_pose(i)
        c = np.cos(yaw)
        R += ridge((X - px) * c, (Y - py) * c)
    Z += R

    gx, gy = np.gradient(Z, xs, ys)
    n = np.stack([-gx, -gy, np.ones_like(Z)], -1).reshape(-1, 3)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    # Texture u runs along the rows, as on the original soil strips.
    uv = np.stack([Y / SOIL_TILE[0], X / SOIL_TILE[1]], -1).reshape(-1, 2)
    ids = np.arange(X.size).reshape(X.shape) + 1
    a, b, c, d = (q.ravel() for q in (ids[:-1, :-1], ids[1:, :-1], ids[1:, 1:], ids[:-1, 1:]))
    faces = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])
    with open(os.path.join(ASSETS, 'terrain.obj'), 'w') as f:
        f.write('mtllib terrain.mtl\no terrain\n')
        np.savetxt(f, np.stack([X, Y, Z], -1).reshape(-1, 3), 'v %.4f %.4f %.4f')
        np.savetxt(f, uv, 'vt %.5f %.5f')
        np.savetxt(f, n, 'vn %.4f %.4f %.4f')
        f.write('usemtl soil\n')
        np.savetxt(f, np.repeat(faces, 3, axis=1), 'f %d/%d/%d %d/%d/%d %d/%d/%d')
    with open(os.path.join(ASSETS, 'terrain.mtl'), 'w') as f:
        f.write('newmtl soil\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd soil.jpg\n')
    # Collision mesh: only the cells that stand clear of the ground plane.
    solid = faces[(R.ravel()[faces - 1] > 0.01).any(1)]
    used, index = np.unique(solid, return_inverse=True)
    with open(os.path.join(ASSETS, 'ridges_collision.obj'), 'w') as f:
        f.write('o ridges\n')
        np.savetxt(f, np.stack([X, Y, R], -1).reshape(-1, 3)[used - 1], 'v %.4f %.4f %.4f')
        np.savetxt(f, n[used - 1], 'vn %.4f %.4f %.4f')
        np.savetxt(f, np.repeat(index.reshape(-1, 3) + 1, 2, axis=1), 'f %d//%d %d//%d %d//%d')
    print(f'terrain: {len(faces)} triangles, ridge collision: {len(solid)}')


def build_soil_texture():
    """Turn the original soil photo into an even, seamless tile."""
    image = Image.open(os.path.join(WORLDS, 'Map #4.010.jpg')).resize((4096, 2896), Image.LANCZOS)
    a = np.asarray(image, np.float32)
    # Remove the broad dark bands that were painted for the ridge.
    a += a.mean((0, 1)) - gaussian_filter(a, (110, 110, 0), mode='reflect')
    for axis in (0, 1):  # cross-fade the far edge into the near edge
        a = np.moveaxis(a, axis, 0)
        n, k = len(a), len(a) // 8
        w = (0.5 - 0.5 * np.cos(np.linspace(0, np.pi, k))).reshape(-1, 1, 1)
        mean = a.mean((0, 1))
        blend = ((a[:k] - mean) * w + (a[n - k:] - mean) * (1 - w)) / np.sqrt(w**2 + (1 - w)**2)
        a = np.moveaxis(np.concatenate([blend + mean, a[k:n - k]]), 0, axis)
    out = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8)).resize((4096, 2896), Image.LANCZOS)
    out.save(os.path.join(ASSETS, 'soil.jpg'), quality=92)


def solid_parts(data, row_z):
    """Collision shapes of one row: posts and trunks as cylinders, canopy as a box."""
    shapes = []
    r = 0.045 * PLANT_SCALE
    for k, (kind, pole) in enumerate(zip(data['kinds'], data['poles'])):
        x, y, z0, z1 = PLANT_SCALE * pole
        shapes.append(f"""
        <collision name='{kind}_{k}'>
          <pose>{x:.3f} {y:.3f} {(z0 + z1) / 2:.3f} 0 0 0</pose>
          <geometry>
            <cylinder><radius>{r:.4f}</radius><length>{z1 - z0:.3f}</length></cylinder>
          </geometry>
        </collision>""")
    y0, y1, z0, z1 = PLANT_SCALE * data['canopy']
    shapes.append(f"""
        <collision name='canopy'>
          <pose>0 {(y0 + y1) / 2:.3f} {(z0 + z1) / 2:.3f} 0 0 0</pose>
          <geometry><box><size>{CANOPY_WIDTH} {y1 - y0:.3f} {z1 - z0:.3f}</size></box></geometry>
        </collision>""")
    print(f'collision: {len(shapes)} shapes per row, canopy {z0 + row_z:.2f}'
          f'-{z1 + row_z:.2f} m above the alley')
    return ''.join(shapes)


def write_world(shapes, row_z):
    rows = ''
    for i in range(len(ROW_X)):
        x, y, yaw = row_pose(i)
        rows += f"""
    <model name='row_{i + 1}'>
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {row_z:.3f} 0 0 {yaw:.6f}</pose>
      <link name='link'>
        <visual name='visual'>
          <geometry><mesh><uri>vineyard_assets/vine_row.obj</uri>
            <scale>{PLANT_SCALE} {PLANT_SCALE} {PLANT_SCALE}</scale></mesh></geometry>
        </visual>{shapes}
      </link>
    </model>"""
    with open(os.path.join(HERE, 'vineyard.sdf.in')) as f:
        world = f.read().replace('@ROWS@', rows)
    with open(os.path.join(WORLDS, 'vineyard.sdf'), 'w') as f:
        f.write(world)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--rebuild-row', action='store_true',
                    help='rebuild the vine model and soil texture from the original mesh')
    args = ap.parse_args()
    if args.rebuild_row:
        os.makedirs(ASSETS, exist_ok=True)
        points, uvs, groups = load_source(os.path.join(WORLDS, '3d_vineyard.dae'))
        build_row(points, uvs, groups)
        write_row_materials()
        build_soil_texture()
        measure_row(points, groups)
    data = np.load(ROW_DATA)
    ridge, source_height = ridge_sampler(data)
    build_terrain(ridge)
    # Lower the scaled plants so their trunks still start in the crest of the ridge.
    row_z = RIDGE_HEIGHT - PLANT_SCALE * (ALLEY_Z + source_height)
    write_world(solid_parts(data, row_z), row_z)
    print(f'{N_ROWS} rows of {ROW_LENGTH:.1f} m, post tops at '
          f'{PLANT_SCALE * 2.318 + row_z:.2f} m')


if __name__ == '__main__':
    main()
