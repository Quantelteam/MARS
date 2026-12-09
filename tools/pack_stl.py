"""Pack Papaya Pathfinder Mini STL parts (Apache-2.0, github.com/tronxi/papaya-pathfinder) into a compact JS asset.
Positions: CAD millimetres ×100 as int16; triangles: uint16 indices. Usage: python pack_stl.py <3d-models dir> <out.js>"""
import struct, sys, base64, json, numpy as np
src, out = sys.argv[1], sys.argv[2]
def load(f):
    d = open(f, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]), count=n)
    return a['v'].reshape(-1, 3).astype(np.float64)
parts = {}
for name in ['body', 'arm_left', 'pivot_left', 'differential_bar', 'differencial_link', 'rim', 'tire']:
    v = load(f'{src}/{name}.stl')
    q = np.round(v * 100).astype(np.int32)
    uq, inv = np.unique(q, axis=0, return_inverse=True)
    assert len(uq) < 65536 and np.abs(uq).max() < 32767
    idx = inv.reshape(-1).astype(np.uint16)
    tri = idx.reshape(-1, 3); tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
    parts[name] = {'v': base64.b64encode(uq.astype('<i2').tobytes()).decode(), 'i': base64.b64encode(tri.astype('<u2').tobytes()).decode()}
    print(name, len(uq), 'verts', len(tri), 'tris')
open(out, 'w').write('// Papaya Pathfinder Mini 3D parts — © tronxi, Apache-2.0 (github.com/tronxi/papaya-pathfinder)\nconst ROVER_MESH = ' + json.dumps(parts) + ';\n')
