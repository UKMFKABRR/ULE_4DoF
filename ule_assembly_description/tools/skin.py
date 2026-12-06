"""Minimal COLLADA skinned-mesh poser (numpy) for Gazebo's actor human (sitting.dae)."""
import xml.etree.ElementTree as ET

import numpy as np

T = lambda e: e.tag.split('}')[1]  # noqa: E731


def floats(e):
    return np.array(e.text.split(), float)


def rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    R = np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                  [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                  [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]])
    M = np.eye(4)
    M[:3, :3] = R
    return M


def node_matrix(n, ns):
    M = np.eye(4)
    for c in n:
        t = T(c)
        if t == 'matrix':
            M = M @ floats(c).reshape(4, 4)
        elif t == 'translate':
            Tm = np.eye(4)
            Tm[:3, 3] = floats(c)
            M = M @ Tm
        elif t == 'rotate':
            v = floats(c)
            M = M @ rot(v[:3], v[3])
        elif t == 'scale':
            M = M @ np.diag(list(floats(c)) + [1])
    return M


class Skinned:
    def __init__(self, path):
        r = ET.parse(path).getroot()
        self.ns = ns = {'c': r.tag.split('}')[0][1:]}
        mesh = r.find('.//c:geometry/c:mesh', ns)
        srcs = {s.get('id'): floats(s.find('c:float_array', ns)) for s in mesh.findall('c:source', ns)}
        vert = mesh.find('c:vertices', ns)
        pos_id = vert.find('c:input[@semantic="POSITION"]', ns).get('source')[1:]
        self.V = srcs[pos_id].reshape(-1, 3)
        tris = []
        for pl in mesh.findall('c:polylist', ns):
            inputs = pl.findall('c:input', ns)
            stride = max(int(i.get('offset')) for i in inputs) + 1
            voff = int(next(i for i in inputs if i.get('semantic') == 'VERTEX').get('offset'))
            vc = floats(pl.find('c:vcount', ns)).astype(int)
            p = floats(pl.find('c:p', ns)).astype(int).reshape(-1, stride)[:, voff]
            k = 0
            for n in vc:
                for j in range(1, n - 1):
                    tris.append((p[k], p[k + j], p[k + j + 1]))
                k += n
        self.F = np.array(tris)

        skin = r.find('.//c:skin', ns)
        self.bsm = floats(skin.find('c:bind_shape_matrix', ns)).reshape(4, 4)
        ssrc = {s.get('id'): s for s in skin.findall('c:source', ns)}
        jin = skin.find('c:joints', ns)
        jsrc = ssrc[jin.find('c:input[@semantic="JOINT"]', ns).get('source')[1:]]
        self.joints = jsrc.find('c:Name_array', ns).text.split()
        ibm_src = ssrc[jin.find('c:input[@semantic="INV_BIND_MATRIX"]', ns).get('source')[1:]]
        self.ibm = floats(ibm_src.find('c:float_array', ns)).reshape(-1, 4, 4)
        vw = skin.find('c:vertex_weights', ns)
        wsrc = ssrc[vw.find('c:input[@semantic="WEIGHT"]', ns).get('source')[1:]]
        wts = floats(wsrc.find('c:float_array', ns))
        vc = floats(vw.find('c:vcount', ns)).astype(int)
        v = floats(vw.find('c:v', ns)).astype(int).reshape(-1, 2)
        self.W = np.zeros((len(self.V), len(self.joints)))
        k = 0
        for i, n in enumerate(vc):
            for j, wi in v[k:k + n]:
                self.W[i, j] += wts[wi]
            k += n
        self.W /= self.W.sum(1, keepdims=True)

        # skeleton hierarchy + rest local matrices
        self.parent, self.local, self.order = {}, {}, []
        vs = r.find('.//c:visual_scene', ns)

        def walk(n, par):
            name = n.get('sid') or n.get('name') or n.get('id')
            if n.get('type') == 'JOINT':
                self.parent[name] = par
                self.local[name] = node_matrix(n, ns)
                self.order.append(name)
                par = name
            for c in n.findall('c:node', ns):
                walk(c, par)
        for n in vs.findall('c:node', ns):
            walk(n, None)
        # animation keyframes (matrix per joint)
        self.anim = {}
        for a in r.findall('.//c:animation', ns):
            ch = a.find('c:channel', ns)
            if ch is None:
                continue
            jt = ch.get('target').split('/')[0]
            samp = a.find('c:sampler', ns)
            out_id = samp.find('c:input[@semantic="OUTPUT"]', ns).get('source')[1:]
            out = a.find(f'c:source[@id="{out_id}"]', ns)
            name = next((k for k in self.local if k == jt or jt.endswith(k)), None)
            node = vs.find(f'.//c:node[@id="{jt}"]', ns)
            if node is not None:
                name = node.get('sid') or node.get('name')
            self.anim[name] = floats(out.find('c:float_array', ns)).reshape(-1, 4, 4)

    def frame_locals(self, k):
        loc = dict(self.local)
        for j, mats in self.anim.items():
            if j in loc:
                loc[j] = mats[min(k, len(mats) - 1)]
        return loc

    def world(self, loc):
        Wm = {}
        for j in self.order:
            p = self.parent[j]
            Wm[j] = (Wm[p] if p else np.eye(4)) @ loc[j]
        return Wm

    def skin(self, Wm):
        Vh = np.c_[self.V, np.ones(len(self.V))] @ self.bsm.T
        out = np.zeros((len(self.V), 3))
        for ji, j in enumerate(self.joints):
            w = self.W[:, ji]
            if not w.any():
                continue
            M = Wm[j] @ self.ibm[ji]
            out += w[:, None] * (Vh @ M.T)[:, :3]
        return out


def write_stl(path, V, F):
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    data = np.zeros(len(F), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    data['n'] = n
    data['v'] = tri.reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(b'patient mesh'.ljust(80, b' '))
        f.write(np.uint32(len(F)).tobytes())
        f.write(data.tobytes())
