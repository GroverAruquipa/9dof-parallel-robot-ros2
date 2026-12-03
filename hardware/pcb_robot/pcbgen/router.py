"""Grid maze router (two layers, 8 directions, vias) for the controller section.

It is a plain A* on a raster: every copper object of another net is drawn
into an occupancy grid, inflated by clearance + half track width, and the
net is routed between its pads one connection at a time (nearest unconnected
pad to the routed tree).  The result is written as KiCad tracks and vias and
then checked with KiCad's own DRC.
"""

import heapq
import math

import numpy as np
from PIL import Image, ImageDraw

import pcbnew
from kicadlib import ORIGIN

LAYERS = (pcbnew.F_Cu, pcbnew.B_Cu)


def to_mm(v):
    return (pcbnew.ToMM(v.x) - ORIGIN[0], ORIGIN[1] - pcbnew.ToMM(v.y))


class Grid:
    def __init__(self, x0, y0, x1, y1, pitch):
        self.x0, self.y0, self.p = x0, y0, pitch
        self.nx = int(math.ceil((x1 - x0) / pitch)) + 1
        self.ny = int(math.ceil((y1 - y0) / pitch)) + 1

    def ij(self, x, y):
        return int(round((x - self.x0) / self.p)), int(round((y - self.y0) / self.p))

    def xy(self, i, j):
        return self.x0 + i * self.p, self.y0 + j * self.p

    SS = 4   # supersampling of the raster

    def px(self, x, y):
        # supersampled raster: cell i is sampled at sub-pixel SS*i + SS//2,
        # whose centre is at x0 + i*p (PIL pixel k spans [k, k + 1))
        s = self.SS
        return ((x - self.x0) / self.p * s + s / 2, (y - self.y0) / self.p * s + s / 2)

    def image(self):
        return Image.new('1', (self.nx * self.SS, self.ny * self.SS), 0)

    def sample(self, img):
        a = np.array(img, dtype=bool)
        s = self.SS
        return a[s // 2::s, s // 2::s][:self.ny, :self.nx].T


class Router:
    def __init__(self, board, region, pitch=0.25, clearance=0.2):
        self.B = board
        self.g = Grid(*region, pitch)
        self.clear = clearance
        self.region = region
        self.objects = []   # (net, layer_index or None for both, shapely-like polygon list)

    # ---------------------------------------------------------- obstacles
    def collect(self):
        """Register pads, existing tracks, vias and edge cuts as obstacles."""
        b = self.B.b
        self.objects = []
        for fp in b.GetFootprints():
            for pad in fp.Pads():
                poly = pad.GetEffectivePolygon()
                pts = []
                outline = poly.Outline(0)
                for k in range(outline.PointCount()):
                    pts.append(to_mm(outline.CPoint(k)))
                layers = []
                if pad.IsOnLayer(pcbnew.F_Cu):
                    layers.append(0)
                if pad.IsOnLayer(pcbnew.B_Cu):
                    layers.append(1)
                if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    layers = [0, 1]
                net = pad.GetNetname() or None
                for L in layers:
                    self.objects.append((net, L, ('poly', pts)))
                if pad.HasHole():
                    c = to_mm(pad.GetPosition())
                    d = max(pcbnew.ToMM(pad.GetDrillSize().x), pcbnew.ToMM(pad.GetDrillSize().y))
                    for L in (0, 1):
                        self.objects.append((net if pad.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH else '#hole',
                                             L, ('circle', c, d / 2 + 0.05)))
        for t in b.GetTracks():
            net = t.GetNetname() or None
            if t.Type() == pcbnew.PCB_VIA_T:
                c = to_mm(t.GetPosition())
                for L in (0, 1):
                    self.objects.append((net, L, ('circle', c, pcbnew.ToMM(t.GetWidth()) / 2)))
            else:
                L = 0 if t.GetLayer() == pcbnew.F_Cu else 1
                self.objects.append((net, L, ('seg', to_mm(t.GetStart()), to_mm(t.GetEnd()),
                                               pcbnew.ToMM(t.GetWidth()) / 2)))
        for d in b.GetDrawings():
            if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_SEGMENT:
                for L in (0, 1):
                    self.objects.append(('#edge', L, ('seg', to_mm(d.GetStart()), to_mm(d.GetEnd()), 0.3)))
        for z in b.Zones():
            if z.GetIsRuleArea():
                ol = z.Outline().Outline(0)
                pts = [to_mm(ol.CPoint(k)) for k in range(ol.PointCount())]
                for L in (0, 1):
                    if z.IsOnLayer(LAYERS[L]):
                        self.objects.append(('#keepout', L, ('poly', pts)))

    def raster(self, net, half_w, via_r):
        """Blocked masks for a net: [layer0, layer1] for tracks, and a via mask."""
        g = self.g
        masks = []
        for L in (0, 1):
            img = g.image()
            dr = ImageDraw.Draw(img)
            for onet, ol, shp in self.objects:
                if ol != L or (onet is not None and onet == net):
                    continue
                infl = self.clear + half_w
                self._draw(dr, shp, infl)
            masks.append(g.sample(img))
        vmask = []
        for L in (0, 1):
            img = g.image()
            dr = ImageDraw.Draw(img)
            for onet, ol, shp in self.objects:
                if ol != L or (onet is not None and onet == net):
                    continue
                self._draw(dr, shp, self.clear + via_r)
            vmask.append(g.sample(img))
        # outside region
        return masks, vmask[0] | vmask[1]

    def _draw(self, dr, shp, infl):
        g = self.g
        infl += 0.01      # supersampled raster is conservative by at most one sub-pixel
        if shp[0] == 'poly':
            from shapely.geometry import Polygon
            P = Polygon(shp[1]).buffer(infl, join_style=2, mitre_limit=1.5)
            if P.is_empty:
                return
            for geom in ([P] if P.geom_type == 'Polygon' else P.geoms):
                dr.polygon([g.px(x, y) for x, y in geom.exterior.coords], fill=1)
        elif shp[0] == 'circle':
            (cx, cy), r = shp[1], shp[2] + infl
            x0, y0 = g.px(cx - r, cy - r)
            x1, y1 = g.px(cx + r, cy + r)
            dr.ellipse([x0, y0, x1, y1], fill=1, outline=1)
        elif shp[0] == 'seg':
            (ax, ay), (bx, by), hw = shp[1], shp[2], shp[3] + infl
            from shapely.geometry import LineString
            P = LineString([(ax, ay), (bx, by)]).buffer(hw, cap_style=1)
            dr.polygon([g.px(x, y) for x, y in P.exterior.coords], fill=1)

    # ------------------------------------------------------------- search
    def route_net(self, net, width=0.25, via_d=0.6, via_drill=0.3, layers=(0, 1), via_cost=8.0,
                  layer_cost=(1.0, 3.0), bbox_margin=None):
        """Route all pads of `net`.  Returns number of failed connections."""
        self.collect()
        self.pad_min = {}
        pads = []
        for fp in self.B.b.GetFootprints():
            for pad in fp.Pads():
                if pad.GetNetname() == net:
                    c = to_mm(pad.GetPosition())
                    x0, y0, x1, y1 = self.region
                    if not (x0 + 0.5 <= c[0] <= x1 - 0.5 and y0 + 0.5 <= c[1] <= y1 - 0.5):
                        continue      # outside this routing window (joined by the pours)
                    ls = [L for L in (0, 1) if pad.IsOnLayer(LAYERS[L])]
                    pads.append((c, ls))
                    for L in ls:
                        self.pad_min[(*self.g.ij(*c), L)] = min(pcbnew.ToMM(pad.GetSize().x),
                                                                pcbnew.ToMM(pad.GetSize().y))
        for t in self.B.b.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == net:
                c = to_mm(t.GetPosition())
                x0, y0, x1, y1 = self.region
                if x0 <= c[0] <= x1 and y0 <= c[1] <= y1:
                    pads.append((c, [0, 1]))
        if len(pads) < 2:
            return 0
        masks, vmask = self.raster(net, width / 2, via_d / 2)
        g = self.g
        # own pads: free inside their copper (shrunk by a quarter of the track)
        for L in (0, 1):
            img = g.image()
            dr = ImageDraw.Draw(img)
            for onet, ol, shp in self.objects:
                if ol == L and onet == net and shp[0] == 'poly':
                    from shapely.geometry import Polygon
                    P = Polygon(shp[1]).buffer(-min(width / 4, 0.05))
                    if not P.is_empty and P.geom_type == 'Polygon':
                        dr.polygon([g.px(x, y) for x, y in P.exterior.coords], fill=1)
            own = g.sample(img)
            masks[L][own] = False
        for L in (0, 1):
            if L not in layers:
                masks[L][:] = True
        self.exact = {}
        for c, ls in pads:
            for L in ls:
                self.exact[(*g.ij(*c), L)] = c
        tree = set()
        c0, ls0 = pads[0]
        i, j = g.ij(*c0)
        for L in ls0:
            tree.add((i, j, L))
            self._clear_pad(masks, i, j, L, net)
        todo = pads[1:]
        fails = 0
        while todo:
            # nearest pad to the tree (by Euclid to any tree cell)
            tc = np.array([(a, b_) for a, b_, _ in tree])
            best = min(range(len(todo)), key=lambda k: np.min(np.hypot(*(tc - np.array(g.ij(*todo[k][0]))).T)))
            c, ls = todo.pop(best)
            ti, tj = g.ij(*c)
            goals = {(ti, tj, L) for L in ls}
            for L in ls:
                self._clear_pad(masks, ti, tj, L, net)
            path = self._astar(tree, goals, masks, vmask, via_cost, layer_cost)
            if path is None:
                fails += 1
                print(f'  route failed: {net} pad at {c}')
                continue
            self._emit(path, net, width, via_d, via_drill)
            tree.update(path)
            # tracks of this net do not block it; nothing else to update
        return fails

    def _clear_pad(self, masks, i, j, L, net):
        # pad centres are always enterable for their own net
        masks[L][max(i - 1, 0):i + 2, max(j - 1, 0):j + 2] = False

    def _astar(self, sources, goals, masks, vmask, via_cost, layer_cost):
        g = self.g
        gi = np.array([[a, b] for a, b, _ in goals])
        def h(i, j):
            return float(np.min(np.hypot(gi[:, 0] - i, gi[:, 1] - j)))
        dist = {}
        prev = {}
        heap = []
        for s in sources:
            dist[s] = 0.0
            heapq.heappush(heap, (h(s[0], s[1]), 0.0, s))
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        nx, ny = g.nx, g.ny
        expanded = 0
        while heap:
            f, d, u = heapq.heappop(heap)
            if d > dist.get(u, 1e18):
                continue
            if u in goals:
                path = [u]
                while u in prev:
                    u = prev[u]
                    path.append(u)
                return path[::-1]
            expanded += 1
            if expanded > 3_000_000:
                return None
            i, j, L = u
            for di, dj, c in moves:
                a, b_ = i + di, j + dj
                if a < 0 or b_ < 0 or a >= nx or b_ >= ny or masks[L][a, b_]:
                    continue
                if di and dj and (masks[L][i + di, j] or masks[L][i, j + dj]):
                    continue
                v = (a, b_, L)
                nd = d + c * layer_cost[L]
                if prev.get(u) is not None:
                    pu = prev[u]
                    if (pu[0] - i, pu[1] - j) != (-di, -dj) and pu[2] == L:
                        nd += 0.3      # bend penalty
                if nd < dist.get(v, 1e18):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd + h(a, b_), nd, v))
            # via
            L2 = 1 - L
            if not vmask[i, j] and not masks[L2][i, j]:
                v = (i, j, L2)
                nd = d + via_cost
                if nd < dist.get(v, 1e18):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(heap, (nd + h(i, j), nd, v))
        return None

    def _emit(self, path, net, width, via_d, via_drill):
        g = self.g
        # split into straight runs
        k = 0
        pts = path
        start = pts[0]
        last_dir = None
        seg_start = start
        for k in range(1, len(pts)):
            a, b_ = pts[k - 1], pts[k]
            if a[2] != b_[2]:
                if seg_start[:2] != a[:2]:
                    self.B.track(g.xy(*seg_start[:2]), g.xy(*a[:2]), width, LAYERS[a[2]], net)
                self.B.via(g.xy(*a[:2]), net, via_d, via_drill)
                seg_start = b_
                last_dir = None
                continue
            dvec = (b_[0] - a[0], b_[1] - a[1])
            if last_dir is not None and dvec != last_dir:
                self.B.track(g.xy(*seg_start[:2]), g.xy(*a[:2]), width, LAYERS[a[2]], net)
                seg_start = a
            last_dir = dvec
        end = pts[-1]
        if seg_start[:2] != end[:2]:
            self.B.track(g.xy(*seg_start[:2]), g.xy(*end[:2]), width, LAYERS[end[2]], net)
        for cell in (pts[0], pts[-1]):
            c = self.exact.get(cell)
            if c is not None and math.dist(c, g.xy(*cell[:2])) > 1e-3:
                w = min(width, self.pad_min.get(cell, width))
                self.B.track(c, g.xy(*cell[:2]), w, LAYERS[cell[2]], net)
