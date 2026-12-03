"""Small helper layer over the KiCad 7 pcbnew API.

Coordinates are given in millimetres with y pointing up (mathematical
convention); they are converted to KiCad's y-down frame around ORIGIN.
"""

import math
import os
import subprocess

import pcbnew

FP_DIR = '/usr/share/kicad/footprints'
ORIGIN = (150.0, 150.0)


def V(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(float(ORIGIN[0] + x)), pcbnew.FromMM(float(ORIGIN[1] - y)))


class Board:
    def __init__(self, title, thickness=1.6, copper_layers=2):
        self.b = pcbnew.CreateEmptyBoard()
        self.b.SetCopperLayerCount(copper_layers)
        ds = self.b.GetDesignSettings()
        ds.SetBoardThickness(pcbnew.FromMM(thickness))
        ds.m_TrackMinWidth = pcbnew.FromMM(0.15)
        ds.m_MinClearance = pcbnew.FromMM(0.15)
        ds.m_ViasMinSize = pcbnew.FromMM(0.5)
        ds.m_MinThroughDrill = pcbnew.FromMM(0.3)
        ds.m_HoleClearance = pcbnew.FromMM(0.25)
        ds.m_CopperEdgeClearance = pcbnew.FromMM(0.3)
        nc = ds.m_NetSettings.m_DefaultNetClass
        nc.SetClearance(pcbnew.FromMM(0.15))
        nc.SetTrackWidth(pcbnew.FromMM(0.25))
        nc.SetViaDiameter(pcbnew.FromMM(0.6))
        nc.SetViaDrill(pcbnew.FromMM(0.3))
        tb = self.b.GetTitleBlock()
        tb.SetTitle(title)
        tb.SetCompany('9-DoF PCB parallel robot')
        self.nets = {}
        self.title = title

    # ----------------------------------------------------------- outline
    def seg(self, p, q, layer=pcbnew.Edge_Cuts, width=0.1):
        s = pcbnew.PCB_SHAPE(self.b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(V(*p))
        s.SetEnd(V(*q))
        s.SetLayer(layer)
        s.SetWidth(pcbnew.FromMM(width))
        self.b.Add(s)
        return s

    def polyline(self, pts, layer=pcbnew.Edge_Cuts, width=0.1, closed=True):
        n = len(pts)
        for k in range(n if closed else n - 1):
            self.seg(pts[k], pts[(k + 1) % n], layer, width)

    def circle(self, c, r, layer=pcbnew.Edge_Cuts, width=0.1, filled=False):
        s = pcbnew.PCB_SHAPE(self.b)
        s.SetShape(pcbnew.SHAPE_T_CIRCLE)
        s.SetCenter(V(*c))
        s.SetEnd(V(c[0] + r, c[1]))
        s.SetLayer(layer)
        s.SetWidth(pcbnew.FromMM(width))
        if filled:
            s.SetFilled(True)
        self.b.Add(s)

    def outline_from_shapely(self, poly, layer=pcbnew.Edge_Cuts):
        """Outer ring and holes of a shapely polygon as Edge.Cuts segments."""
        rings = [poly.exterior] + list(poly.interiors)
        for ring in rings:
            pts = list(ring.coords)[:-1]
            self.polyline(pts, layer)

    # -------------------------------------------------------------- text
    def text(self, s, pos, size=1.5, layer=pcbnew.F_SilkS, angle=0.0, thick=0.2, mirror=False):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(s)
        t.SetPosition(V(*pos))
        t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size)))
        t.SetTextThickness(pcbnew.FromMM(thick))
        t.SetTextAngle(pcbnew.EDA_ANGLE(angle, pcbnew.DEGREES_T))
        if mirror:
            t.SetMirrored(True)
        self.b.Add(t)
        return t

    # -------------------------------------------------------------- nets
    def net(self, name):
        if name not in self.nets:
            ni = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(ni)
            self.nets[name] = ni
        return self.nets[name]

    # -------------------------------------------------------- footprints
    def fp(self, lib, name, ref, pos, angle=0.0, value=None, back=False):
        f = pcbnew.FootprintLoad(os.path.join(FP_DIR, lib + '.pretty'), name)
        if f is None:
            raise FileNotFoundError(f'{lib}:{name}')
        f.SetReference(ref)
        f.SetValue(value or name)
        self.b.Add(f)
        if back:
            f.Flip(f.GetPosition(), False)
        f.SetPosition(V(*pos))
        f.SetOrientationDegrees(angle)
        return f

    def hole(self, pos, d, ref='H', plated=False):
        """Mounting hole (NPTH unless plated)."""
        name = 'MountingHole_%.1fmm' % d
        lib = 'MountingHole'
        path = os.path.join(FP_DIR, lib + '.pretty', name + ('_Pad' if plated else '') + '.kicad_mod')
        if os.path.exists(path):
            f = self.fp(lib, name + ('_Pad' if plated else ''), ref, pos)
        else:
            f = self.custom_hole(pos, d, ref)
        f.Reference().SetVisible(False)
        f.Value().SetVisible(False)
        return f

    def custom_hole(self, pos, d, ref):
        f = pcbnew.FOOTPRINT(self.b)
        f.SetReference(ref)
        p = pcbnew.PAD(f)
        p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(d), pcbnew.FromMM(d)))
        p.SetDrillSize(pcbnew.VECTOR2I(pcbnew.FromMM(d), pcbnew.FromMM(d)))
        p.SetLayerSet(pcbnew.LSET.AllCuMask())
        f.Add(p)
        self.b.Add(f)
        f.SetPosition(V(*pos))
        return f

    def solder_pad(self, pos, w, h, angle=0.0, net=None, back=False, ref='SP'):
        """Bare SMD copper pad (for structural solder joints)."""
        f = pcbnew.FOOTPRINT(self.b)
        f.SetReference(ref)
        f.Reference().SetVisible(False)
        f.Value().SetVisible(False)
        p = pcbnew.PAD(f)
        p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetShape(pcbnew.PAD_SHAPE_RECT)
        p.SetSize(pcbnew.VECTOR2I(pcbnew.FromMM(w), pcbnew.FromMM(h)))
        ls = pcbnew.LSET()
        if back:
            ls.AddLayer(pcbnew.B_Cu)
            ls.AddLayer(pcbnew.B_Mask)
        else:
            ls.AddLayer(pcbnew.F_Cu)
            ls.AddLayer(pcbnew.F_Mask)
        p.SetLayerSet(ls)
        p.SetNumber('1')
        f.Add(p)
        f.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        self.b.Add(f)
        f.SetPosition(V(*pos))
        f.SetOrientationDegrees(angle)
        if net is not None:
            p.SetNet(self.net(net))
        return f

    # ------------------------------------------------------------ copper
    def track(self, p, q, w, layer=pcbnew.F_Cu, net=None):
        t = pcbnew.PCB_TRACK(self.b)
        t.SetStart(V(*p))
        t.SetEnd(V(*q))
        t.SetWidth(pcbnew.FromMM(w))
        t.SetLayer(layer)
        if net:
            t.SetNet(self.net(net))
        self.b.Add(t)
        return t

    def via(self, p, net, d=0.6, drill=0.3):
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(V(*p))
        v.SetWidth(pcbnew.FromMM(d))
        v.SetDrill(pcbnew.FromMM(drill))
        v.SetNet(self.net(net))
        self.b.Add(v)
        return v

    def zone(self, pts, layer, net, clearance=0.3, min_w=0.25, priority=0, thermal_gap=0.4,
             spoke=0.5, solid=False):
        z = pcbnew.ZONE(self.b)
        z.SetLayer(layer)
        if net:
            z.SetNet(self.net(net))
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            v = V(x, y)
            ol.Append(v.x, v.y)
        z.SetLocalClearance(pcbnew.FromMM(clearance))
        z.SetMinThickness(pcbnew.FromMM(min_w))
        z.SetAssignedPriority(priority)
        z.SetThermalReliefGap(pcbnew.FromMM(thermal_gap))
        z.SetThermalReliefSpokeWidth(pcbnew.FromMM(spoke))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if solid else pcbnew.ZONE_CONNECTION_THERMAL)
        self.b.Add(z)
        return z

    def keepout(self, pts, layers=(pcbnew.F_Cu, pcbnew.B_Cu)):
        z = pcbnew.ZONE(self.b)
        z.SetIsRuleArea(True)
        z.SetDoNotAllowCopperPour(True)
        z.SetDoNotAllowTracks(True)
        z.SetDoNotAllowVias(True)
        z.SetDoNotAllowFootprints(False)
        z.SetDoNotAllowPads(False)
        ls = pcbnew.LSET()
        for l in layers:
            ls.AddLayer(l)
        z.SetLayerSet(ls)
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            v = V(x, y)
            ol.Append(v.x, v.y)
        self.b.Add(z)

    # ------------------------------------------------------------ output
    def fill_zones(self):
        pcbnew.ZONE_FILLER(self.b).Fill(self.b.Zones())

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        pcbnew.SaveBoard(path, self.b)

    def drc(self, path):
        pcbnew.WriteDRCReport(self.b, path, pcbnew.EDA_UNITS_MILLIMETRES, True)
        txt = open(path).read()
        return txt


def export_fab(pcb_path, out_dir, pos=False):
    """Gerbers + Excellon drill (+ placement) in the JLCPCB layer set, zipped."""
    gdir = os.path.join(out_dir, 'gerber')
    os.makedirs(gdir, exist_ok=True)
    for f in os.listdir(gdir):
        os.remove(os.path.join(gdir, f))
    layers = 'F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts'
    subprocess.run(['kicad-cli', 'pcb', 'export', 'gerbers', '--layers', layers,
                    '--subtract-soldermask', '--no-x2', '-o', gdir + '/', pcb_path],
                   check=True, capture_output=True)
    subprocess.run(['kicad-cli', 'pcb', 'export', 'drill', '--format', 'excellon',
                    '--excellon-separate-th', '--generate-map', '--map-format', 'gerberx2',
                    '-o', gdir + '/', pcb_path], check=True, capture_output=True)
    name = os.path.splitext(os.path.basename(pcb_path))[0]
    zip_path = os.path.join(out_dir, name + '_gerber.zip')
    if os.path.exists(zip_path):
        os.remove(zip_path)
    subprocess.run(['zip', '-j', '-q', zip_path] + [os.path.join(gdir, f) for f in sorted(os.listdir(gdir))],
                   check=True)
    if pos:
        subprocess.run(['kicad-cli', 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm',
                        '--side', 'both', '--smd-only', '-o', os.path.join(out_dir, name + '_pos_raw.csv'),
                        pcb_path], check=True, capture_output=True)
    return zip_path
