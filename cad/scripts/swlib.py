"""Small SolidWorks API helper layer (pywin32, late-bound COM).

Conventions
  * SolidWorks API units are metres / radians.
  * Robot frame (ROS): x forward, y left, z up.  SolidWorks: X forward, Y up, Z = -robot y.
    Top Plane sketch (u, v) = robot (x, y);  Front Plane sketch (u, v) = robot (x, z).
  * All sizes come from cad/params/cad_params.json (generated from config/robot_params.yaml).
  * Every part links cad/params/equations.txt (global variables). Key dimensions are tied to
    those globals with equations, so a YAML change -> gen_params -> rebuild updates the model.
"""
import json
import math
from pathlib import Path

import pythoncom
import win32com.client
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[2]
PARAMS = ROOT / "cad" / "params" / "cad_params.json"
EQUATIONS = ROOT / "cad" / "params" / "equations.txt"
PART_EQUATIONS = ROOT / "cad" / "params" / "parts"      # per-part subsets of equations.txt
PARTS = ROOT / "cad" / "parts"
ASSEMBLIES = ROOT / "cad" / "assemblies"
SHOTS = ROOT / "cad" / "exports" / "screenshots"
TEMPLATES = Path(r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\MBD")
PART_TEMPLATE = TEMPLATES / "part 0251mm to 1000mm.prtdot"
ASM_TEMPLATE = TEMPLATES / "assembly 0251mm to 1000mm.asmdot"

NOTHING = VARIANT(pythoncom.VT_DISPATCH, None)
SW_ALL_CONFIGS = 2           # swInConfigurationOpts_e.swAllConfiguration
SW_END_BLIND = 0             # swEndConditions_e.swEndCondBlind
SW_END_MIDPLANE = 6          # swEndCondMidPlane
SW_END_THROUGH_ALL = 1
SW_MATERIAL_PROPERTY_DENSITY = 7   # swUserPreferenceDoubleValue_e (document density, kg/m^3)
# Enum values above were verified against SolidWorks.Interop.swconst.dll (SW 2026).


def P() -> dict:
    return json.loads(PARAMS.read_text())


def L(name: str) -> float:
    """Length in metres from cad_params.json."""
    return P()["lengths_m"][name]


def get0(obj, name):
    """Late-bound COM returns zero-argument methods as values; handle both."""
    attr = getattr(obj, name)
    if isinstance(attr, win32com.client.CDispatch) or not callable(attr):
        return attr
    return attr()


SW_INPUT_DIM_VAL_ON_CREATE = 10   # swUserPreferenceToggle_e: "Input dimension value" (modal Modify box)
_saved_prefs: dict = {}


def connect():
    """Attach to SolidWorks and suppress the modal Modify-dimension box for scripting.
    The user's setting is restored by restore_prefs() (called automatically at exit)."""
    import atexit
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = True
    if not _saved_prefs:
        _saved_prefs[SW_INPUT_DIM_VAL_ON_CREATE] = sw.GetUserPreferenceToggle(SW_INPUT_DIM_VAL_ON_CREATE)
        sw.SetUserPreferenceToggle(SW_INPUT_DIM_VAL_ON_CREATE, False)
        atexit.register(restore_prefs, sw)
    return sw


def open_doc(sw, path, kind: int = 1):
    """Open a document silently. kind: 1 part, 2 assembly, 3 drawing."""
    err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    warn = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    doc = sw.OpenDoc6(str(path), kind, 1, "", err, warn)
    if doc is None:
        raise RuntimeError(f"cannot open {path} (err {err.value})")
    return doc


def faces(doc):
    """All faces of all solid bodies of an open part."""
    out = []
    for body in doc.GetBodies2(0, True) or []:
        out += list(body.GetFaces() or [])
    return out


def set_pref(sw, kind: str, key: int, value):
    """Set a system preference for this script run and restore the user's value at exit.
    kind: 'toggle' or 'int'."""
    getter = sw.GetUserPreferenceToggle if kind == "toggle" else sw.GetUserPreferenceIntegerValue
    setter = sw.SetUserPreferenceToggle if kind == "toggle" else sw.SetUserPreferenceIntegerValue
    if (kind, key) not in _saved_extra:
        _saved_extra[(kind, key)] = getter(key)
    setter(key, value)


_saved_extra: dict = {}


def restore_prefs(sw):
    for k, v in _saved_prefs.items():
        sw.SetUserPreferenceToggle(k, v)
    for (kind, key), v in _saved_extra.items():
        (sw.SetUserPreferenceToggle if kind == "toggle" else sw.SetUserPreferenceIntegerValue)(key, v)


class Part:
    """A part document being built by a script."""

    def __init__(self, sw, name: str, uses: str | None = None):
        """uses: text in which the part's global-variable names appear (defaults to the source of the
        calling build function); only those globals are linked (see _link_equations)."""
        import inspect
        if uses is None:
            uses = inspect.getsource(inspect.stack()[1].frame.f_code)
        self._uses = uses
        self.sw, self.name = sw, name
        self.path = PARTS / f"{name}.SLDPRT"
        self.doc = sw.NewDocument(str(PART_TEMPLATE), 0, 0, 0)
        if self.doc is None:
            raise RuntimeError(f"cannot create part {name}")
        self.sk = self.doc.SketchManager
        self.fm = self.doc.FeatureManager
        self.eq = get0(self.doc, "GetEquationMgr")
        self.links: list[str] = []
        self.notes: list[str] = []
        self.doc.SketchManager.AddToDB = True      # no snapping/inference while scripting
        self._link_equations()

    # ---------------------------------------------------------------- equations
    def _link_equations(self):
        """Link the part to cad/params/parts/<name>.txt: the subset of equations.txt whose global
        names appear in the build function. SolidWorks' LinkToFile cost grows ~n^1.6 with file length
        (20 lines 5 s, 116 lines 98 s; probe_eq_bisect.py), so linking the full file per part is too slow."""
        import re
        lines = EQUATIONS.read_text().splitlines()
        names = set(re.findall(r'"([A-Za-z0-9_]+)"', self._uses))
        subset = [ln for ln in lines if ln.split('"')[1] in names]
        PART_EQUATIONS.mkdir(parents=True, exist_ok=True)
        path = PART_EQUATIONS / f"{self.name}.txt"
        path.write_text("\n".join(subset) + "\n", encoding="utf-8")
        self.globals_linked = len(subset)
        if not subset:
            return
        self.eq.FilePath = str(path)
        self.eq.LinkToFile = True
        get0(self.eq, "UpdateValuesFromExternalEquationFile")

    def drive(self, dim_name: str, expr: str):
        """Tie a dimension (e.g. 'D1@Sketch1') to an expression of globals (e.g. '"wheelbase"')."""
        eq_text = f'"{dim_name}" = {expr}'
        # Add3 returns -1 when the manager is linked to an external file; Add2 works and does not
        # write back to equations.txt (verified by cad/scripts/test_equation_add.py).
        idx = self.eq.Add2(-1, eq_text, True)
        if idx < 0:
            raise RuntimeError(f"equation rejected: {eq_text}")
        self.links.append(eq_text)

    # ---------------------------------------------------------------- sketches
    def sketch_on(self, plane: str):
        self.doc.ClearSelection2(True)
        ok = self.doc.Extension.SelectByID2(plane, "PLANE", 0, 0, 0, False, 0, NOTHING, 0)
        if not ok:
            raise RuntimeError(f"cannot select plane {plane}")
        self.sk.InsertSketch(True)
        return get0(self.sk, "ActiveSketch")

    def sketch_on_face(self, face):
        self.doc.ClearSelection2(True)
        face.Select4(False, NOTHING)
        self.sk.InsertSketch(True)

    def close_sketch(self) -> str:
        sketch = get0(self.sk, "ActiveSketch")
        name = sketch.Name if sketch is not None else None
        self.sk.InsertSketch(True)
        return name

    def rect(self, cx, cy, w, h):
        segs = self.sk.CreateCenterRectangle(cx, cy, 0, cx + w / 2, cy + h / 2, 0)
        if segs:
            return [s for s in segs]
        # CreateCenterRectangle returns None for some rectangles straddling the sketch x-axis
        # (seen for centre y = -4 mm, height 12 mm); draw the four sides instead.
        x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
        return [self.sk.CreateLine(ax, ay, 0, bx, by, 0) for (ax, ay), (bx, by) in
                (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0)))]

    def circle(self, cx, cy, r):
        return self.sk.CreateCircleByRadius(cx, cy, 0, r)

    def dim(self, seg, at, var_expr: str | None = None):
        """Dimension a sketch segment, placing text at sketch point `at`; optionally drive it."""
        self.doc.ClearSelection2(True)
        seg.Select4(False, NOTHING)
        d = self.doc.AddDimension2(at[0], at[1], 0)
        self.doc.ClearSelection2(True)
        if d is None:
            raise RuntimeError("AddDimension2 failed")
        full = d.GetDimension2(0).FullName          # D1@Sketch1@part.SLDPRT
        short = "@".join(full.split("@")[:2])
        if var_expr:
            self.drive(short, var_expr)
        return short

    def dim_rect(self, segs, w_expr=None, h_expr=None):
        """Dimension width/height of a rectangle made by rect()."""
        lines = [s for s in segs if get0(s, "GetType") == 0]     # swSketchLINE
        def ends(s):
            a, b = get0(s, "GetStartPoint2"), get0(s, "GetEndPoint2")
            return (a.X, a.Y), (b.X, b.Y)
        # sides are axis-aligned; the centre-rectangle diagonals are not
        # 1e-7 m: SolidWorks stores sketch points with ~1e-9 noise for some values (e.g. 0.07 - 0.006)
        horiz = next((s for s in lines if abs(ends(s)[0][1] - ends(s)[1][1]) < 1e-7), None)
        vert = next((s for s in lines if abs(ends(s)[0][0] - ends(s)[1][0]) < 1e-7), None)
        if horiz is None or vert is None:
            raise RuntimeError(f"dim_rect: no axis-aligned sides among {len(segs)} segments: "
                               f"{[ends(s) for s in lines]}")
        (ax, ay), (bx, by) = ends(horiz)
        width = abs(bx - ax)
        self.dim(horiz, ((ax + bx) / 2, ay + 0.02), w_expr)
        (ax, ay), (bx, by) = ends(vert)
        if h_expr and abs(abs(by - ay) - width) < 1e-9:
            # Driving both sides of a SQUARE centre-rectangle fails the Equations folder (error 1,
            # cad/scripts/diag_square.py). Height stays numeric (set by the script from the YAML).
            self.notes.append(f"square sketch: height not equation-driven ({h_expr})")
            h_expr = None
        self.dim(vert, (ax + 0.02, (ay + by) / 2), h_expr)

    def dim_circle(self, seg, center, radius, expr=None):
        """Diameter dimension of a circle created by circle(); center/radius in sketch coords."""
        return self.dim(seg, (center[0] + radius * 1.3, center[1] + radius * 1.3), expr)

    # ---------------------------------------------------------------- features
    def extrude(self, depth, depth_expr=None, both=False, reverse=False, merge=True, end=SW_END_BLIND):
        cond = SW_END_MIDPLANE if both else end
        f = self.fm.FeatureExtrusion3(True, False, reverse, cond, 0, depth, 0.0, False, False, False, False,
                                      0.0, 0.0, False, False, False, False, merge, True, True, 0, 0, False)
        if f is None:
            raise RuntimeError("extrusion failed")
        if depth_expr:
            self.drive(f"D1@{f.Name}", depth_expr)
        return f

    def cut(self, depth=0.0, depth_expr=None, through_all=False, both=False, reverse=False, two_sided=False):
        """Cut the active sketch. two_sided: through-all in both directions from the sketch plane."""
        if two_sided:
            f = self.fm.FeatureCut4(False, False, False, SW_END_THROUGH_ALL, SW_END_THROUGH_ALL, 0.01, 0.01,
                                    False, False, False, False, 0.0, 0.0, False, False, False, False, False,
                                    True, True, True, True, False, 0, 0, False, False)
            if f is None:
                raise RuntimeError("two-sided cut failed")
            return f
        cond = SW_END_THROUGH_ALL if through_all else (SW_END_MIDPLANE if both else SW_END_BLIND)
        f = self.fm.FeatureCut4(True, False, reverse, cond, 0, depth, 0.0, False, False, False, False,
                                0.0, 0.0, False, False, False, False, False, True, True, True, True,
                                False, 0, 0, False, False)
        if f is None:
            raise RuntimeError("cut failed")
        if depth_expr and not through_all:
            self.drive(f"D1@{f.Name}", depth_expr)
        return f

    def revolve(self, angle=2 * math.pi, merge=True, cut=False):
        """Revolve the active sketch about its (single) centerline; cut=True removes material."""
        f = self.fm.FeatureRevolve2(True, True, False, cut, False, False, 0, 0, angle, 0.0,
                                    False, False, 0.0, 0.0, 0, 0.0, 0.0, merge, True, True)
        if f is None:
            raise RuntimeError("revolve cut failed" if cut else "revolve failed")
        return f

    def polygon(self, pts):
        """Closed polyline through sketch points [(u, v), ...] (sketch must be active)."""
        return [self.sk.CreateLine(a[0], a[1], 0, b[0], b[1], 0) for a, b in zip(pts, pts[1:] + pts[:1])]

    def centerline(self, a, b):
        return self.sk.CreateCenterLine(a[0], a[1], 0, b[0], b[1], 0)

    def shell_open_top(self, thickness, top_point):
        """Shell the body, removing the face picked at top_point (model coordinates)."""
        self.shell_face(thickness, top_point)

    def shell_face(self, thickness, face_point):
        """Shell the body that owns the face at face_point (SW model coords), removing that face."""
        self.doc.ClearSelection2(True)
        if not self.doc.Extension.SelectByID2("", "FACE", *face_point, False, 1, NOTHING, 0):
            if not self._select_planar_face_at(face_point):
                raise RuntimeError(f"cannot pick face at {face_point} for shell")
        self.doc.InsertFeatureShell(thickness, False)
        self.doc.ClearSelection2(True)

    def _select_planar_face_at(self, pt, tol=1e-6) -> bool:
        """Select the planar, axis-aligned face containing pt (SW coords) by searching body faces."""
        for f in faces(self.doc):
            b = list(get0(f, "GetBox"))
            for ax in range(3):
                if abs(b[ax] - b[ax + 3]) < 1e-7 and abs(b[ax] - pt[ax]) < tol and all(
                        min(b[i], b[i + 3]) - tol <= pt[i] <= max(b[i], b[i + 3]) + tol for i in range(3) if i != ax):
                    return bool(f.Select4(False, NOTHING))
        return False

    def fillet_rect_corners(self, segs, radius):
        """Sketch-fillet all four corners of a rectangle made by rect() (sketch must be active)."""
        corners = {}
        for s in segs:
            if get0(s, "GetType") == 0 and not get0(s, "ConstructionGeometry"):
                for pt in (get0(s, "GetStartPoint2"), get0(s, "GetEndPoint2")):
                    corners[(round(pt.X, 6), round(pt.Y, 6))] = pt
        self.doc.ClearSelection2(True)
        for i, pt in enumerate(corners.values()):
            pt.Select4(i > 0, NOTHING)
        if self.sk.CreateFillet(radius, 1) is None:
            self.notes.append("sketch fillet failed")
        self.doc.ClearSelection2(True)

    def density(self, rho: float):
        """Material by density only (kg/m^3) for non-library materials (rubber, ABS-like envelopes)."""
        self.doc.SetUserPreferenceDoubleValue(SW_MATERIAL_PROPERTY_DENSITY, rho)

    def ref_plane_offset(self, base: str, offset: float, name: str):
        self.doc.ClearSelection2(True)
        self.doc.Extension.SelectByID2(base, "PLANE", 0, 0, 0, False, 0, NOTHING, 0)
        f = self.fm.InsertRefPlane(8, offset, 0, 0, 0, 0)     # swRefPlaneReferenceConstraint_Distance
        if f is None:
            raise RuntimeError(f"ref plane {name} failed")
        f.Name = name
        self.doc.ClearSelection2(True)
        return name

    def plane(self, base: str, offset: float, name: str) -> str:
        """Reference plane parallel to `base` at signed `offset` along its normal."""
        if abs(offset) < 1e-12:
            return base
        self.doc.ClearSelection2(True)
        self.doc.Extension.SelectByID2(base, "PLANE", 0, 0, 0, False, 0, NOTHING, 0)
        flags = 8 | (256 if offset < 0 else 0)   # distance | flip
        f = self.fm.InsertRefPlane(flags, abs(offset), 0, 0, 0, 0)
        if f is None:
            raise RuntimeError(f"ref plane {name} failed")
        f.Name = name
        self.doc.ClearSelection2(True)
        return name

    def dim_to_origin(self, point, horizontal: bool, at, expr=None):
        """Horizontal/vertical dimension from a sketch point to the sketch origin, optionally driven."""
        self.doc.ClearSelection2(True)
        point.Select4(False, NOTHING)
        self.doc.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, True, 0, NOTHING, 0)
        d = (self.doc.AddHorizontalDimension2 if horizontal else self.doc.AddVerticalDimension2)(at[0], at[1], 0)
        self.doc.ClearSelection2(True)
        if d is None:
            return None
        short = "@".join(d.GetDimension2(0).FullName.split("@")[:2])
        if expr:
            self.drive(short, expr)
        return short

    def disc(self, plane: str, cx, cy, r_out, depth, r_in=None, d_out_expr=None, d_in_expr=None,
             depth_expr=None, merge=True, reverse=False, both=False):
        """Cylinder or ring along the plane normal (Front Plane -> along SolidWorks Z)."""
        self.sketch_on(plane)
        c = self.circle(cx, cy, r_out)
        self.dim_circle(c, (cx, cy), r_out, d_out_expr)
        if r_in:
            ci = self.circle(cx, cy, r_in)
            self.dim_circle(ci, (cx, cy), r_in, d_in_expr)
        self.close_sketch()
        return self.extrude(depth, depth_expr, merge=merge, reverse=reverse, both=both)

    def z_slab(self, z0, z1, tag):
        """Front-Plane offset plane at z0 for a feature spanning z0..z1 along SolidWorks +Z."""
        return self.plane("Front Plane", z0, f"Z_{tag}"), z1 - z0

    def block(self, plane: str, cx, cy, w, h, depth, w_expr=None, h_expr=None, depth_expr=None,
              merge=True, both=False, reverse=False):
        self.sketch_on(plane)
        segs = self.rect(cx, cy, w, h)
        if not segs:
            raise RuntimeError(f"CreateCenterRectangle returned nothing for centre ({cx:.4f}, {cy:.4f}) "
                               f"size {w:.4f} x {h:.4f} on {plane}")
        self.dim_rect(segs, w_expr, h_expr)
        self.close_sketch()
        return self.extrude(depth, depth_expr, merge=merge, both=both, reverse=reverse)

    # ---------------------------------------------------------------- finish
    def material(self, name="6061-T6 (SS)"):
        self.doc.SetMaterialPropertyName2("", "SOLIDWORKS Materials", name)

    def envelope_mass(self, kg: float) -> float:
        """Envelope parts carry their budget mass: no library material; the part's own density
        (document setting swMaterialPropertyDensity, stored in the part) = kg / CAD volume."""
        self.rebuild()
        vol = get0(self.doc.Extension, "CreateMassProperty").Volume
        self.doc.SetUserPreferenceDoubleValue(SW_MATERIAL_PROPERTY_DENSITY, kg / vol)
        self.rebuild()
        return get0(self.doc.Extension, "CreateMassProperty").Mass

    def rebuild(self):
        self.doc.ForceRebuild3(False)

    def massprops(self) -> dict:
        mp = get0(self.doc.Extension, "CreateMassProperty")
        box = self.doc.GetPartBox(True)
        return {"mass_kg": mp.Mass, "cog_sw_m": list(mp.CenterOfMass),
                "bbox_sw_m": list(box) if box else None}

    def save(self, close=True, extra=("STEP",)):
        PARTS.mkdir(parents=True, exist_ok=True)
        self.rebuild()
        err = self.doc.SaveAs3(str(self.path), 0, 1)
        if err != 0:
            raise RuntimeError(f"save failed ({err}) {self.path}")
        for ext in extra:
            out = ROOT / "cad" / "exports" / ext.lower() / f"{self.name}.{ext}"
            out.parent.mkdir(parents=True, exist_ok=True)
            self.doc.SaveAs3(str(out), 0, 1)
            self.doc.SaveAs3(str(self.path), 0, 1)       # keep the SLDPRT as the active file
        mp = self.massprops()
        if close:
            self.sw.CloseDoc(get0(self.doc, "GetTitle"))
        return mp


class Assembly:
    """An assembly built from saved parts/subassemblies placed by transform and fixed."""

    def __init__(self, sw, name: str, folder: Path = ASSEMBLIES):
        self.sw, self.name = sw, name
        self.path = folder / f"{name}.SLDASM"
        self.doc = sw.NewDocument(str(ASM_TEMPLATE), 0, 0, 0)
        if self.doc is None:
            raise RuntimeError(f"cannot create assembly {name}")
        self.title = get0(self.doc, "GetTitle")
        self.mu = get0(sw, "GetMathUtility")
        self.mu._FlagAsMethod("CreateTransform")     # late binding would otherwise invoke it as a property
        self.doc._FlagAsMethod("AddComponent5", "FixComponent", "ForceRebuild3")
        self.components = []

    def add(self, path: Path, xyz=(0, 0, 0), rot_y_deg: float = 0.0, fix=True):
        """Insert a saved component, placed at SolidWorks xyz with a rotation about +Y."""
        kind = 2 if str(path).upper().endswith(".SLDASM") else 1
        comp_doc = open_doc(self.sw, path, kind)
        err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        self.sw.ActivateDoc3(self.title, False, 0, err)
        comp = self.doc.AddComponent5(str(path), 0, "", False, "", 0.0, 0.0, 0.0)
        if comp is None:
            raise RuntimeError(f"AddComponent5 failed for {path}")
        a = math.radians(rot_y_deg)
        c, s = math.cos(a), math.sin(a)
        # SolidWorks transform array: 3x3 rotation, translation, scale, 3 unused
        data = [c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c, xyz[0], xyz[1], xyz[2], 1.0, 0.0, 0.0, 0.0]
        comp.Transform2 = self.mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data))
        if fix:
            self.doc.ClearSelection2(True)
            comp.Select4(False, NOTHING, False)
            self.doc.FixComponent()
            self.doc.ClearSelection2(True)
        self.components.append(comp)
        if comp_doc is not None and get0(comp_doc, "GetTitle") != self.title:
            pass   # keep component docs loaded until the assembly is saved
        return comp

    def rebuild(self):
        self.doc.ForceRebuild3(False)

    def add_csys(self, name: str, robot_xyz):
        """Named coordinate system aligned with the robot (ROS) axes at robot_xyz (metres):
        x = SW +X, y = SW -Z, z = SW +Y. Built from a 3D sketch point and two axis lines."""
        x, y, z = robot_xyz
        o = (x, z, -y)                                   # robot -> SolidWorks
        sk, fm = self.doc.SketchManager, self.doc.FeatureManager
        sk.AddToDB = True
        self.doc.ClearSelection2(True)
        sk.Insert3DSketch(True)
        pt = sk.CreatePoint(*o)
        lx = sk.CreateLine(*o, o[0] + 0.05, o[1], o[2])
        ly = sk.CreateLine(*o, o[0], o[1], o[2] - 0.05)
        sk.Insert3DSketch(True)
        self.doc.ClearSelection2(True)
        data = get0(get0(self.doc, "SelectionManager"), "CreateSelectData")
        for ent, mark, append in ((pt, 1, False), (lx, 2, True), (ly, 4, True)):
            data.Mark = mark
            ent.Select4(append, data)
        cs = fm.InsertCoordinateSystem(False, False, False)
        if cs is None:
            raise RuntimeError(f"coordinate system {name} failed")
        cs.Name = name
        self.doc.ClearSelection2(True)
        return name

    def csys_positions(self, names) -> dict:
        """Robot-frame origin (m) of named coordinate systems, read back from SolidWorks."""
        out = {}
        for n in names:
            t = self.doc.Extension.GetCoordinateSystemTransformByName(n)
            if t is None:
                out[n] = None
                continue
            a = list(t.ArrayData)
            out[n] = {"xyz": [a[9], -a[11], a[10]],
                      "axes_ok": abs(a[0] - 1) < 1e-9 and abs(a[5] + 1) < 1e-9 and abs(a[7] - 1) < 1e-9}
        return out

    def massprops(self) -> dict:
        mp = get0(self.doc.Extension, "CreateMassProperty")
        return {"mass_kg": mp.Mass, "cog_sw_m": list(mp.CenterOfMass)}

    def interference(self) -> list[dict]:
        """Static interference check between all components (treat coincident as interference = False)."""
        mgr = get0(self.doc, "InterferenceDetectionManager")
        mgr.TreatCoincidenceAsInterference = False
        mgr.TreatSubAssembliesAsComponents = False
        mgr.IncludeMultibodyPartInterferences = False
        mgr.MakeInterferingPartsTransparent = False
        mgr.CreateFastenersFolder = False
        mgr.IgnoreHiddenBodies = True
        res = get0(mgr, "GetInterferences") or []
        out = []
        for itf in res:
            comps = [get0(c, "Name2") for c in (get0(itf, "Components") or [])]
            out.append({"components": comps, "volume_mm3": round(get0(itf, "Volume") * 1e9, 1)})
        get0(mgr, "Done")
        return out

    def save(self, close=False):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.rebuild()
        err = self.doc.SaveAs3(str(self.path), 0, 1)
        if err != 0:
            raise RuntimeError(f"save failed ({err}) {self.path}")
        mp = self.massprops()
        if close:
            self.sw.CloseDoc(get0(self.doc, "GetTitle"))
        return mp


def close_all_parts(sw):
    """Close every open document that lives inside this repo (keeps the user's own files)."""
    doc = get0(sw, "GetFirstDocument")
    titles = []
    while doc is not None:
        path = get0(doc, "GetPathName") or ""
        if str(ROOT).lower() in path.lower():
            titles.append(get0(doc, "GetTitle"))
        doc = get0(doc, "GetNext")
    for t in titles:
        sw.CloseDoc(t)


def screenshot(doc, name: str, views=("*Isometric", "*Top", "*Front", "*Right")) -> list[str]:
    """Save view images of an open document to cad/exports/screenshots/<name>_<view>.png."""
    SHOTS.mkdir(parents=True, exist_ok=True)
    out = []
    for toggle in (5, 6):          # swDisplayPlanes, swDisplayOrigins (document-level view settings)
        doc.SetUserPreferenceToggle(toggle, False)
    for v in views:
        doc.ShowNamedView2(v, -1)
        get0(doc, "ViewZoomtofit2")
        get0(doc, "GraphicsRedraw2")
        tag = v.strip("*").lower()
        path = SHOTS / f"{name}_{tag}.png"
        if doc.SaveAs3(str(path), 0, 1) != 0 or not path.exists():
            path = path.with_suffix(".jpg")
            doc.SaveAs3(str(path), 0, 1)
        out.append(str(path))
    return out
