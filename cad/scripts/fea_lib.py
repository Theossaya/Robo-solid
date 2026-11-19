"""SolidWorks Simulation helpers for the Stage 8 static studies (pywin32, late-bound COM; D-108).

Studies run on multibody FEA models in cad/fea/ built from the master parts (fea_models.py); the master CAD in
cad/parts/ is never modified. Units: SI (m, N, N*m, Pa, m/s^2) in and out; SolidWorks axes as in swlib
(X forward, Y up, Z = -robot y). Enum values below were read from cosworks.tlb (SW 2026).

Known API quirks (found with fea_smoke.py, 2026-11-03)
- Entity lists must be a VARIANT array of VARIANT(dispatch), as VBA's Array(face, ...); a plain dispatch array throws.
- Zero-argument methods (BeginEdit/EndEdit, RunAnalysis, CreateSelectData) come back as values: use get0().
- After one analysis, a later script run in the same SolidWorks session stops at 0 DOF (RunAnalysis error 24), even on
  a model that has just passed; every run therefore starts a fresh session (fresh_solidworks). Remote loads, face
  forces and acceleration loads all reproduce beam theory in a fresh session (fea_smoke.py).
- InsertSplitLineProject added no face when tried (in a session already in that state); not used: load footprints
  and mass locations come from separate bodies instead.
- GetFreeBodyForcesAndMoments crashed SolidWorks; per-fixture reactions are summed over node sets instead.
  GetDisplacementAtPoints needs a flat VARIANT array of VARIANT doubles (an R8 array gives error 7, invalid entity).
- Frequency studies return RunAnalysis error 22 (authorization failed): not in this licence. Frequencies are estimated
  from static stiffness (calculations/stage8_post.py).
- LoadAddIn returns -1 when Simulation is already running; GetAddInObject is the reliable check.
"""
import os
from pathlib import Path

import pythoncom
from win32com.client import VARIANT

from swlib import NOTHING, ROOT, faces, get0

SIM_DLL = Path(r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\Simulation\cosworks.dll")
SW_MATERIALS = Path(r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\lang\english\sldmaterials\solidworks materials.sldmat")
FEA_MODELS = ROOT / "cad" / "fea"
RESULTS = ROOT / "results" / "stage8"
SOLVER_TMP = Path(os.environ.get("TEMP", str(ROOT))) / "robo_fea"   # solver databases (large, not kept)

STUDY_STATIC = 0                              # swsAnalysisStudyType_e
RESTRAINT_FIXED = 0                           # swsRestraintType_e
FORCE_OR_MOMENT, TORQUE = 0, 2                # swsForceType_e
REMOTE_DIRECT, REMOTE_RIGID = 0, 1            # swsRemoteLoadType_e
LINEAR_MM, LINEAR_M = 0, 2                    # swsLinearUnit_e
STRESS_PA = 0                                 # swsStrengthUnit_e
VON_MISES = 9                                 # swsStaticNodalStress_VON
URES = 3                                      # swsStaticDisplacement_URES
ACCEL_MPS2 = 0                                # swsAccelerationUnit_e
FORCE_N = 0                                   # swsForceUnit_e (N or N*m)


def err_ref():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def disp_array(items):
    """Entity list as the API's VBA examples pass it (Array(face, ...)): a VARIANT array of VARIANT(dispatch)."""
    return VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [VARIANT(pythoncom.VT_DISPATCH, f) for f in items])


def simulation(sw):
    """The CosmosWorks object of the Simulation add-in (loaded if needed)."""
    addin = sw.GetAddInObject("SldWorks.Simulation")
    rc = None
    if addin is None:
        rc = sw.LoadAddIn(str(SIM_DLL))
        addin = sw.GetAddInObject("SldWorks.Simulation")
    if addin is None:
        raise RuntimeError(f"Simulation add-in did not load ({rc})")
    return get0(addin, "CosmosWorks")


def fresh_solidworks():
    """Start each FEA run in a new SolidWorks session: after one analysis, a later run in the same session stopped at
    0 DOF (error 24) even on a model that had just passed. Exits SolidWorks only when every open document is an FEA
    model, an unsaved scratch part, or an unmodified part (e.g. a master part held as an Insert Part reference: closing
    it loses nothing); a modified document blocks the run, so no one's unsaved work is ever closed."""
    import subprocess
    import time
    import win32com.client
    if "SLDWORKS.exe" in subprocess.run(["tasklist", "/FI", "IMAGENAME eq SLDWORKS.exe"], capture_output=True,
                                        text=True).stdout:
        sw = win32com.client.Dispatch("SldWorks.Application")
        doc = get0(sw, "GetFirstDocument")
        while doc is not None:
            path = get0(doc, "GetPathName") or ""
            if path and Path(path).resolve().parent != FEA_MODELS.resolve() and get0(doc, "GetSaveFlag"):
                raise RuntimeError(f"SolidWorks has a modified document open ({path}): save or close it first")
            doc = get0(doc, "GetNext")
        sw.ExitApp()
        del sw
        for _ in range(120):
            if "SLDWORKS.exe" not in subprocess.run(["tasklist", "/FI", "IMAGENAME eq SLDWORKS.exe"],
                                                    capture_output=True, text=True).stdout:
                break
            time.sleep(1)
        else:
            raise RuntimeError("SolidWorks did not exit")
    from swlib import connect
    return connect()


def close_fea_docs(sw):
    """Close documents left open by an aborted FEA run: files under cad/fea/ and never-saved PartN scratch parts.
    Every other open document (the user's) is left alone."""
    doc, titles = get0(sw, "GetFirstDocument"), []
    while doc is not None:
        titles.append((get0(doc, "GetTitle"), get0(doc, "GetPathName") or ""))
        doc = get0(doc, "GetNext")
    for title, path in titles:
        if (path and Path(path).resolve().parent == FEA_MODELS.resolve()) or (not path and title.startswith("Part")):
            sw.CloseDoc(title)


def face_at(doc, pt, tol=2e-5, prefer=None, body=None):
    """The face whose closest point to pt (SW model coords, m) lies within tol. With several candidates (pt on an
    edge), `prefer(face)` -> bool picks among them; otherwise the smallest-area face wins."""
    hits = []
    for f in (list(body.GetFaces() or []) if body is not None else faces(doc)):
        c = f.GetClosestPointOn(*pt)
        if c is None:
            continue
        if sum((c[i] - pt[i]) ** 2 for i in range(3)) ** 0.5 <= tol:
            hits.append(f)
    if prefer:
        hits = [f for f in hits if prefer(f)] or hits
    if not hits:
        raise RuntimeError(f"no face at {pt}")
    return min(hits, key=lambda f: get0(f, "GetArea"))


def is_cylinder(f):
    return bool(get0(get0(f, "GetSurface"), "IsCylinder"))


def is_plane(f):
    return bool(get0(get0(f, "GetSurface"), "IsPlane"))


def bodies_by_name(doc) -> dict:
    return {get0(b, "Name"): b for b in doc.GetBodies2(0, True) or []}


def front_plane(doc):
    """The Front Plane feature: reference for gravity and face-force components (dir1, dir2, normal) = SW (X, Y, Z)."""
    feat = doc.FeatureByName("Front Plane")
    if feat is None:
        raise RuntimeError("no Front Plane")
    return feat


class Study:
    """One static study on the active part document."""

    def __init__(self, cw, name):
        self.cwdoc = get0(cw, "ActiveDoc")
        if self.cwdoc is None:
            raise RuntimeError("Simulation has no active document")
        e = err_ref()
        self.study = get0(self.cwdoc, "StudyManager").CreateNewStudy3(name, STUDY_STATIC, 0, e)
        if self.study is None or e.value:
            raise RuntimeError(f"CreateNewStudy3 failed ({e.value})")
        self.name = name
        run_dir = SOLVER_TMP / str(os.getpid())   # per script run: a rerun in the same SolidWorks session must not
        run_dir.mkdir(parents=True, exist_ok=True)  # reuse the databases of the previous run (solver stops at 0 DOF)
        get0(self.study, "StaticStudyOptions").ResultFolder = str(run_dir)
        self.lr = get0(self.study, "LoadsAndRestraintsManager")
        self.log = []

    def _check(self, obj, e, what):
        if obj is None or e.value:
            raise RuntimeError(f"{what} failed (error {e.value})")
        self.log.append(what)
        return obj

    # ------------------------------------------------------------------ materials
    def solid_bodies(self) -> dict:
        """Study bodies by SolidWorks body name."""
        sm, out = get0(self.study, "SolidManager"), {}
        for ci in range(get0(sm, "ComponentCount")):
            e = err_ref()
            comp = sm.GetComponentAt(ci, e)
            for bi in range(get0(comp, "SolidBodyCount")):
                e = err_ref()
                b = comp.GetSolidBodyAt(bi, e)
                out[get0(b, "SolidBodyName")] = b
        return out

    @staticmethod
    def material_name(body):
        """Material the study took from the part (SetLibraryMaterial inside a study throws on SW 2026, so materials
        are set on the part bodies and only checked here)."""
        m = get0(body, "GetSolidBodyMaterial")
        return get0(m, "MaterialName") if m is not None else None

    @staticmethod
    def expect_material(body, name):
        got = Study.material_name(body)
        if got != name:
            raise RuntimeError(f"body {get0(body, 'SolidBodyName')}: material {got!r}, expected {name!r}")
        return got

    @staticmethod
    def custom_material(body, name, density, e_mod, nu=0.3):
        """Override the study material of a body (which must carry a part material) with an isotropic linear-elastic
        one: used for the soft mass bodies."""
        m = get0(body, "GetSolidBodyMaterial")
        if m is None:
            raise RuntimeError(f"custom material {name}: no material object")
        m.MaterialName = name
        m.MaterialUnits = 0                       # SI
        for prop, v in (("EX", e_mod), ("NUXY", nu), ("DENS", density), ("GXY", e_mod / (2 * (1 + nu)))):
            m.SetPropertyByName(prop, float(v), 0)
        rc = body.SetSolidBodyMaterial(m)
        if rc:
            raise RuntimeError(f"custom material {name}: error {rc}")

    # ------------------------------------------------------------------ boundary conditions
    def fix(self, fs, label="fixed"):
        e = err_ref()
        return self._check(self.lr.AddRestraint(RESTRAINT_FIXED, disp_array(fs), NOTHING, e), e, f"fixture {label}")

    def face_force(self, fs, plane_entity, force_xyz, label="force"):
        """Total force (N) spread uniformly over faces fs, components along the reference plane's (dir1, dir2,
        normal); with the Front Plane that is SW (X, Y, Z)."""
        e = err_ref()
        f = self._check(self.lr.AddForce2(FORCE_OR_MOMENT, 0, disp_array(fs), plane_entity, e), e, f"force {label}")
        get0(f, "ForceBeginEdit")
        f.Unit = FORCE_N
        f.SetForceComponentValues(*(int(bool(c)) for c in force_xyz), *map(float, force_xyz))
        rc = get0(f, "ForceEndEdit")
        if rc:
            raise RuntimeError(f"force {label}: EndEdit error {rc}")
        return f

    def remote_load(self, fs, at, force=(0.0, 0.0, 0.0), moment=(0.0, 0.0, 0.0), rigid=True, label="remote"):
        """Force (N) and moment (N*m) acting at point `at` (SW coords, m), coupled to faces fs by a rigid connection
        (or direct transfer: the faces deform freely)."""
        e = err_ref()
        rl = self._check(self.lr.AddRemoteLoad(REMOTE_RIGID if rigid else REMOTE_DIRECT, disp_array(fs), LINEAR_M,
                                               at[0], at[1], at[2], e), e, f"remote load {label}")
        get0(rl, "RemoteLoadBeginEdit")
        rl.ForceUnit, rl.MomentUnit = FORCE_N, FORCE_N
        rl.SetForceOrTranslationValues2(True, True, float(force[0]), True, float(force[1]), True, float(force[2]))
        if any(moment):
            rl.SetMomentOrRotationValues2(True, True, float(moment[0]), True, float(moment[1]), True, float(moment[2]))
        rc = get0(rl, "RemoteLoadEndEdit")
        if rc:
            raise RuntimeError(f"remote load {label}: EndEdit error {rc}")
        return rl

    def torque(self, fs, axis_face, value_nm, label="torque"):
        """Torque (N*m) about the axis of the cylindrical face axis_face, spread over faces fs."""
        e = err_ref()
        f = self._check(self.lr.AddForce2(TORQUE, 0, disp_array(fs), axis_face, e), e, f"torque {label}")
        get0(f, "ForceBeginEdit")
        f.Unit = FORCE_N
        f.NormalForceOrTorqueValue = float(value_nm)
        rc = get0(f, "ForceEndEdit")
        if rc:
            raise RuntimeError(f"torque {label}: EndEdit error {rc}")
        return f

    def gravity(self, plane_entity, accel_xyz, label="inertia"):
        """Uniform acceleration load (m/s^2, SW axes via the Front Plane) on the mass of every body: the inertia of
        all modelled masses, including the mass bodies."""
        e = err_ref()
        g = self._check(self.lr.AddGravity(plane_entity, e), e, f"gravity {label}")
        get0(g, "GravityBeginEdit")
        g.Unit = ACCEL_MPS2
        g.SetGravitationalAcclerationValues(*map(float, accel_xyz))
        rc = get0(g, "GravityEndEdit")
        if rc:
            raise RuntimeError(f"gravity {label}: EndEdit error {rc}")
        return g

    # ------------------------------------------------------------------ mesh, run, results
    def mesh(self, size_m, tol_m=None, high_quality=True):
        m = get0(self.study, "Mesh")
        m.Quality = 1 if high_quality else 0
        rc = self.study.CreateMesh(LINEAR_MM, size_m * 1e3, (tol_m or size_m * 0.05) * 1e3)
        if rc:
            raise RuntimeError(f"mesh failed ({rc}) at {size_m * 1e3:.2f} mm")
        m = get0(self.study, "Mesh")
        return {"element_size_mm": round(size_m * 1e3, 3), "nodes": get0(m, "NodeCount"),
                "elements": get0(m, "ElementCount")}

    def run(self):
        rc = get0(self.study, "RunAnalysis")
        if rc:
            raise RuntimeError(f"analysis failed ({rc})")
        return get0(self.study, "Results")

    @staticmethod
    def peak_von_mises(res):
        e = err_ref()
        v = res.GetMinMaxStress(VON_MISES, 0, 1, NOTHING, STRESS_PA, e)
        if e.value or v is None:
            raise RuntimeError(f"GetMinMaxStress error {e.value}")
        return {"max_pa": v[3], "max_node": int(v[2])}

    @staticmethod
    def peak_displacement(res):
        e = err_ref()
        v = res.GetMinMaxDisplacement(URES, 1, NOTHING, LINEAR_M, e)
        if e.value or v is None:
            raise RuntimeError(f"GetMinMaxDisplacement error {e.value}")
        return {"max_m": v[3], "max_node": int(v[2])}

    @staticmethod
    def von_mises_on(res, fs):
        """Nodal von Mises on the given entities as {node: Pa} (the API returns node, value pairs)."""
        return Study.stress_on(res, fs, VON_MISES)

    @staticmethod
    def stress_on(res, fs, component):
        """Nodal stress component (swsStaticNodalStress_e: 0 SX, 1 SY, 2 SZ, ..., 9 von Mises) on entities: {node: Pa}."""
        e = err_ref()
        v = res.GetStressForEntities3(True, component, 1, NOTHING, disp_array(fs), STRESS_PA, 0, 0, False, e)
        if e.value or v is None:
            raise RuntimeError(f"GetStressForEntities3 error {e.value}")
        v = list(v)
        return {int(v[i]): v[i + 1] for i in range(0, len(v) - 1, 2)}

    @staticmethod
    def node_ids(res, fs):
        """Mesh nodes on the given entities (from a displacement query, which returns node, value pairs)."""
        e = err_ref()
        v = res.GetDisplacementForEntities(URES, 1, NOTHING, disp_array(fs), LINEAR_M, e)
        if e.value or v is None:
            raise RuntimeError(f"GetDisplacementForEntities error {e.value}")
        return {int(x) for x in list(v)[0::2]}

    @staticmethod
    def displacement_at(res, points_sw):
        """Displacement (m, SW axes) at the mesh node nearest each point: [(ux, uy, uz), ...]. The points must be a
        flat VARIANT array of VARIANT doubles in metres; the API returns node, value pairs per point."""
        flat = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, [float(c) for p in points_sw for c in p])
        comps = []
        for comp in (0, 1, 2):                                   # UX, UY, UZ
            e = err_ref()
            v = res.GetDisplacementAtPoints(comp, 1, NOTHING, flat, LINEAR_M, e)
            if e.value or v is None:
                raise RuntimeError(f"GetDisplacementAtPoints error {e.value}")
            comps.append(list(v)[1::2])
        return list(zip(*comps))

    @staticmethod
    def reactions_by_group(res, groups):
        """Fixture reaction force (N, SW axes) summed over the nodes of each group of entities {name: [faces]}.
        (GetFreeBodyForcesAndMoments crashed SolidWorks; the per-node reaction list is grouped by node sets instead.)"""
        e = err_ref()
        v = res.GetReactionForcesAndMoments(1, NOTHING, FORCE_N, e)
        if e.value or v is None:
            raise RuntimeError(f"GetReactionForcesAndMoments error {e.value}")
        rows = {int(v[i]): v[i + 1:i + 4] for i in range(0, len(v), 9)}
        out = {}
        for name, fs in groups.items():
            ids = Study.node_ids(res, fs)
            out[name] = [sum(float(rows[n][k]) for n in ids if n in rows) for k in range(3)]
        return out

    def mesh_control(self, fs, size_m, ratio=1.5, label="control"):
        """Local element size on entities fs (applied before meshing)."""
        e = err_ref()
        mc = get0(self.study, "Mesh").ApplyMeshControl(disp_array(fs), e)
        if mc is None or e.value:
            raise RuntimeError(f"mesh control {label} failed ({e.value})")
        get0(mc, "MeshControlBeginEdit")
        mc.Units = LINEAR_MM
        mc.ElementSize = size_m * 1e3
        mc.Ratio = ratio
        rc = get0(mc, "MeshControlEndEdit")
        if rc:
            raise RuntimeError(f"mesh control {label}: EndEdit error {rc}")
        self.log.append(f"mesh control {label} {size_m * 1e3:g} mm on {len(fs)} entities")
        return mc

    @staticmethod
    def reactions(res):
        """Sum of the fixture reaction forces (N, SW axes). The API returns 9 values per fixed node: node, Fx, Fy, Fz,
        Fres, Mx, My, Mz, Mres."""
        e = err_ref()
        v = res.GetReactionForcesAndMoments(1, NOTHING, FORCE_N, e)
        if e.value or v is None:
            raise RuntimeError(f"GetReactionForcesAndMoments error {e.value}")
        rows = [v[i:i + 9] for i in range(0, len(v), 9)]
        return [sum(float(r[k]) for r in rows) for k in (1, 2, 3)]
