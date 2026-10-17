"""List rebuild errors and evaluated driving equations of saved parts.
Usage: check_part.py name [name ...]   (names of cad/parts/*.SLDPRT, or 'all')"""
import sys

from swlib import PARTS, connect, get0, open_doc


def check(sw, name):
    doc = open_doc(sw, PARTS / f"{name}.SLDPRT")
    doc.ForceRebuild3(False)
    errors = []
    feat = get0(doc, "FirstFeature")
    while feat is not None:
        warn = VARIANT_FALSE()
        code = feat.GetErrorCode2(warn)
        if code not in (0, None):
            errors.append(f"{feat.Name}: error {code}")
        feat = get0(feat, "GetNextFeature")
    eq = get0(doc, "GetEquationMgr")
    n = get0(eq, "GetCount")
    driving = []
    for i in range(n):
        text = eq.Equation(i)
        if text.startswith('"D'):
            driving.append(f"{text}  -> {eq.Value(i) * 1000:.2f} mm" if "deg" not in text else text)
    sw.CloseDoc(get0(doc, "GetTitle"))
    return errors, driving


def VARIANT_FALSE():
    import pythoncom
    from win32com.client import VARIANT
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False)


if __name__ == "__main__":
    sw = connect()
    names = sys.argv[1:]
    if names == ["all"]:
        names = sorted(p.stem for p in PARTS.glob("*.SLDPRT") if not p.name.startswith("~$"))
    bad = 0
    for name in names:
        errs, drv = check(sw, name)
        bad += bool(errs)
        print(f"{name}: {'OK' if not errs else 'ERRORS ' + '; '.join(errs)} | {len(drv)} driven dims")
        if errs:
            for d in drv:
                print("    ", d)
    print(f"{len(names) - bad}/{len(names)} parts rebuild cleanly")
