"""Mass budget: non-payload items (with growth margin) + battery + full payload."""
from calculations.params import val


def battery_mass(p: dict) -> float:
    b = p["battery"]
    return b["nominal_voltage"] * b["capacity_ah"] / b["pack_specific_energy"]


def wheel_mass(p: dict) -> float:
    """Explicit drivetrain.wheel_mass wins (used by wheel comparisons); else scale the reference by D^2."""
    d = p["drivetrain"]
    if "wheel_mass" in d:
        return d["wheel_mass"]
    ref = d["wheel_mass_reference"]
    return ref["mass"] * (p["geometry"]["wheel_diameter"] / ref["diameter"]) ** 2


def drive_module_mass_ex_motor(p: dict) -> float:
    d = p["drivetrain"]
    return d["driven_wheels"] * (wheel_mass(p) + d["hub_shaft_bearing_mass"])


def breakdown(p: dict, battery_kg: float | None = None) -> dict:
    """All mass items in kg, keyed like cg_estimate. Growth margin applies to non-payload items."""
    mb = p["mass_budget"]
    g = 1.0 + mb["growth_margin"]
    items = {k: v * g for k, v in mb["items"].items()}
    items["drive_modules_ex_motor"] = drive_module_mass_ex_motor(p) * g
    items["motors"] = p["drivetrain"]["driven_wheels"] * p["drivetrain"]["motor"]["mass"] * g
    items["battery"] = (battery_mass(p) if battery_kg is None else battery_kg) * g
    items.update(mb["payload_allocation"])
    return items


def total(p: dict, battery_kg: float | None = None) -> float:
    return sum(breakdown(p, battery_kg).values())


def check_payload_allocation(p: dict) -> bool:
    return abs(sum(p["mass_budget"]["payload_allocation"].values())
               - val(p["requirements"], "payload_mass")) < 1e-6
