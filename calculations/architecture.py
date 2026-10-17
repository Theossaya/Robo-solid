"""Weighted trade study for the mechanical architecture (scores 1-5, higher is better).

Scores are engineering judgement for an indoor/semi-structured plant robot built as a
digital portfolio project; the rationale for each is printed in the report.
"""

CRITERIA = {  # weight
    "mechanical_complexity": 0.20,
    "manufacturability": 0.15,
    "obstacle_capability": 0.15,
    "stability": 0.15,
    "cad_and_sim_workload": 0.15,
    "odometry_and_control_quality": 0.10,
    "indoor_plant_suitability": 0.10,
}

OPTIONS = {
    "A_rigid_4wd_skid_steer": {
        "scores": {"mechanical_complexity": 5, "manufacturability": 5, "obstacle_capability": 2,
                   "stability": 4, "cad_and_sim_workload": 5, "odometry_and_control_quality": 3,
                   "indoor_plant_suitability": 3},
        "rationale": "Simplest; but on uneven floors one wheel can unload (3 points define a plane), "
                     "hurting traction and odometry.",
    },
    "B_rocker_bogie": {
        "scores": {"mechanical_complexity": 1, "manufacturability": 2, "obstacle_capability": 5,
                   "stability": 3, "cad_and_sim_workload": 1, "odometry_and_control_quality": 3,
                   "indoor_plant_suitability": 3},
        "rationale": "Excellent rough terrain, but 6 wheels/differential linkage is overkill for "
                     "concrete plant floors and multiplies CAD, URDF and simulation effort.",
    },
    "C_4wd_skid_steer_passive_compliance": {
        "scores": {"mechanical_complexity": 4, "manufacturability": 4, "obstacle_capability": 3,
                   "stability": 4, "cad_and_sim_workload": 4, "odometry_and_control_quality": 4,
                   "indoor_plant_suitability": 5},
        "rationale": "Rigid chassis plus elastomer-isolated drive modules and semi-pneumatic tyres "
                     "keep all four wheels loaded on uneven floors and gratings at little extra cost.",
    },
}


def evaluate() -> list[dict]:
    assert abs(sum(CRITERIA.values()) - 1.0) < 1e-9
    rows = []
    for name, opt in OPTIONS.items():
        total = sum(CRITERIA[c] * s for c, s in opt["scores"].items())
        rows.append({"option": name, "weighted_score": total, **opt})
    rows.sort(key=lambda r: r["weighted_score"], reverse=True)
    return rows


def sensitivity(delta: float = 0.05) -> list[dict]:
    """Shift each criterion weight by +-delta (renormalised) and report the winner."""
    out = []
    for crit in CRITERIA:
        for sign in (+1, -1):
            w = dict(CRITERIA)
            w[crit] = max(0.0, w[crit] + sign * delta)
            s = sum(w.values())
            w = {k: v / s for k, v in w.items()}
            scores = {n: sum(w[c] * v for c, v in o["scores"].items()) for n, o in OPTIONS.items()}
            out.append({"criterion": crit, "shift": sign * delta,
                        "winner": max(scores, key=scores.get), "scores": scores})
    return out
