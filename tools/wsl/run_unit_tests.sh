#!/usr/bin/env bash
# Unit/consistency tests of every package with tests (Stage 7 suite): colcon test + per-test JUnit results.
# Output: results/stage7/unit_tests.json (or $UNIT_TESTS_OUT) (per package: tests, failures, errors, skipped; failing test names)
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
cd ~/rover_ws
PKGS="rover_description rover_mission"
rm -rf build/rover_description/test_results build/rover_mission/test_results
colcon test --packages-select $PKGS --event-handlers console_direct- > /tmp/unit_tests.log 2>&1
colcon test-result --all --verbose | tail -15
python3 - "${UNIT_TESTS_OUT:-$ROVER_REPO/results/stage7/unit_tests.json}" $PKGS <<'EOF'
import json, sys, glob, xml.etree.ElementTree as ET
out = {"what": "colcon test (pytest JUnit XML) on the ROS workspace", "packages": {}}
for pkg in sys.argv[2:]:
    agg = {"tests": 0, "failures": 0, "errors": 0, "skipped": 0, "failed": []}
    for f in glob.glob(f"build/{pkg}/test_results/**/*.xml", recursive=True):
        root = ET.parse(f).getroot()
        for ts in ([root] if root.tag == "testsuite" else root.findall("testsuite")):
            for k in ("tests", "failures", "errors", "skipped"):
                agg[k] += int(ts.get(k, 0))
            for tc in ts.findall("testcase"):
                if tc.find("failure") is not None or tc.find("error") is not None:
                    agg["failed"].append(f"{tc.get('classname')}.{tc.get('name')}")
    agg["pass"] = agg["tests"] > 0 and agg["failures"] == 0 and agg["errors"] == 0
    out["packages"][pkg] = agg
out["pass"] = all(p["pass"] for p in out["packages"].values())
open(sys.argv[1], "w").write(json.dumps(out, indent=2))
print(json.dumps(out))
EOF
