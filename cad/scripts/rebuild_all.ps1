# Rebuild every CAD part and assembly from cad_params.json, then audit and check rebuild health.
# Usage: powershell -File cad\scripts\rebuild_all.ps1
$run = Join-Path $PSScriptRoot "run_sw.ps1"
$steps = @(
  @("close_scratch_docs.py"),
  @("build_layout.py"),
  @("build_chassis.py"),
  @("build_drive.py"),
  @("build_mast.py", "mast"), @("build_mast.py", "pan_housing"), @("build_mast.py", "pan_rotor"),
  @("build_mast.py", "tilt_yoke"), @("build_mast.py", "head"), @("build_mast.py", "pt_cable"),
  @("build_mast.py", "lidar"), @("build_mast.py", "imu"),
  @("build_mast.py", "bumpers"), @("build_mast.py", "ultrasonics"),
  @("build_fittings.py"),
  @("build_assembly.py"),
  @("export_urdf_links.py"),
  @("check_part.py", "all"),
  @("audit_cad.py")
)
foreach ($s in $steps) {
  "=== $($s -join ' ')"
  $env:SW_TIMEOUT = 900
  & powershell -ExecutionPolicy Bypass -File $run @s
}
"REBUILD_ALL_DONE"
