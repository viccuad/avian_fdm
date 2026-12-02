#!/usr/bin/env python3
"""Print the JSBSim J3Cub mass properties in JSBSim units.

Outputs `name,value,unit` CSV lines to stdout. The script does not convert
units. avian_fdm_j3cub_jsbsim stores these values in their source units and
converts them with `uom`.

The script uses the same initial conditions and engine setup as
run_jsbsim.py. It reads the mass properties after one step, because JSBSim
adds the fuel and the wheel pointmasses only when the first step runs. From
the second step, the float hydrodynamics of this J3Cub revision give NaN
in standalone JSBSim (`hydro/float/roll-deg`), and the NaN gets into the
float pointmasses.

The current J3Cub checkout does not load in standalone JSBSim:

1. J3Cub.xml has a malformed number (`-32.5.0`). The script copies the
   aircraft to a temporary directory and applies TEXT_FIXES to the copy.
2. The systems read FlightGear properties that standalone JSBSim does not
   create. The script creates each missing property with the value 0 and
   tries again. Stderr lists the created properties.

JSBSim can abort the process when a property is missing. Thus, each attempt
runs in a child process.

Environment:
    JSBSIM_DATA_PATH      JSBSim root (must contain engine/, systems/).
    J3CUB_AIRCRAFT_PATH   Parent directory of the J3Cub folder.
                          Defaults to dirname(JSBSIM_DATA_PATH).
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile

INITIAL_ALT_M = 300.0
INITIAL_TAS_MS = 27.0
FT_PER_M = 3.28084
SETTLE_STEPS = 1
MAX_ATTEMPTS = 200

# (file relative to the J3Cub folder, bad text, good text)
TEXT_FIXES = [
    ("J3Cub.xml", "<z> -32.5.0 </z>", "<z> -32.5 </z>"),
]

PROPERTIES = [
    ("inertia/weight-lbs", "lb"),
    ("inertia/empty-weight-lbs", "lb"),
    ("inertia/cg-x-in", "in"),
    ("inertia/cg-y-in", "in"),
    ("inertia/cg-z-in", "in"),
    ("inertia/ixx-slugs_ft2", "slug*ft2"),
    ("inertia/iyy-slugs_ft2", "slug*ft2"),
    ("inertia/izz-slugs_ft2", "slug*ft2"),
    ("inertia/ixy-slugs_ft2", "slug*ft2"),
    ("inertia/ixz-slugs_ft2", "slug*ft2"),
    ("inertia/iyz-slugs_ft2", "slug*ft2"),
    ("propulsion/total-fuel-lbs", "lb"),
]

MISSING_PROPERTY = re.compile(r"[Pp]roperty (\S+) does not exist")
CHILD_FLAG = "--child"


def resolve_paths():
    data_path = os.environ.get("JSBSIM_DATA_PATH", "")
    if not data_path:
        print("ERROR: JSBSIM_DATA_PATH not set.", file=sys.stderr)
        sys.exit(1)
    data_path = os.path.abspath(data_path)
    aircraft_path = os.path.abspath(
        os.environ.get("J3CUB_AIRCRAFT_PATH", os.path.dirname(data_path))
    )
    j3cub_dir = os.path.join(aircraft_path, "J3Cub")
    if not os.path.isdir(j3cub_dir):
        print(f"ERROR: J3Cub aircraft directory not found at {j3cub_dir}.",
              file=sys.stderr)
        sys.exit(1)
    return data_path, j3cub_dir


def patched_copy(j3cub_dir, work_dir):
    copy_dir = os.path.join(work_dir, "J3Cub")
    shutil.copytree(j3cub_dir, copy_dir,
                    ignore=shutil.ignore_patterns(".git", "Models", "dev",
                                                  "Sounds", "gui", "Dialogs"))
    for rel, bad, good in TEXT_FIXES:
        path = os.path.join(copy_dir, rel)
        with open(path, encoding="utf-8") as f:
            text = f.read()
        if bad in text:
            with open(path, "w", encoding="utf-8") as f:
                f.write(text.replace(bad, good))
            print(f"patched {rel}: {bad!r} -> {good!r}", file=sys.stderr)


def child(data_path, aircraft_path, stubs):
    import jsbsim

    # JSBSim prints a banner on the C-level stdout. Keep stdout clean for CSV.
    saved_fd = os.dup(1)
    devnull_fd = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull_fd, 1)
    os.close(devnull_fd)
    fdm = jsbsim.FGFDMExec(data_path, None)
    fdm.set_debug_level(0)
    fdm.set_aircraft_path(aircraft_path)
    pm = fdm.get_property_manager()
    for prop in stubs:
        pm.get_node(prop, True).set_double_value(0.0)
    loaded = fdm.load_model("J3Cub")
    os.dup2(saved_fd, 1)
    os.close(saved_fd)
    if not loaded:
        print("ERROR: failed to load J3Cub model.", file=sys.stderr)
        sys.exit(1)

    fdm["ic/h-agl-ft"] = INITIAL_ALT_M * FT_PER_M
    fdm["ic/vt-fps"] = INITIAL_TAS_MS * FT_PER_M
    fdm["ic/theta-rad"] = 0.0
    fdm["ic/phi-rad"] = 0.0
    fdm["ic/psi-true-rad"] = 0.0
    fdm["ic/terrain-elevation-ft"] = 0.0
    fdm.run_ic()
    fdm["propulsion/engine[0]/set-running"] = 1
    fdm["fcs/throttle-cmd-norm[0]"] = 0.5
    fdm["fcs/mixture-cmd-norm[0]"] = 1.0
    for _ in range(SETTLE_STEPS):
        fdm.run()

    print("name,value,unit")
    for prop, unit in PROPERTIES:
        print(f"{prop},{fdm[prop]:.6f},{unit}")
    i = 0
    while pm.hasNode(f"inertia/pointmass-weight-lbs[{i}]"):
        weight = fdm[f"inertia/pointmass-weight-lbs[{i}]"]
        if weight != 0.0:
            print(f"inertia/pointmass-weight-lbs[{i}],{weight:.6f},lb")
        i += 1
    i = 0
    while pm.hasNode(f"propulsion/tank[{i}]/contents-lbs"):
        contents = fdm[f"propulsion/tank[{i}]/contents-lbs"]
        if contents != 0.0:
            print(f"propulsion/tank[{i}]/contents-lbs,{contents:.6f},lb")
        i += 1
    sys.stdout.flush()
    # Skip the JSBSim destructors. They can abort on missing properties.
    os._exit(0)


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == CHILD_FLAG:
        child(sys.argv[2], sys.argv[3], sys.argv[4:])
        return

    data_path, j3cub_dir = resolve_paths()
    with tempfile.TemporaryDirectory(prefix="j3cub_probe_") as work_dir:
        patched_copy(j3cub_dir, work_dir)
        stubs = []
        for _ in range(MAX_ATTEMPTS):
            proc = subprocess.run(
                [sys.executable, __file__, CHILD_FLAG, data_path, work_dir,
                 *stubs],
                capture_output=True, text=True,
            )
            if proc.returncode == 0:
                break
            missing = [m for m in MISSING_PROPERTY.findall(proc.stderr)
                       if m not in stubs]
            if not missing:
                sys.stderr.write(proc.stderr)
                print("ERROR: JSBSim failed for an unknown reason.",
                      file=sys.stderr)
                sys.exit(1)
            stubs.append(missing[0])
        else:
            print("ERROR: too many missing properties.", file=sys.stderr)
            sys.exit(1)

    print(f"created {len(stubs)} missing properties with value 0:",
          file=sys.stderr)
    for prop in stubs:
        print(f"  {prop}", file=sys.stderr)
    sys.stdout.write(proc.stdout)


if __name__ == "__main__":
    main()
