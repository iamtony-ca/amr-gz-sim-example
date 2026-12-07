"""GUI viewer: open a stage exported by run_fleet.py --dump-stage (or any .usd/.usda) in Isaac Sim with a window.
   /isaac-sim/python.sh view_stage.py <stage.usda> [--play]
Does not touch run_fleet.py. Close the window (or Ctrl-C) to quit."""
import sys, argparse
ap = argparse.ArgumentParser()
ap.add_argument("stage")
ap.add_argument("--play", action="store_true", help="start the timeline (physics) after opening")
a = ap.parse_args()
from isaacsim import SimulationApp
app = SimulationApp({"headless": False, "width": 1600, "height": 900})
import omni.usd, omni.timeline
from omni.kit.viewport.utility import get_active_viewport
omni.usd.get_context().open_stage(a.stage)
for _ in range(30):
    app.update()
try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-11.5, -1.5, 4.0], target=[-15.0, 2.4, 0.2])
except Exception as e:
    print("[view] camera:", e, flush=True)
if a.play:
    omni.timeline.get_timeline_interface().play()
print("[view] opened", a.stage, flush=True)
while app.is_running():
    app.update()
app.close()
