import pygame
from Controller import Cone, ConeColor, VehicleState, mock_perception, compute_path, project, spline_t, ControlOutput
from render import init, render_world, precompute_projection_grid
from control_plots import ControlPlots
from controller_thread import ControllerThread, params
from sim_thread import SimThread
# from mdf_logger import MdfLogger
import argparse
import ctypes
import math
import platform
import yaml

# optional initial conditions, e.g. `python main.py --x 3 --y -1.5 --v-x 8`. anything not given keeps its default: at
# the origin, at rest, and (unless --psi is given) pointing along the center line. given any, the sim starts paused.
# pausing (P) prints the flags for the current state, to start again from there
parser = argparse.ArgumentParser(description="Autonomous sim")
parser.add_argument("--x", type=float, help="initial x position [m]")
parser.add_argument("--y", type=float, help="initial y position [m]")
parser.add_argument("--psi", type=float, help="initial heading [rad], defaults to along the center line")
parser.add_argument("--v-x", type=float, help="initial longitudinal velocity [m/s]")
parser.add_argument("--v-y", type=float, help="initial lateral velocity [m/s]")
parser.add_argument("--r", type=float, help="initial yaw rate [rad/s]")
parser.add_argument("--track", default="labels/0000017.txt",
                    help="cone file: a labels/*.txt file, or an FSG style .yaml (e.g. FSG.yaml) [default: %(default)s]")
parser.add_argument("--trajectory-ribbon", action="store_true",
                    help="draw the predicted trajectory as a translucent blue band the width of the car, fading out along the plan, "
                         "instead of a line with dots")
args = parser.parse_args()

# dpi awareness for windows - prevents blurry rendering on high dpi displays
# if platform.system() == "Windows":
#     try:
#         # Set DPI Awareness (Windows 10/8)
#         ctypes.windll.shcore.SetProcessDpiAwareness(2)
#     except AttributeError:
#         # Windows 7/Vista
#         ctypes.windll.user32.SetProcessDPIAware()

def load_label_cones(path: str) -> list[Cone]:
    """a labels/*.txt file: one cone per line, `x y z w l h yaw Cone_Yellow|Cone_Blue`"""
    cones = []
    with open(path, "r") as f:
        for line in f:
            x, y, _, _, _, _, _, color = line.strip().split()
            cone_color = ConeColor.YELLOW if color == "Cone_Yellow" else ConeColor.BLUE
            cones.append(Cone(float(x), float(y), cone_color))
    return cones

def load_yaml_cones(path: str) -> tuple[list[Cone], tuple[float, float, float] | None]:
    """
    an FSG style track yaml (e.g. FSG.yaml): cones_left / cones_right as [x, y] lists, and starting_pose_front_wing
    [x, y, yaw]. returns the cones and the starting pose (None if the file has none).
    this sim has the yellow cones on the car's left and the blue on its right (like the label files), so left -> YELLOW
    and right -> BLUE. orange cones (start/finish gates) are left out: the path only knows blue and yellow boundaries
    """
    with open(path, "r") as f:
        track = yaml.safe_load(f)
    cones = []
    for key, color in (("cones_left", ConeColor.YELLOW), ("cones_right", ConeColor.BLUE)):
        points = [(float(p[0]), float(p[1])) for p in track.get(key) or []]
        # closed tracks repeat the first cone at the end, and a duplicate point would break the triangulation
        if len(points) > 1 and math.dist(points[0], points[-1]) < 1e-6:
            points.pop()
        cones += [Cone(x, y, color) for x, y in points]
    pose = track.get("starting_pose_front_wing")
    return cones, (tuple(float(v) for v in pose[:3]) if pose else None)

start_pose = None
if args.track.endswith((".yaml", ".yml")):
    CONE_POSITIONS, start_pose = load_yaml_cones(args.track)
else:
    CONE_POSITIONS = load_label_cones(args.track)

# pygame setup
pygame.init()
# window size is in OS points; shrink it to fit the desktop (e.g. a 1728x1117 point retina macbook)
desktop_w, desktop_h = pygame.display.get_desktop_sizes()[0]
window_size = (min(1900, int(desktop_w * 0.9)), min(1200, int(desktop_h * 0.9)))
# allow_high_dpi gives a framebuffer in physical pixels on retina macs instead of an upscaled (blurry) one
window = pygame.Window('Autonomous Sim', window_size, resizable=True, allow_high_dpi=True)
screen = window.get_surface()
clock = pygame.time.Clock()
running = True
ui_scale = screen.get_width() / window.size[0]  # pixels per point, 2.0 on retina
# ui_scale = 1.0
init(ui_scale, trajectory_ribbon=args.trajectory_ribbon)

vehicle_state: VehicleState = VehicleState()
if start_pose is not None:
    # the yaml's starting position (of the front wing, close enough to the car's own position for a start). its yaw is
    # ignored: the car is pointed along the center line below, unless --psi is given
    vehicle_state.x, vehicle_state.y = start_pose[0], start_pose[1]
for field in ("x", "y", "psi", "v_x", "v_y", "r"):
    if getattr(args, field) is not None:
        setattr(vehicle_state, field, getattr(args, field))

ran = False
def simulate_cone_detection(state: VehicleState):
    global ran
    if not ran:
        mock_perception(CONE_POSITIONS)
        compute_path()
        ran = True
    return CONE_POSITIONS

simulate_cone_detection(vehicle_state)
if args.psi is None:
    # point the car along the center line, so that progress along the path means driving forward
    start_t = project(vehicle_state.x, vehicle_state.y)
    p0, p1 = spline_t(start_t), spline_t(start_t + 0.1)
    vehicle_state.psi = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
precompute_projection_grid()  # slow, so do it once now, before the controller thread starts calling project() too

manual_control_output = ControlOutput(0, 0, 0)

plots = ControlPlots(params, ui_scale)
# logger = MdfLogger(params)
logger = None
# the sim, the controller and drawing each run on their own thread, at their own rate
sim = SimThread(vehicle_state, step_ms=5, logger=logger)  # steps vehicle_state in real time
if any(getattr(args, field) is not None for field in ("x", "y", "psi", "v_x", "v_y", "r")):
    sim.toggle_pause()  # start paused when given initial conditions, to look at them first (P to go)
controller = ControllerThread(sim.snapshot, period_s=1.0/20.0, logger=logger)  # solves from the sim's state at 20 Hz
controller.set_paused(sim.manual_control)  # the sim starts in manual control, so only the first solve runs
sim.start(lambda: controller.latest()[0], lambda: manual_control_output)  # drives with the controller's most recent plan

def toggle_manual_control():
    # the solver only runs with autosteer on. in manual control it is paused, and n runs one solve (to inspect its plan)
    sim.toggle_manual_control()
    controller.set_paused(sim.manual_control)

def handle_key_down(key: int):
    match key:
        case pygame.K_d: manual_control_output.delta = -0.2
        case pygame.K_a: manual_control_output.delta = 0.2
        case pygame.K_w: manual_control_output.ax = 1
        case pygame.K_s: manual_control_output.ax = -1
        case pygame.K_n:
            controller.step()  # one solve, if the solver is paused (does nothing otherwise)
        case pygame.K_SPACE: toggle_manual_control()
        case pygame.K_p: sim.toggle_pause()

def handle_key_up(key: int):
    match key:
        case pygame.K_d: manual_control_output.delta = 0
        case pygame.K_a: manual_control_output.delta = 0
        case pygame.K_w: manual_control_output.ax = 0
        case pygame.K_s: manual_control_output.ax = 0

# save the log even if the sim or controller thread fails, since that is when it is most useful
try:
    while running:
        # handle events
        # pygame.QUIT event means the user clicked X to close your window
        for event in pygame.event.get():
            if event.type in (pygame.QUIT, pygame.WINDOWCLOSE):
                running = False
            elif event.type == pygame.KEYDOWN:
                handle_key_down(event.key)
            elif event.type == pygame.KEYUP:
                handle_key_up(event.key)
        screen = window.get_surface()  # the surface is replaced when the window is resized

        # this is what is running on the 
        detected_cones = simulate_cone_detection(vehicle_state)
        # draw whatever the sim and controller threads are up to, so drawing never waits for (or slows down) either
        state, time_s = sim.snapshot()
        controls, trajectory = controller.latest()
        if not sim.paused:  # sim time is frozen, so pushing would grow the plot history forever
            plots.push(time_s, controls, state)

        screen.fill("black")
        render_world(state, CONE_POSITIONS, screen, trajectory)
        plots.draw(screen)

        # flip() the display to put your work on screen
        window.flip()
        clock.tick(60)  # limits FPS to 60
finally:
    sim.stop()
    controller.stop()
    if logger is not None:
        log_path = logger.save()
        if log_path is not None:
            print(f"logged to {log_path}")
    pygame.quit()
