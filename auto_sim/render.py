
import pygame
from scipy.spatial.transform import Rotation as R
from constants import VEHICLE_WIDTH_M
from Controller import VehicleState, Cone, ConeColor, get_center_points, project, spline_t, get_center_line_length, get_offline_edges, get_boundary_edges, get_cones
from math import ceil, degrees
import numpy as np
from colorsys import hsv_to_rgb

PIXELS_PER_M = 	20.0
UI_SCALE = 1.0  # physical pixels per OS point, 2.0 on retina displays
TRAJECTORY_RIBBON = False  # draw the predicted trajectory as a blue band (drawTrajectoryRibbon) instead of a line with dots
w: int
h: int

car: pygame.Surface
vignette: pygame.Surface

def init(ui_scale: float = 1.0, trajectory_ribbon: bool = False):
	global car, vignette, UI_SCALE, PIXELS_PER_M, TRAJECTORY_RIBBON
	UI_SCALE = ui_scale
	TRAJECTORY_RIBBON = trajectory_ribbon
	PIXELS_PER_M *= ui_scale
	car = pygame.image.load('fsae.png').convert_alpha()
	vignette_image = pygame.image.load('vignette.png').convert_alpha()
	vignette_image = pygame.transform.scale(vignette_image, (30 * PIXELS_PER_M,30 * PIXELS_PER_M))
	vignette_size = int(3000 * ui_scale)
	vignette = pygame.Surface((vignette_size, vignette_size), pygame.SRCALPHA)
	vignette.blit(vignette_image, vignette_image.get_rect(center=(vignette_size/2, vignette_size/2)))

def transform(x: float, y: float, vehicle_state: VehicleState) -> tuple[int, int]:
	"""
	Transforms from global coordinates to screen space coordinates
	"""
	global w, h
	r = R.from_euler('z', -vehicle_state.psi + np.pi/2, degrees=False)
	rel_x, rel_y = x - vehicle_state.x, y - vehicle_state.y
	rotated_x, rotated_y,_ = r.apply([rel_x, rel_y, 0])
	screen_x = int(w / 2 + rotated_x * PIXELS_PER_M)
	screen_y = int((h * 0.67) - rotated_y * PIXELS_PER_M)
	# Simple transformation - replace with actual coordinate transformation logic
	return (screen_x, screen_y)

def create_grid_surface(l: int, spacing_px: int, color: str) -> pygame.Surface:
	grid_surf = pygame.Surface((2*l,2*l), pygame.SRCALPHA)
	for x in range(0, 2*l, spacing_px):
		pygame.draw.line(grid_surf, color, (x, 0), (x, 2*l), round(2 * UI_SCALE))
	for y in range(0, 2*l, spacing_px):
		pygame.draw.line(grid_surf, color, (0, y), (2*l, y), round(2 * UI_SCALE))
	return grid_surf

old_state = None, None, None
old_grid_surf = None
def drawGrid(screen: pygame.Surface, state: VehicleState, color=(45, 45, 45), spacing_m=1):
	global h, w, old_state, old_grid_surf, vignette
	# create grid, cached
	spacing_px =  int(spacing_m * PIXELS_PER_M)
	l: int= ceil(np.hypot(w/2, h/2) * 0.4 / spacing_m) * spacing_m
	if (spacing_m, color, l) != old_state or old_grid_surf is None:
		print("RERENDERING GRID")
		old_state = (spacing_m, color, l)
		old_grid_surf = create_grid_surface(2*l, spacing_px, color)
	grid_surf = old_grid_surf

	# grid
	screen_grid = pygame.surface.Surface((w, h), pygame.SRCALPHA)

	# Calculate grid offset to align with world coordinates
	r = R.from_euler('z', -state.psi + np.pi/2, degrees=False)
	x, y = r.apply([state.x % spacing_m, state.y % spacing_m, 0])[:2]
	rotated_surf: pygame.Surface = pygame.transform.rotate(grid_surf, degrees(-state.psi - np.pi/2))
	screen_grid.blit(rotated_surf, rotated_surf.get_rect(center=(
		w/2 - x * PIXELS_PER_M,
		0.67 * h + y * PIXELS_PER_M
	)).topleft)

	# vignette
	screen_grid.blit(vignette, vignette.get_rect(center=(w/2, 0.67*h)), special_flags=pygame.BLEND_RGBA_MULT)

	screen.blit(screen_grid, (0, 0))


# def create_spline_surface():
# 	surf = pygame.Surface((77 * PIXELS_PER_M, 47 * PIXELS_PER_M), pygame.SRCALPHA)
# 	length = get_center_line_length()
# 	for x in range(int(77 * PIXELS_PER_M)):
# 		for y in range(int(47 * PIXELS_PER_M)):
# 			k = hsv_to_rgb(project(22-x/PIXELS_PER_M, -39+y/PIXELS_PER_M)/length, 1, 1)
# 			surf.set_at((x, y), (int(k[0]*255), int(k[1]*255), int(k[2]*255)))
# 	return surf

# spline_surface = None
# def drawSplintSurface(screen: pygame.Surface, vehicle_state: VehicleState):
# 	global spline_surface	
# 	if spline_surface is None:
# 		spline_surface = create_spline_surface()
# 	rotated_surf: pygame.Surface = pygame.transform.rotate(spline_surface, degrees(-vehicle_state.psi - np.pi/2))
# 	screen.blit(rotated_surf, rotated_surf.get_rect(center=transform(-16.5, -15.5, vehicle_state)))
	

def int_to_color(value: ConeColor) -> str:
	match value:
		case ConeColor.BLUE:
			return "blue"
		case ConeColor.YELLOW:
			return "yellow"
		case _:
			return "white"

def drawTrajectory(screen: pygame.Surface, trajectory: list[VehicleState], vehicle_state: VehicleState, color="#00FF88"):
	"""
	Draws the future states predicted by the controller
	"""
	if len(trajectory) == 0:
		return
	points = [transform(s.x, s.y, vehicle_state) for s in trajectory]
	pygame.draw.lines(screen, color, False, points, round(2 * UI_SCALE))
	for point in points:
		pygame.draw.circle(screen, color, point, 4 * UI_SCALE)

# the ribbon style of the predicted trajectory (TRAJECTORY_RIBBON): a car wide translucent blue band, solid near the car
# and fading out towards the end of the horizon, with a soft glow along its edges
RIBBON_SAMPLES_PER_STEP = 4  # the plan's points are up to ~2 m apart at speed, so smooth between them
RIBBON_FADE_START = 0.25  # fraction of the plan's length after which the band starts fading out
# (width as a multiple of the car's, color, alpha). drawn in order, each replacing the pixels of the one before it, so the
# wide faint layers only show past the edge of the narrower ones: a stepped approximation of a blurred edge
RIBBON_LAYERS = [
	# (2.0, (70, 150, 255), 12),
	# (1.75, (70, 150, 255), 25),
	# (1.5, (70, 150, 255), 45),
	# (1.3, (70, 150, 255), 75),
	(1.12, (60, 140, 255), 120),
	(1.0, (35, 110, 255), 215),
]

def _catmull_rom(points: np.ndarray, samples: int) -> np.ndarray:
	"""a smooth curve through `points` (N, 2): `samples` points per segment, ending at the last point"""
	# repeat the end points, so the curve starts and ends at them
	p = np.vstack([points[:1], points, points[-1:]])
	t = np.linspace(0, 1, samples, endpoint=False)[:, None]
	t2, t3 = t * t, t * t * t
	segments = []
	for i in range(1, len(p) - 2):
		p0, p1, p2, p3 = p[i - 1], p[i], p[i + 1], p[i + 2]
		segments.append(0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (3 * p1 - p0 - 3 * p2 + p3) * t3))
	segments.append(points[-1:])
	return np.vstack(segments)

def _to_screen(xy: np.ndarray, vehicle_state: VehicleState) -> np.ndarray:
	"""transform() for an (N, 2) array of points, as floats"""
	a = -vehicle_state.psi + np.pi / 2
	rel = xy - (vehicle_state.x, vehicle_state.y)
	rotated_x = np.cos(a) * rel[:, 0] - np.sin(a) * rel[:, 1]
	rotated_y = np.sin(a) * rel[:, 0] + np.cos(a) * rel[:, 1]
	return np.column_stack([w / 2 + rotated_x * PIXELS_PER_M, h * 0.67 - rotated_y * PIXELS_PER_M])

def drawTrajectoryRibbon(screen: pygame.Surface, trajectory: list[VehicleState], vehicle_state: VehicleState):
	"""
	Draws the future states predicted by the controller as a band the width of the car, like a driver assistance display
	"""
	if len(trajectory) < 2:
		return
	path = _catmull_rom(np.array([(s.x, s.y) for s in trajectory]), RIBBON_SAMPLES_PER_STEP)
	seg_len = np.hypot(*np.diff(path, axis=0).T)
	length = seg_len.sum()
	if length < 0.1:
		return  # parked: nothing to show
	# offset the path sideways along its normal. a stationary stretch (e.g. the start of a plan from standstill) has no
	# tangent, so it borrows the nearest one before it, or the first one if there is none before it
	tangent = np.gradient(path, axis=0)
	norm = np.hypot(*tangent.T)
	good = norm > 1e-6
	use = np.maximum.accumulate(np.where(good, np.arange(len(path)), -1))
	use[use < 0] = np.argmax(good)
	tangent = tangent[use] / norm[use, None]
	normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
	# 1 near the car, fading to 0 at the end of the horizon (smoothstep, by distance along the path)
	s = np.concatenate([[0.0], np.cumsum(seg_len)]) / length
	f = np.clip((s - RIBBON_FADE_START) / (1 - RIBBON_FADE_START), 0, 1)
	fade = 1 - f * f * (3 - 2 * f)

	# draw onto a surface just big enough for the band, then blend that onto the screen in one go
	layers = []
	for width_scale, color, alpha in RIBBON_LAYERS:
		half_width = width_scale * VEHICLE_WIDTH_M / 2
		left = _to_screen(path + half_width * normal, vehicle_state)
		right = _to_screen(path - half_width * normal, vehicle_state)
		layers.append((left, right, color, alpha))
	corners = np.vstack([np.vstack([l, r]) for l, r, _, _ in layers])
	origin = np.floor(corners.min(axis=0)) - 1
	size = np.ceil(corners.max(axis=0) - origin) + 2
	if size[0] > 4 * w or size[1] > 4 * h:
		return  # a diverged plan: not worth a huge surface
	overlay = pygame.Surface((int(size[0]), int(size[1])), pygame.SRCALPHA)
	for left, right, color, alpha in layers:
		left, right = left - origin, right - origin
		for i in range(len(path) - 1):
			a = round(alpha * (fade[i] + fade[i + 1]) / 2)
			if a > 0:
				pygame.draw.polygon(overlay, (*color, a), (left[i], left[i + 1], right[i + 1], right[i]))
	screen.blit(overlay, origin)

def draw_triangulation(screen: pygame.Surface, vehicle_state: VehicleState):
	cones = get_cones()
	for edge in get_offline_edges():
		v1, v2 = cones[edge.v1()], cones[edge.v2()]
		default_colour = "#676767"
		pygame.draw.line(screen, default_colour,
			transform(v1.x, v1.y, vehicle_state),
			transform(v2.x, v2.y, vehicle_state), 2
		)
	for edge in get_boundary_edges():
		v1, v2 = cones[edge.v1()], cones[edge.v2()]
		default_colour = "#FF0000"
		if v1.c == v2.c:
			match v1.c:
				case ConeColor.BLUE:
					default_colour = "blue"
				case ConeColor.YELLOW:
					default_colour = "yellow"
		pygame.draw.line(screen, default_colour,
			transform(v1.x, v1.y, vehicle_state),
			transform(v2.x, v2.y, vehicle_state), 1
		)

def draw_center_line(screen: pygame.Surface, vehicle_state: VehicleState):
	center_points = get_center_points()
	for point in center_points:
		pygame.draw.circle(screen, "white", transform(point.x, point.y, vehicle_state), 2)
	for i in range(len(center_points)):
		v1, v2 = center_points[i], center_points[(i+1) % len(center_points)] # returns cone objects
		default_colour = "#676767"
		pygame.draw.line(screen, default_colour,
			transform(v1.x, v1.y, vehicle_state),
			transform(v2.x, v2.y, vehicle_state), 2
		)

def draw_spline(screen: pygame.Surface, vehicle_state: VehicleState):
    steps = 100
    dt = get_center_line_length() / steps
    for t in range(steps):
        x1 = spline_t(t * dt)
        x2 = spline_t((t + 1) * dt)
        pygame.draw.line(screen, "#676767",
                         transform(x1[0], x1[1], vehicle_state),
                         transform(x2[0], x2[1], vehicle_state), 2)


def draw_path_projection(screen: pygame.Surface, vehicle_state: VehicleState):
	at_t = project(vehicle_state.x, vehicle_state.y)
	x = spline_t(at_t)
	pygame.draw.circle(screen, "red", transform(x.x, x.y, vehicle_state), 5)

projection_grid_surface: pygame.Surface | None = None
projection_grid_origin = (0.0, 0.0)  # world (x_min, y_max), i.e. the top left corner of the surface
def precompute_projection_grid(spacing_m: float = 0.5, margin_m: float = 5.0, radius_m: float = 0.10):
	"""
	Renders a grid of circles covering the track's bounding box (plus margin) onto a world-aligned surface, each
	coloured by the hue of project(x, y) / center line length, i.e. where that point projects onto the center line.
	project() does a slow global search, so do this once after compute_path() (and after init(), since the surface
	is drawn at PIXELS_PER_M); draw_projection_grid() then only rotates and blits the visible part.
	"""
	global projection_grid_surface, projection_grid_origin
	cones = get_cones()
	length = get_center_line_length()
	if len(cones) == 0 or length <= 0:
		return
	x_min, x_max = min(c.x for c in cones) - margin_m, max(c.x for c in cones) + margin_m
	y_min, y_max = min(c.y for c in cones) - margin_m, max(c.y for c in cones) + margin_m
	surf = pygame.Surface((ceil((x_max - x_min) * PIXELS_PER_M), ceil((y_max - y_min) * PIXELS_PER_M)), pygame.SRCALPHA)
	radius_px = max(1, radius_m * PIXELS_PER_M)
	for x in np.arange(x_min, x_max + spacing_m / 2, spacing_m):
		for y in np.arange(y_min, y_max + spacing_m / 2, spacing_m):
			try:
				t = project(float(x), float(y))
			except RuntimeError:
				continue  # projection did not converge, leave this point blank
			r, g, b = hsv_to_rgb((t / length) % 1.0, 1, 1)
			# surface y points down, world y points up
			pygame.draw.circle(surf, (int(r * 255), int(g * 255), int(b * 255)),
				((x - x_min) * PIXELS_PER_M, (y_max - y) * PIXELS_PER_M), radius_px)
	projection_grid_surface = surf
	projection_grid_origin = (x_min, y_max)

def draw_projection_grid(screen: pygame.Surface, vehicle_state: VehicleState):
	"""
	Draws the surface from precompute_projection_grid() in the vehicle's frame
	"""
	if projection_grid_surface is None:
		precompute_projection_grid()
		if projection_grid_surface is None:
			return
	x_min, y_max = projection_grid_origin
	# only rotate the part of the surface that can land on screen: a square around the car, big enough to cover the
	# screen at any heading (the car sits at (w/2, 0.67h), so the farthest corner is a bottom/top one)
	reach = ceil(np.hypot(w / 2, max(0.67 * h, 0.33 * h)))
	car_px = ((vehicle_state.x - x_min) * PIXELS_PER_M, (y_max - vehicle_state.y) * PIXELS_PER_M)
	crop = pygame.Rect(int(car_px[0]) - reach, int(car_px[1]) - reach, 2 * reach, 2 * reach)
	crop = crop.clip(projection_grid_surface.get_rect())
	if crop.width == 0 or crop.height == 0:
		return
	# world position of the crop's center, which stays the center after rotating
	crop_center_x = x_min + (crop.x + crop.width / 2) / PIXELS_PER_M
	crop_center_y = y_max - (crop.y + crop.height / 2) / PIXELS_PER_M
	rotated = pygame.transform.rotate(projection_grid_surface.subsurface(crop), degrees(-vehicle_state.psi + np.pi / 2))
	screen.blit(rotated, rotated.get_rect(center=transform(crop_center_x, crop_center_y, vehicle_state)))

at_t = None
def render_world(vehicle_state: VehicleState, cones: list[Cone], screen: pygame.Surface, trajectory: list[VehicleState]):
	global w, h, at_t
	w, h = screen.get_width(), screen.get_height()

	# grid for context
	# drawGrid(screen, vehicle_state)
	# drawSplintSurface(screen, vehicle_state)
	# draw_projection_grid(screen, vehicle_state)

	# pygame.draw.circle(screen, "white", transform(0, 0, vehicle_state), 5)

	# draw_triangulation(screen, vehicle_state)
	# draw_center_line(screen, vehicle_state)
	# draw_path_projection(screen, vehicle_state)
	# draw_spline(screen, vehicle_state)

	for cone in cones:
		pygame.draw.circle(
			screen, int_to_color(cone.c),
			transform(cone.x, cone.y, vehicle_state), 0.2 * PIXELS_PER_M
		)

	# DRAW PREDICTED TRAJECTORY
	if TRAJECTORY_RIBBON:
		drawTrajectoryRibbon(screen, trajectory, vehicle_state)
	else:
		drawTrajectory(screen, trajectory, vehicle_state)

	car_rotated = pygame.transform.rotate(car,-90)
	scale_factor = VEHICLE_WIDTH_M / car_rotated.get_width() * PIXELS_PER_M
	car_scaled = pygame.transform.scale(car_rotated, (
		car_rotated.get_width() * scale_factor, car_rotated.get_height() * scale_factor
	))
	car_rect = car_scaled.get_rect(center=transform(vehicle_state.x, vehicle_state.y, vehicle_state))
	screen.blit(car_scaled, car_rect)