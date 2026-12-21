
import FreeCAD as App
import Part
import math
from FreeCAD import Vector

# ============================================================
# 1. PARAMETERS (mm)
# ============================================================

L = 6000.0
W = 3000.0
H = 2000.0
ANGLE_DEG = 45.0

TARGET_RAFTER_STEP = 700.0
END_ALLOWANCE = 105.0

RAFTER_WIDTH = 50.0
RAFTER_HEIGHT = 76.5

EAVES_DEPTH = 77.5
EAVES_HEIGHT = 127.5

RIDGE_DEPTH = 38.0
RIDGE_HEIGHT = 122.25

STEEL_SECTION_WIDTH = 80.0
STEEL_SECTION_DEPTH = 40.0
STEEL_BOTTOM_Z = -15.0
STEEL_OUTER_OFFSET = 105.5
STEEL_GAP_TO_RAFTER = 10.0

MAX_STEEL_SUPPORT_STEP = 3000.0
MAX_END_TO_SUPPORT = 1500.0

RAFTER_COLOR = (0.78, 0.64, 0.42)
PROFILE_COLOR = (0.72, 0.75, 0.78)
STEEL_COLOR = (0.35, 0.38, 0.42)

TOL = 1e-7

# ============================================================
# 2. VALIDATE PARAMETERS AND CALCULATE RAFTER GRID
# ============================================================

if L <= 0 or W <= 0 or H <= 0:
    raise ValueError("L, W and H must be positive.")

if TARGET_RAFTER_STEP <= 0:
    raise ValueError("TARGET_RAFTER_STEP must be positive.")

if not 5.0 <= ANGLE_DEG <= 50.0:
    raise ValueError("Roof angle must be between 5 and 50 degrees.")

if L <= 2.0 * END_ALLOWANCE:
    raise ValueError("Length is too short for the end allowances.")

alpha = math.radians(ANGLE_DEG)
sin_a = math.sin(alpha)
cos_a = math.cos(alpha)
tan_a = math.tan(alpha)

usable_length = L - 2.0 * END_ALLOWANCE
interval_count = math.ceil(usable_length / TARGET_RAFTER_STEP)
rafter_step = round(usable_length / interval_count)

if rafter_step > TARGET_RAFTER_STEP:
    raise ValueError("Calculated rafter step exceeds target maximum.")

rafter_count = interval_count + 1
first_x = -rafter_step * interval_count / 2.0

rafter_xs = [
    first_x + i * rafter_step
    for i in range(rafter_count)
]

# ============================================================
# 3. ROOF GEOMETRY
# ============================================================

y1 = -W / 2.0 + 35.0 - 17.5 * sin_a
z1 = H + 137.5 + 17.5 * cos_a

y2 = -16.0 + 7.0 * sin_a
z2 = z1 + (y2 - y1) * tan_a

S = (y2 - y1) / cos_a
rafter_length = S + 52.5 - 4.75

y_bottom = y1 - 52.5 * cos_a
z_bottom = z1 - 52.5 * sin_a

y_top = y2 - 4.75 * cos_a
z_top = z2 - 4.75 * sin_a

z_ridge_pivot = z2 + 7.0 * cos_a
z_ridge_bottom = z_ridge_pivot - 6.82
z_ridge_top = z_ridge_pivot + 115.43

def left_roof_z(y):
    return z_bottom + (y - y_bottom) * tan_a

def right_roof_z(y):
    return z_bottom + (-y - y_bottom) * tan_a

def left_steel_top_z(y):
    return left_roof_z(y) - STEEL_GAP_TO_RAFTER / cos_a

def right_steel_top_z(y):
    return right_roof_z(y) - STEEL_GAP_TO_RAFTER / cos_a

# ============================================================
# 4. SUPPORT STATION SELECTION
#
# Hard requirements:
# - no support at either end-rafter station;
# - support stations must be existing rafter stations;
# - distance between supports <= MAX_STEEL_SUPPORT_STEP;
# - distance from each greenhouse end to nearest support
#   <= MAX_END_TO_SUPPORT.
#
# Soft preference:
# - maximize symmetry about X = 0.
# - if symmetry scores tie, use fewer supports.
#
# All feasible station combinations are evaluated. This is
# intended for the normal greenhouse rafter grid.
# ============================================================



def choose_support_indices(xs, length, max_step, max_end):
    """
    Efficient support selection.

    Hard constraints:
    - never use either end-rafter station;
    - all supports coincide with rafter stations;
    - support spacing <= max_step;
    - distance from both ends <= max_end.

    Preference:
    - use the fewest supports;
    - among equally short layouts, prefer symmetry around X = 0.
    """
    tol = 1e-7

    if len(xs) < 3:
        raise ValueError("At least three rafter stations are required.")

    left_end = -length / 2.0
    right_end = length / 2.0

    # Exclude the two end rafters.
    candidates = list(xs[1:-1])
    n = len(candidates)

    first_allowed = [
        i for i, x in enumerate(candidates)
        if x - left_end <= max_end + tol
    ]

    last_allowed = [
        i for i, x in enumerate(candidates)
        if right_end - x <= max_end + tol
    ]

    if not first_allowed or not last_allowed:
        raise ValueError(
            "No interior rafter stations satisfy the end-distance limit."
        )

    # Each state stores only paths with the minimum number of supports
    # reaching that station. This avoids exponential enumeration.
    best_count = [float("inf")] * n
    best_paths = [[] for _ in range(n)]

    for i in first_allowed:
        best_count[i] = 1
        best_paths[i] = [[i]]

    for j in range(n):
        if not best_paths[j]:
            continue

        for k in range(j + 1, n):
            if candidates[k] - candidates[j] > max_step + tol:
                break

            new_count = best_count[j] + 1

            if new_count > best_count[k]:
                continue

            new_paths = [
                path + [k]
                for path in best_paths[j]
            ]

            if new_count < best_count[k]:
                best_count[k] = new_count
                best_paths[k] = new_paths
            else:
                best_paths[k].extend(new_paths)

    feasible_paths = []

    for i in last_allowed:
        if not best_paths[i]:
            continue

        for path in best_paths[i]:
            positions = [candidates[j] for j in path]

            if positions[0] - left_end > max_end + tol:
                continue

            if right_end - positions[-1] > max_end + tol:
                continue

            # Score symmetry by comparing every position with its mirror.
            remaining = list(positions)
            symmetry_error = 0.0

            while remaining:
                x = remaining.pop(0)

                if abs(x) <= tol:
                    continue

                if not remaining:
                    symmetry_error += abs(x)
                    break

                target = -x
                nearest = min(
                    range(len(remaining)),
                    key=lambda j: abs(remaining[j] - target)
                )

                mirror_x = remaining[nearest]

                if abs(mirror_x - target) <= tol:
                    remaining.pop(nearest)
                else:
                    symmetry_error += abs(x)

            end_error = abs(
                (positions[0] - left_end)
                - (right_end - positions[-1])
            )

            feasible_paths.append((
                symmetry_error,
                end_error,
                tuple(positions)
            ))

    if not feasible_paths:
        raise ValueError(
            "No support layout satisfies all hard constraints. "
            "Check the rafter grid and support limits."
        )

    feasible_paths.sort(key=lambda item: (
        item[0], item[1], item[2]
    ))

    return list(feasible_paths[0][2])


support_xs = choose_support_indices(
    rafter_xs,
    L,
    MAX_STEEL_SUPPORT_STEP,
    MAX_END_TO_SUPPORT
)

# ============================================================
# 5. GEOMETRY HELPERS
# ============================================================

def prism_from_yz(x_start, x_width, points_yz):
    points = [
        Vector(x_start, y, z)
        for y, z in points_yz
    ]

    if len(points) < 3:
        raise ValueError("Polygon needs at least three points.")

    wire = Part.makePolygon(points + [points[0]])
    face = Part.Face(wire)

    return face.extrude(Vector(x_width, 0, 0))

def box_at(x, y, z, dx, dy, dz):
    return Part.makeBox(
        dx, dy, dz,
        Vector(x, y, z)
    )

def clip_polygon_y(points, boundary, keep_less):
    """Clip a polygon in the YZ plane against Y = boundary."""

    if not points:
        return []

    def inside(p):
        if keep_less:
            return p[0] <= boundary + TOL
        return p[0] >= boundary - TOL

    def intersection(a, b):
        dy = b[0] - a[0]

        if abs(dy) < 1e-12:
            return (boundary, a[1])

        t = (boundary - a[0]) / dy
        return (
            boundary,
            a[1] + t * (b[1] - a[1])
        )

    result = []
    previous = points[-1]
    previous_inside = inside(previous)

    for current in points:
        current_inside = inside(current)

        if current_inside:
            if not previous_inside:
                result.append(intersection(previous, current))

            result.append(current)

        elif previous_inside:
            result.append(intersection(previous, current))

        previous = current
        previous_inside = current_inside

    clean = []

    for p in result:
        if not clean or (
            abs(p[0] - clean[-1][0]) > TOL
            or abs(p[1] - clean[-1][1]) > TOL
        ):
            clean.append(p)

    if len(clean) > 1 and (
        abs(clean[0][0] - clean[-1][0]) < TOL
        and abs(clean[0][1] - clean[-1][1]) < TOL
    ):
        clean.pop()

    return clean

def add_feature(group, name, label, shape, color):
    obj = doc.addObject("PartDesign::Feature", name)
    obj.Label = label
    obj.Shape = shape

    obj.ViewObject.ShapeColor = color
    obj.ViewObject.LineColor = (0.15, 0.15, 0.15)

    group.addObject(obj)
    return obj

# ============================================================
# 6. CREATE DOCUMENT AND GROUPS
# ============================================================

doc = App.newDocument("Greenhouse_Test")

group_rafters = doc.addObject(
    "App::DocumentObjectGroup", "Rafters"
)
group_rafters.Label = "Стропила"

group_eaves = doc.addObject(
    "App::DocumentObjectGroup", "Eaves"
)
group_eaves.Label = "Нижняя обвязка"

group_ridge = doc.addObject(
    "App::DocumentObjectGroup", "Ridge"
)
group_ridge.Label = "Коньковый профиль"

group_steel = doc.addObject(
    "App::DocumentObjectGroup", "SteelSupports"
)
group_steel.Label = "Стальные поперечные опоры"

# ============================================================
# 7. RAFTERS
# ============================================================

left_rafter_profile = [
    (y_bottom, z_bottom),
    (y_top, z_top),
    (
        y_top - RAFTER_HEIGHT * sin_a,
        z_top + RAFTER_HEIGHT * cos_a
    ),
    (
        y_bottom - RAFTER_HEIGHT * sin_a,
        z_bottom + RAFTER_HEIGHT * cos_a
    )
]

right_rafter_profile = [
    (-y, z) for y, z in left_rafter_profile
]
right_rafter_profile.reverse()

for i, x_center in enumerate(rafter_xs):
    x_start = x_center - RAFTER_WIDTH / 2.0

    left_shape = prism_from_yz(
        x_start, RAFTER_WIDTH, left_rafter_profile
    )

    right_shape = prism_from_yz(
        x_start, RAFTER_WIDTH, right_rafter_profile
    )

    add_feature(
        group_rafters,
        "Rafter_L_{:03d}".format(i + 1),
        "Стропило левое {:03d}".format(i + 1),
        left_shape,
        RAFTER_COLOR
    )

    add_feature(
        group_rafters,
        "Rafter_R_{:03d}".format(i + 1),
        "Стропило правое {:03d}".format(i + 1),
        right_shape,
        RAFTER_COLOR
    )

# ============================================================
# 8. EAVES PROFILES
# ============================================================

left_eaves = box_at(
    -L / 2.0,
    -W / 2.0 + 25.0,
    H,
    L,
    EAVES_DEPTH,
    EAVES_HEIGHT
)

right_eaves = box_at(
    -L / 2.0,
    W / 2.0 - 25.0 - EAVES_DEPTH,
    H,
    L,
    EAVES_DEPTH,
    EAVES_HEIGHT
)

add_feature(
    group_eaves,
    "Eaves_L",
    "Нижняя обвязка левая",
    left_eaves,
    PROFILE_COLOR
)

add_feature(
    group_eaves,
    "Eaves_R",
    "Нижняя обвязка правая",
    right_eaves,
    PROFILE_COLOR
)

# ============================================================
# 9. RIDGE PROFILE
# ============================================================

ridge_shape = box_at(
    -L / 2.0,
    -RIDGE_DEPTH / 2.0,
    z_ridge_bottom,
    L,
    RIDGE_DEPTH,
    RIDGE_HEIGHT
)

add_feature(
    group_ridge,
    "RidgeProfile",
    "Коньковый профиль",
    ridge_shape,
    PROFILE_COLOR
)

# ============================================================
# 10. STEEL SUPPORTS
#
# Support X positions are a selected subset of rafter stations.
# Inclined members are mitered against each other at Y = 0.
# No lower horizontal cross-member is created.
# ============================================================

steel_x_width = STEEL_SECTION_DEPTH
steel_normal = STEEL_SECTION_WIDTH

for i, x_center in enumerate(support_xs):
    x_start = x_center - steel_x_width / 2.0

    # LEFT VERTICAL POST
    left_outer_y = -W / 2.0 + STEEL_OUTER_OFFSET
    left_inner_y = left_outer_y + steel_normal

    left_post_profile = [
        (left_outer_y, STEEL_BOTTOM_Z),
        (left_inner_y, STEEL_BOTTOM_Z),
        (
            left_inner_y,
            left_steel_top_z(left_inner_y)
        ),
        (
            left_outer_y,
            left_steel_top_z(left_outer_y)
        )
    ]

    left_post = prism_from_yz(
        x_start, steel_x_width, left_post_profile
    )

    # LEFT INCLINED MEMBER
    left_beam_profile = [
        (
            left_outer_y,
            left_steel_top_z(left_outer_y)
        ),
        (
            0.0,
            left_steel_top_z(0.0)
        ),
        (
            steel_normal * sin_a,
            left_steel_top_z(0.0)
            - steel_normal * cos_a
        ),
        (
            left_outer_y + steel_normal * sin_a,
            left_steel_top_z(left_outer_y)
            - steel_normal * cos_a
        )
    ]

    left_beam_profile = clip_polygon_y(
        left_beam_profile, 0.0, True
    )

    left_beam = prism_from_yz(
        x_start, steel_x_width, left_beam_profile
    )

    # RIGHT VERTICAL POST
    right_outer_y = W / 2.0 - STEEL_OUTER_OFFSET
    right_inner_y = right_outer_y - steel_normal

    right_post_profile = [
        (right_inner_y, STEEL_BOTTOM_Z),
        (right_outer_y, STEEL_BOTTOM_Z),
        (
            right_outer_y,
            right_steel_top_z(right_outer_y)
        ),
        (
            right_inner_y,
            right_steel_top_z(right_inner_y)
        )
    ]

    right_post = prism_from_yz(
        x_start, steel_x_width, right_post_profile
    )

    # RIGHT INCLINED MEMBER
    right_beam_profile = [
        (
            right_outer_y,
            right_steel_top_z(right_outer_y)
        ),
        (
            0.0,
            right_steel_top_z(0.0)
        ),
        (
            -steel_normal * sin_a,
            right_steel_top_z(0.0)
            - steel_normal * cos_a
        ),
        (
            right_outer_y - steel_normal * sin_a,
            right_steel_top_z(right_outer_y)
            - steel_normal * cos_a
        )
    ]

    right_beam_profile = clip_polygon_y(
        right_beam_profile, 0.0, False
    )

    right_beam = prism_from_yz(
        x_start, steel_x_width, right_beam_profile
    )

    left_support = left_post.fuse(left_beam)
    right_support = right_post.fuse(right_beam)

    try:
        left_support = left_support.removeSplitter()
    except Exception:
        pass

    try:
        right_support = right_support.removeSplitter()
    except Exception:
        pass

    support_shape = Part.makeCompound([
        left_support,
        right_support
    ])

    add_feature(
        group_steel,
        "SteelSupport_{:03d}".format(i + 1),
        "Стальная поперечная опора {:03d}".format(i + 1),
        support_shape,
        STEEL_COLOR
    )

# ============================================================
# 11. REPORT AND VIEW
# ============================================================

doc.recompute()

print("==========================================")
print("Greenhouse test model created")
print("Length: {:.1f} mm".format(L))
print("Width: {:.1f} mm".format(W))
print("Roof angle: {:.1f} deg".format(ANGLE_DEG))
print("Rafter width along X: {:.1f} mm".format(RAFTER_WIDTH))
print("Rafter count per slope: {}".format(rafter_count))
print("Actual rafter step: {:.1f} mm".format(rafter_step))
print("Steel support count: {}".format(len(support_xs)))
print("Steel support X coordinates:")

for x in support_xs:
    print("  X = {:.1f} mm".format(x))

print("Support distances:")
for j in range(len(support_xs) - 1):
    print(
        "  {:.1f} mm".format(
            support_xs[j + 1] - support_xs[j]
        )
    )

print(
    "Left end distance: {:.1f} mm".format(
        support_xs[0] + L / 2.0
    )
)

print(
    "Right end distance: {:.1f} mm".format(
        L / 2.0 - support_xs[-1]
    )
)

print("==========================================")

Gui.activeDocument().activeView().viewAxonometric()
Gui.activeDocument().activeView().fitAll()
