import FreeCAD as App
import FreeCADGui as Gui
import Part
import math
from FreeCAD import Vector

# ============================================================
# 1. ПАРАМЕТРЫ
# ============================================================

L = 6000.0
W = 3000.0
H = 2000.0
ANGLE_DEG = 45.0

TARGET_RAFTER_STEP = 700.0
END_ALLOWANCE = 105.0

# Стропила
RAFTER_WIDTH = 50.0
RAFTER_HEIGHT = 76.5

# Нижняя обвязка
EAVES_DEPTH = 77.5
EAVES_HEIGHT = 127.5

# Коньковый профиль
RIDGE_DEPTH = 38.0
RIDGE_HEIGHT = 122.25

# Стальные опоры
STEEL_SECTION_WIDTH = 80.0
STEEL_SECTION_DEPTH = 40.0
STEEL_BOTTOM_Z = -15.0
STEEL_OUTER_OFFSET = 105.5
STEEL_GAP_TO_RAFTER = 10.0

MAX_STEEL_SUPPORT_STEP = 3000.0
MAX_END_TO_SUPPORT = 1500.0

TOL = 1e-7

RAFTER_COLOR = (0.78, 0.64, 0.42)
PROFILE_COLOR = (0.72, 0.75, 0.78)
STEEL_COLOR = (0.35, 0.38, 0.42)

# ============================================================
# 2. ПРОВЕРКА ИСХОДНЫХ ДАННЫХ
# ============================================================

if L <= 0 or W <= 0 or H <= 0:
    raise ValueError("L, W и H должны быть положительными.")

if TARGET_RAFTER_STEP <= 0:
    raise ValueError("Шаг стропил должен быть положительным.")

if not 5.0 <= ANGLE_DEG <= 50.0:
    raise ValueError("Угол кровли должен быть от 5 до 50 градусов.")

if L <= 2.0 * END_ALLOWANCE:
    raise ValueError("Длина теплицы слишком мала.")

alpha = math.radians(ANGLE_DEG)
sin_a = math.sin(alpha)
cos_a = math.cos(alpha)
tan_a = math.tan(alpha)

# ============================================================
# 3. СЕТКА СТРОПИЛ
# ============================================================

usable_length = L - 2.0 * END_ALLOWANCE
interval_count = math.ceil(usable_length / TARGET_RAFTER_STEP)

# Округление сохраняет равномерный шаг, не превышающий заданный.
rafter_step = round(usable_length / interval_count)

if rafter_step > TARGET_RAFTER_STEP:
    raise ValueError("Расчётный шаг стропил превышает заданный.")

rafter_count = interval_count + 1
first_x = -rafter_step * interval_count / 2.0

rafter_xs = [
    first_x + i * rafter_step
    for i in range(rafter_count)
]

# ============================================================
# 4. ГЕОМЕТРИЯ КРОВЛИ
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

def left_roof_z(y):
    return z_bottom + (y - y_bottom) * tan_a

def right_roof_z(y):
    return z_bottom + (-y - y_bottom) * tan_a

def left_steel_top_z(y):
    return left_roof_z(y) - STEEL_GAP_TO_RAFTER / cos_a

def right_steel_top_z(y):
    return right_roof_z(y) - STEEL_GAP_TO_RAFTER / cos_a

# ============================================================
# 5. СИММЕТРИЧНЫЙ ВЫБОР ПОЗИЦИЙ ОПОР
#
# Жёсткие ограничения:
# - крайние стропила не использовать для опор;
# - опоры размещать только на осях стропил;
# - шаг между соседними опорами <= MAX_STEEL_SUPPORT_STEP;
# - расстояние от каждого торца до ближайшей опоры
#   <= MAX_END_TO_SUPPORT.
#
# Приоритеты выбора:
# 1. Минимальное количество опор.
# 2. Максимальная симметрия относительно X = 0.
# 3. Минимальная разница отступов от торцов.
# 4. При полном равенстве — лексикографически первый вариант.
# ============================================================

def choose_support_indices(xs, length, max_step, max_end):
    tol = 1e-7

    if len(xs) < 3:
        raise ValueError(
            "Для размещения опор требуется минимум три оси стропил."
        )

    left_end = -length / 2.0
    right_end = length / 2.0

    # Исключаем два крайних стропила.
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
            "Нет внутренних осей стропил, удовлетворяющих "
            "ограничению по расстоянию от торцов."
        )

    # Динамическое программирование:
    # для каждой оси храним все пути с минимальным числом опор,
    # заканчивающиеся на этой оси.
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

            # Ошибка симметрии:
            # для каждой опоры ищем парную на координате -X.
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

            # Сравниваем расстояния от торцов до крайних опор.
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
            "Не удалось разместить опоры при заданных ограничениях. "
            "Проверьте длину, шаг стропил и допустимые расстояния."
        )

    # Варианты с минимальным числом опор уже отобраны DP.
    feasible_paths.sort(
        key=lambda item: (
            item[0],
            item[1],
            item[2]
        )
    )

    return list(feasible_paths[0][2])


support_xs = choose_support_indices(
    rafter_xs,
    L,
    MAX_STEEL_SUPPORT_STEP,
    MAX_END_TO_SUPPORT
)

# ============================================================
# 6. ГЕОМЕТРИЧЕСКИЕ ФУНКЦИИ
# ============================================================

def prism_from_yz(x_start, x_width, points_yz):
    """Выдавливает профиль из плоскости Y-Z вдоль оси X."""

    if len(points_yz) < 3:
        raise ValueError("Профиль содержит менее трёх точек.")

    points = [
        Vector(x_start, y, z)
        for y, z in points_yz
    ]

    wire = Part.makePolygon(points + [points[0]])
    face = Part.Face(wire)
    shape = face.extrude(Vector(x_width, 0, 0))

    if shape.isNull() or not shape.isValid():
        raise ValueError("Создана некорректная геометрия призмы.")

    return shape


def box_at(x, y, z, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, Vector(x, y, z))


def clip_polygon(points, inside, intersection):
    """Обрезает двумерный полигон по заданному условию."""

    if not points:
        return []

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

    if len(clean) > 1:
        if (
            abs(clean[0][0] - clean[-1][0]) < TOL
            and abs(clean[0][1] - clean[-1][1]) < TOL
        ):
            clean.pop()

    return clean


def clip_polygon_u(points, boundary, keep_less=True):
    """Обрезает профиль (u,z) вертикальной линией u=boundary."""

    def inside(p):
        if keep_less:
            return p[0] <= boundary + TOL
        return p[0] >= boundary - TOL

    def intersection(a, b):
        du = b[0] - a[0]

        if abs(du) < 1e-12:
            return (boundary, a[1])

        t = (boundary - a[0]) / du

        return (
            boundary,
            a[1] + t * (b[1] - a[1])
        )

    return clip_polygon(points, inside, intersection)


def clip_polygon_miter(points, line_point, line_slope, keep_positive):
    """
    Обрезает профиль (u,z) общей линией реза:
        z = z0 + line_slope * (u - u0)
    """

    u0, z0 = line_point

    def signed(p):
        return p[1] - (
            z0 + line_slope * (p[0] - u0)
        )

    def inside(p):
        value = signed(p)

        if keep_positive:
            return value >= -TOL

        return value <= TOL

    def intersection(a, b):
        sa = signed(a)
        sb = signed(b)
        denom = sa - sb

        if abs(denom) < 1e-12:
            return a

        t = sa / denom

        return (
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1])
        )

    return clip_polygon(points, inside, intersection)


def polygon_center(points):
    return (
        sum(p[0] for p in points) / len(points),
        sum(p[1] for p in points) / len(points)
    )


def signed_to_miter(point, line_point, line_slope):
    u0, z0 = line_point
    return point[1] - (
        z0 + line_slope * (point[0] - u0)
    )


def local_to_global_yz(points, side):
    """u направлена от карниза к коньку на обеих сторонах."""

    if side == "L":
        return [
            (-W / 2.0 + u, z)
            for u, z in points
        ]

    return [
        (W / 2.0 - u, z)
        for u, z in points
    ]


def add_feature(group, name, label, shape, color):
    obj = doc.addObject("PartDesign::Feature", name)
    obj.Label = label
    obj.Shape = shape
    obj.ViewObject.ShapeColor = color
    obj.ViewObject.LineColor = (0.15, 0.15, 0.15)
    group.addObject(obj)
    return obj

# ============================================================
# 7. ДОКУМЕНТ И ГРУППЫ
# ============================================================

# При повторном запуске не удаляем предыдущий документ
# автоматически, чтобы случайно не потерять работу.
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
# 8. СТРОПИЛА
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
    (-y, z)
    for y, z in left_rafter_profile
]
right_rafter_profile.reverse()

for i, x_center in enumerate(rafter_xs):
    x_start = x_center - RAFTER_WIDTH / 2.0

    left_shape = prism_from_yz(
        x_start,
        RAFTER_WIDTH,
        left_rafter_profile
    )

    right_shape = prism_from_yz(
        x_start,
        RAFTER_WIDTH,
        right_rafter_profile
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
# 9. НИЖНЯЯ ОБВЯЗКА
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
# 10. КОНЬКОВЫЙ ПРОФИЛЬ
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
# 11. СТАЛЬНЫЕ ОПОРЫ
#
# Для каждой опоры создаются четыре независимых объекта:
# - левая вертикальная стойка;
# - левая наклонная балка;
# - правая вертикальная стойка;
# - правая наклонная балка.
#
# Стойка и наклонная балка обрезаются по общей линии.
# Объединения деталей через fuse() не выполняется.
# ============================================================

steel_x_width = STEEL_SECTION_DEPTH
steel_width = STEEL_SECTION_WIDTH

# Линия реза — биссектриса между вертикальной стойкой
# и наклонной балкой в поперечном сечении.
miter_slope = math.tan(
    (alpha - math.pi / 2.0) / 2.0
)

for i, x_center in enumerate(support_xs):
    x_start = x_center - steel_x_width / 2.0

    for side in ("L", "R"):

        u_outer = STEEL_OUTER_OFFSET
        u_inner = u_outer + steel_width
        u_center = (u_outer + u_inner) / 2.0

        def global_y(u):
            if side == "L":
                return -W / 2.0 + u
            return W / 2.0 - u

        def roof_z_local(u):
            y = global_y(u)

            if side == "L":
                return left_steel_top_z(y)

            return right_steel_top_z(y)

        # Верхняя грань наклонной балки отстоит от кровли
        # на заданный зазор по нормали к скату.
        z_miter = (
            roof_z_local(u_center)
            - steel_width / (2.0 * cos_a)
        )

        miter_point = (u_center, z_miter)

        # ----------------------------------------------------
        # 11.1. Вертикальная стойка — исходный профиль
        # ----------------------------------------------------

        roof_at_post = max(
            roof_z_local(u_outer),
            roof_z_local(u_inner)
        )

        post_top = roof_at_post + 300.0

        post_profile = [
            (u_outer, STEEL_BOTTOM_Z),
            (u_inner, STEEL_BOTTOM_Z),
            (u_inner, post_top),
            (u_outer, post_top)
        ]

        # ----------------------------------------------------
        # 11.2. Наклонная балка — исходный профиль
        # ----------------------------------------------------

        u_ridge = W / 2.0

        beam_top_start_z = roof_z_local(0.0)
        beam_top_end_z = roof_z_local(u_ridge)

        beam_profile = [
            (0.0, beam_top_start_z),
            (u_ridge, beam_top_end_z),
            (
                u_ridge + steel_width * sin_a,
                beam_top_end_z - steel_width * cos_a
            ),
            (
                steel_width * sin_a,
                beam_top_start_z - steel_width * cos_a
            )
        ]

        # Отсекаем профиль балки на оси конька.
        beam_profile = clip_polygon_u(
            beam_profile,
            u_ridge,
            keep_less=True
        )

        # ----------------------------------------------------
        # 11.3. Общий рез на ус
        # ----------------------------------------------------

        post_center = polygon_center(post_profile)
        beam_center = polygon_center(beam_profile)

        post_side = signed_to_miter(
            post_center,
            miter_point,
            miter_slope
        )

        beam_side = signed_to_miter(
            beam_center,
            miter_point,
            miter_slope
        )

        post_keep_positive = post_side >= 0.0
        beam_keep_positive = beam_side >= 0.0

        # У деталей должны остаться противоположные стороны
        # общей линии реза.
        if post_keep_positive == beam_keep_positive:
            raise ValueError(
                "Не удалось определить стороны реза на ус: "
                "опора {}, сторона {}.".format(i + 1, side)
            )

        post_profile = clip_polygon_miter(
            post_profile,
            miter_point,
            miter_slope,
            post_keep_positive
        )

        beam_profile = clip_polygon_miter(
            beam_profile,
            miter_point,
            miter_slope,
            beam_keep_positive
        )

        if len(post_profile) < 3 or len(beam_profile) < 3:
            raise ValueError(
                "После реза на ус получен некорректный профиль "
                "опоры {}.".format(i + 1)
            )

        post_profile_yz = local_to_global_yz(
            post_profile, side
        )

        beam_profile_yz = local_to_global_yz(
            beam_profile, side
        )

        post_shape = prism_from_yz(
            x_start,
            steel_x_width,
            post_profile_yz
        )

        beam_shape = prism_from_yz(
            x_start,
            steel_x_width,
            beam_profile_yz
        )

        side_label = (
            "левая" if side == "L" else "правая"
        )

        # Каждая деталь добавляется отдельно.
        add_feature(
            group_steel,
            "SteelPost_{}_{}".format(side, i + 1),
            "Стойка {} опоры {:03d}".format(
                side_label, i + 1
            ),
            post_shape,
            STEEL_COLOR
        )

        add_feature(
            group_steel,
            "SteelBeam_{}_{}".format(side, i + 1),
            "Наклонная балка {} опоры {:03d}".format(
                side_label, i + 1
            ),
            beam_shape,
            STEEL_COLOR
        )

# ============================================================
# 12. ПЕРЕСЧЁТ И ОТОБРАЖЕНИЕ
# ============================================================

doc.recompute()

print("")
print("==============================================")
print("Тестовая модель теплицы создана.")
print("==============================================")
print("Длина теплицы: {:.1f} мм".format(L))
print("Ширина теплицы: {:.1f} мм".format(W))
print("Угол кровли: {:.1f} град.".format(ANGLE_DEG))
print("Количество стропил на каждом скате: {}".format(rafter_count))
print("Шаг стропил: {:.1f} мм".format(rafter_step))
print("Количество поперечных опор: {}".format(len(support_xs)))
print("Координаты опор:")

for x in support_xs:
    print("  X = {:.1f} мм".format(x))

print("Стойки и наклонные балки — отдельные объекты.")
print("Рамы не создавались.")
print("==============================================")

Gui.activeDocument().activeView().viewAxonometric()
Gui.activeDocument().activeView().fitAll()