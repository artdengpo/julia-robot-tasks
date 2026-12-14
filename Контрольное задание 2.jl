"""
Решения контрольного задания 2.

Файл подключается командой `include("Контрольное задание 2.jl")`.
Функции доступны в модуле `ControlAssignment2`, например:
`ControlAssignment2.task1_1!(robot, (10, 20))`.

Для задач 4.2 и 4.3 размер крупной клетки `N` задаётся явно, так как в PDF
значение этого параметра не указано.
"""
module ControlAssignment2

using HorizonSideRobots
import HorizonSideRobots: move!, isborder, ismarker, putmarker!

const DIRS = (Nord, West, Sud, Ost)
const DELTA = ((0, 1), (-1, 0), (0, -1), (1, 0))

inverse(s::HorizonSide) = HorizonSide(mod(Int(s) + 2, 4))
left(s::HorizonSide) = HorizonSide(mod(Int(s) + 1, 4))
right(s::HorizonSide) = HorizonSide(mod(Int(s) + 3, 4))

"""Задаёт направление прямой как пару последовательных сторон горизонта."""
struct AngleSide
    sides::NTuple{2,HorizonSide}
    function AngleSide(sides::NTuple{2,HorizonSide})
        a, b = sides
        iseven(Int(a) - Int(b)) && throw(ArgumentError("Стороны должны быть ортогональны"))
        new(sides)
    end
end
AngleSide(a::HorizonSide, b::HorizonSide) = AngleSide((a, b))
(s::AngleSide)() = s.sides
inverse(s::AngleSide) = AngleSide((inverse(s.sides[1]), inverse(s.sides[2])))
move!(r, s::AngleSide) = (move!(r, s.sides[1]); move!(r, s.sides[2]); nothing)
isborder(r, s::AngleSide) = isborder(r, s.sides[1]) || isborder(r, s.sides[2])

"""
    trace_kross!(robot, directions)

Обходит лучи прямого или диагонального креста и возвращает робота в центр.
`directions` содержит `HorizonSide` и/или `AngleSide`.
ДАНО: робот стоит в произвольной клетке прямоугольного поля без препятствий
на лучах. РЕЗУЛЬТАТ: робот возвращён в исходную клетку.
"""
function trace_kross!(robot, directions)
    for side in directions
        n = 0
        while !isborder(robot, side)
            move!(robot, side)
            n += 1
        end
        for _ in 1:n
            move!(robot, inverse(side))
        end
    end
    return nothing
end

abstract type AbstractCrossRobot{R} end

"""Робот-обёртка, маркирующий пройденные клетки с температурой в интервале."""
struct RangeMarkerRobot{R} <: AbstractCrossRobot{R}
    robot::R
    interval::NTuple{2,Int}
end
function move!(r::RangeMarkerRobot, s)
    move!(r.robot, s)
    lo, hi = r.interval
    lo <= temperature(r.robot) <= hi && putmarker!(r.robot)
    return nothing
end
isborder(r::RangeMarkerRobot, s) = isborder(r.robot, s)
ismarker(r::RangeMarkerRobot) = ismarker(r.robot)
putmarker!(r::RangeMarkerRobot) = putmarker!(r.robot)

"""Обёртка для накопления температур помеченных клеток на лучах."""
mutable struct MeanRobot{R} <: AbstractCrossRobot{R}
    robot::R
    total::Float64
    count::Int
end
MeanRobot(robot) = MeanRobot(robot, 0.0, 0)
function move!(r::MeanRobot, s)
    move!(r.robot, s)
    if ismarker(r.robot)
        r.total += temperature(r.robot)
        r.count += 1
    end
    return nothing
end
isborder(r::MeanRobot, s) = isborder(r.robot, s)
ismarker(r::MeanRobot) = ismarker(r.robot)
putmarker!(r::MeanRobot) = putmarker!(r.robot)

"""Обёртка для поиска минимальной и максимальной температуры на лучах."""
mutable struct MinMaxRobot{R} <: AbstractCrossRobot{R}
    robot::R
    minimum::Union{Nothing,Float64}
    maximum::Union{Nothing,Float64}
end
MinMaxRobot(robot) = MinMaxRobot(robot, nothing, nothing)
function move!(r::MinMaxRobot, s)
    move!(r.robot, s)
    t = Float64(temperature(r.robot))
    r.minimum = r.minimum === nothing ? t : min(r.minimum, t)
    r.maximum = r.maximum === nothing ? t : max(r.maximum, t)
    return nothing
end
isborder(r::MinMaxRobot, s) = isborder(r.robot, s)
ismarker(r::MinMaxRobot) = ismarker(r.robot)
putmarker!(r::MinMaxRobot) = putmarker!(r.robot)

"""
    task1_1!(robot, interval; directions=DIRS)

Маркирует клетки лучей креста, температура которых входит в закрытый интервал.
ДАНО: поле без препятствий на лучах и `(нижняя_граница, верхняя_граница)`.
РЕЗУЛЬТАТ: маркеры поставлены на подходящих клетках; робот дома, центр не тронут.
"""
function task1_1!(robot, interval::NTuple{2,Int}; directions=DIRS)
    interval[1] <= interval[2] || throw(ArgumentError("Неверный интервал температур"))
    trace_kross!(RangeMarkerRobot(robot, interval), directions)
    return nothing
end

"""
    task1_2(robot; directions=DIRS)

Возвращает среднюю температуру уже помеченных клеток на лучах креста.
ДАНО: поле без препятствий на лучах. РЕЗУЛЬТАТ: `Float64` или `nothing`,
если подходящих помеченных клеток нет; робот дома.
"""
function task1_2(robot; directions=DIRS)
    r = MeanRobot(robot)
    trace_kross!(r, directions)
    return r.count == 0 ? nothing : r.total / r.count
end

"""
    task1_3(robot; directions=DIRS)

Возвращает `(максимум, минимум)` температуры клеток на лучах креста.
ДАНО: поле без препятствий на лучах. РЕЗУЛЬТАТ: пара значений или `nothing`
для пустых лучей; робот дома.
"""
function task1_3(robot; directions=DIRS)
    r = MinMaxRobot(robot)
    trace_kross!(r, directions)
    return r.minimum === nothing ? nothing : (r.maximum, r.minimum)
end

"""Тип робота-обёртки для перемещения по рядам с обходом препятствий."""
struct LineTraceBorderRobot{R}
    robot::R
end
base(r::LineTraceBorderRobot) = base(r.robot)
base(r) = r

"""
    try_move!(robot, direction)

Пытается перейти в следующую клетку ряда, обходя изолированное препятствие
слева и возвращаясь на исходный ряд. Возвращает `false` у внешней рамки.
"""
function try_move!(robot::LineTraceBorderRobot, direction::HorizonSide)
    r = base(robot)
    if !isborder(r, direction)
        move!(r, direction)
        return true
    end
    bypass = left(direction)
    n = 0
    while isborder(r, direction) && !isborder(r, bypass)
        move!(r, bypass)
        n += 1
    end
    if isborder(r, direction)
        for _ in 1:n
            move!(r, inverse(bypass))
        end
        return false
    end
    move!(r, direction)
    side_wall = right(direction)
    while isborder(r, side_wall) && !isborder(r, direction)
        move!(r, direction)
    end
    for _ in 1:n
        move!(r, inverse(bypass))
    end
    return true
end

"""Перемещает робота к следующей клетке ряда, если она доступна."""
try_move!(robot, direction::HorizonSide) =
    isborder(robot, direction) ? false : (move!(robot, direction); true)
function move!(robot::LineTraceBorderRobot, direction::HorizonSide)
    try_move!(robot, direction) ||
        throw(ArgumentError("Невозможно продолжить движение вдоль ряда"))
    return nothing
end

"""
    trace_snake_field!(robot, angle_side::AngleSide; action=()->nothing)

Обходит прямоугольное поле змейкой. `angle_side()[1]` задаёт первый ход,
а `[2]` — направление перехода к следующему ряду. `action` вызывается
в каждой посещённой клетке.
ДАНО: поле без препятствий либо с изолированными отрезками, не мешающими змейке.
РЕЗУЛЬТАТ: посещены все клетки, робот в последнем ряду.
"""
function trace_snake_field!(robot, angle_side::AngleSide; action=()->nothing)
    direction, row_step = angle_side()
    while true
        action()
        while try_move!(robot, direction)
            action()
        end
        isborder(base(robot), row_step) && break
        move!(robot, row_step)
        direction = inverse(direction)
    end
    return nothing
end

"""
    trace_snake_field_border!(robot, angle_side::AngleSide; action=()->nothing)

Змейкой обходит поле через обёртку, обходящую изолированные прямоугольные
или линейные препятствия.
ДАНО: препятствия изолированы и допускают обход с возвращением в ряд.
РЕЗУЛЬТАТ: посещены доступные клетки, робот завершает обход у рамки.
"""
trace_snake_field_border!(robot, angle_side::AngleSide; action=()->nothing) =
    trace_snake_field!(LineTraceBorderRobot(robot), angle_side; action=action)

"""
Рекурсивно собирает сведения обо всех доступных клетках, а затем возвращает
робота в исходную клетку. Координаты отсчитываются от старта.
"""
function collect_field(robot)
    cells = Dict{NTuple{2,Int},NamedTuple}()
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y)
        push!(visited, p)
        cells[p] = (temperature=temperature(robot), marker=ismarker(robot),
                    walls=Tuple(s for s in DIRS if isborder(robot, s)))
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]
            q = (x + dx, y + dy)
            if !isborder(robot, s) && !(q in visited)
                move!(robot, s)
                visit(q...)
                move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return cells
end

"""Возвращает внутренние стены и клетки, граничащие с ними."""
function internal_walls(cells)
    xs = first.(keys(cells)); ys = last.(keys(cells))
    minx, maxx = extrema(xs); miny, maxy = extrema(ys)
    edges = Set{Tuple{Int,Int,HorizonSide}}()
    adjacent = Set{NTuple{2,Int}}()
    for (p, cell) in cells, s in cell.walls
        dx, dy = DELTA[Int(s) + 1]
        q = (p[1] + dx, p[2] + dy)
        if q in keys(cells) && minx <= q[1] <= maxx && miny <= q[2] <= maxy
            edge = s in (Nord, Ost) ? (p[1], p[2], s) : (q[1], q[2], inverse(s))
            push!(edges, edge)
            push!(adjacent, p)
            push!(adjacent, q)
        end
    end
    return edges, adjacent
end

"""
    task2_1!(robot)

Маркирует доступные клетки, соседние с внутренними перегородками.
ДАНО: прямоугольное поле с изолированными линейными перегородками одного
направления. РЕЗУЛЬТАТ: промаркированы клетки у внутренних перегородок;
робот возвращён в начальную клетку.
"""
function task2_1!(robot)
    cells = collect_field(robot)
    _, adjacent = internal_walls(cells)
    visited = Set{NTuple{2,Int}}()
    function mark_visit(x, y)
        p = (x, y); p in visited && return
        push!(visited, p)
        p in adjacent && putmarker!(robot)
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if q in keys(cells) && !isborder(robot, s)
                move!(robot, s); mark_visit(q...); move!(robot, inverse(s))
            end
        end
    end
    mark_visit(0, 0)
    return nothing
end

"""
    task2_2(robot)

Возвращает среднюю температуру клеток у внутренних перегородок, если их ряд
содержит маркер. ДАНО: поле с изолированными прямыми перегородками.
РЕЗУЛЬТАТ: среднее или `nothing`; робот возвращён домой.
"""
function task2_2(robot)
    cells = collect_field(robot)
    _, adjacent = internal_walls(cells)
    marked_rows = Set(y for ((_, y), cell) in cells if cell.marker)
    values = [cells[p].temperature for p in adjacent if p[2] in marked_rows]
    return isempty(values) ? nothing : sum(values) / length(values)
end

"""
    task2_3(robot)

Считает изолированные отрезки внутренних перегородок, ориентированных только
по вертикали или только по горизонтали. ДАНО: все перегородки доступны и
изолированы. РЕЗУЛЬТАТ: число отрезков; робот дома.
"""
function task2_3(robot)
    cells = collect_field(robot)
    edges, _ = internal_walls(cells)
    remaining = Set(edges)
    count = 0
    while !isempty(remaining)
        count += 1
        start = pop!(remaining)
        x, y, s = start
        step = s == Ost ? (0, 1) : (1, 0)
        for sign in (-1, 1)
            q = (x + sign * step[1], y + sign * step[2], s)
            while q in remaining
                delete!(remaining, q)
                q = (q[1] + sign * step[1], q[2] + sign * step[2], s)
            end
        end
    end
    return count
end

"""
    task3_1!(robot)

Версия задачи 2.1 для поля с изолированными прямоугольными и линейными
перегородками. ДАНО: поле связно; РЕЗУЛЬТАТ: клетки у перегородок отмечены,
робот в исходном положении.
"""
task3_1!(robot) = task2_1!(robot)
"""Версия задачи 2.2 для изолированных прямоугольных и линейных препятствий."""
task3_2(robot) = task2_2(robot)
"""Версия задачи 2.3 для изолированных прямоугольных и линейных препятствий."""
task3_3(robot) = task2_3(robot)

"""
    task4_1!(robot)

Маркирует шахматные клетки, начиная с исходной клетки, и возвращает робота.
ДАНО: связное поле; РЕЗУЛЬТАТ: шахматная разметка, старт промаркирован.
"""
function task4_1!(robot)
    cells = collect_field(robot)
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); p in visited && return
        push!(visited, p)
        iseven(x + y) && putmarker!(robot)
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if q in keys(cells) && !isborder(robot, s)
                move!(robot, s); visit(q...); move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return nothing
end

"""
    task4_2!(robot, N)

Маркирует клетки шахматно окрашенных блоков N×N. `N` — положительный размер
блока. ДАНО: робот стоит в левом нижнем углу блока; РЕЗУЛЬТАТ: разметка
завершена, робот дома.
"""
function task4_2!(robot, N::Integer)
    N > 0 || throw(ArgumentError("N должно быть положительным"))
    cells = collect_field(robot)
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); p in visited && return
        push!(visited, p)
        iseven(fld(x, N) + fld(y, N)) && putmarker!(robot)
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if q in keys(cells) && !isborder(robot, s)
                move!(robot, s); visit(q...); move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return nothing
end

"""
    task4_3!(robot, N)

Маркирует шахматные блоки N×N, причём внутри каждого отмеченного блока
используется обычная шахматная разметка с его левого нижнего угла.
ДАНО: старт — левый нижний угол блока; РЕЗУЛЬТАТ: робот дома.
"""
function task4_3!(robot, N::Integer)
    N > 0 || throw(ArgumentError("N должно быть положительным"))
    cells = collect_field(robot)
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); p in visited && return
        push!(visited, p)
        block_color = iseven(fld(x, N) + fld(y, N))
        inner_color = iseven(mod(x, N) + mod(y, N))
        block_color && inner_color && putmarker!(robot)
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if q in keys(cells) && !isborder(robot, s)
                move!(robot, s); visit(q...); move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return nothing
end

"""
    task5_1!(robot)

Повторяет задачу о маркировке внешней и внутренней прямоугольных рамок.
Отмечает доступные клетки у внутренних стен и по периметру доступной области.
ДАНО: робот находится между внешней рамкой и единственной внутренней
прямоугольной перегородкой. РЕЗУЛЬТАТ: обе границы отмечены, робот дома.
"""
function task5_1!(robot)
    cells = collect_field(robot)
    _, adjacent = internal_walls(cells)
    xs = first.(keys(cells)); ys = last.(keys(cells))
    minx, maxx = extrema(xs); miny, maxy = extrema(ys)
    for (p, cell) in cells, s in cell.walls
        is_outer = (s == West && p[1] == minx) || (s == Ost && p[1] == maxx) ||
                   (s == Sud && p[2] == miny) || (s == Nord && p[2] == maxy)
        !is_outer && push!(adjacent, p)
    end
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); p in visited && return
        push!(visited, p)
        (p in adjacent || x == minx || x == maxx || y == miny || y == maxy) &&
            putmarker!(robot)
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if q in keys(cells) && !isborder(robot, s)
                move!(robot, s); visit(q...); move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return nothing
end

"""Перемещает робота до тех пор, пока `stop_condition()` не станет истинным."""
function move_until!(stop_condition::Function, robot, side)
    while !stop_condition()
        move!(robot, side)
    end
    return nothing
end

"""Челночное движение с увеличением числа шагов до выполнения условия."""
function trace_shuttle!(stop_condition::Function, robot, side)
    n = 1
    while !stop_condition()
        for _ in 1:n
            stop_condition() && return nothing
            move!(robot, side)
        end
        side = inverse(side)
        n += 1
    end
    return nothing
end

"""Раскручивающаяся спираль до выполнения условия останова."""
function trace_spiral!(stop_condition::Function, robot, side, rot=left)
    rot in (left, right) || throw(ArgumentError("rot должен быть left или right"))
    n = 1
    while !stop_condition()
        for _ in 1:2
            for _ in 1:n
                stop_condition() && return nothing
                move!(robot, side)
            end
            side = rot(side)
        end
        n += 1
    end
    return nothing
end

"""Задача 5.2а: ищет проход в бесконечной стене, заданной направлением."""
function task5_2a!(robot, wall_side::HorizonSide)
    along = left(wall_side)
    while isborder(robot, wall_side)
        move!(robot, along)
        along = inverse(along)
    end
    move!(robot, wall_side)
    return nothing
end

"""Задача 5.2б: ищет маркер на линии, проверяя оба направления челноком."""
function task5_2b!(robot, side::HorizonSide)
    line = LineTraceBorderRobot(robot)
    stop = () -> ismarker(robot)
    trace_shuttle!(stop, line, side)
    return nothing
end

"""Задачи 5.3: ищет маркер на неограниченном поле обходом спиралью."""
function task5_3!(robot)
    trace_spiral!(() -> ismarker(robot), LineTraceBorderRobot(robot), Nord)
    return nothing
end

end # module ControlAssignment2
