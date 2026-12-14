"""
Решения контрольного задания 4 (обе части PDF).
Подключение: `include("Контрольное задание 4.jl")`.
Функции расположены в модуле `ControlAssignment4`.
"""
module ControlAssignment4

using HorizonSideRobots
import HorizonSideRobots: move!, isborder, ismarker, putmarker!

const DIRS = (Nord, West, Sud, Ost)
inverse(s::HorizonSide) = HorizonSide(mod(Int(s) + 2, 4))
left(s::HorizonSide) = HorizonSide(mod(Int(s) + 1, 4))
right(s::HorizonSide) = HorizonSide(mod(Int(s) + 3, 4))

"""
    RootedTree(root, children)

Корневое дерево: `root` — вершина, `children[v]` — список её потомков.
"""
struct RootedTree{V}
    root::V
    children::Dict{V,Vector{V}}
end

"""Рекурсивный обход дерева с передачей вершины и глубины в действие."""
function foreach_vertex(action::Function, tree::RootedTree)
    function visit(v, depth)
        action(v, depth)
        for child in get(tree.children, v, [])
            visit(child, depth + 1)
        end
    end
    visit(tree.root, 0)
    return nothing
end

"""Высота корневого дерева в рёбрах; дерево из одного корня имеет высоту 0."""
function tree_height(tree::RootedTree)
    height(v) = isempty(get(tree.children, v, [])) ?
                0 : 1 + maximum(height(c) for c in tree.children[v])
    return height(tree.root)
end

"""Число вершин дерева."""
function vertex_count(tree::RootedTree)
    n = Ref(0); foreach_vertex((_, _) -> (n[] += 1), tree); return n[]
end

"""Число вершин, удовлетворяющих условию."""
function count_vertices(tree::RootedTree, predicate::Function)
    n = Ref(0)
    foreach_vertex((v, _) -> (n[] += predicate(v)), tree)
    return n[]
end

"""Число листьев дерева."""
function leaf_count(tree::RootedTree)
    count_vertices(tree, v -> isempty(get(tree.children, v, [])))
end

"""Максимальная исходящая степень вершины."""
function maximum_degree(tree::RootedTree)
    result = Ref(0)
    foreach_vertex((v, _) -> (result[] = max(result[], length(get(tree.children, v, [])))), tree)
    return result[]
end

"""Средняя степень внутренних вершин; возвращает `nothing` для одноузлового дерева."""
function mean_internal_degree(tree::RootedTree)
    total = Ref(0); count = Ref(0)
    foreach_vertex(tree) do v, _
        degree = length(get(tree.children, v, []))
        if degree > 0
            total[] += degree
            count[] += 1
        end
    end
    return count[] == 0 ? nothing : total[] / count[]
end

"""Средняя длина пути от корня до всех вершин (в рёбрах)."""
function mean_depth(tree::RootedTree)
    sumdepth = Ref(0); n = Ref(0)
    foreach_vertex(tree) do _, depth
        sumdepth[] += depth; n[] += 1
    end
    return sumdepth[] / n[]
end

"""Средняя длина пути от корня до листьев."""
function mean_leaf_depth(tree::RootedTree)
    sumdepth = Ref(0); n = Ref(0)
    foreach_vertex(tree) do v, depth
        if isempty(get(tree.children, v, []))
            sumdepth[] += depth; n[] += 1
        end
    end
    return sumdepth[] / n[]
end

"""Возвращает ближайшего общего предка двух вершин, включая саму вершину."""
function lowest_common_ancestor(tree::RootedTree, a, b)
    parent = Dict{Any,Any}(tree.root => nothing)
    function visit(v)
        for c in get(tree.children, v, [])
            parent[c] = v
            visit(c)
        end
    end
    visit(tree.root)
    haskey(parent, a) && haskey(parent, b) ||
        throw(ArgumentError("Одна из вершин отсутствует в дереве"))
    ancestors = Set()
    v = a
    while v !== nothing
        push!(ancestors, v); v = parent[v]
    end
    v = b
    while !(v in ancestors)
        v = parent[v]
    end
    return v
end

"""Строит дерево типов Julia, обрезанное по предикату `keep`."""
function type_tree(T::Type, keep::Function = _ -> true)
    children = Dict{Any,Vector{Any}}()
    function visit(t)
        subs = Any[s for s in subtypes(t) if keep(s)]
        children[t] = subs
        foreach(visit, subs)
    end
    visit(T)
    return RootedTree{Any}(T, children)
end

"""Строит дерево каталогов файловой системы, включая файлы как листья."""
function filesystem_tree(root::AbstractString)
    isdir(root) || throw(ArgumentError("Указанный путь не является каталогом"))
    children = Dict{String,Vector{String}}()
    function visit(path)
        entries = sort(readdir(path; join=true))
        children[path] = entries
        for entry in entries
            isdir(entry) && visit(entry)
            isfile(entry) && (children[entry] = String[])
        end
    end
    visit(abspath(root))
    return RootedTree{String}(abspath(root), children)
end

"""Обёртка робота с собственным направлением движения."""
mutable struct DirectRobot{R}
    robot::R
    direction::HorizonSide
end
move!(r::DirectRobot) = move!(r.robot, r.direction)
turn_left!(r::DirectRobot) = (r.direction = left(r.direction); r)
turn_right!(r::DirectRobot) = (r.direction = right(r.direction); r)
turn_back!(r::DirectRobot) = (r.direction = inverse(r.direction); r)
isborder(r::DirectRobot, relative::HorizonSide) =
    isborder(r.robot, relative_direction(r.direction, relative))
get_direction(r::DirectRobot) = r.direction
get_base_robot(r::DirectRobot) = get_base_robot(r.robot)
get_special_robot(r::DirectRobot) = r.robot
get_base_robot(r) = r
relative_direction(direction, relative) =
    HorizonSide(mod(Int(direction) + Int(relative), 4))

"""Координатная обёртка для отслеживания перемещений."""
mutable struct CoordsRobot{R}
    robot::R
    x::Int
    y::Int
end
CoordsRobot(robot) = CoordsRobot(robot, 0, 0)
function move!(r::CoordsRobot, side::HorizonSide)
    move!(r.robot, side)
    dx, dy = ((0, 1), (-1, 0), (0, -1), (1, 0))[Int(side) + 1]
    r.x += dx; r.y += dy
    return nothing
end
isborder(r::CoordsRobot, side) = isborder(r.robot, side)
ismarker(r::CoordsRobot) = ismarker(r.robot)
putmarker!(r::CoordsRobot) = putmarker!(r.robot)
get_base_robot(r::CoordsRobot) = get_base_robot(r.robot)
get_special_robot(r::CoordsRobot) = r.robot

"""
    EdgeRobot(robot, border_side, positive=true)

Обёртка для обхода стены: при положительной ориентации стена остаётся слева,
при отрицательной — справа. Конструктор проверяет стену и ищет свободное
направление движения вдоль неё.
"""
mutable struct EdgeRobot{R}
    robot::R
    positive::Bool
    start_state::Union{Nothing,Tuple{Int,Int,HorizonSide}}
end
function EdgeRobot(robot::DirectRobot, border_side::HorizonSide, positive::Bool=true)
    base = get_base_robot(robot)
    isborder(base, border_side) ||
        throw(ArgumentError("С указанной стороны нет перегородки"))
    direction = positive ? right(border_side) : left(border_side)
    isborder(base, direction) &&
        throw(ArgumentError("Невозможно начать движение вдоль перегородки"))
    robot.direction = direction
    return EdgeRobot{typeof(robot)}(robot, positive, nothing)
end
get_base_robot(r::EdgeRobot) = get_base_robot(r.robot)
get_special_robot(r::EdgeRobot) = r.robot
get_direction(r::EdgeRobot) = get_direction(r.robot)

"""
    make_edge_robot(robot, border_side; positive=true, direction=Nord)

Создаёт EdgeRobot вместе с координатной и направленной обёртками, нужными
для отслеживания замкнутого обхода.
"""
function make_edge_robot(robot, border_side::HorizonSide;
                         positive::Bool=true, direction::HorizonSide=Nord)
    coords = CoordsRobot(robot)
    return EdgeRobot(DirectRobot(coords, direction), border_side, positive)
end

function move!(r::EdgeRobot)
    d = r.robot.direction
    sidewall = r.positive ? left(d) : right(d)
    forwardwall = r.robot.direction
    otherwall = r.positive ? right(d) : left(d)
    if !isborder(r.robot.robot, sidewall)
        r.positive ? turn_left!(r.robot) : turn_right!(r.robot)
        move!(r.robot)
    elseif !isborder(r.robot.robot, forwardwall)
        move!(r.robot)
    elseif !isborder(r.robot.robot, otherwall)
        r.positive ? turn_right!(r.robot) : turn_left!(r.robot)
        move!(r.robot)
    else
        turn_back!(r.robot)
        move!(r.robot)
    end
    return nothing
end

"""Перемещает робота на указанное число шагов."""
function move!(robot::DirectRobot, n::Integer)
    n >= 0 || throw(ArgumentError("Число шагов должно быть неотрицательным"))
    for _ in 1:n
        isborder(robot, Nord) && throw(ArgumentError("Впереди перегородка"))
        move!(robot)
    end
    return nothing
end
function move!(robot::EdgeRobot, n::Integer)
    n >= 0 || throw(ArgumentError("Число шагов должно быть неотрицательным"))
    for _ in 1:n
        move!(robot)
    end
    return nothing
end

"""Челночный поиск условия на траектории обхода границы."""
function shuttle!(stop_condition::Function, robot)
    n = 1
    while !stop_condition()
        for _ in 1:n
            stop_condition() && return nothing
            move!(robot)
        end
        if robot isa EdgeRobot
            robot.positive = !robot.positive
            turn_back!(robot.robot)
        end
        n += 1
    end
    return nothing
end

"""
    around!(robot::EdgeRobot; action=()->nothing)

Обходит границу до повторного появления исходного положения и направления.
`action` вызывается на каждом шаге. ДАНО: граница замкнута и доступна для обхода.
РЕЗУЛЬТАТ: выполнен один полный обход.
"""
function around!(robot::EdgeRobot; action=()->nothing, max_steps::Int=100000)
    start = (robot.robot.robot.x, robot.robot.robot.y, robot.robot.direction)
    visited = Set{Tuple{Int,Int,HorizonSide}}()
    for _ in 1:max_steps
        state = (robot.robot.robot.x, robot.robot.robot.y, robot.robot.direction)
        state in visited && state == start && return nothing
        push!(visited, state)
        action()
        move!(robot)
    end
    throw(ArgumentError("Обход границы не замкнулся за max_steps"))
end
around!(action::Function, robot::EdgeRobot; max_steps::Int=100000) =
    around!(robot; action=action, max_steps=max_steps)

const PositiveEdgeRobot{R} = EdgeRobot{R}
const NegativeEdgeRobot{R} = EdgeRobot{R}

"""Полный круговой обход в положительном направлении."""
positive_around!(robot::EdgeRobot; kwargs...) =
    (robot.positive = true; around!(robot; kwargs...))

"""Маркирует приграничные клетки за один обход доступной границы."""
function mark_boundary!(edge::EdgeRobot)
    around!(edge; action=() -> putmarker!(get_base_robot(edge)))
    return nothing
end

"""Ищет ближайший помеченный пункт траектории обхода границы челноком."""
function task4_find_boundary_marker!(edge::EdgeRobot)
    shuttle!(() -> ismarker(get_base_robot(edge)), edge)
    return nothing
end

"""Собирает температуры клеток границы без повторного учёта координат."""
function boundary_temperatures(edge::EdgeRobot)
    values = Float64[]
    seen = Set{Tuple{Int,Int}}()
    around!(edge) do
        coords = edge.robot.robot
        p = (coords.x, coords.y)
        if !(p in seen)
            push!(seen, p); push!(values, temperature(get_base_robot(edge)))
        end
    end
    isempty(values) && throw(ArgumentError("Граница не содержит посещённых клеток"))
    return (maximum(values), minimum(values), sum(values) / length(values))
end

"""Подсчитывает клетки в ограниченной области через площадь по контуру."""
function enclosed_area(edge::EdgeRobot)
    area2 = Ref(0)
    first_point = Ref{Union{Nothing,Tuple{Int,Int}}}(nothing)
    previous = Ref{Union{Nothing,Tuple{Int,Int}}}(nothing)
    around!(edge) do
        c = edge.robot.robot
        point = (c.x, c.y)
        first_point[] === nothing && (first_point[] = point)
        if previous[] !== nothing
            px, py = previous[]
            area2[] += px * point[2] - point[1] * py
        end
        previous[] = point
    end
    if previous[] !== nothing && first_point[] !== nothing
        px, py = previous[]; fx, fy = first_point[]
        area2[] += px * fy - fx * py
    end
    return abs(area2[]) ÷ 2
end

"""
    task6_inside_or_outside(edge)

Определяет сторону замкнутой границы по её нижней точке.
РЕЗУЛЬТАТ: `:inside` или `:outside`; робот остаётся на начальной клетке.
"""
function task6_inside_or_outside(edge::EdgeRobot)
    lowest_y = Ref(typemax(Int))
    side_at_lowest = Ref{Union{Nothing,HorizonSide}}(nothing)
    start_direction = edge.robot.direction
    around!(edge) do
        coords = edge.robot.robot
        if coords.y < lowest_y[]
            lowest_y[] = coords.y
            side_at_lowest[] = edge.positive ?
                left(edge.robot.direction) : right(edge.robot.direction)
        end
    end
    edge.robot.direction = start_direction
    side_at_lowest[] === nothing && throw(ArgumentError("Граница не была обойдена"))
    return side_at_lowest[] == Nord ? :outside :
           side_at_lowest[] == Sud ? :inside :
           throw(ArgumentError("Не удалось определить сторону по нижней точке"))
end

"""Задача 6.1: маркирует приграничные клетки."""
task6_1!(edge::EdgeRobot) = mark_boundary!(edge)
"""Задача 6.2: возвращает максимум, минимум и среднее температур границы."""
task6_2(edge::EdgeRobot) = boundary_temperatures(edge)
"""Задача 6.3: возвращает `:inside` или `:outside`."""
task6_3(edge::EdgeRobot) = task6_inside_or_outside(edge)
"""Задача 6.4: возвращает площадь области, ограниченной замкнутой границей."""
task6_4(edge::EdgeRobot) = enclosed_area(edge)

"""
    task6_5(robot)

Считает компоненты внутренних перегородок/лабиринтов в доступной области.
Внешняя рамка исключается по экстремальным координатам; изолированные
внутренние границы и отрезки считаются отдельными компонентами.
"""
function task6_5(robot)
    coords = CoordsRobot(robot)
    walls = Dict{NTuple{2,Int},Vector{HorizonSide}}()
    visited = Set{NTuple{2,Int}}()
    delta = ((0, 1), (-1, 0), (0, -1), (1, 0))
    function scan(x, y)
        p = (x, y); push!(visited, p)
        walls[p] = HorizonSide[s for s in DIRS if isborder(coords, s)]
        for s in DIRS
            dx, dy = delta[Int(s) + 1]; q = (x + dx, y + dy)
            if !isborder(coords, s) && !(q in visited)
                move!(coords, s); scan(q...); move!(coords, inverse(s))
            end
        end
    end
    scan(0, 0)
    xs = first.(collect(keys(walls))); ys = last.(collect(keys(walls)))
    minx, maxx = extrema(xs); miny, maxy = extrema(ys)
    segments = Set{Tuple{NTuple{2,Int},NTuple{2,Int}}}()
    for (p, sides) in walls, s in sides
        outer = (s == West && p[1] == minx) || (s == Ost && p[1] == maxx) ||
                (s == Sud && p[2] == miny) || (s == Nord && p[2] == maxy)
        outer && continue
        x, y = p
        a, b = if s == Nord
            ((2x - 1, 2y + 1), (2x + 1, 2y + 1))
        elseif s == Sud
            ((2x - 1, 2y - 1), (2x + 1, 2y - 1))
        elseif s == Ost
            ((2x + 1, 2y - 1), (2x + 1, 2y + 1))
        else
            ((2x - 1, 2y - 1), (2x - 1, 2y + 1))
        end
        push!(segments, isless(a, b) ? (a, b) : (b, a))
    end
    remaining = collect(segments)
    count = 0
    while !isempty(remaining)
        count += 1
        first_segment = pop!(remaining)
        endpoints = Set((first_segment[1], first_segment[2]))
        changed = true
        while changed
            changed = false
            i = 1
            while i <= length(remaining)
                a, b = remaining[i]
                if a in endpoints || b in endpoints
                    push!(endpoints, a); push!(endpoints, b)
                    deleteat!(remaining, i)
                    changed = true
                else
                    i += 1
                end
            end
        end
    end
    return count
end

end # module ControlAssignment4
