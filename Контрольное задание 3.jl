"""
Решения контрольного задания 3. Подключение: `include("Контрольное задание 3.jl")`.
Функции расположены в модуле `ControlAssignment3`.
"""
module ControlAssignment3

using HorizonSideRobots
import HorizonSideRobots: move!, isborder, ismarker, putmarker!

const DIRS = (Nord, West, Sud, Ost)
const DELTA = ((0, 1), (-1, 0), (0, -1), (1, 0))
inverse(s::HorizonSide) = HorizonSide(mod(Int(s) + 2, 4))

"""
    move_to_border!(robot, side)

Рекурсивно перемещает робота до перегородки с указанной стороны.
ДАНО: расстояние до перегородки конечно. РЕЗУЛЬТАТ: робот стоит у неё.
"""
function move_to_border!(robot, side::HorizonSide)
    if !isborder(robot, side)
        move!(robot, side)
        move_to_border!(robot, side)
    end
    return nothing
end

"""
    recursive_sum(values)

Рекурсивно суммирует элементы индексируемой последовательности.
ДАНО: конечный вектор чисел. РЕЗУЛЬТАТ: сумма элементов; для пустого вектора — ноль.
"""
recursive_sum(values) = recursive_sum(values, firstindex(values), lastindex(values))
recursive_sum(values, first, last) =
    first > last ? zero(eltype(values)) :
    values[first] + recursive_sum(values, first + 1, last)

"""Рекурсивно возвращает индекс первого элемента, удовлетворяющего условию."""
function find_index(predicate::Function, values, i=firstindex(values))
    i > lastindex(values) && return nothing
    predicate(values[i]) && return i
    return find_index(predicate, values, i + 1)
end

"""Исключение для остановки рекурсивного обхода при выполнении условия."""
struct StopTraversal <: Exception end

"""
    walk_maze_recursive!(robot, action=()->nothing)

Рекурсивно посещает все достижимые клетки лабиринта и возвращает робота домой.
ДАНО: конечный связный лабиринт. РЕЗУЛЬТАТ: действие выполнено один раз в каждой
клетке; робот в исходной клетке.
"""
function walk_maze_recursive!(robot, action::Function=()->nothing)
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); push!(visited, p); action()
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if !isborder(robot, s) && !(q in visited)
                move!(robot, s)
                visit(q...)
                move!(robot, inverse(s))
            end
        end
    end
    visit(0, 0)
    return nothing
end

"""
    walk_until_exception!(robot, stop_condition, side=Nord)

Идёт рекурсивно в заданном направлении до выполнения условия, используя
исключение для разматывания стека. ДАНО: условие достижимо до рамки.
РЕЗУЛЬТАТ: робот остаётся в клетке, где условие стало истинным.
"""
function walk_until_exception!(robot, stop_condition::Function, side::HorizonSide=Nord)
    stop_condition() && throw(StopTraversal())
    isborder(robot, side) && return false
    move!(robot, side)
    return walk_until_exception!(robot, stop_condition, side)
end

"""
    walk_until_bool!(robot, stop_condition, visited=Set(), x=0, y=0)

Рекурсивно ищет клетку, возвращая `true` при успехе и не делая обратных ходов
на найденном пути. ДАНО: искомая клетка достижима. РЕЗУЛЬТАТ: робот в ней.
"""
function walk_until_bool!(robot, stop_condition::Function,
                          visited=Set{NTuple{2,Int}}(), x=0, y=0)
    stop_condition() && return true
    p = (x, y); push!(visited, p)
    for s in DIRS
        dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
        if !isborder(robot, s) && !(q in visited)
            move!(robot, s)
            walk_until_bool!(robot, stop_condition, visited, q...) && return true
            move!(robot, inverse(s))
        end
    end
    return false
end

"""
    walk_maze_iterative!(robot, action=()->nothing)

Нерекурсивный DFS-обход доступных клеток с возвратом в исходную клетку.
ДАНО: конечный лабиринт. РЕЗУЛЬТАТ: действие выполнено в каждой клетке.
"""
function walk_maze_iterative!(robot, action::Function=()->nothing)
    visited = Set([(0, 0)])
    stack = [(0, 0, 1)]
    action()
    while !isempty(stack)
        x, y, i = stack[end]
        if i > length(DIRS)
            pop!(stack)
            isempty(stack) && break
            move!(robot, inverse(DIRS[stack[end][3] - 1]))
            continue
        end
        stack[end] = (x, y, i + 1)
        s = DIRS[i]; dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
        if !isborder(robot, s) && !(q in visited)
            move!(robot, s)
            push!(visited, q)
            push!(stack, (q[1], q[2], 1))
            action()
        end
    end
    return nothing
end

"""Маркирует лабиринт рекурсивным обходом и возвращается домой."""
task3_1!(robot) = walk_maze_recursive!(robot, () -> putmarker!(robot))

"""
    count_markers(robot)

Считает маркеры в достижимых клетках. ДАНО: конечный лабиринт.
РЕЗУЛЬТАТ: число маркеров, робот возвращён домой.
"""
function count_markers(robot)
    count = Ref(0)
    walk_maze_recursive!(robot, () -> (count[] += ismarker(robot)))
    return count[]
end

"""Возвращает максимальную температуру лабиринта, не меняя стартовую позицию."""
function maximum_temperature(robot)
    result = Ref(-Inf)
    walk_maze_recursive!(robot, () -> (result[] = max(result[], temperature(robot))))
    return result[]
end

"""Перемещает робота в клетку с единственным маркером."""
function go_to_marker!(robot)
    walk_until_bool!(robot, () -> ismarker(robot)) ||
        throw(ArgumentError("В доступных клетках не найден маркер"))
    return nothing
end

"""Перемещает робота в клетку с максимальной температурой лабиринта."""
function go_to_maximum_temperature!(robot)
    temps = Dict{NTuple{2,Int},Float64}()
    graph = Dict{NTuple{2,Int},Vector{Tuple{NTuple{2,Int},HorizonSide}}}()
    visited = Set{NTuple{2,Int}}()
    function scan(x, y)
        p = (x, y); push!(visited, p); temps[p] = temperature(robot)
        graph[p] = Tuple{NTuple{2,Int},HorizonSide}[]
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if !isborder(robot, s)
                push!(graph[p], (q, s))
                if !(q in visited)
                    move!(robot, s); scan(q...); move!(robot, inverse(s))
                end
            end
        end
    end
    scan(0, 0)
    target = first(k for (k, v) in temps if v == maximum(values(temps)))
    parent = Dict{NTuple{2,Int},Tuple{NTuple{2,Int},HorizonSide}}()
    queue = [(0, 0)]; seen = Set(queue)
    while !isempty(queue) && !(target in seen)
        p = popfirst!(queue)
        for (q, s) in graph[p]
            if !(q in seen)
                push!(seen, q); parent[q] = (p, s); push!(queue, q)
            end
        end
    end
    path = HorizonSide[]
    while target != (0, 0)
        p, s = parent[target]; pushfirst!(path, s); target = p
    end
    foreach(s -> move!(robot, s), path)
    return nothing
end

"""
    adjacency_graph(robot)

Возвращает граф смежности доступных клеток как словарь координат к спискам
соседних координат. ДАНО: конечный связный лабиринт; РЕЗУЛЬТАТ: граф,
робот возвращён домой.
"""
function adjacency_graph(robot)
    graph = Dict{NTuple{2,Int},Vector{NTuple{2,Int}}}()
    visited = Set{NTuple{2,Int}}()
    function visit(x, y)
        p = (x, y); push!(visited, p); graph[p] = NTuple{2,Int}[]
        for s in DIRS
            dx, dy = DELTA[Int(s) + 1]; q = (x + dx, y + dy)
            if !isborder(robot, s)
                push!(graph[p], q)
                if !(q in visited)
                    move!(robot, s); visit(q...); move!(robot, inverse(s))
                end
            end
        end
    end
    visit(0, 0)
    return graph
end

"""
    print_subtypes(T, indent=0)

Рекурсивно печатает все подтипы `T`, отступая на четыре пробела на уровень.
ДАНО: тип Julia. РЕЗУЛЬТАТ: иерархия выведена в `stdout`.
"""
function print_subtypes(T, indent::Integer=0)
    for subtype in subtypes(T)
        println(repeat(" ", indent), subtype)
        print_subtypes(subtype, indent + 4)
    end
    return nothing
end

end # module ControlAssignment3
