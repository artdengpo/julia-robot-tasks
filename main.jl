using HorizonSideRobots
using GLMakie
import HorizonSideRobots: move!, isborder, ismarker, putmarker!

# Основные вызовы:
# krest!(robot)                  — задача 1
# obvodka!(robot)                — задачи 2–3
# obhod_polya!(robot)            — задачи 4 и 6
# dve_ramki!(robot)              — задача 5
# count_markers(task!, robot)    — задачи 7–12
# najti_prohod!(robot, Nord)     — задача 13
# poisk_markera!(robot)          — задачи 14–15

# =====================================================================
#  «РОБОТ-СЧЁТЧИК»
# =====================================================================
mutable struct CountRobot{R}
    robot::R
    n::Int
end
CountRobot(robot) = CountRobot(robot, 0)

move!(c::CountRobot, side)     = move!(c.robot, side)
isborder(c::CountRobot, side)  = isborder(c.robot, side)
ismarker(c::CountRobot)        = ismarker(c.robot)
putmarker!(c::CountRobot)      = (c.n += ismarker(c.robot); nothing)

function count_markers(task!, robot, args...)
    c = CountRobot(robot)
    task!(c, args...)
    return c.n
end

# =====================================================================
#  ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ
# =====================================================================
inverse(side::HorizonSide)       = HorizonSide(mod(Int(side) + 2, 4))
povorot_levo(side::HorizonSide)  = HorizonSide(mod(Int(side) + 1, 4))
povorot_pravo(side::HorizonSide) = HorizonSide(mod(Int(side) + 3, 4))

const DXY = ((0, 1), (-1, 0), (0, -1), (1, 0))

function move_mnogo!(robot, side, n)
    for _ in 1:n
        move!(robot, side)
    end
end

function move_home(robot, path)
    for side in path
        move!(robot, inverse(side))
    end
end

function go_edge(robot, side::HorizonSide)
    num_step = 0
    while !isborder(robot, side)
        move!(robot, side)
        num_step += 1
    end
    return num_step
end

function go_edge(robot, angle_direct::NTuple{2,HorizonSide})
    path = HorizonSide[]
    while !isborder(robot, angle_direct[1]) || !isborder(robot, angle_direct[2])
        for side in angle_direct
            if !isborder(robot, side)
                move!(robot, side)
                push!(path, side)
            end
        end
    end
    return path
end

function go_marking(robot, side)
    num_step = 0
    while !isborder(robot, side)
        move!(robot, side)
        putmarker!(robot)
        num_step += 1
    end
    return num_step
end

# Обход препятствий при движении к краю (для задачи 3)
function go_edge_obhod(robot, side::HorizonSide)
    path = HorizonSide[]
    p = povorot_levo(side)
    while true
        while !isborder(robot, side)
            move!(robot, side)
            push!(path, side)
        end
        for dir in (p, inverse(p))
            while isborder(robot, side) && !isborder(robot, dir)
                move!(robot, dir)
                push!(path, dir)
            end
            !isborder(robot, side) && break
        end
        isborder(robot, side) && return path
    end
end

function go_edge_obhod(robot, angle_direct::NTuple{2,HorizonSide})
    path = go_edge_obhod(robot, angle_direct[1])
    append!(path, go_edge_obhod(robot, angle_direct[2]))
    return path
end

# =====================================================================
#  ЗАДАЧИ 1–6
# =====================================================================

# Задача 1
function krest!(robot)
    for side in instances(HorizonSide)
        n = go_marking(robot, side)
        move_mnogo!(robot, inverse(side), n)
    end
end

# Задача 2 и 3
function perimetr!(robot, side)
    side = inverse(side)
    for _ in 1:4
        while !isborder(robot, side)
            putmarker!(robot)
            move!(robot, side)
        end
        side = povorot_levo(side)
    end
end

function obvodka!(robot)
    path = go_edge_obhod(robot, (Nord, West))
    perimetr!(robot, Nord)
    move_home(robot, reverse(path))
end

# Задачи 4 и 6
function obhod_polya!(robot)
    visited = Set{Tuple{Int,Int}}()
    function dfs(x, y)
        push!(visited, (x, y))
        putmarker!(robot)
        for side in instances(HorizonSide)
            dx, dy = DXY[Int(side) + 1]
            if !isborder(robot, side) && (x + dx, y + dy) ∉ visited
                move!(robot, side)
                dfs(x + dx, y + dy)
                move!(robot, inverse(side))
            end
        end
    end
    dfs(0, 0)
end

# Задача 5
function obhod_ramki!(robot, side)
    for _ in 1:4
        t = povorot_pravo(side)
        while isborder(robot, side)
            putmarker!(robot)
            move!(robot, t)
        end
        putmarker!(robot)
        move!(robot, side)
        side = povorot_levo(side)
    end
end

function dve_ramki!(robot)
    path = go_edge_obhod(robot, (Nord, West))
    perimetr!(robot, Nord)

    W = go_edge(robot, Ost)
    move_mnogo!(robot, West, W)

    path2 = HorizonSide[]
    while true
        n = go_edge(robot, Ost)
        if n < W
            append!(path2, fill(Ost, n))
            break
        end
        move_mnogo!(robot, West, n)
        move!(robot, Sud)
        push!(path2, Sud)
    end

    obhod_ramki!(robot, Ost)

    move_home(robot, reverse(path2))
    move_home(robot, reverse(path))
end

# =====================================================================
#  ЗАДАЧИ 13–15
# =====================================================================

# Задача 13
function najti_prohod!(robot, side)
    dir = povorot_levo(side)
    n = 1
    while isborder(robot, side)
        for _ in 1:n
            !isborder(robot, side) && break
            !isborder(robot, dir) && move!(robot, dir) # защита от края поля
        end
        dir = inverse(dir)
        n += 1
    end
    move!(robot, side)
end

# Задачи 14 и 15
function poisk_markera!(robot)
    R = 0
    while true
        visited = Set{Tuple{Int,Int}}()
        dfs_poisk!(robot, 0, 0, R, visited) && return
        R += 1
    end
end

function dfs_poisk!(robot, x, y, R, visited)
    push!(visited, (x, y))
    ismarker(robot) && return true
    for side in instances(HorizonSide)
        dx, dy = DXY[Int(side) + 1]
        nx, ny = x + dx, y + dy
        if max(abs(nx), abs(ny)) <= R && (nx, ny) ∉ visited && !isborder(robot, side)
            move!(robot, side)
            dfs_poisk!(robot, nx, ny, R, visited) && return true
            move!(robot, inverse(side))
        end
    end
    return false
end
