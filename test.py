import heapq

# 1. 根据图片左侧地图，定义图的邻接表及其路径实际距离 (g(n))
graph = {
    'Arad': {'Zerind': 75, 'Sibiu': 140, 'Timisoara': 118},
    'Zerind': {'Arad': 75, 'Oradea': 71},
    'Oradea': {'Zerind': 71, 'Sibiu': 151},
    'Sibiu': {'Arad': 140, 'Oradea': 151, 'Fagaras': 99, 'Rimnicu Vilcea': 80},
    'Timisoara': {'Arad': 118, 'Lugoj': 111},
    'Lugoj': {'Timisoara': 111, 'Mehadia': 70},
    'Mehadia': {'Lugoj': 70, 'Drobeta': 75},
    'Drobeta': {'Mehadia': 75, 'Craiova': 120},
    'Craiova': {'Drobeta': 120, 'Rimnicu Vilcea': 146, 'Pitesti': 138},
    'Rimnicu Vilcea': {'Sibiu': 80, 'Craiova': 146, 'Pitesti': 97},
    'Fagaras': {'Sibiu': 99, 'Bucharest': 211},
    'Pitesti': {'Rimnicu Vilcea': 97, 'Craiova': 138, 'Bucharest': 101},
    'Bucharest': {'Fagaras': 211, 'Pitesti': 101, 'Giurgiu': 90, 'Urziceni': 85},
    'Giurgiu': {'Bucharest': 90},
    'Urziceni': {'Bucharest': 85, 'Vaslui': 142, 'Hirsova': 98},
    'Hirsova': {'Urziceni': 98, 'Eforie': 86},
    'Eforie': {'Hirsova': 86},
    'Vaslui': {'Urziceni': 142, 'Iasi': 92},
    'Iasi': {'Vaslui': 92, 'Neamt': 87},
    'Neamt': {'Iasi': 87}
}

# 2. 根据图片右侧表格，定义各个城市到 Bucharest 的直线距离启发式数值 (h(n))
heuristic = {
    'Arad': 366, 'Bucharest': 0, 'Craiova': 160, 'Drobeta': 242, 'Eforie': 161,
    'Fagaras': 178, 'Giurgiu': 77, 'Hirsova': 151, 'Iasi': 226, 'Lugoj': 244,
    'Mehadia': 241, 'Neamt': 234, 'Oradea': 380, 'Pitesti': 98,
    'Rimnicu Vilcea': 193, 'Sibiu': 253, 'Timisoara': 329, 'Urziceni': 80,
    'Vaslui': 199, 'Zerind': 374
}

def a_star_search(graph, start, goal, h):
    """
    A* 算法实现
    """
    # open_set 是一个优先队列，存放元组: (f_score, 当前节点名字)
    # 使用 heapq 可以自动保证每次弹出的都是 f(n) 最小的节点
    open_set = []
    heapq.heappush(open_set, (0 + h[start], start))

    # came_from 用于记录路径，key 是节点，value 是它的父节点
    came_from = {}

    # g_score 记录从起点到每个节点的实际最低代价，初始化为无穷大
    g_score = {node: float('inf') for node in graph}
    g_score[start] = 0

    while open_set:
        # 弹出当前 f(n) 最小的节点作为当前探索节点
        current_f, current_node = heapq.heappop(open_set)

        # 如果到达目标节点，开始回溯路径
        if current_node == goal:
            path = []
            while current_node in came_from:
                path.append(current_node)
                current_node = came_from[current_node]
            path.append(start)
            path.reverse() # 反转得到正向路径
            return path, g_score[goal]

        # 遍历当前节点的所有相邻城市
        for neighbor, distance in graph[current_node].items():
            # 计算走到邻居节点的暂定实际代价: g(n) = 起点到 current 的代价 + current 到 neighbor 的距离
            tentative_g_score = g_score[current_node] + distance

            # 如果找到了一条实际代价更小的路径，则更新数据
            if tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current_node
                g_score[neighbor] = tentative_g_score
                
                # 计算 f(n) = g(n) + h(n)
                f_score = tentative_g_score + h[neighbor]
                
                # 将邻居节点推入优先队列
                heapq.heappush(open_set, (f_score, neighbor))

    return None, float('inf') # 如果优先队列空了还没找到，说明不连通

# 3. 运行算法并输出结果
start_city = 'Arad'
goal_city = 'Bucharest'
path, total_cost = a_star_search(graph, start_city, goal_city, heuristic)

print(f"算法任务: 寻找从 {start_city} 到 {goal_city} 的最短路径")
print("-" * 50)
if path:
    print(f"A* 算法找到的最优路径: {' -> '.join(path)}")
    print(f"总路径代价: {total_cost}")
else:
    print("未找到有效路径")
