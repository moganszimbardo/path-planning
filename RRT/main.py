import math
import matplotlib.pyplot as plt          # 导入绘图库
from matplotlib.patches import Rectangle # 导入矩形图形
import random

fig, ax = plt.subplots()         #创建画布和坐标轴,fig是整体,是画布，ax是坐标系
ax.set_xlim(0,200)     #设置x轴范围
ax.set_ylim(0,200)   #设置y轴范围
ax.set_aspect('equal')           #x轴y轴单位一样，不变形

obstacles = [
    (40,40,30,60),
    (100,80,20,30),
    (140,20,30,50),
]

#遍历每个障碍物，画成灰色矩形
for (x,y,w,h) in obstacles:
    ax.add_patch(Rectangle((x,y),w,h,color='gray'))

start = (10, 10)                            #起点坐标
goal  = (190, 190)
ax.plot(*start, 'go',markersize=10)   #g代表green，o代表圆点形状
ax.plot(*goal, 'ro',markersize=10)    #r代表red,*表示拆开start，本质和直接填写10，10没区别

class Node:
    def __init__(self,x,y):
        self.x = x
        self.y = y
        self.parent = None

def sample():
    return Node(random.uniform(0,200),random.uniform(0,200))

def nearest(tree, q_rand):    #返回的就是q_near
    min_dist = float('inf')
    nearest_node = None
    for node in tree:
        dist = math.sqrt((node.x - q_rand.x)**2 + (node.y - q_rand.y)**2)
        if dist < min_dist:
            min_dist = dist
            nearest_node = node
    return nearest_node


def steer(q_near, q_rand, step_size):  #找到q_new
    if step_size >= math.sqrt((q_near.x - q_rand.x)**2 + (q_near.y - q_rand.y)**2):
        q_new = q_rand
    else:
        theta = math.atan2(q_rand.y - q_near.y, q_rand.x - q_near.x)
        x_new = q_near.x + step_size * math.cos(theta)
        y_new = q_near.y + step_size * math.sin(theta)
        q_new = Node(x_new, y_new)
    q_new.parent = q_near
    return q_new

def is_collision_free(q_near, q_new, obstacles, n_checks=20):
    #分别取20个点，判断是不是在矩形障碍物内
    #n_check是数值,要写range
    for i in range(n_checks):
        t = i / n_checks
        x_new = q_near.x + t * (q_new.x - q_near.x)
        y_new = q_near.y + t * (q_new.y - q_near.y)
        #把路径上的点和障碍物范围做比较
        for (x, y, w, h) in obstacles:
            #判断是否在举行障碍物内
            #障碍物的x,定义的是左下角的x，y
            if x < x_new < x+w and y < y_new < y+h:
                return False  #在矩形范围内
    return True

def rrt(start, goal, obstacles, step_size=20, max_iter=500):
    #把起点加入树
    start_node = Node(start[0], start[1])
    goal_node = Node(goal[0], goal[1])
    tree = []
    tree.append(start_node)
    for i in range (max_iter):
        q_rand = sample()
        q_near = nearest(tree, q_rand)
        q_new = steer(q_near, q_rand, step_size)
        if is_collision_free(q_near, q_new, obstacles):  #如果没有碰到障碍物
            tree.append(q_new)
            dist_to_goal = math.sqrt((q_new.x - goal[0])**2 + (q_new.y - goal[1])**2)
            if dist_to_goal < step_size:
                path = []
                node = q_new
                while node is not None:
                    path.append(node)
                    node = node.parent
                path.reverse()  # 变成 [start → ... → goal]
                path.append(goal_node)  #加入终点到path
                return path

path = rrt(start, goal, obstacles)
if path:
    for i in range(len(path) - 1):
        ax.plot([path[i].x, path[i+1].x],
                [path[i].y, path[i+1].y], 'b-')

plt.show()
















