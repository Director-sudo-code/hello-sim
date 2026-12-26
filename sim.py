"""
3智能体集群轨迹仿真
协同规则：
1.朝向共同目标点移动
2.与令居移动速度保持一致
3.彼此间保持最小距离"""

import numpy as np
import matplotlib.pyplot as plt
#1.参数设置
num_agents = 10            #无人机数量
steps = 300               #仿真步数
dt = 0.1                  #时间步长
target = np.array([10.0,10.0])          #共同目标点
rng = np.random.default_rng(42)         #固定随机种子，便于复现

#初始位置（3，2）与初始速度（3,2）
positions = rng.uniform(0, 3, size=(num_agents, 2))
velocities = rng.uniform(-0.5, 0.5, size=(num_agents, 2))

#保存步骤位置
history = [positions.copy()]

#控制权重
w_target = 1.0              #向目标移动
w_align = 0.1               #速度一致性
w_separate = 1.8            #避免碰撞
leader_idx = 0              #0号机作为领航者
min_dist = 1.0              #最小安全距离
v_max = 2.0                 #最大速度限制
w_damp = 0.5              #速度阻尼系数





#2.主仿真循环
offsets = np.zeros((num_agents,2))
for i in range(num_agents):
    if i != leader_idx:
        angle = 2 * np.pi * (i - 1) / (num_agents - 1)
        radius = 2.0                                        #编队半径
        offsets[i] = np.array([radius * np.cos(angle), radius * np.sin(angle)])

#异常监控参数
error_threshold = 2.5           #从机偏离期望槽位阈值（m）
grace_steps = 80                #起飞集合阶段
alert_cooldown = 30             #同一架无人机报警冷却步数
last_alert_step = [-999] * num_agents
alerts = []

for step in range(steps):
    #两两位置差：diff[i, j] = positions[j] - positions[i]
    diff = positions[None, :, :] - positions[:, None, :]
    dist = np.linalg.norm(diff, axis=2) + 1e-6          #加小量防止除0
    
    acc = np.zeros_like(positions)
    
    for i in range(num_agents):                
        #目标吸引
        if i == leader_idx:
            goal = target
        else :
            goal = positions[leader_idx] + offsets[i]
        acc[i] += w_target * (goal - positions[i])

        for j in range(num_agents):
            if i == j:
                continue

            acc[i] += w_align * (velocities[j] - velocities[i])

            if dist[i, j] < min_dist:
                push_dir = (positions[i] - positions[j]) / dist[i, j]
                acc[i] += w_separate * push_dir

    #更新速度并且限制幅度
    velocities += acc * dt
    speeds = np.linalg.norm(velocities, axis=1,keepdims=True)
    velocities = np.where(speeds > v_max, velocities / speeds * v_max, velocities)

    for i in range(num_agents):
        if i == leader_idx:
            goal = target 
        else:
            positions[leader_idx] + offsets[i]
        
        d_goal = np.linalg.norm(goal - positions[i])

        if d_goal < 2.0:
            slowdown = np.clip(d_goal / 2.0, 0.2, 1.0)
            velocities[i] *= slowdown

    #更新位置
    positions += velocities * dt
    history.append(positions.copy())

    if step >= grace_steps:
        for i in range(num_agents):
            if i == leader_idx:
                continue

            expected = positions[leader_idx] + offsets[i]
            err = np.linalg.norm(expected - positions[i])

            if err > error_threshold and (step - last_alert_step[i] >= alert_cooldown):
                last_alert_step[i] = step
                msg = f"[上报人工] step {step}: UAV{i+1} 偏离编队 {err:.2f} m."
                print(msg)
                alerts.append((step, f"UAV{i+1}", round(err, 2), "formation_deviation"))

#最终收敛检查
final_leader_dist = np.linalg.norm(positions[leader_idx] - target)

slave_errors = []
for i in range(num_agents):
    if i == leader_idx:
        continue
    expected = positions[leader_idx] + offsets[i]
    
slave_errors.append(np.linalg.norm(expected - positions[i]))
max_slave_err = max(slave_errors) if slave_errors else 0.0

if final_leader_dist <= 0.5 and max_slave_err <= 1.5:
    print("[系统状态]主机已到达目标，编队收敛正常")
else:
    msg = (

        f"[上报人工]主机未能在预期时间内到达目标，"
        f"剩余距离{final_leader_dist:.2f}m,从机最大偏差{max_slave_err:.2f} m."
    )
    print(msg)
    alerts.append((
        steps,
        "LEADER/ALL",
        round(final_leader_dist, 2),
        "final_convergence_failure"
    ))

import csv

with open("alerts.csv", "w", newline="", encoding="utf-8") as f:
    writer = csv.writer(f)
    writer.writerow(["step", "uav", "error_m", "type"])
    writer.writerows(alerts)


#3.可视化
history = np.array(history)                     #形状：（steps+1, num_agents,2）
cmap = plt.get_cmap('tab20')
colors = [cmap(i % 20) for i in range(num_agents)]

plt.figure(figsize=(8, 8))

for i in range(num_agents):
    plt.plot(history[:, i, 0], history[:, i, 1], label=f'UAV{i+1}', color=colors[i])
    plt.scatter(history[0, i, 0], history[0, i, 1], color=colors[i], marker='o')
    plt.scatter(history[-1, i, 0],history[-1, i, 1], color=colors[i], marker='x', s=80)

plt.scatter(target[0], target[1], color='black', marker='*', s=200, label='Target')
plt.title(f'{num_agents}-Agent Swarm Trajectory Simulation')
plt.xlabel('X Position (m)')
plt.ylabel('Y Position (m)')
plt.legend()
plt.grid(True)
plt.axis('equal')
plt.savefig('trajectory.png',dpi=150)
plt.show()

print("仿真完成，轨迹图已保存为trajectory.png")