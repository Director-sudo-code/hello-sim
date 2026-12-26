项目简介：10机领航-跟随集群仿真
协同规则：目标吸引，速度一致，避碰，编队偏移
异常监控：起飞宽限期，偏离阈值，冷却周期，最终收敛检查
运行方法：
    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements.txt
    python sim.py

输出文件：trajectory.png , alerts.csv
下一步计划：3D/ROS2/Gazebo 仿真 ， 避障 ， 地面站界面