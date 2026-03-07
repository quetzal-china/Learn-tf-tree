# TF 坐标变换考核作业

## 作者信息
- **姓名**: liuyuxin
- **学号**: 2025303313
- **ROS 版本**: ROS2 Foxy

---

## 编译与运行

### 1. 编译功能包
```bash
cd ~/ros2_ws
colcon build --packages-select tf_work
```

### 2. 加载环境变量 (每次打开新终端必须执行)
```bash
source ~/ros2_ws/install/setup.bash
```

### 3. 可选：永久加载环境变量
```bash
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 任务运行命令

### 任务 1 - 静态 TF 树构建

**终端 1 - 启动节点:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch tf_work task1_static_tf.launch.py
```

**终端 2 - 查看 TF 树:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run tf2_tools view_frames.py
evince frames.pdf
```

**终端 2 - 或使用 rviz2 查看:**
```bash
cd ~/ros2_ws
source install/setup.bash
rviz2
```
> 在 Rviz2 中添加 `TF` 显示组件

---

### 任务 2 - 多机器人动态 TF 广播

**终端 1 - 启动节点:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch tf_work task2_dynamic_tf.launch.py
```

**终端 2 - 在 Rviz2 中查看:**
```bash
cd ~/ros2_ws
source install/setup.bash
rviz2
```

**终端 3 - 查看 TF 信息:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run tf2_tools tf2_monitor.py
```

---

### 任务 3 - TF 监听器与历史查询

**终端 1 - 启动监听器节点:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch tf_work task3_tf_listener.launch.py
```

**终端 2 - 启动 TF 广播 (任务 1 或任务 2):**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch tf_work task1_static_tf.launch.py
```

**终端 3 - 发送查询请求:**
```bash
cd ~/ros2_ws
source install/setup.bash
# 格式："source_frame,target_frame,timestamp_sec,timestamp_nanosec"
ros2 topic pub /target_query std_msgs/msg/String "{data: 'robot_0/odom,robot_0/base_link,1234567890,0'}"
```

**终端 4 - 查看查询结果:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 topic echo /tf_query_result
```

---

### 任务 4 - 动态 TF 树重构 (选做)

**终端 1 - 启动动态管理节点:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch tf_work task4_dynamic_manager.launch.py
```

**终端 2 - 发送抓取/释放命令:**
```bash
cd ~/ros2_ws
source install/setup.bash

# robot_0 抓取 robot_1
ros2 topic pub /grasp_command std_msgs/msg/String "{data: 'grasp robot_0 robot_1'}"

# robot_0 释放 robot_1
ros2 topic pub /grasp_command std_msgs/msg/String "{data: 'release robot_0 robot_1'}"
```

**终端 3 - 查看 TF 树状态:**
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run tf2_tools tf2_monitor.py
```

---

## TF 树结构

### 任务 1/2/3 结构
```
world → odom → base_link → base_footprint
                         → arm_base → arm_joint1 → arm_joint2 → gripper
```

### 任务 4 结构 (简化，忽略 odom)
```
world → base_link → base_footprint
                  → arm_base → arm_joint1 → arm_joint2 → gripper
```

---

## 提交文件结构
```
[舞基考核]-lyx-2025303313/
├── tf_work/           # 功能包源码
├── result/
│   ├── task1/         # 任务 1 运行截图 (终端输出 + Rviz)
│   ├── task2/         # 任务 2 运行截图 (终端输出 + Rviz)
│   ├── task3/         # 任务 3 运行截图 (终端输出 + 查询结果)
│   └── task4/         # 任务 4 运行截图 (可选)
└── note/
    ├── 学习笔记.pdf
    └── 做题思路.pdf
```

---

## 常见问题

### 问题 1: `Package 'tf_work' not found`
**原因:** 未加载环境变量  
**解决:**
```bash
source ~/ros2_ws/install/setup.bash
```

### 问题 2: `view_frames.py: command not found`
**原因:** 未安装 tf2_tools  
**解决:**
```bash
sudo apt install ros-foxy-tf2-tools
```

### 问题 3: Rviz2 中看不到 TF
**解决:** 
1. 确保 Fixed Frame 设置为 `world`
2. 在 Displays 中添加 `TF` 组件
3. 确认 TF 广播节点正在运行

---

## 笔记
- 学习笔记和做题思路需导出为 PDF 格式放入 `note/` 目录
- 运行结果截图需标注任务编号放入 `result/taskX/` 目录
