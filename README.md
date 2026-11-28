# STM32H723 RoboMaster 步兵机器人电控工程 (`rm_project`)

主控硬件：**达妙 DM-MC-Board02（STM32H723VGT6，480 MHz Cortex-M7）**  
构建工具：**CMake + Ninja + arm-none-eabi-gcc**（`AutoSources.cmake` 自动递归收集 `APP`、`BSP`、`modules` 源码）

---

## 一、 工程架构与核心约定（换电脑接着写必看）

本工程采用三层解耦架构 + **静态强类型黑板总线（`robot_msg_bus.h`）**，不搞动态链表/字符串匹配的消息中心：

1. **`BSP/`（板级支持层）**：封装 STM32H7 外设硬件细节（FDCAN 过滤器与收发、SPI DMA 互斥与片选、UART DMA + IDLE + 环形 FIFO）。
2. **`modules/`（纯算法与单设备协议层）**：只做数学解算或单器件协议解析（如 `chassis`、`PID`、`slope`、`C620`、`BMI088`、`attitude`、`Gamepad`、`ws2812`），**不创建 FreeRTOS 任务，不直接跨模块耦合**。
3. **`APP/`（应用与任务层）**：
   * **`APP/message/robot_msg_bus.h`（整车唯一数据交换黑板）**：
     * **铁律**：任务与任务之间**绝不互相 `#include`**，所有跨任务状态与指令统一通过 `g_robot_bus` 用 `BUS_Publish` / `BUS_SUBSCRIBE`（关中断整包原子拷贝）交换。
     * **单一写者原则**：每个状态结构体只有唯一的生产者任务能写；控制指令（`chassis_cmd`、未来的 `gimbal_cmd` / `shoot_cmd`）全车只允许总控任务（`gamepad_control`）写，避免多源冲突。
   * **`APP/init/`**：调度器启动前完成外设实例注册与陀螺仪初始零偏标定。
   * **`APP/task/app_task/`**：集中管理全车所有 FreeRTOS 任务的栈大小、优先级与句柄。

### 板载硬件资源分配表（DM-MC-Board02）

| 功能模块 | 外设接口 | 引脚 | 当前状态 |
| :--- | :--- | :--- | :--- |
| 板载 IMU（BMI088） | `SPI2` + EXTI | `PB13/PC1/PC2_C`，CS:`PC0/PC3_C`，INT:`PE10/PE12` | 已完成 |
| 底盘 4×M3508（C620） | `FDCAN1` | `PD0 (RX)` / `PD1 (TX)` | 已完成 |
| 手柄接收链路 | `UART7` (DMA+IDLE) | `PE7 (RX)` / `PE8 (TX)` | 已完成 |
| 板载 WS2812 状态彩灯 | `SPI6` (只发 7.5Mbps) | `PA7 (SPI6_MOSI)` | 已完成 |
| 板载无源蜂鸣器 (4kHz) | `TIM12_CH2` | `PB15` | 待接入 |
| IMU 恒温加热电阻 | `TIM3_CH4` | `PB1` | 可选 |
| 第二路 CAN（云台/发射） | `FDCAN2` / `FDCAN3` | `PB5/PB6` 或 `PD12/PD13` | 待接入 |
| 舵机 PWM（弹舱盖等） | `TIM1` / `TIM2` | `PA0 / PA2 / PE9 / PE13`（需开 `PC15` 5V 供电） | 待接入 |

---

## 二、 已完成进度清单

- [x] **底层驱动**：`bsp_can`、`bsp_spi`（`RAM_D1 .dma_buffer`）、`bsp_uart`（环形 FIFO + 溢出自愈）
- [x] **姿态解算**：BMI088 1.6 kHz 中断采样 + VQF 姿态融合 + DWT 微秒级 `dt` + 上电静止零位标定（`zero_ready`）+ 连续多圈偏航角 `yaw_total_deg`
- [x] **底盘基础闭环**：麦轮逆运动学 `Chassis_Solve` + 正运动学 `Chassis_Forward`（实测车速反馈）+ 1 kHz C620 速度闭环（含粘滞前馈 `kf` + 库伦静摩擦前馈 `kc`、加减速斜坡 `slope`、堵转检测自动重试）
- [x] **遥控与消息黑板**：36 字节 CRC16 手柄协议解析 + 50ms 失联保护 + `robot_msg_bus` 整车黑板总线
- [x] **WS2812 状态指示灯 (`led_task`)**：
  * 黄灯闪烁：IMU 上电静止零位标定中（勿动车）
  * 红灯闪烁：底盘有电机掉线或硬件故障码
  * 蓝灯常亮：IMU 与电机正常，等待手柄连接
  * 绿灯常亮：整车就绪

---

## 三、 下一步开发顺序与详细实现指南

### 阶段 1.2（代码已完成，上楼实测手册） —— 指示灯验收 & 摩擦前馈标定步骤

#### A. WS2812 状态灯上电验收
1. 板子平放不动上电：前 2.5~3 秒应**黄灯闪烁**（陀螺仪零位标定中，勿碰车）；
2. 标定完成后：
   * 若 24V 电机未通电或任意 C620 掉线 $\rightarrow$ **红灯闪烁**；
   * 若 4 个电机全部在线、手柄未开 $\rightarrow$ **蓝灯常亮**；
   * 手柄连上且在线 $\rightarrow$ **绿灯常亮**。

#### B. 摩擦阻力前馈（`kc` & `kf`）落地实测标定步骤
> **前提准备**：
> 1. **必须将车放在真实比赛地面上测**（架空测无地面正压力，摩擦力不准），车前留出 1 米空地；
> 2. 临时将 `APP/init/app_init.h` 中的 `#define APP_GAMEPAD_CONTROL_ENABLE` 改为 `0` 编译烧录（防止手柄控制任务每 10ms 把 `chassis_cmd` 刷回 0）；
> 3. 在调试器 Watch 窗口添加以下变量：
>    * `g_c620_speed_kp`、`g_c620_speed_ki`、`g_c620_speed_kf`、`g_c620_speed_kc`
>    * `g_robot_bus.chassis_cmd.vx_mm_s`（发测试车速）
>    * `g_robot_bus.motor_state.vx_real_mm_s`（看正解算实测车速）
>    * `g_c620_speed_rpm`（看 4 个轮子各自转速）
>    * `g_c620_pid_integral`（看 4 个轮子积分项）

1. **第一步：测起步静摩擦 `g_c620_speed_kc`**
   * 在 Watch 窗口将 `g_c620_speed_kp = 0`、`g_c620_speed_ki = 0`、`g_c620_speed_kf = 0`、`g_c620_speed_kc = 0`；
   * 令 `g_robot_bus.chassis_cmd.vx_mm_s = 100.0f`（对应轮速约 26 rpm > 5 rpm 过渡区，确保吃满 `+kc`）；
   * 将 `g_c620_speed_kc` 从 `50 -> 100 -> 150 -> 200 -> 250...` 逐步每次 `+50` 往上加，观察 `g_c620_speed_rpm[0..3]` 各自刚开始变成非零（车轮开始慢速蠕动）时的临界值。
   * **如果四个轮子临界值不一样怎么填？**
     * **相差不大（20% 以内，如 `280 ~ 340`）**：按**最小（最松、最先转）的那个轮子临界值 × 0.8** 填入 `g_c620_speed_kc`（例如 `280 × 0.8 ≈ 220`），绝不按最大值填以免松的轮子过补偿乱窜，剩余小差距交给 `kp` 1ms 内抹平。
     * **前后配重/减速箱差距很大（如前轮 `220` 就转、后轮要 `420` 才转）**：将 `c620_task.c` 里的 `g_c620_speed_kc` 改为 4 元素数组：
       ```c
       float g_c620_speed_kc[APP_C620_MOTOR_NUM] = {250.0f, 250.0f, 250.0f, 250.0f};
       // C620_SpeedLoop 循环内改为：
       speed_pid[i].kc = g_c620_speed_kc[i];
       ```
       把测出的 4 个轮子临界值分别 `× 0.8` 填入对应下标即可彻底消除配重与个体差异。

2. **第二步：测粘滞阻尼前馈 `g_c620_speed_kf`**
   * 保持 `kp = 0`、`ki = 0`，填好刚测出的 `kc`；
   * 令 `g_robot_bus.chassis_cmd.vx_mm_s = 600.0f`（测试完及时改回 `0` 停车）；
   * 微调 `g_c620_speed_kf`（默认 `3.0f`），使实测车速 `g_robot_bus.motor_state.vx_real_mm_s` 光靠前馈就能稳定跑到目标的 **85% ~ 90%（约 `510 ~ 540 mm/s`）**。

3. **第三步：恢复闭环检验成果**
   * 先把 `vx_mm_s` 改回 `0`，再将 `g_c620_speed_kp` 改回 `120.0f`、`g_c620_speed_ki` 改回 `30.0f`；
   * 把测试好的 `kc` 和 `kf` 数值写回 `c620_task.c` 源码固定下来，并将 `APP_GAMEPAD_CONTROL_ENABLE` 改回 `1`；
   * 用手柄慢推/快推测试：观察 `g_c620_pid_integral[0..3]`，调准后积分项全程只会在 **`0` 附近小范围（±60 内）浮动**，轻推摇杆零死区起步、松手干脆刹停。

---

### 当前下一步：阶段 1.3 —— 底盘陀螺仪闭环（直线锁航向 + 陀螺仪小陀螺 + 模式切换）

在 `gamepad_control.c` 中订阅 `g_robot_bus.imu_state`（零新硬件）：
1. **上电校准门禁**：`!imu.zero_ready` 时强制调用 `Gamepad_Control_Stop()` 不发车速。
2. **底盘模式状态机**：检测手柄 `pad.buttons` 按键上升沿（`pressed = pad.buttons & (~s_last_buttons)`），切换：
   * `CHASSIS_MODE_NORMAL`（普通模式 + 陀螺仪航向锁定）
   * `CHASSIS_MODE_SPIN`（小陀螺模式 + 变速旋转）
3. **直线航向锁定（防麦轮跑偏）**：
   * 右摇杆有输入（`|rx| > 死区`）时：正常给 `cmd.wz_rad_s`，同时实时令 `s_target_yaw_deg = imu.yaw_total_deg`；
   * 右摇杆回中时：用角度 `Pid_Instance` 计算 `s_target_yaw_deg - imu.yaw_total_deg` 输出给 `cmd.wz_rad_s`，走直线被撞也能自动修回原车头方向。
4. **陀螺仪小陀螺（无头平移坐标变换）**：
   * 记录进入受控时的初始车头角 `s_init_yaw_deg`，计算当前车头转角 $\theta = (\text{yaw\_total\_deg} - \text{init\_yaw\_deg}) \times \frac{\pi}{180}$；
   * 将操作手视角速度 $(v_{x,\text{cmd}}, v_{y,\text{cmd}})$ 旋转到车体坐标系：
     $$v_{x,\text{chassis}} = v_{x,\text{cmd}} \cos\theta + v_{y,\text{cmd}} \sin\theta$$
     $$v_{y,\text{chassis}} = -v_{x,\text{cmd}} \sin\theta + v_{y,\text{cmd}} \cos\theta$$
   * 同时给 `cmd.wz_rad_s` 赋固定或正弦变速角速度 $\omega_0 + A\sin(\omega t)$（防敌方自瞄预测）。

---

### 阶段 2 —— 底盘功率限制模型 + 坡道识别 + 板载蜂鸣器

1. **动态功率闭环（替换 `c620_task.c` 里的固定 `1.25A` 限流）**：
   * 建立电机功率估算模型：$P_i = k_0 I_i \omega_i + k_1 \omega_i^2 + k_2 I_i^2 + P_{\text{static}}$；
   * 当四轮总预测功率 $\sum P_i > P_{\text{limit}}$（如 45W / 60W）时，解二次方程求统一缩放系数 $s \in (0, 1]$ 等比缩放四轮输出，保证小陀螺平移限功率时不走歪弧线。
2. **坡道倾角识别**：利用 `imu_state.pitch_deg` 识别爬坡（$>8^\circ$），按重心后移比例提高后两轮力矩/功率权重，减少前轮空转打滑。
3. **板载蜂鸣器 (`PB15 / TIM12_CH2`)**：陀螺仪标定完成提示音、模式切换提示音、电机故障报警音。

---

### 阶段 3 —— 发射机构（摩擦轮 + 拨弹盘 + 防卡弹 + 虚拟热量）

1. **电机驱动复用**：复用 `C620`（`0x1FF` 控制 ID 5~8）驱动 2 个摩擦轮 M3508 + 1 个拨弹盘 M2006（C610 报文与 C620 一致，减速比 `36:1`，满量程电流 `10000 ↔ 10A`）。
2. **发射任务 `shoot_task`**：
   * 双摩擦轮速度闭环；
   * 拨弹盘单发（角度闭环每次累加一格弹丸角度）/ 连发（速度闭环）；
   * **防卡弹自动反转退弹**：直接检测 `pid.blocked == 1`，触发后目标角度回退半格反转吐弹，解除后再恢复正转；
   * **本地虚拟枪口热量预测**：每拨一发本地立即累加 10 热量、每毫秒按冷却速率衰减，接近上限提前停火防超热量扣血；
   * **弹舱盖 PWM 舵机联动**：开盖补弹时强制停转摩擦轮。

---

### 阶段 4 —— 云台控制（GM6020）与底盘跟随联动

1. **硬件拓扑关注点**：云台需过滑环 360° 旋转，且 BMI088 需测云台绝对空间姿态：
   * *单板方案（板装云台）*：`FDCAN1` 过滑环控底盘四轮 + 超电，`FDCAN2` 控云台 Pitch + 摩擦轮 + 拨弹盘；
   * *双板方案*：上下板通过 CAN 自定义帧互发 `Bus_Chassis_Cmd` 与裁判系统状态。
2. **`modules/GM6020/` 驱动**：仿照 `c620.c` 实现反馈帧解析与电压/电流控制帧发送。
3. **云台串级 PID (`gimbal_task`)**：
   * Yaw / Pitch 双环：角度外环（`imu_state` 绝对角反馈）$\rightarrow$ 角速度内环（陀螺仪角速度反馈）；
   * **Pitch 余弦重力前馈**：补偿枪管重心偏置 $I_g = k_g \cos(\theta_{\text{pitch}})$；
   * **小陀螺云台前馈解耦**：根据底盘实测角速度 `wz_real_rad_s` 前馈补偿滑环轴承摩擦；
   * **Pitch 编码器软限位**与**一键 180° 掉头**。
4. **底盘跟随云台**：
   * 用云台 Yaw 电机编码器 `ecd` 与机械中值 `center_ecd` 的夹角 $\theta_{\text{err}}$ 替代阶段 1.3 的纯陀螺仪夹角：
     * 正向跟随（$0^\circ$ 对齐枪口）
     * 侧身迎敌跟随（$45^\circ$ 斜身减小受弹面积）
     * 真·小陀螺（始终以云台枪口方向为操作手正前方）

---

### 阶段 5 —— 裁判系统 + 超级电容 + 视觉自瞄 + UI

1. **裁判系统串口解析 (`referee_task`)**：复用 `bsp_uart` 环形 FIFO，解析 `0xA5` 帧头 + CRC8/CRC16，将真实底盘功率上限、60J 缓冲能量、枪口热量、实测弹速发布到 `g_robot_bus.referee_state`（闭环修正摩擦轮转速与底盘功率上限）。
2. **超级电容 CAN 模块**：实时管理缓冲能量与电容剩余电压，冲刺/爬坡释放超电功率。
3. **视觉自瞄通信（USB CDC / 高速串口）**：发送当前云台四元数/欧拉角与弹速给上位机（MiniPC），接收自瞄目标角度与开火指令，在 `gamepad_control` 中按左扳机 `lt` 一键切自瞄接管。
4. **操作手客户端 UI 绘制**：准星、小陀螺/弹舱盖状态指示、超级电容电量条、车身轮廓线与云台朝向指示。
