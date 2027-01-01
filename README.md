# STM32H723 RoboMaster 步兵机器人电控工程 (`rm_project`)

主控硬件：**达妙 DM-MC-Board02（STM32H723VGT6，480 MHz Cortex-M7）**  
构建工具：**CMake + Ninja + arm-none-eabi-gcc**（`AutoSources.cmake` 自动递归收集 `APP`、`BSP`、`modules` 源码）

---

## 一、 工程架构与核心约定（换电脑接着写必看）

本工程采用三层解耦架构 + **静态强类型黑板总线（`robot_msg_bus.h`）**，不搞动态链表/字符串匹配的消息中心：

1. **`BSP/`（板级支持层）**：封装 STM32H7 外设硬件细节（FDCAN 过滤器与收发、SPI DMA 互斥与片选、UART DMA + IDLE + 环形 FIFO）。
2. **`modules/`（纯算法与单设备协议层）**：只做数学解算或单器件协议解析（如 `chassis`、`PID`、`slope`、`C620`、`power_meter`、`power__limit`、`BMI088`、`attitude`、`Gamepad`、`ws2812`），**不创建 FreeRTOS 任务，不直接跨模块耦合**。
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
| 底盘 4×M3508（C620） | `FDCAN1` (1 Mbps) | `PD0 (RX)` / `PD1 (TX)` | 已完成 |
| PIP 彩屏功率计 (`0x300/0x301`) | `FDCAN2` (500 kbps, Offset=512) | `PB5 (RX)` / `PB6 (TX)` | 已完成 |
| 手柄接收链路 (36B CRC16) | `UART7` (115200 8N1, DMA+IDLE) | `PE7 (RX)` / `PE8 (TX)` | 已完成 |
| 板载 WS2812 状态彩灯 | `SPI6` (只发 7.5Mbps) | `PA7 (SPI6_MOSI)` | 已完成 |
| 板载无源蜂鸣器 (4kHz) | `TIM12_CH2` | `PB15` | 待接入 |
| IMU 恒温加热电阻 | `TIM3_CH4` | `PB1` | 可选 |
| 第三路 CAN（上下板通信 `0x401/0x402`） | `FDCAN3` (1 Mbps, Offset=1024) | `PD12 (RX)` / `PD13 (TX)` | 已完成（待联调） |
| 舵机 PWM（弹舱盖等） | `TIM1` / `TIM2` | `PA0 / PA2 / PE9 / PE13`（需开 `PC15` 5V 供电） | 待接入 |

---

## 二、 已完成进度清单

- [x] **底层驱动**：`bsp_can`、`bsp_spi`（`RAM_D1 .dma_buffer`）、`bsp_uart`（环形 FIFO + 溢出自愈）
- [x] **姿态解算**：BMI088 1.6 kHz 中断采样 + VQF 姿态融合 + DWT 微秒级 `dt` + 上电静止零位标定（`zero_ready`）+ 连续多圈偏航角 `yaw_total_deg`
- [x] **底盘基础闭环**：X 型全向轮逆运动学 `Chassis_Solve` + 正运动学 `Chassis_Forward`（实测车速反馈）+ 1 kHz C620 速度闭环（全重 + 胶轮落地实测标定：`kp=95, ki=25, kf=2.0, kc={400, 650, 380, 280}`、正反转对称加减速斜坡 `slope (2.0 / 3.5)`、堵转检测自动重试）
- [x] **底盘陀螺仪闭环（阶段 1.3）**：`gamepad_control.c` 订阅 `imu_state`，已实现上电校准门禁、在线总开关 `g_gamepad_control_enable`、直线航向锁定（`Yaw_Kp=0.18, Yaw_Kd=0`，+30° 阶跃 0.4s 定稳）、X 键上升沿切换小陀螺与无头平移坐标变换
- [x] **PIP 彩屏功率计接入（`FDCAN2`）**：`modules/power_meter/` 小端解析 `0x300`（电压/电流/状态）与 `0x301`（功率/电能），已上板实测接通（`voltage≈25.76V`、静态 `power≈5.69W`），发布至 `g_robot_bus.power_meter_state`
- [x] **底盘动态功率限制模型（阶段 2）**：`modules/power__limit/` 二次方程四轮等比缩放功率限制，实车联测拟合 120 W 底盘功率模型（`limit_a=8.0A, k0=0.28, k1=0.030, k2=0.25, p_static=5.6W, p_limit=115.0W`），已接入 `c620_task.c` 替换原固定 `2.4A` 限流
- [x] **遥控链路 & 网页模拟手柄上位机**：36 字节 CRC16 协议解析 + 50 ms 失联保护 + `tools/gamepad_sim.html`（Chrome/Edge Web Serial `115200 8N1`，已同步写入 `rm_project.ioc`；支持 Web Worker 后台 50 Hz 保活、控制开关、键盘 `WASD/QE/X`、虚拟双摇杆与物理手柄直通）
- [x] **上下板 CAN 通信（`FDCAN3`，双板方案）**：`modules/gimbal_link/` + `gimbal_link_task`（100 Hz），接收云台 C5 发来的 `0x401`（`vx, vy, yaw_rel, mode, seq`，50 ms 超时）并在云台在线时接管 `chassis_cmd`（支持停机/跟随/小陀螺/分离及 `yaw_rel` 坐标系旋转；离线自动发一次停机后回退手柄直控），同时回传 `0x402`（实测 `wz_real_rad_s`、状态位及预留裁判系统字节）
- [x] **WS2812 状态指示灯 (`led_task`)**：
  * 黄灯闪烁：IMU 上电静止零位标定中（勿动车）
  * 红灯闪烁：底盘有电机掉线或硬件故障码
  * 蓝灯常亮：IMU 与电机正常，等待手柄连接
  * 绿灯常亮：整车就绪

---

## 三、 下一步开发顺序与详细实现指南

### 阶段 1.2（已完成） —— 指示灯验收 & 摩擦前馈闭环标定手册

#### A. WS2812 状态灯上电验收
1. 板子平放不动上电：前 2.5~3 秒应**黄灯闪烁**（陀螺仪零位标定中，勿碰车）；
2. 标定完成后：
   * 若 24V 电机未通电或任意 C620 掉线 $\rightarrow$ **红灯闪烁**；
   * 若 4 个电机全部在线、手柄未开 $\rightarrow$ **蓝灯常亮**；
   * 手柄连上且在线 $\rightarrow$ **绿灯常亮**。

#### B. 摩擦阻力前馈（`kc` & `kf`）落地闭环两速标定法（换轮/换地面/改悬挂后复用）
> **前提准备**：
> 1. **必须将车放在真实地面上测**，车前留出 1 米空地；
> 2. 在调试器中将 `g_gamepad_control_enable` 设为 **`0`**（无需重编固件，停用手柄覆写 `chassis_cmd`）；
> 3. 观察变量：`g_c620_speed_kp`、`g_c620_speed_ki`、`g_c620_speed_kf`、`g_c620_speed_kc[0..3]`、`g_c620_pid_integral[0..3]`、`g_c620_pid_out[0..3]`、`g_robot_bus.chassis_cmd.vx_mm_s`、`g_robot_bus.motor_state.vx_real_mm_s`。

1. **保持闭环运行**：`kp = 80.0f`、`ki = 30.0f`（不关 PI，避免单轮硬推与突破静摩擦后猛冲）。
2. **跑一慢一快两档**：
   * 慢速：给 `vx_mm_s = 100.0f` 走 ~1.5 秒，记录稳态 `g_c620_pid_integral[0..3]`，立刻归 `0` 停车；
   * 中速：给 `vx_mm_s = 500.0f` 走 ~1.0 秒，记录稳态 `g_c620_pid_integral[0..3]`，立刻归 `0` 停车。
3. **两条口诀收口**：
   * **定 `kf`**：比较慢速与中速的四轮积分均值——若整体无漂移则 `kf` 已准；若中速均值明显偏大则加 `kf`（$\Delta k_f \approx \Delta \bar{I} / 63.6$），偏小则减 `kf`；
   * **定逐轮 `kc[i]`**：遵循“**正加负减，留 `+20` 正余量防窜车**”，使四轮稳态积分落回 `0 ~ +60` 区间。
4. 调完将 `g_gamepad_control_enable` 恢复为 `1`，并把新值写回 `c620_task.c`。

---

### 阶段 1.3（已完成） —— 底盘陀螺仪闭环（直线锁航向 + 陀螺仪小陀螺 + X 键切换）

已在 `gamepad_control.c` 中实现：
1. **上电校准门禁**：`!imu.zero_ready || !pad.online` 时强制停机并复位模式与航向目标；
2. **X 键上升沿模式切换**：按 Xbox `X`（`0x4000`）切换 `Chassis_Mode_Normal`（直线锁航向）与 `Chassis_Mode_Spin`（小陀螺），退出小陀螺时同步 `target_yaw_deg = imu.yaw_total_deg` 防倒转；
3. **直线航向锁定**：右摇杆超过死区（`1500`）时主动转向并实时跟随 `target_yaw_deg`；回中后纯 P 闭环（`Yaw_Kp = 0.18f, Yaw_Kd = 0.0f`，死区 `0.5°`，+30° 阶跃 0.4 s 定稳）；
4. **无头小陀螺坐标变换**：以进入瞬间车头角 `init_yaw_deg` 为操作手正前方，每 10 ms 按 $\theta = (\text{yaw\_total\_deg} - \text{init\_yaw\_deg}) \times \frac{\pi}{180}$ 将 $(v_{x,\text{cmd}}, v_{y,\text{cmd}})$ 旋转到车体系并叠加 `Yaw_wz_rad`。

---

### 当前下一步：阶段 2 —— 底盘动态功率限制模型（已完成）+ 坡道识别 + 板载蜂鸣器

1. **动态功率闭环（已完成，已替换 `c620_task.c` 固定 `2.4 A` 限流）**：
   * 在 `modules/power__limit/` 中实现四轮统一缩放模型：$P = k_0 \sum I_i \omega_i + k_1 \sum \omega_i^2 + k_2 \sum I_i^2 + P_{\text{static}}$，超限时解一元二次方程 $a s^2 + b s + c = 0$ 等比缩放四轮输出，保证高速前进小陀螺限功率时不走歪；
   * 实车结合 `FDCAN2` 功率计同步采样拟合参数：`g_c620_speed_limit_a = 8.0f`、`k0 = 0.28f`、`k1 = 0.030f`、`k2 = 0.25f`、`p_static = 5.6f`、`p_limit = 115.0f`（120 W 上限留 5 W 裕量）。
2. **坡道倾角识别（待做）**：利用 `imu_state.pitch_deg` 识别爬坡（$>8^\circ$），按重心后移比例提高后两轮力矩/功率权重，减少前轮空转打滑。
3. **板载蜂鸣器 (`PB15 / TIM12_CH2`，待做)**：陀螺仪标定完成提示音、模式切换提示音、电机故障报警音。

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

### 阶段 4 —— 云台双板联调（C593 云台板 + H723 底盘板，已完成跟随与小陀螺验收）

已确定采用**双板方案**（云台板为达妙 `DM-MC-Board01-V2.0 / STM32C593RET6`，工程仓库 `RM_Gimbal`），遥控器接在云台 C5 上：
1. **双板 CAN 通信（已实机联调通过）**：
   * 物理链路：C5 `FDCAN2` ↔ 滑环 ↔ H723 `FDCAN3`（经典 CAN 1 Mbps，小端 8 字节；若滑环干扰大可切换两板均有的硬件 RS-485 `USART2`）；
   * `0x401`（C5 → H7，200 Hz）：`[0..1] vx_mm`、`[2..3] vy_mm`、`[4..5] yaw_rel_deg*100`、`[6] mode (0=停机/1=跟随/2=小陀螺/3=分离)`、`[7] seq`；
   * `0x402`（H7 → C5，100 Hz）：`[0..1] wz_real_rad_s*1000`、`[2..5]` 预留（后续填裁判系统枪口热量/弹速）、`[6] status`、`[7] seq`。
2. **底盘跟随与真·小陀螺（已写入 `gimbal_link_task.c` 并实机验收）**：
   * 云台在线时 `gamepad_control.c` 门禁 0 完全让权，由 `gimbal_link_task` 接管 `g_robot_bus.chassis_cmd`；云台离线时触发一次零速停机并回退本地手柄直控。
   * **模式 1 底盘跟随**：滞回死区（`1.8°` 启动、`0.9°` 且 `|gyro|<0.35` 退出）+ 输出微死区（`<0.15 rad/s` 归零防敲击 `±kc` 抖动）+ **BMI088 真实陀螺仪物理制动距离预测**（$\theta_{\text{stop}}=\omega|\omega|/(2a)$，`kp=0.24, brake_acc=6.5, kd=0.22, max_wz=4.5`），实测 ±100° 双向零超调无抖动停在 `±0.35°` 内。
   * **模式 2 真·小陀螺**：连续旋转 1.5 圈滑环零丢帧，云台稳瞄误差 `±0.11°`；待下次通电补验模式 3 斜向平移矩阵方向。

---

### 阶段 5 —— 裁判系统 + 超级电容 + 视觉自瞄 + UI

1. **裁判系统串口解析 (`referee_task`)**：复用 `bsp_uart` 环形 FIFO，解析 `0xA5` 帧头 + CRC8/CRC16，将真实底盘功率上限、60J 缓冲能量、枪口热量、实测弹速发布到 `g_robot_bus.referee_state`（闭环修正摩擦轮转速与底盘功率上限）。
2. **超级电容 CAN 模块**：实时管理缓冲能量与电容剩余电压，冲刺/爬坡释放超电功率。
3. **视觉自瞄通信（USB CDC / 高速串口）**：发送当前云台四元数/欧拉角与弹速给上位机（MiniPC），接收自瞄目标角度与开火指令，在 `gamepad_control` 中按左扳机 `lt` 一键切自瞄接管。
4. **操作手客户端 UI 绘制**：准星、小陀螺/弹舱盖状态指示、超级电容电量条、车身轮廓线与云台朝向指示。
