# 机场—无人机近场通信方案（讨论稿）

> 状态：讨论稿，硬件选型与接口字段尚未冻结。
> 范围：操作员起飞命令、裁判系统输入、机场机位状态、NFC 近场授权和机载 PX4/VIO 起飞控制。
> 不在范围：机场监视相机、视频回传与 OSD；飞行中的连续遥控；多机编队。
> 并发策略：机场全局互斥，一次只处理一个放行/起飞事务。本文不要求下一架必须等前一架降落；上一架已确认离位、事务锁已释放后，可以处理下一条命令。

## 1. 设计目标与基本原则

1. **机位号是机场坐标系中的地址，不是飞机身份。** `pad_id` 由机场与操作员界面使用；同一份机载程序可部署到所有飞机，NFC 令牌不包含机位号或比赛机器人身份。
2. **裁判系统是命令入口之一，NFC 是近场授权，不是飞控链路。** 比赛/客户端命令经裁判协议进入机场；NFC 只传一次性起飞授权。VIO、setpoint、PX4 控制和状态遥测使用机载 ROS/MAVROS/专网链路。
3. **失效时闭锁。** 命令来源不明、比赛状态过期、机位状态未知、令牌无效或机载健康检查未通过，均不得起飞。
4. **授权与起飞分阶段确认。** NFC 写入成功不代表机载已接受；机载接受不代表 PX4 已解锁；解锁也不代表已经离位。机场状态和客户端 ACK 必须区分这些阶段。
5. **一次事务最多触发一次起飞。** 重复消息、串口重连、NFC 重读或状态上报重发只能返回已有事务结果，不可重新触发。

## 2. 现有代码依据

### 2.1 客户端/裁判系统命令入口

`rm_ws/src/rm_control/rm_referee` 通过 115200 baud 串口解析裁判协议。`TARGET_POS_CMD`（`0x0303`）当前解码为 `rm_msgs/ClientMapSendData` 并发布 `client_map_send_data`。相关源码：

- [裁判协议消息定义](../../../rm_ws/src/rm_control/rm_msgs/msg/referee/ClientMapSendData.msg)
- [TARGET_POS_CMD 解码与发布](../../../rm_ws/src/rm_control/rm_referee/src/referee.cpp)
- [话题发布者](../../../rm_ws/src/rm_control/rm_referee/include/rm_referee/referee.h)
- [GameStatus 消息定义](../../../rm_ws/src/rm_control/rm_msgs/msg/referee/GameStatus.msg)

该消息包含 `command_keyboard`、`target_robot_ID`、`cmd_source` 和目标坐标等字段，但当前消息里没有明确的起飞 opcode、唯一请求号、确认序号或客户端二次确认状态。仓库可见源码中尚未找到机场端的放行消费者，也未找到自定义客户端 UI 的实现。因此：

- 起飞键值/命令编码必须与客户端实现方约定，不能仅凭字段名推断。
- `target_robot_ID` 是比赛系统机器人 ID，不可当作 `pad_id` 或飞机身份；只有在比赛规则明确要求目标机器人筛选时才作为机场的输入校验条件。
- 不应直接用 `command_keyboard` 的单个键值触发 NFC 写入。建议先在机场适配层转换为带唯一请求号的类型化请求，并执行幂等处理。
- 当前可见裁判 ROS 消息没有唯一请求号。若上游协议不能携带请求号，适配层只能用协议允许的命令字段、接收窗口和状态转移做有限去重，不能声称在任意延迟/重放情况下严格 exactly-once；优先扩展上游协议或客户端请求 ID。
- `rm_referee` 还发布 `GameStatus`，但在线标记 `referee_data_is_online_` 是内部字段，不是当前可见的独立 ROS 状态话题。机场需拥有自己的裁判数据 freshness watchdog；比赛阶段白名单须由比赛规则配置，状态缺失或过期按拒绝处理。

`rm_ws/src/rm_manual` 中 `DroneManual` 处理的是遥控器 DBUS/键盘和机器人 UI 控制，不是机场起飞命令消费者，不应将此手动控制输入链路误接为 NFC 授权源。

### 2.2 机载 VIO 与 offboard

机载工作区在 `rm_uav/rmUAV/catkin_ws/src`：

- [VIO 统一接口说明](../catkin_ws/src/localization/vins_mavros_bridge/README.md)：输入适配后输出 `/localization/odometry`，可经 MAVROS 发布外部视觉；桥负责将 twist 规范成 world-frame，ENU/NED 转换由 MAVROS 处理。
- [OpenVINS 适配配置](../catkin_ws/src/localization/vins_mavros_bridge/config/openvins.yaml)：当前 `input_timeout=0.5`、`output_rate=0`，外参是需实测替换的占位值。
- [PX4 外部视觉参数辅助脚本](../catkin_ws/src/localization/vins_mavros_bridge/scripts/enable_px4_external_vision.sh)：脚本区分 PX4 新旧参数组；不能不看飞控版本而直接照搬单组参数。
- [offboard 控制节点](../catkin_ws/src/control/offboard/src/node/offboard_planner_tracker.cpp)：当前通过 `/offboard/go` 触发；先 OFFBOARD、arm、爬升，再等待 VIO 稳定并交接位置控制。

当前顺序与本方案要求的“停靠态 VIO 先稳定，获得 NFC 授权后再 OFFBOARD/arm/起飞”不一致。当前 `positionEstimateReady()` 检查新鲜度和 PX4 estimator 状态，但不是完整的停靠起飞门槛：仍需加入连续稳定时长、协方差/质量阈值及明确的停靠态健康状态。

## 3. 系统分层与接口建议

```text
操作员自定义客户端
  │ 起飞请求（选机位、二次确认、唯一 request_id）
  ▼
裁判系统客户端链路 / TARGET_POS_CMD
  ▼
rm_referee → /rm_referee/client_map_send_data
  ▼
机场命令适配器
  ├─ 解析客户端字段 → pad_id/opcode/request_id
  ├─ 裁判状态 freshness / 比赛阶段策略
  ├─ 全局单事务锁 + 幂等表
  ├─ pad presence / Reader 选择 / NFC 事务
  └─ 状态与拒绝原因 → 客户端
        │ NFC mailbox（只含一次性授权数据）
        ▼
机载 NFC gate → 本地授权状态机 → VIO/PX4 健康检查
                                  → offboard 控制器 → PX4
        ▲                               │
        └──── 状态 ACK/遥测（专网）─────┘
```

职责边界：

| 子系统 | 职责 | 不承担 |
|---|---|---|
| 自定义客户端/裁判链路 | 操作员选择机位、确认操作；传递命令；显示阶段 ACK 和拒绝原因 | 直接写 NFC、直接解锁飞控 |
| 机场 NUC | 命令校验、比赛状态门控、4 个 pad 状态、单事务锁、Reader 调度、令牌签发、事务日志、机载状态监视 | 估计机载 VIO、直接替代机载 offboard 控制 |
| NFC 近场 | 挑战/响应和一次性授权令牌传输 | 视频、连续遥测、setpoint、空中急停 |
| 机载电脑 | 令牌验证/消费、VIO 与 PX4 健康检查、offboard 起飞、状态上报 | 识别自己是哪一个 pad 或依赖固定飞机 ID |
| PX4 | 姿态/位置估计融合和飞控 failsafe | 读取机场 pad 状态或验证 NFC 签名 |

若裁判系统与机场 NUC 不在同一 ROS 网络，使用仅转发必要命令和状态的网关/桥接服务；专网隔离、源白名单、认证和超时必须在网关处实现。不要为了连通一条话题而将 ROS master 暴露给不可信网络。

## 4. 机位、状态机与互锁

### 4.1 `pad_id` 语义

四个位采用键盘九宫格语义，例如：

| 画面布局/位置 | `pad_id` 建议值 | 客户端键值 |
|---|---:|---|
| 左上 | 7 | 待客户端协议确认 |
| 右上 | 9 | 待客户端协议确认 |
| 左下 | 1 | 待客户端协议确认 |
| 右下 | 3 | 待客户端协议确认 |

上表是建议映射，不是已实现协议。客户端发来的 `target_robot_ID` 不可直接等价于表中 `pad_id`。若现有裁判协议没有 pad 字段，应与客户端定义一个明确、版本化的编码规则；不要依赖坐标浮点值推导机位。

### 4.2 机场状态

每个机位至少保存：`presence`、`pad_state`、当前事务 `request_id`、当前 `challenge/session_nonce`、当前轮询 UID（仅本次物理会话）、最后机载状态及接收时刻、最近拒绝原因。推荐状态：

```text
EMPTY → PRESENT → READY → SELECTED → AUTHORIZING → AUTHORIZED
                                              → LAUNCHING → DEPARTED
    └────────────────────────────── 任意不确定/冲突 ─→ FAULT/UNKNOWN
```

- `EMPTY`：无有效 NFC 响应或机位 presence 传感器确认空位。
- `PRESENT`：检测到标签/传感器，但机载健康尚未确认。
- `READY`：机载报告 disarmed、VIO 稳定、PX4 estimator 可用且在允许的比赛/安全条件内。
- `SELECTED`：机场接受命令并取得全局互斥锁。
- `AUTHORIZING`：只开启目标 Reader 场，进行 challenge 与令牌写入。
- `AUTHORIZED`：机载已验证并消费当前令牌，尚未确认起飞阶段。
- `LAUNCHING`：机载执行 OFFBOARD/arm/起飞。
- `DEPARTED`：机载已报告离位；可以释放全局事务锁。
- `FAULT/UNKNOWN`：超时、链路中断或状态无法确定；闭锁，人工或可靠状态查询后恢复。

机场全局事务锁在 `SELECTED` 前获取，在 `DEPARTED` 或明确安全中止后释放。**不能仅因 NFC 断开、客户端超时或 ACK 丢失释放锁**，因为飞机可能已消费令牌或开始起飞。若系统要限制空中同时飞机数量，需要另增飞行中配额策略；本讨论中的单事务互斥本身不限制已离位飞机。

### 4.3 presence 与 UID

NFC UID 是物理近场读到标签的瞬时证据，不是身份认证。UID 不做飞机白名单，也不跨机位持久绑定。NFC 无法独自证明机体已正确坐在停机位；监视相机不在本轮范围，因此推荐增加独立机位触点/载荷传感器，或其他可验证的在位检测。其误报、失效模式和机械安装需实际验证。

四个位置的 RF 场必须互斥：优先评估每个 pad 一套 Reader 射频前端及其天线线圈并配硬件互锁，或单个 Reader 前端经射频开关矩阵连接四个 pad 天线；要求任意时刻最多一个天线场打开。Reader 前端和天线线圈是 NFC 主动端的一套射频链路，不是 Reader 与天线两个独立通信端。多天线切换需 break-before-make；非选中天线应按射频设计断开或端接，避免并挂前端造成互耦和功率分流。Mux 导通电阻、寄生电容以及铁氧体背衬都会改变谐振/匹配，每个选通路径均需逐一调试和测量，不能复制一套匹配值。相邻线圈的互感可能在未选机位标签上感应出场边沿；除单场互锁外，还要通过 pad 会话状态、当前 challenge 和签名校验避免误放行。Reader 应 inventory 后以本次会话读到的 UID 选中并寻址读写，禁止对邻位可能收到的标签使用广播写入；UID 仅是当前 RF 选择地址，不是飞机身份或 pad 绑定。若邻位标签也落入有效场且机位 presence 传感器无法确认物理对应关系，则机场无法仅靠无身份 NFC 证明响应标签就在所选 pad，须通过线圈场型/机械约束解决并列为验收风险。金属机架/电池可能削弱磁场，应验证铁氧体背衬、天线下方地平面避让、线圈朝向与机械定位公差。软件“只调用一个 Reader”不足以证明射频上无邻位串扰。

## 5. NFC 事务与协议草案

### 5.1 器件方向

候选方向是机场做 NFC 主动发起端（initiator/reader），机载侧做动态 NFC 标签（tag）。机场 NUC 连接 NFC Reader 模块/射频前端；Reader 连接调谐到 13.56 MHz 的天线线圈。机载电脑连接动态标签芯片的 I2C/GPO 主机接口；标签芯片同样需要自己的 NFC 天线线圈（按所选器件的参考设计接入），但它不需要再装一套主动 Reader 模块。标签侧必须由机载 VCC 常供电，使 I2C/GPO/mailbox 主机在停靠待机时可工作；本方案不假设纯无源标签能主动生成随机数或执行机载逻辑。

Reader 前端驱动机场线圈产生近场 RF 磁场并发送读写命令；机载标签线圈通过电磁感应耦合该场，标签芯片以负载调制等机制回应。对于支持 mailbox 的动态标签，RF 空口会话由机场 Reader 发起，但 mailbox 的两侧主机都能交换数据：机载电脑经 I2C 写入 challenge，机场经 RF 读取；机场再经 RF 写入签名令牌，机载电脑收到标签侧事件后经 I2C 读取并验证。也就是说，**空口会话由机场 Reader 发起，但飞机仍有标签芯片和天线线圈**。Reader 模块负责射频收发，天线线圈负责耦合能量与数据；常见成品 Reader 板可能已集成线圈，也可能需外接天线。

这是 Reader↔动态 Tag 的非对称方案，适合这里“机场选定一个机位并写入一次性授权”的需求。**协议族必须匹配**：ST25DV 系列属于 ISO/IEC 15693（NFC Type 5 / NFC-V）动态标签，机场 Reader 必须明确支持 ISO 15693 及该标签 mailbox 所需的 RF `Read Message` / `Write Message` 命令。仅标称支持 NFC、ISO 14443A/B 或 NFCIP-1 的 Reader 并不因此支持 NFC-V；例如常见 PN532 方案不能直接与 ST25DV mailbox 互通。若选 ISO 14443A 标签与 Reader（如 NTAG I2C 或 M24SR 配合相应 Reader），mailbox/共享内存语义不同：NTAG I2C 的 SRAM pass-through 或 M24SR 的 APDU/NDEF 文件不能假设具备 ST25DV 的 Read/Write Message 行为，需重新设计会话、握手和防撕裂流程。

因此建议优先评估路线 A：ST25DV（NFC-V）+ 明确支持 ISO 15693 mailbox 命令的 Reader 前端；可评估的前端候选包括 ST25R3911B、ST25R3916、ST25R210、ST25R95/CR95HF 或 PN5180，但必须核对具体芯片/模块、固件、驱动库和命令封装确实支持所需 NFC-V 操作。路线 B 是改用 ISO 14443A 标签和相应 Reader，并重做 mailbox 应用层。PN532/nfcpy 等若用于 ISO 14443A 路线，不可直接复用为 ST25DV NFC-V Reader。若让机载端也使用主动 Reader 做 P2P/双主动设备通信，则是另一种协议和射频仲裁设计，不属于此 mailbox 拓扑。

选型前需要核对：

- 具体标签型号的数据手册：mailbox 容量、读写原子性、`MB_CTRL_Dyn` 等动态寄存器复位值、RF 场撤销/标签复位后的缓冲状态；
- GPO 事件源与极性：分别核对 `FIELD_RISING/FALLING`、`RF_PUT_MSG`、`RF_GET_MSG`、`RF_WRITE`、`RF_ACTIVITY`；机载侧收到 RF 下行 mailbox 消息应使用对应的 `RF_PUT_MSG` 事件，而不是把 EEPROM 的 `RF_WRITE` 当成 mailbox 到达事件；
- Reader 到 NUC 接口、机场 Reader 与标签两侧的天线匹配/布局，以及 4 路机场天线的切换硬件与隔离方法；
- 认证算法、签名/校验长度、写入时间与最差读取距离；
- 供电、电平、I2C/GPO 上拉与 GPIO 电压域匹配、ESD/去耦、EMI、温度和标签靠近机架金属时的表现。若所选标签 GPO 为开漏低有效输出，需按数据手册外接合适上拉，并验证上拉电压符合机载 GPIO 域（例如 1.8 V 或 3.3 V）；不要直接假定各型号引脚电气特性完全相同。

机场每次只在授权事务期间打开 RF 场。机载端在检测到 `FIELD_RISING` 后唤醒 NFC gate，在同一场会话内生成新 challenge、I2C 写入 mailbox，机场 RF 读取 challenge、签发并 RF 写入令牌，机载经 GPO 事件唤醒后 I2C 读取并验签；不要依赖预先写入的 challenge 或 mailbox 跨 RF 场保持。上电初始化必须显式配置并使能 mailbox/GPO，动态寄存器复位值以数据手册对应料号和实测为准。

RF 与 I2C 主机访问可能发生仲裁冲突；若 I2C 因 RF mailbox 帧访问而 NACK，驱动应按数据手册时序有限重试并报告最终错误，不能把瞬时 NACK 当成标签损坏。challenge 与令牌只经 mailbox 传输，不访问 EEPROM 区。对 GPO 的 `RF_PUT_MSG` 与 `FIELD_RISING` 分别处理；若多标签共用 IRQ，需查询中断源、去抖并确认是哪一路 pad 的事件。

mailbox 虽可能具有大于应用需要的容量，本方案不定义应用层分片。将授权帧限制为单个 mailbox 消息，目标最大长度不超过 128 字节；最终单次 RF 读/写长度及 Reader API 限制须实测确认。未完成数据手册核对和台架验证前，不冻结字节偏移、帧长与时间预算。

### 5.2 信任模型与一次性 challenge

建议机场保存签名私钥，机载共用固件只内置机场公钥；这样不需要每架飞机的固定身份密钥，也不把秘密写入标签。私钥应受操作系统权限/硬件安全存储保护，并有密钥轮换与 `key_id` 机制。CRC 只能发现传输损坏，不能认证机场来源。

一次事务建议严格保持在单次 RF 场会话内：

1. 机场取得全局事务锁，开启目标 pad 的 NFC-V Reader 场并 inventory 标签，以本次会话读到的 UID 选择、寻址后续 mailbox 操作；机载标签由常供电的 VCC 主机检测 `FIELD_RISING`，唤醒 gate。只有当前 pad 的 gate 在 READY 时继续。UID 仅用于本场会话的 RF 选址，不作为飞机白名单。
2. 机载端生成高熵随机 128-bit `aircraft_nonce`，经 I2C 写入已使能的 mailbox。机场 Reader 经 NFC-V mailbox `Read Message` 读取 nonce；机载不预先写 challenge，不要求 mailbox 跨场保存。
3. 机场检查本次 pad/session、客户端请求和比赛状态仍有效后，以机场私钥签发一次性 `AUTHORIZE_TAKEOFF` 令牌，并经 NFC-V `Write Message` 写入标签 mailbox。整个挑战—响应期间不关闭 RF 场。
4. 机载端由 `RF_PUT_MSG` 对应的 GPO 事件获知 RF 写入的 mailbox 消息，再经 I2C 读取。有限重试处理总线仲裁导致的 NACK；验证签名、nonce、请求/序号、命令参数和本次场会话有效期后，将 nonce 标记为已消费，再进入授权状态。
5. 机载健康检查和飞控状态上报按第 6 节执行。相同令牌重读只返回已有处理结果，不得再次触发；掉电/复位后的旧令牌必须因新 nonce 不匹配或过期而被拒绝。若 `FIELD_FALLING`、场中断或标签复位使本次会话失效，立即丢弃未完成 challenge；重新开场必须生成新 nonce、使用新事务状态，不能接着使用旧 challenge/token。

机场私钥仅用于签发，建议采用 Ed25519；机载端只保存公钥，不保存可签发凭据。不要将机场私钥以明文放在 NUC 普通文件系统中；评估 TPM/安全元件或受限密钥服务、文件权限、备份和轮换方案。若退化使用 HMAC，四台机共用同一把机场级秘密会使任一机载设备被攻破后都能伪造全站令牌，必须显式接受并缓解该风险，不能把它视为与公钥验签等价。

令牌应用帧可控制在不超过 128 字节且不分片。例如逻辑字段：`magic(2) + version(1) + command(1) + alt_cm(2) + station_seq(4) + aircraft_nonce(16) + validity_ms(4) + request_id(16) + key_id(1) + Ed25519_signature(64) + CRC16(2)`，总长 113 字节；签名覆盖除签名本身和 CRC 外的全部字段。该示例只证明逻辑字段可放入目标长度，不是最终 wire format；最终要按具体 tag mailbox 定义原子操作、Reader API 单次读写上限、字段编码和签名域分隔。若实测单消息不支持此长度，需先调整字段/认证编码或器件路线，不应默认引入应用层分片。

`validity_ms` 表示从本次 `FIELD_RISING`/challenge 会话开始计的最大有效时长，由机载本地 monotonic timer 判定，不依赖两端墙上时钟。具体窗口要由完整挑战、签名计算、RF 读写、I2C/GPO 处理和最差耦合距离的时序测量决定，不预设未经验证的固定毫秒数。机场 `station_seq` 为签发者全局单调序号并持久化；机载端重启时生成新的高熵 nonce，因此重启前令牌不匹配。随机源不可用时拒绝 READY。

### 5.3 请求、响应及状态 ACK

逻辑消息建议（不是冻结的 wire format）：

| 消息 | 方向 | 主要字段/语义 |
|---|---|---|
| `PAD_STATUS` | 机场 → 客户端 | `pad_id`、状态、presence、机载 READY、最后状态时间、当前请求号 |
| `LAUNCH_REQUEST` | 客户端 → 机场（经 referee topic） | `request_id`、pad 选择、命令类型、操作员确认；现有消息需适配或扩展 |
| `REQUEST_ACK` | 机场 → 客户端 | 请求接受/拒绝、拒绝原因、`request_id`；接受不表示 NFC 已写或飞机已起飞 |
| `AIRCRAFT_CHALLENGE` | 机载 → NFC → 机场 | 随机 nonce、协议版本、机载 READY/拒绝原因 |
| `SIGNED_TOKEN` | 机场 → NFC → 机载 | 上节一次性签名授权数据 |
| `TOKEN_RESULT` | 机载 → NFC → 机场 | `TOKEN_ACCEPTED` / 拒绝原因、当前 nonce/事务关联 |
| `FLIGHT_STATUS` | 机载 → 专网 → 机场 → 客户端 | `READY`、`OFFBOARD`、`ARMED`、`TAKEOFF`、`DEPARTED`、`ABORTED` 等及单调序号/接收时间 |

候选拒绝原因应机器可读、可在客户端显示：`UNKNOWN_PAD`、`REFEREE_OFFLINE`、`GAME_PHASE_NOT_ALLOWED`、`PAD_EMPTY`、`PAD_BUSY`、`GLOBAL_LOCKED`、`AIRCRAFT_NOT_READY`、`NFC_PROTOCOL_MISMATCH`、`NFC_TIMEOUT`、`TOKEN_INVALID`、`TOKEN_REPLAY`、`TELEMETRY_STALE`、`AUTH_STATE_UNKNOWN`。

### 5.4 失败、超时与取消

- 令牌写入之前可取消并关闭 Reader 场。
- 一旦机场开始写令牌，若写结果/ACK 不确定，机场和 pad 进入 `AUTH_UNKNOWN`；禁止自动重试新事务。优先查询同一 nonce 的机载结果；无法确认时需操作员核实并执行显式复位流程。
- NFC 被移开不是急停。机载已接受令牌后，撤销需走机载状态机的明确取消/降落流程，并由 PX4 failsafe 提供独立后备行为。
- 无 ACK、遥测超时、进程重启或机场掉电时，保存事务状态并恢复为闭锁/待核实，不能将所有状态默认初始化为 `IDLE`。
- 消息重传必须使用相同 `request_id` 和相同事务内容；同一 ID 但内容不同应拒绝并记录。

## 6. 起飞授权与机载控制集成

机载生命周期建议重排为：

```text
上电/校验
  → VIO 初始化、原点归零、PX4 外部视觉融合确认
  → 停靠态 READY（持续发布经验证的安全 setpoint；不 arm、不起飞）
  → 收到并消费 NFC 一次性令牌
  → 再做一次起飞前健康门控
  → OFFBOARD setpoint 预流 → OFFBOARD → arm → 起飞
  → DEPARTED 状态回报
```

`READY` 和令牌消费之间需要二次健康检查，避免 VIO 在等待授权期间已经失效。最少检查项：

- VIO 桥 `/vins_mavros_bridge/valid` 为真且 `/localization/odometry` 新鲜；
- 连续稳定时间达到配置阈值；位置/速度协方差及跳变处于实测阈值内；
- PX4 已连接，EKF/姿态/本地位置状态有效，外部视觉确实被融合；
- 停靠姿态/高度合理，电池与硬件诊断正常；
- 机场命令仍对应当前有效 session，未取消、未过期；
- 当前飞行阶段、最大起飞高度、爬升速度等参数在允许范围内。

若检查失败，在 DISARMED 状态返回 `AIRCRAFT_NOT_READY` 或具体错误，不进入 OFFBOARD/arm；令牌已消费时不可用同一令牌再次启动，应由明确恢复流程重新授权。

现有节点当前需要的改造方向：

1. 把 VIO 稳定检查从爬升后移到授权前/起飞前；当前顺序不满足无 GPS/VIO 起飞要求。
2. 将 `/offboard/go` 改为来自验证后的单次授权事件，而不是不带上下文的 `std_msgs/Empty`；传递 `request_id`、参数和授权状态。
3. 把 setpoint 预流设计成可在停靠态安全运行的阶段，并确认 PX4 在此阶段是否允许及如何处理；避免在未授权时解锁或开始爬升。
4. 增加 VIO covariance/连续稳定检查、授权 watchdog、事务状态上报、重启恢复策略及明确的 failsafe 状态。
5. 对照实际 PX4 固件版本设定 EKF2 参数。已有脚本中新版 `EKF2_EV_CTRL=7`，旧版回退使用不同参数；不可直接照抄其他 PX4 版本教程中的位掩码或参数名。外参和延迟需实测、重启后复核 EKF 融合。
6. VIO 失效后的动作要以具体 PX4 版本和无 GPS 环境验证为准。不能仅凭参数名推断“必定降落”或“悬停安全”；无可靠位置估计时，保持悬停可能造成漂移。

## 7. 机场运行策略与状态可见性

### 7.1 比赛状态门控

机场订阅新鲜 `GameStatus`，并检查 referee 输入是否在线。允许放行的比赛阶段必须由赛制/操作规程明确配置；没有明确阶段、状态超时或裁判链路离线时一律拒绝。操作员客户端的确认不能覆盖这类硬安全门槛，除非另有经过批准的维护模式，且维护模式需有独立授权与审计。

### 7.2 单事务锁

机场同一时间只有一个 `request_id` 可进入 `SELECTED` 及之后的 NFC/起飞状态。其他机位请求返回 `GLOBAL_LOCKED` 并由客户端提示排队/重试；机场不得在后台悄悄缓存过期请求。离位/安全中止后客户端需发新请求或确认重试。

### 7.3 客户端状态

客户端应显示每个 pad 的当前阶段、最后更新时间、当前命令结果及拒绝原因。每次操作员动作有一条最终结果（接受、拒绝、取消、结果待确认），但最终结果可能是“状态未知，需要人工核实”，不可用超时包装成成功。比赛状态、pad 状态和机载状态均由其实际权威来源提供，不重复维护一份相互竞争的状态副本。

## 8. 建议实施顺序与验收清单

### 阶段 A：冻结上游命令

- [ ] 与自定义客户端确认 `command_keyboard` 的起飞键/释放/二次确认编码。
- [ ] 定义 `pad_id` 映射，明确 `target_robot_ID` 是否只作比赛身份过滤。
- [ ] 为命令增加唯一 `request_id`、协议版本和 ACK/拒绝通道；若不能扩展 referee payload，规定 adapter 的去重边界。
- [ ] 明确允许的比赛阶段与 referee 状态 freshness 超时。

### 阶段 B：选型与台架验证

- [ ] 选定协议匹配的 Reader 与标签：ST25DV NFC-V 路线必须验证 Reader/驱动支持 ISO 15693 mailbox `Read Message` / `Write Message`；若选 ISO 14443A，则重新设计标签访问和 mailbox 会话。
- [ ] 按标签数据手册核对 `MB_CTRL_Dyn` 复位值、mailbox 使能、GPO 映射/极性、`FIELD_RISING` 与 `RF_PUT_MSG` 时序、RF 场撤销后的状态，并在目标固件上实测。
- [ ] 验证四路硬件互锁与 break-before-make、每路天线选通态匹配、邻位串扰/感应唤醒、UID inventory 与定址写入、金属环境和机械重复定位公差。
- [ ] 用 VNA/LCR 测量每条 Mux 路径和铁氧体安装后的谐振/匹配；验证天线下地平面避让、线圈朝向与最差耦合距离。
- [ ] 验证重复/截断写、RF/I2C 仲裁、I2C NACK 有界重试、GPO 低有效开漏上拉、电压域、ESD/去耦、标签 VCC 常供电和断电恢复。
- [ ] 确认授权令牌以单个 mailbox 消息完成读写（目标 ≤128B），实测 Reader API 和标签命令的单次长度上限；本方案不引入应用层分片。
- [ ] 测量从 `FIELD_RISING` 到 challenge、签名、token 写入、GPO/I2C 读取的端到端时序，并据此确定有效期，验证最差距离和场中断情况。
- [ ] 实测 `MB_CTRL_Dyn` 复位/初始化值、mailbox 跨场/复位行为、`RF_PUT_MSG` 实际中断时序、每路选通态 S11/谐振及单次 RF mailbox 读写最大长度；结果记录具体器件料号、固件和测试条件。
- [ ] 设定 Reader 仅在事务窗口开场、RF 输出功率和占空比上限；评估持续/误配置开场导致邻位标签反复唤醒的风险。
- [ ] 验证机载随机源、nonce 生命周期、重启后旧 token 拒绝和签名私钥保护。
- [ ] 验证机位 presence 传感器与 NFC 各自失效时都不会误放行。

### 阶段 C：软件联调与故障注入

- [ ] 模拟不同 pad 的正常事务和全局锁拒绝；确认单事务只执行一次。
- [ ] 注入重复命令、相同 request ID 不同 payload、过期令牌、错误签名、旧 nonce、ACK 丢失、NFC 移除、NUC/机载重启。
- [ ] 在 PX4 SITL 验证 VIO 先稳定、授权前不 arm/起飞、授权后按顺序切模式/解锁。
- [ ] 注入 VIO stale、协方差异常、位置跳变、PX4 断连、比赛状态过期和遥测丢失；所有情况闭锁或进入经验证的 failsafe。
- [ ] 做断网恢复演练，确认 `AUTH_UNKNOWN` 不自动变回 `IDLE`，也不重复起飞。

### 阶段 D：硬件在环与受控飞行

- [ ] 无桨验证 reader/标签、机场状态机、机载 gate 和 PX4 状态全链路。
- [ ] 受控环境验证电机启动电磁噪声、电压跌落、起飞振动对 NFC、VIO、NUC/飞控串口的影响。
- [ ] 在温度变化和四台机同时上电条件下验证铁氧体/天线匹配漂移、地弹与供电瞬态；机械重复定位公差应留有经测量的最差耦合余量，必要时使用导向结构。
- [ ] 单机逐步验证停靠 READY、令牌授权、离位确认和故障降落；通过安全评审后再启用下一台。

## 9. 尚未冻结的决策

| 项目 | 当前建议 | 冻结所需依据 |
|---|---|---|
| Reader / tag 型号 | 优先评估 ST25DV NFC-V + 明确支持 ISO 15693 mailbox 命令的 Reader；ISO 14443A 为需重做会话的备选 | 数据手册命令支持、驱动/模块实现、mailbox 容量、I2C/GPO、天线距离、区域合规、台架串扰 |
| pad key 编码 | 小键盘 7/9/1/3 对应四角 | 自定义客户端的真实 payload 定义 |
| 命令幂等 ID | 上游新增 `request_id`，机场保存近期结果 | 裁判客户端/协议可扩展范围 |
| 签名方案 | 机场私钥签发、全机公钥验证，Ed25519 候选 | 单 mailbox 消息长度、密码库、私钥保护和评审 |
| 比赛阶段白名单 | 显式配置；状态缺失默认拒绝 | 竞赛规则与操作规程 |
| 机载 READY 判据 | VIO 稳定 + PX4 融合/本地状态 + 电量/硬件诊断 | PX4 版本、VIO 实测协方差/延迟阈值 |
| AUTH_UNKNOWN 恢复 | 查询状态或人工核实，不自动续发 | 状态持久化、人工操作规程 |

## 10. 本轮方案结论

当前可复用的确定接口是裁判链路解析后的 `/rm_referee/client_map_send_data`；机场消费者、客户端 ACK、机场 pad 状态机、NFC Reader/gate 和机载授权入口均需新增或扩展。主干方案为“操作员命令 → 机场校验与全局互斥 → 目标 pad 的一次性 NFC 签名授权 → 机载在起飞前确认 VIO/PX4 健康 → offboard 起飞 → 机载离位状态回报”。

在 Reader/tag 和客户端命令字段落实前，本文件定义逻辑接口和安全语义，不是可直接烧录的最终 NFC 二进制帧规范或接线表。
