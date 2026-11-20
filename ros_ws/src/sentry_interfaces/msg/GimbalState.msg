# 云台状态（STM32 0x86 帧）
# 大 yaw 编码器角与角速度；用于把 body(雷达/IMU) 与底盘系之间的旋转补上。
std_msgs/Header header
uint32 mcu_ts_ms
int32 enc_yaw_udeg       # 大 yaw 相对角（微度）
int32 yaw_rate_mdeg_s    # 大 yaw 角速度（毫度/秒）
int32 pitch_udeg         # pitch 相对角（微度）
uint8 mode               # 高 4 位云台总模式，低 4 位底盘模式
uint8 flags              # bit0 编码器有效 / bit1 roll 已抬起 / bit2 主机在线
bool lifted              # roll 是否已抬起（展开态）
bool host_active         # 主机链路是否有效
