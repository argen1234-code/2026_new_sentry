/**
  * @file       legacy_proto.h
  * @brief      上位机（Jetson）<-> STM32 USB CDC 桥协议（纯逻辑，无 HAL 依赖）
  * @details    帧格式与 ROS 侧 ros_ws/src/sentry_hardware/usb_bridge/usb_bridge/protocol.py
  *             完全一致：
  *
  *                 AA 55 | id | seq | len | payload[len] | xor
  *                 xor = id ^ seq ^ len ^ payload[0] ^ ... ^ payload[len-1]
  *
  *             本文件只做收发编解码，不访问任何外设，便于在 PC 上做协议单元测试。
  *
  *             上位机只使用“次顶层”语义：底盘平移速度、云台大 yaw 角速度、高层模式；
  *             不包含任何关节角/电流/电机目标命令。
  */

#ifndef LEGACY_PROTO_H
#define LEGACY_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================= 帧常量 ========================= */
#define LEGACY_SOF0                       0xAAu
#define LEGACY_SOF1                       0x55u
#define LEGACY_MAX_PAYLOAD                64u
#define LEGACY_MAX_FRAME                  (5u + LEGACY_MAX_PAYLOAD + 1u)

#define LEGACY_ID_HOST_HEARTBEAT          0x01u
#define LEGACY_ID_UNIFIED_CMD             0x10u
#define LEGACY_ID_HOST_HELLO              0x11u
#define LEGACY_ID_MCU_STATE               0x81u
#define LEGACY_ID_MCU_HEARTBEAT           0x82u
#define LEGACY_ID_WHEEL_STATE             0x83u
#define LEGACY_ID_IMU_STATE               0x84u
#define LEGACY_ID_ODOM_STATE              0x85u
#define LEGACY_ID_GIMBAL_STATE            0x86u
#define LEGACY_ID_ROLL_DEBUG              0x87u   /* 临时诊断：roll 控制量/反馈 */

#define LEGACY_UNIFIED_CMD_LEN            45u
#define LEGACY_HOST_HELLO_LEN             8u
#define LEGACY_MCU_STATE_LEN              40u
#define LEGACY_MCU_HEARTBEAT_LEN          8u
#define LEGACY_WHEEL_STATE_LEN            58u
#define LEGACY_ODOM_STATE_LEN             36u
#define LEGACY_GIMBAL_STATE_LEN           20u
#define LEGACY_ROLL_DEBUG_LEN             32u

/* UnifiedCmd.chassis_status 位定义 */
#define LEGACY_CMD_VALID                  0x0001u
#define LEGACY_CMD_MOTION_ENABLE          0x0002u
#define LEGACY_CMD_HOST_ONLY              0x0004u  /* 主：该帧为上位机自主控制（无遥控） */

/* UnifiedCmd.gimbal_status 位定义 */
#define LEGACY_GIMBAL_CMD_ROLL_TOGGLE     0x0002u  /* bit1：切换 roll 抬起/收起（上升沿触发；bit0 留给视觉 target_valid） */

/* 0x81 status 位定义（在旧语义基础上扩展） */
#define LEGACY_STATE_HOST_ONLINE          0x0001u
#define LEGACY_STATE_INS_OK               0x0002u
#define LEGACY_STATE_GIMBAL_FB_OK         0x0008u
#define LEGACY_STATE_RC_ONLINE            0x0010u
#define LEGACY_STATE_RC_PRESENT           0x0004u  /* 真实遥控在位（SBUS 帧新鲜），与主机代填区分 */
#define LEGACY_STATE_RC_OVERRIDE          0x0020u
#define LEGACY_STATE_STOWED               0x0040u  /* roll 未抬起（收起态） */
#define LEGACY_STATE_TAKEOVER_PENDING     0x0080u  /* 遥控已接管但正在等主机动作完成到位 */

/* 0x86 flags 位定义 */
#define LEGACY_GIMBAL_FLAG_ENCODER_OK     0x01u
#define LEGACY_GIMBAL_FLAG_LIFTED         0x02u
#define LEGACY_GIMBAL_FLAG_HOST_ACTIVE    0x04u

/* ========================= 上位机专用模式（新增，不改原有 GIMBAL_TOTAL_*） =========================
 * 这两个编号只存在于“上位机命令”语义里，由 behavior 层映射到现有模式：
 *   HOST_STOP      -> GIMBAL_TOTAL_MOTIONLESS
 *   HOST_TRANSLATE -> GIMBAL_TOTAL_FOLLOW（收起态下底盘即 YAW_HOLD：只平移、航向锁定）
 * 未知编号一律按 HOST_STOP 处理（安全优先）。
 */
/* 统一模式表：与遥控器共用同一组总模式（0..4），未知编号一律按 STOP 处理
 *   0 STOP    停
 *   1 FOLLOW  云台跟随（底盘随云台转或收起态锁航向）
 *   2 SPIN    小陀螺
 *   3 HOLD    驻守：AUTO_SENTINEL + 底盘小陀螺 + 小 yaw 扫描（需 roll 抬起）
 *   4 CRUISE  巡航：底盘只平移（锁航向）+ 大 yaw 由主机驱动（需 roll 抬起）
 *   5 TUNNEL  过洞：roll 下放并保持，大 yaw 锁安全角，底盘平移 + 航向保持
 *   6 TUNNEL_ALIGN 洞对准：roll 下放并保持，底盘平移 + 主动航向控制（可旋转对准）
 */
#define LEGACY_HOST_MODE_STOP             0   /* -> 姿态保持停止（roll 保持目标，大 yaw 零速） */
#define LEGACY_HOST_MODE_FOLLOW           1   /* -> 云台 FOLLOW + 底盘跟随/锁航向 */
#define LEGACY_HOST_MODE_TRANSLATE        LEGACY_HOST_MODE_FOLLOW  /* 兼容旧名 */
#define LEGACY_HOST_MODE_SPIN             2   /* -> 云台 SPIN + 底盘 SPIN（需 roll 已抬起） */
#define LEGACY_HOST_MODE_HOLD             3   /* 驻守：AUTO_SENTINEL（小 yaw 扫描）+ 底盘 CHASSIS_SPIN */
#define LEGACY_HOST_MODE_CRUISE           4   /* 巡航：底盘 YAW_HOLD 只平移，大 yaw 由主机角速度驱动 */
#define LEGACY_HOST_MODE_TUNNEL           5   /* 过洞：roll 下放保持，底盘平移 + 航向保持 */
#define LEGACY_HOST_MODE_TUNNEL_ALIGN     6   /* 洞对准：roll 下放保持，底盘平移 + 主机角速度旋转对准 */
#define LEGACY_HOST_MODE_TUNNEL_EXIT      7   /* 出洞过渡：主动锁 yaw、禁止平移，允许抬 roll */

/* 协议版本（与 ROS 侧 PROTOCOL_VERSION 一致） */
#define LEGACY_PROTOCOL_VERSION           1u

/* 大 yaw 角速度符号（实车标定项：+1 或 -1） */
#ifndef LEGACY_HOST_YAW_SIGN
#define LEGACY_HOST_YAW_SIGN              1.0f
#endif

/**
 * @brief 一个完整的帧（已通过 xor 校验）
 */
typedef struct
{
    uint8_t msg_id;
    uint8_t seq;
    uint8_t payload_len;
    uint8_t payload[LEGACY_MAX_PAYLOAD];
} legacy_frame_t;

/**
 * @brief UnifiedCmd 解码结果（字段与 ROS 侧一致）
 */
typedef struct
{
    int32_t delta_yaw_udeg;
    int32_t delta_pitch_udeg;
    uint16_t gimbal_status;
    int32_t vx_mm_s;          /* 底盘平移 x（车体系，mm/s） */
    int32_t vy_mm_s;          /* 底盘平移 y（车体系，mm/s） */
    int32_t wz_mdeg_s;        /* 展开态：大 yaw 角速度（mdeg/s） */
    int32_t chassis_mode;     /* LEGACY_HOST_MODE_* */
    uint16_t chassis_status;
    uint8_t fire_on;
    int32_t fire_mode;
    int32_t burst_count;
    uint64_t host_ts_ns;
} legacy_unified_cmd_t;

/**
 * @brief HostHello 解码结果
 */
typedef struct
{
    uint16_t version;
    uint16_t caps;
    uint32_t seq;
} legacy_host_hello_t;

/**
 * @brief 增量帧解析器
 */
typedef struct
{
    uint8_t buf[LEGACY_MAX_FRAME];
    uint16_t len;
    uint32_t rx_frames;
    uint32_t errors;
} legacy_parser_t;

/** @brief 非本协议字节的透传回调（交给 uproto 解析器） */
typedef void (*legacy_pass_fn)(uint8_t byte, void *user);

/** @brief 完整帧回调 */
typedef void (*legacy_frame_fn)(const legacy_frame_t *frame, void *user);

void legacy_parser_init(legacy_parser_t *parser);

/**
 * @brief 增量喂入接收字节
 * @details 只把 0x01(len=2)/0x10(len=45)/0x11(len=8) 识别为本协议主机帧，
 *          其余字节原样交给 pass，使 uproto 数据流可与本协议共用同一条 USB CDC。
 */
void legacy_parser_feed(legacy_parser_t *parser,
                        const uint8_t *data,
                        uint32_t len,
                        legacy_pass_fn pass,
                        legacy_frame_fn on_frame,
                        void *user);

/**
 * @brief 组帧
 * @retval 帧总长度；参数非法返回 0
 */
uint16_t legacy_encode_frame(uint8_t *out,
                             uint8_t msg_id,
                             uint8_t seq,
                             const uint8_t *payload,
                             uint8_t payload_len);

/** @brief 解码 UnifiedCmd；返回 1 成功，0 帧 ID/长度不符 */
uint8_t legacy_decode_unified_cmd(const legacy_frame_t *frame,
                                  legacy_unified_cmd_t *out);

/** @brief 解码 HostHello；返回 1 成功 */
uint8_t legacy_decode_host_hello(const legacy_frame_t *frame,
                                 legacy_host_hello_t *out);

/** @brief 小端读写 */
uint16_t legacy_read_u16(const uint8_t *p);
uint32_t legacy_read_u32(const uint8_t *p);
int32_t legacy_read_i32(const uint8_t *p);
uint64_t legacy_read_u64(const uint8_t *p);
float legacy_read_f32(const uint8_t *p);
void legacy_write_u16(uint8_t *p, uint16_t v);
void legacy_write_u32(uint8_t *p, uint32_t v);
void legacy_write_i32(uint8_t *p, int32_t v);
void legacy_write_u64(uint8_t *p, uint64_t v);
void legacy_write_f32(uint8_t *p, float v);

#ifdef __cplusplus
}
#endif

#endif /* LEGACY_PROTO_H */
