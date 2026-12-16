#ifndef OPENFERRET_PROTOCOL_H
#define OPENFERRET_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OF_FRAME_MAGIC        0x4F46u  /* 'O', 'F' */
#define OF_PROTO_VERSION      1u
#define OF_MAX_PAYLOAD_BYTES  256u
#define OF_HEADER_BYTES       8u       /* magic(2) + ver(1) + type(1) + seq(2) + len(2) */
#define OF_CRC_BYTES          2u
#define OF_TOF_ZONES          64u

typedef enum {
    OF_MSG_HEARTBEAT    = 0x01u,
    OF_MSG_SET_LASER    = 0x02u,
    OF_MSG_IMU_SAMPLE   = 0x10u,
    OF_MSG_TOF_FRAME    = 0x11u,
    OF_MSG_SAFETY_TELEM = 0x12u,
    OF_MSG_SCAN_EVENT   = 0x13u,
    OF_MSG_ACK          = 0x80u
} of_msg_type_t;

#if defined(__GNUC__) || defined(__clang__)
#define OF_PACKED __attribute__((packed))
#else
#define OF_PACKED
#endif

typedef struct OF_PACKED {
    uint16_t magic;
    uint8_t  version;
    uint8_t  msg_type;
    uint16_t seq;
    uint16_t payload_len;
} of_frame_hdr_t;

typedef struct OF_PACKED {
    uint8_t  enable_laser;
    uint8_t  laser_pwm_pct;   /* 0..100 */
    uint8_t  ir_led_pwm_pct;  /* 0..100 */
    uint8_t  reserved;
    uint32_t host_ts_ms;
} of_cmd_heartbeat_t;

typedef struct OF_PACKED {
    uint32_t t_us;
    int16_t  accel_lsb[3];    /* +-8g full scale */
    int16_t  gyro_lsb[3];     /* +-1000 dps full scale */
    int16_t  temp_cdeg;       /* temperature * 100 C */
} of_imu_sample_t;

typedef struct OF_PACKED {
    uint32_t t_us;
    uint16_t min_valid_mm;
    uint8_t  valid_count;
    uint8_t  reserved;
    uint16_t dist_mm[OF_TOF_ZONES];
    uint8_t  target_status[OF_TOF_ZONES];
} of_tof_frame_t;

typedef struct OF_PACKED {
    uint32_t t_ms;
    uint8_t  interlock_state; /* 0=SAFE_IDLE, 1=ARMED, 2=FAULT_LATCHED */
    uint8_t  fault_mask;
    uint16_t min_tof_mm;
    int16_t  laser_temp_cdeg; /* C * 100 */
    int16_t  pcb_temp_cdeg;   /* C * 100 */
    uint16_t laser_current_ma;
    uint16_t vbus_mv;
    uint8_t  applied_pwm_pct;
    uint8_t  scan_btn_pressed;
} of_safety_telem_t;

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no xorout */
uint16_t of_crc16_ccitt(const uint8_t *data, size_t len);

/* Serializes header + payload + big/little-endian CRC16 (LE uint16 at tail); returns total frame bytes or 0 on error */
size_t of_pack_frame(uint8_t *dst, size_t dst_cap, uint8_t msg_type, uint16_t seq,
                     const void *payload, uint16_t payload_len);

/* Validates magic, version, length, and trailing CRC-16; returns 0 on valid frame, <0 on error */
int of_unpack_frame(const uint8_t *src, size_t src_len, of_frame_hdr_t *out_hdr,
                    const uint8_t **out_payload);

#ifdef __cplusplus
}
#endif

#endif /* OPENFERRET_PROTOCOL_H */
