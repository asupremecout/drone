#ifndef __FLOW_TOF_H
#define __FLOW_TOF_H

#include <stdint.h>

#define FLOW_TYPE_NONE      0u
#define FLOW_TYPE_UPIXELS   1u   /* Upixels LC302/LC307 (19200, 0xFE 0x04 / 0x0A) */
#define FLOW_TYPE_MICOLINK  2u   /* MicoAir MTF-02/02P  (115200, 0xEF ... 0x51)   */

#define TOF_TYPE_NONE       0u
#define TOF_TYPE_VL53L1X    1u   /* ST VL53L1X on PB8/PB9 I2C 0x29                */
#define TOF_TYPE_VL53L0X    2u   /* ST VL53L0X on PB8/PB9 I2C 0x29                */
#define TOF_TYPE_MICOLINK   3u   /* Integrated ToF inside MTF-02 Micolink UART    */

typedef struct {
    uint32_t magic;          /* 0x46544F46 ("FTOF") */
    uint32_t uart_baud;      /* Current USART1 baudrate */
    uint32_t uart_rx_bytes;  /* Total bytes received on PA10 */
    uint32_t uart_err_cnt;   /* Framing/Overrun/Noise error count */
    uint32_t flow_frames;    /* Valid parsed optical flow frames */
    uint32_t tof_frames;     /* Valid parsed ToF distance frames */
    uint8_t  flow_type;      /* FLOW_TYPE_* */
    uint8_t  tof_type;       /* TOF_TYPE_* */
    uint8_t  i2c_found_cnt;  /* I2C devices found on PB8/PB9 */
    uint8_t  i2c_addrs[8];   /* 7-bit I2C addresses found */
    uint16_t tof_model_id;   /* 0xEACC=VL53L1X, 0xEEAA=VL53L0X */
    uint8_t  tof_boot_ok;    /* 1 if I2C ToF initialized cleanly */
    uint8_t  tof_status;     /* Raw status byte (9=VL53L1X valid; Micolink dis_status) */
    uint16_t tof_dist_mm;    /* Latest distance in mm */
    uint16_t tof_strength;   /* Signal strength / timespan_us low */
    int16_t  flow_x;         /* Latest raw flow X */
    int16_t  flow_y;         /* Latest raw flow Y */
    uint8_t  flow_quality;   /* Optical flow quality / valid (0xF5=245) */
    uint8_t  flow_status;    /* Optical flow version/status byte */
    uint8_t  uart_raw_len;   /* Bytes captured in uart_raw (0..32) */
    uint8_t  uart_locked;    /* 1 once protocol + baudrate locked */
    uint8_t  uart_raw[32];   /* Rolling capture of recent raw bytes on PA10 */
    uint32_t last_flow_ms;   /* ticks of last valid flow frame */
    uint32_t last_tof_ms;    /* ticks of last valid ToF reading */
} FlowTofState;

typedef struct {
    float    alt_m;          /* Tilt-corrected smooth altitude (m) */
    float    vz_mps;         /* Vertical velocity (m/s, + = upward) */
    float    vx_mps;         /* Forward velocity (m/s, + = nose forward) */
    float    vy_mps;         /* Right velocity (m/s, + = right wing) */
    float    pos_x_m;        /* Forward drift integral during hold (m) */
    float    pos_y_m;        /* Right drift integral during hold (m) */
    float    pitch_corr_deg; /* Flow pitch brake command (+ = nose up/back) */
    float    roll_corr_deg;  /* Flow roll brake command (+ = roll left) */
    float    alt_target_m;   /* Locked target altitude (m) */
    int16_t  alt_pwm_corr;   /* Altitude hold PWM offset (+-240) */
    uint8_t  flow_ok;        /* 1 if gyro-compensated flow velocity is fresh */
    uint8_t  alt_ok;         /* 1 if VL53L1X altitude is fresh */
    uint8_t  alt_locked;     /* 1 if altitude hold is actively locked */
    uint8_t  pad;
} FlowTofNav;

extern volatile FlowTofState flowTof;
extern volatile FlowTofNav   flowNav;

/* Live-tunable hover controller parameters (synced wirelessly from Remote) */
extern volatile uint8_t  flowHoldEn;
extern volatile uint8_t  altHoldEn;
extern volatile float    flowKp;
extern volatile float    flowKi;
extern volatile float    flowMaxDeg;
extern volatile uint16_t flowMinCm;
extern volatile uint16_t altMinCm;
extern volatile float    altKp;
extern volatile float    altKi;
extern volatile float    altKd;
extern volatile uint16_t altMaxPwm;

void FlowTof_Init(void);
void FlowTof_FeedGyro(float gx_dps, float gy_dps, float pitch_deg, float roll_deg);
void FlowTof_Poll(void);

#endif
