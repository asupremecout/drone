#include "stm32f10x.h"
#include "FlowTof.h"
#include "Delay.h"
#include "RadioLink.h"
#include <math.h>
#include <string.h>

extern volatile uint32_t ticks;

volatile FlowTofState flowTof;
volatile FlowTofNav   flowNav;

/* Live-tunable conservative indoor hover parameters (overwritten by Remote config) */
volatile uint8_t  flowHoldEn = 1u;
volatile uint8_t  altHoldEn  = 1u;
volatile float    flowKp     = 11.0f;  /* deg per (m/s) horizontal velocity brake */
volatile float    flowKi     = 3.5f;   /* deg per m integrated drift (steady trim) */
volatile float    flowMaxDeg = 6.5f;   /* max horizontal brake tilt angle (deg) */
volatile uint16_t flowMinCm  = 4u;     /* min height (cm) to engage optical flow */
volatile uint16_t altMinCm   = 10u;    /* min height (cm) to engage laser alt-hold */
volatile float    altKp      = 280.0f; /* PWM per m height error */
volatile float    altKi      = 120.0f; /* PWM per (m*s) battery-sag trim */
volatile float    altKd      = 160.0f; /* PWM per (m/s) vertical damping */
volatile uint16_t altMaxPwm  = 240u;   /* max altitude-hold PWM trim */

#define FT_DEG2RAD 0.0174532925f

/* Gyro window accumulator (250Hz -> averaged over each ~20.8ms flow frame) */
static float    gyro_gx_sum = 0.0f;
static float    gyro_gy_sum = 0.0f;
static uint16_t gyro_cnt    = 0u;
static float    prev_gx_avg = 0.0f;
static float    prev_gy_avg = 0.0f;
static float    att_pitch_deg = 0.0f;
static float    att_roll_deg  = 0.0f;
static float    prev_alt_m    = 0.0f;
static uint32_t prev_alt_ms   = 0u;
static uint8_t  has_prev_alt  = 0u;
static uint8_t  tof_zero_streak = 0u;

static float ft_clamp(float x, float lo, float hi)
{
    if (x > hi) return hi;
    if (x < lo) return lo;
    return x;
}

void FlowTof_FeedGyro(float gx_dps, float gy_dps, float pitch_deg, float roll_deg)
{
    gyro_gx_sum  += gx_dps;
    gyro_gy_sum  += gy_dps;
    if (gyro_cnt < 1000u) gyro_cnt++;
    att_pitch_deg = pitch_deg;
    att_roll_deg  = roll_deg;
}

/* ============================================================================
 * Part 1: Soft-I2C on H3 (PB8 = SCL, PB9 = SDA), shared cleanly with OLED
 * ============================================================================ */
static void tof_i2c_delay(void)
{
    Delay_us(2);
}

static void tof_scl(uint8_t v)
{
    GPIO_WriteBit(GPIOB, GPIO_Pin_8, v ? Bit_SET : Bit_RESET);
    tof_i2c_delay();
}

static void tof_sda(uint8_t v)
{
    GPIO_WriteBit(GPIOB, GPIO_Pin_9, v ? Bit_SET : Bit_RESET);
    tof_i2c_delay();
}

static uint8_t tof_sda_read(void)
{
    return GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) ? 1u : 0u;
}

static void tof_i2c_start(void)
{
    tof_sda(1);
    tof_scl(1);
    tof_sda(0);
    tof_scl(0);
}

static void tof_i2c_stop(void)
{
    tof_sda(0);
    tof_scl(1);
    tof_sda(1);
}

static uint8_t tof_i2c_write_byte(uint8_t b)
{
    uint8_t i, ack;
    for (i = 0; i < 8; i++) {
        tof_sda((b & (0x80u >> i)) ? 1u : 0u);
        tof_scl(1);
        tof_scl(0);
    }
    tof_sda(1);
    tof_scl(1);
    ack = (tof_sda_read() == 0u) ? 1u : 0u;
    tof_scl(0);
    return ack;
}

static uint8_t tof_i2c_read_byte(uint8_t send_ack)
{
    uint8_t i, b = 0;
    tof_sda(1);
    for (i = 0; i < 8; i++) {
        tof_scl(1);
        if (tof_sda_read()) b |= (uint8_t)(0x80u >> i);
        tof_scl(0);
    }
    tof_sda(send_ack ? 0u : 1u);
    tof_scl(1);
    tof_scl(0);
    tof_sda(1);
    return b;
}

static uint8_t tof_i2c_probe(uint8_t addr7)
{
    uint8_t ack;
    tof_i2c_start();
    ack = tof_i2c_write_byte((uint8_t)(addr7 << 1));
    tof_i2c_stop();
    return ack;
}

static uint8_t vl53l1x_write8(uint16_t reg, uint8_t val)
{
    uint8_t ok;
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x52u)
      && tof_i2c_write_byte((uint8_t)(reg >> 8))
      && tof_i2c_write_byte((uint8_t)(reg & 0xFFu))
      && tof_i2c_write_byte(val);
    tof_i2c_stop();
    return ok;
}

static uint8_t vl53l1x_write32(uint16_t reg, uint32_t val)
{
    uint8_t ok;
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x52u)
      && tof_i2c_write_byte((uint8_t)(reg >> 8))
      && tof_i2c_write_byte((uint8_t)(reg & 0xFFu))
      && tof_i2c_write_byte((uint8_t)((val >> 24) & 0xFFu))
      && tof_i2c_write_byte((uint8_t)((val >> 16) & 0xFFu))
      && tof_i2c_write_byte((uint8_t)((val >>  8) & 0xFFu))
      && tof_i2c_write_byte((uint8_t)(val & 0xFFu));
    tof_i2c_stop();
    return ok;
}

static uint8_t vl53l1x_read_multi(uint16_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i, ok;
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x52u)
      && tof_i2c_write_byte((uint8_t)(reg >> 8))
      && tof_i2c_write_byte((uint8_t)(reg & 0xFFu));
    if (!ok) {
        tof_i2c_stop();
        return 0u;
    }
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x53u);
    if (!ok) {
        tof_i2c_stop();
        return 0u;
    }
    for (i = 0; i < len; i++) {
        buf[i] = tof_i2c_read_byte((i + 1u < len) ? 1u : 0u);
    }
    tof_i2c_stop();
    return 1u;
}

static uint8_t vl53l1x_read8(uint16_t reg, uint8_t *val)
{
    return vl53l1x_read_multi(reg, val, 1u);
}

static uint8_t vl53l0x_write8(uint8_t reg, uint8_t val)
{
    uint8_t ok;
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x52u)
      && tof_i2c_write_byte(reg)
      && tof_i2c_write_byte(val);
    tof_i2c_stop();
    return ok;
}

static uint8_t vl53l0x_read_multi(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i, ok;
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x52u) && tof_i2c_write_byte(reg);
    if (!ok) {
        tof_i2c_stop();
        return 0u;
    }
    tof_i2c_start();
    ok = tof_i2c_write_byte(0x53u);
    if (!ok) {
        tof_i2c_stop();
        return 0u;
    }
    for (i = 0; i < len; i++) {
        buf[i] = tof_i2c_read_byte((i + 1u < len) ? 1u : 0u);
    }
    tof_i2c_stop();
    return 1u;
}

/* ST Ultra Lite Driver (ULD) default 91-byte config for VL53L1X (0x002D..0x0087) */
static const uint8_t VL53L1X_DEFAULT_CFG[91] = {
    0x00, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00,
    0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff,
    0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b,
    0x00, 0x00, 0x02, 0x0a, 0x21, 0x00, 0x00, 0x05, 0x00,
    0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01,
    0x00, 0x08, 0x00, 0x00, 0x01, 0xdb, 0x0f, 0x01, 0xf1,
    0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00,
    0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00, 0x00,
    0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00
};

static uint8_t vl53l1x_int_pol = 0u;

static uint8_t vl53l1x_data_ready(void)
{
    uint8_t hv = 0;
    if (!vl53l1x_read8(0x0031u, &hv)) return 0u;
    return ((hv & 1u) == vl53l1x_int_pol) ? 1u : 0u;
}

static uint8_t vl53l1x_init_sensor(void)
{
    uint8_t v = 0;
    uint8_t pll[2] = {0, 0};
    uint16_t addr;
    int wait_ms;

    for (wait_ms = 0; wait_ms < 100; wait_ms++) {
        if (vl53l1x_read8(0x00E5u, &v) && (v & 1u)) break;
        Delay_ms(2);
    }
    if (!(v & 1u)) return 0u;

    for (addr = 0x002Du; addr <= 0x0087u; addr++) {
        if (!vl53l1x_write8(addr, VL53L1X_DEFAULT_CFG[addr - 0x002Du])) return 0u;
    }

    v = 0;
    vl53l1x_read8(0x0030u, &v);
    vl53l1x_int_pol = (v & 0x10u) ? 0u : 1u;

    /* Run initial VHV calibration range */
    vl53l1x_write8(0x0087u, 0x40u);
    for (wait_ms = 0; wait_ms < 150; wait_ms++) {
        if (vl53l1x_data_ready()) break;
        Delay_ms(2);
    }
    vl53l1x_write8(0x0086u, 0x01u);
    vl53l1x_write8(0x0087u, 0x00u);
    vl53l1x_write8(0x0008u, 0x09u);
    vl53l1x_write8(0x000Bu, 0x00u);

    /* Speed up inter-measurement period from 100ms -> 52ms (~19Hz with 50ms budget) */
    if (vl53l1x_read_multi(0x0006u, pll, 2u)) {
        uint16_t clock_pll = (uint16_t)((((uint16_t)pll[0] << 8) | pll[1]) & 0x03FFu);
        if (clock_pll > 10u) {
            uint32_t period = (uint32_t)((float)clock_pll * 52.0f * 1.075f);
            vl53l1x_write32(0x006Cu, period);
        }
    }

    vl53l1x_write8(0x0086u, 0x01u);
    vl53l1x_write8(0x0087u, 0x40u);
    return 1u;
}

static void update_alt_estimate(uint16_t dist_mm, uint8_t valid)
{
    if (!valid || dist_mm > 3500u) return;
    /* Reject isolated mid-air 0mm VL53L1X glitches so Flow/Alt hold never drop falsely */
    if (has_prev_alt && flowNav.alt_m > 0.05f && dist_mm < 5u) {
        if (++tof_zero_streak < 3u) return;
    } else {
        tof_zero_streak = 0u;
    }

    float cp = cosf(att_pitch_deg * FT_DEG2RAD);
    float cr = cosf(att_roll_deg  * FT_DEG2RAD);
    float tilt = cp * cr;
    if (tilt < 0.70f) tilt = 0.70f;
    float h_m = ((float)dist_mm * 0.001f) * tilt;

    uint32_t dt_ms = ticks - prev_alt_ms;
    if (!has_prev_alt || dt_ms > 300u) {
        flowNav.alt_m  = h_m;
        flowNav.vz_mps = 0.0f;
        prev_alt_m     = h_m;
        prev_alt_ms    = ticks;
        has_prev_alt   = 1u;
    } else if (dt_ms >= 15u) {
        float dt_s = (float)dt_ms * 0.001f;
        float alt_new = 0.35f * flowNav.alt_m + 0.65f * h_m;
        float vz_raw  = ft_clamp((alt_new - prev_alt_m) / dt_s, -2.0f, 2.0f);
        flowNav.alt_m  = alt_new;
        flowNav.vz_mps = 0.70f * flowNav.vz_mps + 0.30f * vz_raw;
        prev_alt_m     = alt_new;
        prev_alt_ms    = ticks;
    }
    flowNav.alt_ok = 1u;
}

static void tof_i2c_init_and_scan(void)
{
    uint8_t addr;
    uint8_t id[2] = {0, 0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    {
        GPIO_InitTypeDef g;
        g.GPIO_Mode  = GPIO_Mode_Out_OD;
        g.GPIO_Speed = GPIO_Speed_50MHz;
        g.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_9;
        GPIO_Init(GPIOB, &g);
    }
    GPIO_SetBits(GPIOB, GPIO_Pin_8 | GPIO_Pin_9);
    Delay_ms(5);

    for (addr = 0; addr < 9; addr++) {
        tof_scl(0);
        tof_scl(1);
    }
    tof_i2c_stop();

    flowTof.i2c_found_cnt = 0;
    for (addr = 0x08u; addr <= 0x77u; addr++) {
        if (tof_i2c_probe(addr)) {
            if (flowTof.i2c_found_cnt < 8u) {
                flowTof.i2c_addrs[flowTof.i2c_found_cnt] = addr;
            }
            flowTof.i2c_found_cnt++;
        }
    }

    if (tof_i2c_probe(0x29u)) {
        if (vl53l1x_read_multi(0x010Fu, id, 2u) && id[0] == 0xEAu && id[1] == 0xCCu) {
            flowTof.tof_type     = TOF_TYPE_VL53L1X;
            flowTof.tof_model_id = 0xEACCu;
            flowTof.tof_boot_ok  = vl53l1x_init_sensor();
        } else if (vl53l0x_read_multi(0xC0u, id, 2u) && id[0] == 0xEEu) {
            flowTof.tof_type     = TOF_TYPE_VL53L0X;
            flowTof.tof_model_id = (uint16_t)(((uint16_t)id[0] << 8) | id[1]);
            vl53l0x_write8(0x00u, 0x02u);
            flowTof.tof_boot_ok  = 1u;
        }
    }
}

/* ============================================================================
 * Part 2: USART1 (PA9 TX / PA10 RX) auto-baud & Upixels + Micolink parsers
 * ============================================================================ */
#if !LINK_USART

#define FLOW_RX_SIZE 128u
#define FLOW_RX_MASK (FLOW_RX_SIZE - 1u)

static volatile uint8_t  rx_buf[FLOW_RX_SIZE];
static volatile uint8_t  rx_head = 0u, rx_tail = 0u;
static uint32_t          baud_switch_ms = 0u;
static uint32_t          uart_reinit_ms = 0u;
static uint8_t           baud_idx = 0u;
static const uint32_t    baud_table[2] = {19200u, 115200u};

static uint8_t up_buf[16];
static uint8_t up_pos = 0u;

static uint8_t ml_buf[64];
static uint8_t ml_pos = 0u;
static uint8_t ml_need = 0u;

void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        uint8_t b = (uint8_t)USART1->DR;
        if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
            flowTof.uart_err_cnt++;
        } else {
            uint8_t h = rx_head;
            uint8_t next = (uint8_t)((h + 1u) & FLOW_RX_MASK);
            flowTof.uart_rx_bytes++;
            if (next != rx_tail) {
                rx_buf[h] = b;
                rx_head = next;
            }
        }
    }
}

static void flow_uart_set_baud(uint32_t baud)
{
    NVIC_DisableIRQ(USART1_IRQn);
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->BRR = (SystemCoreClock + baud / 2u) / baud;
    (void)USART1->SR;
    (void)USART1->DR;
    rx_head = rx_tail = 0u;
    up_pos = 0u;
    ml_pos = 0u;
    ml_need = 0u;
    flowTof.uart_baud = baud;
    flowTof.uart_raw_len = 0u;
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_SetPriority(USART1_IRQn, 9);
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART1_IRQn);
}

static void flow_uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    GPIOA->BSRR = (1u << 10) | (1u << 9);
    GPIOA->CRH  = (GPIOA->CRH & ~0x00000FF0u) | 0x000008B0u;
    baud_idx = 0u;
    flow_uart_set_baud(baud_table[baud_idx]);
    baud_switch_ms = ticks;
}

/* Verified calibration from SafetyV2/flowtof_logs (6-axis hand tests):
 *   Forward translation -> +flow_y, Pitch nose-down (gy < 0) -> -flow_y (r=+0.98)
 *   Right translation   -> -flow_x, Roll right-down (gx < 0) -> +flow_x (r=-0.96)
 */
static void update_upixels_velocity(int16_t fx, int16_t fy, uint16_t timespan_us, uint8_t valid)
{
    float gx_cur = (gyro_cnt > 0u) ? (gyro_gx_sum / (float)gyro_cnt) : 0.0f;
    float gy_cur = (gyro_cnt > 0u) ? (gyro_gy_sum / (float)gyro_cnt) : 0.0f;
    /* Blend 60% previous 20ms window + 40% current window to match ~20ms exposure/UART latency */
    float gx_avg = 0.60f * prev_gx_avg + 0.40f * gx_cur;
    float gy_avg = 0.60f * prev_gy_avg + 0.40f * gy_cur;
    prev_gx_avg = gx_cur;
    prev_gy_avg = gy_cur;
    gyro_gx_sum = 0.0f;
    gyro_gy_sum = 0.0f;
    gyro_cnt    = 0u;

    if (valid != 0xF5u) return;
    if (fx > 3000 || fx < -3000 || fy > 3000 || fy < -3000) return;

    float dt_s = (float)timespan_us * 1e-6f;
    if (dt_s < 0.008f || dt_s > 0.060f) dt_s = 0.0208f;

    float omega_fwd   = ((float)fy * 1e-4f) / dt_s - 1.02f * (gy_avg * FT_DEG2RAD);
    float omega_right = (-(float)fx * 1e-4f) / dt_s - 1.00f * (gx_avg * FT_DEG2RAD);

    float h_eff = flowNav.alt_ok ? ft_clamp(flowNav.alt_m, 0.05f, 2.50f) : 0.25f;
    float v_fwd   = ft_clamp(omega_fwd   * h_eff, -1.5f, 1.5f);
    float v_right = ft_clamp(omega_right * h_eff, -1.5f, 1.5f);

    /* Reject single-frame texture-edge spikes (>0.22 m/s per 20ms frame = 11 m/s^2 > 1.1g) */
    if (flowNav.flow_ok) {
        v_fwd   = ft_clamp(v_fwd,   flowNav.vx_mps - 0.22f, flowNav.vx_mps + 0.22f);
        v_right = ft_clamp(v_right, flowNav.vy_mps - 0.22f, flowNav.vy_mps + 0.22f);
    }

    flowNav.vx_mps  = 0.35f * flowNav.vx_mps + 0.65f * v_fwd;
    flowNav.vy_mps  = 0.35f * flowNav.vy_mps + 0.65f * v_right;
    flowNav.flow_ok = 1u;
}

static void parse_upixels_byte(uint8_t b)
{
    if (up_pos == 0u) {
        if (b == 0xFEu) up_buf[up_pos++] = b;
        return;
    }
    if (up_pos == 1u) {
        if (b == 0x04u || b == 0x0Au) {
            up_buf[up_pos++] = b;
        } else {
            up_pos = (b == 0xFEu) ? 1u : 0u;
        }
        return;
    }
    up_buf[up_pos++] = b;

    if (up_buf[1] == 0x04u && up_pos >= 9u) {
        uint8_t sum = (uint8_t)(up_buf[2] + up_buf[3] + up_buf[4] + up_buf[5]);
        if (sum == up_buf[6] && (up_buf[8] == 0xAAu || up_buf[8] == 0xBBu)) {
            int16_t fx = (int16_t)(((uint16_t)up_buf[3] << 8) | up_buf[2]);
            int16_t fy = (int16_t)(((uint16_t)up_buf[5] << 8) | up_buf[4]);
            flowTof.flow_x       = fx;
            flowTof.flow_y       = fy;
            flowTof.flow_quality = up_buf[7];
            flowTof.flow_status  = (up_buf[8] == 0xAAu) ? 1u : 2u;
            flowTof.flow_type    = FLOW_TYPE_UPIXELS;
            flowTof.flow_frames++;
            flowTof.last_flow_ms = ticks;
            flowTof.uart_locked  = 1u;
            update_upixels_velocity(fx, fy, 20000u, (up_buf[7] >= 30u) ? 0xF5u : 0u);
        }
        up_pos = 0u;
    } else if (up_buf[1] == 0x0Au && up_pos >= 14u) {
        uint8_t x = 0, i;
        for (i = 2; i < 12; i++) x ^= up_buf[i];
        if (x == up_buf[12] && up_buf[13] == 0x55u) {
            int16_t  fx = (int16_t)(((uint16_t)up_buf[3] << 8) | up_buf[2]);
            int16_t  fy = (int16_t)(((uint16_t)up_buf[5] << 8) | up_buf[4]);
            uint16_t ts = (uint16_t)(((uint16_t)up_buf[7] << 8) | up_buf[6]);
            flowTof.flow_x       = fx;
            flowTof.flow_y       = fy;
            flowTof.tof_strength = ts;
            flowTof.flow_quality = up_buf[10];
            flowTof.flow_status  = up_buf[11];
            flowTof.flow_type    = FLOW_TYPE_UPIXELS;
            flowTof.flow_frames++;
            flowTof.last_flow_ms = ticks;
            flowTof.uart_locked  = 1u;
            update_upixels_velocity(fx, fy, ts, up_buf[10]);
        }
        up_pos = 0u;
    } else if (up_pos >= sizeof(up_buf)) {
        up_pos = 0u;
    }
}

static void parse_micolink_byte(uint8_t b)
{
    if (ml_pos == 0u) {
        if (b == 0xEFu) {
            ml_buf[0] = b;
            ml_pos = 1u;
            ml_need = 0u;
        }
        return;
    }
    if (ml_pos < sizeof(ml_buf)) {
        ml_buf[ml_pos++] = b;
    } else {
        ml_pos = 0u;
        ml_need = 0u;
        return;
    }

    if (ml_pos == 6u) {
        uint8_t plen = ml_buf[5];
        if (plen > 48u) {
            ml_pos = 0u;
            ml_need = 0u;
            return;
        }
        ml_need = (uint8_t)(6u + plen + 1u);
    }

    if (ml_need != 0u && ml_pos >= ml_need) {
        uint8_t sum = 0u, i;
        for (i = 0u; i < (uint8_t)(ml_need - 1u); i++) sum = (uint8_t)(sum + ml_buf[i]);
        if (sum == ml_buf[ml_need - 1u] && ml_buf[3] == 0x51u && ml_buf[5] >= 20u) {
            const uint8_t *p = &ml_buf[6];
            uint32_t dist = (uint32_t)p[4]
                          | ((uint32_t)p[5] << 8)
                          | ((uint32_t)p[6] << 16)
                          | ((uint32_t)p[7] << 24);
            flowTof.tof_dist_mm  = (dist > 65535u) ? 65535u : (uint16_t)dist;
            flowTof.tof_strength = p[8];
            flowTof.tof_status   = p[10];
            flowTof.flow_x       = (int16_t)(((uint16_t)p[13] << 8) | p[12]);
            flowTof.flow_y       = (int16_t)(((uint16_t)p[15] << 8) | p[14]);
            flowTof.flow_quality = p[16];
            flowTof.flow_status  = p[17];
            flowTof.flow_type    = FLOW_TYPE_MICOLINK;
            if (flowTof.tof_type == TOF_TYPE_NONE) {
                flowTof.tof_type    = TOF_TYPE_MICOLINK;
                flowTof.tof_boot_ok = 1u;
            }
            flowTof.flow_frames++;
            flowTof.tof_frames++;
            flowTof.last_flow_ms = ticks;
            flowTof.last_tof_ms  = ticks;
            flowTof.uart_locked  = 1u;
            update_alt_estimate(flowTof.tof_dist_mm, (p[10] == 1u) ? 1u : 0u);
        }
        ml_pos = 0u;
        ml_need = 0u;
    }
}

#endif /* !LINK_USART */

static uint32_t last_tof_poll_ms = 0u;

void FlowTof_Init(void)
{
    memset((void *)&flowTof, 0, sizeof(flowTof));
    memset((void *)&flowNav, 0, sizeof(flowNav));
    gyro_gx_sum = gyro_gy_sum = 0.0f;
    prev_gx_avg = prev_gy_avg = 0.0f;
    gyro_cnt = 0u;
    has_prev_alt = 0u;
    tof_zero_streak = 0u;
    flowTof.magic = 0x46544F46u;
    tof_i2c_init_and_scan();
#if !LINK_USART
    flow_uart_init();
#endif
    last_tof_poll_ms = ticks;
}

void FlowTof_Poll(void)
{
#if !LINK_USART
    while (rx_tail != rx_head) {
        uint8_t b = rx_buf[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1u) & FLOW_RX_MASK);
        if (flowTof.uart_raw_len < 32u) {
            flowTof.uart_raw[flowTof.uart_raw_len++] = b;
        }
        parse_upixels_byte(b);
        parse_micolink_byte(b);
    }

    if (!flowTof.uart_locked && (ticks - baud_switch_ms >= 1000u)) {
        baud_switch_ms = ticks;
        baud_idx = (uint8_t)((baud_idx + 1u) & 1u);
        flow_uart_set_baud(baud_table[baud_idx]);
    } else if (flowTof.uart_locked && (ticks - flowTof.last_flow_ms > 2000u) && (ticks - uart_reinit_ms > 2000u)) {
        uart_reinit_ms = ticks;
        flow_uart_set_baud(flowTof.uart_baud);
    }
#endif

    /* Poll I2C ToF every 12ms (non-blocking; VL53L1X fires at ~19Hz) */
    if ((flowTof.tof_type == TOF_TYPE_VL53L1X || flowTof.tof_type == TOF_TYPE_VL53L0X)
        && flowTof.tof_boot_ok
        && (ticks - last_tof_poll_ms >= 12u)) {
        last_tof_poll_ms = ticks;
        if (flowTof.tof_type == TOF_TYPE_VL53L1X) {
            if (vl53l1x_data_ready()) {
                uint8_t st = 0;
                uint8_t mm[2] = {0, 0};
                if (vl53l1x_read8(0x0089u, &st) && vl53l1x_read_multi(0x0096u, mm, 2u)) {
                    uint8_t rst = (uint8_t)(st & 0x1Fu);
                    uint16_t d  = (uint16_t)(((uint16_t)mm[0] << 8) | mm[1]);
                    flowTof.tof_status  = rst;
                    flowTof.tof_dist_mm = d;
                    flowTof.tof_frames++;
                    flowTof.last_tof_ms = ticks;
                    update_alt_estimate(d, (rst == 9u) ? 1u : 0u);
                }
                vl53l1x_write8(0x0086u, 0x01u);
            }
        } else if (flowTof.tof_type == TOF_TYPE_VL53L0X) {
            uint8_t st = 0;
            uint8_t mm[2] = {0, 0};
            if (vl53l0x_read_multi(0x14u, &st, 1u) && vl53l0x_read_multi(0x1Eu, mm, 2u)) {
                uint8_t rst = (uint8_t)((st & 0x78u) >> 3);
                uint16_t d  = (uint16_t)(((uint16_t)mm[0] << 8) | mm[1]);
                flowTof.tof_status  = rst;
                flowTof.tof_dist_mm = d;
                flowTof.tof_frames++;
                flowTof.last_tof_ms = ticks;
                update_alt_estimate(d, (rst == 11u) ? 1u : 0u);
            }
        }
    }

    /* Staleness guard: smoothly zero velocities if sensors stop updating */
    if (flowNav.flow_ok && (ticks - flowTof.last_flow_ms > 150u)) {
        flowNav.flow_ok = 0u;
        flowNav.vx_mps  = 0.0f;
        flowNav.vy_mps  = 0.0f;
    }
    if (flowNav.alt_ok && (ticks - flowTof.last_tof_ms > 250u)) {
        flowNav.alt_ok = 0u;
        flowNav.vz_mps = 0.0f;
    }
}
