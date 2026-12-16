#include <stdio.h>
#include <string.h>

#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "interlock.h"
#include "pinmap.h"
#include "protocol.h"

#define VL53L8CX_I2C_ADDR          0x29u
#define ICM42688_REG_WHO_AM_I      0x75u
#define ICM42688_REG_PWR_MGMT0     0x4Eu
#define ICM42688_REG_GYRO_CFG0     0x4Fu
#define ICM42688_REG_ACCEL_CFG0    0x50u
#define ICM42688_REG_TEMP_DATA1    0x1Du

#define PWM_WRAP_25KHZ             4999u /* 125 MHz / 5000 = 25.0 kHz */
#define PCB_TEMP_CUTOFF_CDEG       6500  /* 65.00 C thermal guard on RT2 */

static volatile uint32_t g_imu_t_us = 0u;
static volatile int16_t  g_imu_accel[3] = {0, 0, 0};
static volatile int16_t  g_imu_gyro[3]  = {0, 0, 0};
static volatile int16_t  g_imu_temp_cdeg = 2500;
static volatile bool     g_imu_sample_ready = false;

static void write_pwm_pct(uint gpio, uint8_t pct)
{
    uint clamped = (pct > 100u) ? 100u : pct;
    uint level = ((uint32_t)(PWM_WRAP_25KHZ + 1u) * clamped) / 100u;
    pwm_set_gpio_level(gpio, (uint16_t)level);
}

static void init_pwm_25khz(uint gpio)
{
    gpio_set_function(gpio, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(gpio);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_config_set_wrap(&cfg, PWM_WRAP_25KHZ);
    pwm_init(slice, &cfg, true);
    pwm_set_gpio_level(gpio, 0u);
}

/* Deterministic bit-banged WS2812B-2020 driver for 5 rear distance-bar pixels */
static void ws2812b_push_5leds(const uint32_t grb[OF_NUM_STATUS_LEDS])
{
    uint32_t irq_state = save_and_disable_interrupts();
    for (int i = 0; i < OF_NUM_STATUS_LEDS; ++i) {
        uint32_t word = grb[i];
        for (int b = 23; b >= 0; --b) {
            bool one = ((word >> b) & 1u) != 0u;
            gpio_put(PIN_LED_BAR_DIN, 1);
            if (one) {
                busy_wait_at_least_cycles(95u);  /* ~760 ns T1H */
                gpio_put(PIN_LED_BAR_DIN, 0);
                busy_wait_at_least_cycles(55u);  /* ~440 ns T1L */
            } else {
                busy_wait_at_least_cycles(44u);  /* ~350 ns T0H */
                gpio_put(PIN_LED_BAR_DIN, 0);
                busy_wait_at_least_cycles(105u); /* ~840 ns T0L */
            }
        }
    }
    restore_interrupts(irq_state);
    busy_wait_us_32(80u); /* >50 us reset latch */
}

static uint16_t read_adc_avg(uint ch)
{
    adc_select_input(ch);
    uint32_t acc = 0u;
    for (int i = 0; i < 4; ++i) {
        acc += adc_read();
    }
    return (uint16_t)(acc >> 2);
}

static void imu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {(uint8_t)(reg & 0x7Fu), val};
    gpio_put(PIN_IMU_CS_N, 0);
    spi_write_blocking(spi0, buf, 2);
    gpio_put(PIN_IMU_CS_N, 1);
}

static void imu_read_burst(uint8_t start_reg, uint8_t *dst, size_t len)
{
    uint8_t cmd = (uint8_t)(start_reg | 0x80u);
    gpio_put(PIN_IMU_CS_N, 0);
    spi_write_blocking(spi0, &cmd, 1);
    spi_read_blocking(spi0, 0x00u, dst, len);
    gpio_put(PIN_IMU_CS_N, 1);
}

/* Core 1: 1 kHz ICM-42688-P IMU acquisition + 30 Hz stereo camera FSYNC pulse */
static void core1_imu_entry(void)
{
    spi_init(spi0, 8u * 1000u * 1000u);
    gpio_set_function(PIN_IMU_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_IMU_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_IMU_MISO, GPIO_FUNC_SPI);

    gpio_init(PIN_IMU_CS_N);
    gpio_set_dir(PIN_IMU_CS_N, GPIO_OUT);
    gpio_put(PIN_IMU_CS_N, 1);

    gpio_init(PIN_IMU_FSYNC);
    gpio_set_dir(PIN_IMU_FSYNC, GPIO_OUT);
    gpio_put(PIN_IMU_FSYNC, 0);

    gpio_init(PIN_IMU_INT1);
    gpio_set_dir(PIN_IMU_INT1, GPIO_IN);

    sleep_ms(10);
    /* Configure ICM-42688-P: +-8g accel (1 kHz ODR), +-1000 dps gyro (1 kHz ODR), LN mode */
    imu_write_reg(ICM42688_REG_GYRO_CFG0, 0x26u);
    imu_write_reg(ICM42688_REG_ACCEL_CFG0, 0x26u);
    imu_write_reg(ICM42688_REG_PWR_MGMT0, 0x0Fu);

    uint32_t fsync_div = 0u;
    uint32_t next_tick_us = time_us_32() + 1000u;

    while (true) {
        while ((int32_t)(next_tick_us - time_us_32()) > 0) {
            tight_loop_contents();
        }
        next_tick_us += 1000u;

        if (++fsync_div >= 33u) {
            fsync_div = 0u;
            gpio_put(PIN_IMU_FSYNC, 1);
            busy_wait_us_32(25u);
            gpio_put(PIN_IMU_FSYNC, 0);
        }

        uint8_t raw[14] = {0};
        imu_read_burst(ICM42688_REG_TEMP_DATA1, raw, sizeof(raw));

        int16_t temp_raw = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
        int16_t ax = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
        int16_t ay = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
        int16_t az = (int16_t)(((uint16_t)raw[6] << 8) | raw[7]);
        int16_t gx = (int16_t)(((uint16_t)raw[8] << 8) | raw[9]);
        int16_t gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
        int16_t gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

        g_imu_t_us = time_us_32();
        g_imu_temp_cdeg = (int16_t)(2500 + ((int32_t)temp_raw * 100) / 132);
        g_imu_accel[0] = ax;
        g_imu_accel[1] = ay;
        g_imu_accel[2] = az;
        g_imu_gyro[0] = gx;
        g_imu_gyro[1] = gy;
        g_imu_gyro[2] = gz;
        g_imu_sample_ready = true;
    }
}

/* Poll VL53L8CX 8x8 dToF zone summary over I2C0 -> TXS0104EPWR level shifter */
static bool poll_vl53l8cx(of_tof_frame_t *out_frame)
{
    uint8_t status_reg[2] = {0x00u, 0x00u};
    uint8_t rdy = 0u;
    if (i2c_write_timeout_us(i2c0, VL53L8CX_I2C_ADDR, status_reg, 2, true, 1500u) != 2) {
        return false;
    }
    if (i2c_read_timeout_us(i2c0, VL53L8CX_I2C_ADDR, &rdy, 1, false, 1500u) != 1 || rdy == 0u) {
        return false;
    }

    uint8_t zones_buf[OF_TOF_ZONES * 3u] = {0};
    uint8_t data_addr[2] = {0x01u, 0x00u};
    if (i2c_write_timeout_us(i2c0, VL53L8CX_I2C_ADDR, data_addr, 2, true, 3000u) != 2) {
        return false;
    }
    if (i2c_read_timeout_us(i2c0, VL53L8CX_I2C_ADDR, zones_buf, sizeof(zones_buf), false, 5000u) != (int)sizeof(zones_buf)) {
        return false;
    }

    uint16_t min_mm = 4000u;
    uint8_t valid_cnt = 0u;
    for (uint8_t z = 0u; z < OF_TOF_ZONES; ++z) {
        uint16_t d = (uint16_t)zones_buf[z * 2u] | (uint16_t)((uint16_t)zones_buf[z * 2u + 1u] << 8);
        uint8_t st = zones_buf[OF_TOF_ZONES * 2u + z];
        out_frame->dist_mm[z] = d;
        out_frame->target_status[z] = st;
        if (st == 5u || st == 9u) {
            ++valid_cnt;
            if (d < min_mm) {
                min_mm = d;
            }
        }
    }
    out_frame->t_us = time_us_32();
    out_frame->min_valid_mm = (valid_cnt > 0u) ? min_mm : 0u;
    out_frame->valid_count = valid_cnt;
    out_frame->reserved = 0u;
    return valid_cnt > 0u;
}

static void emit_frame(uint8_t msg_type, uint16_t *seq, const void *payload, uint16_t len)
{
    uint8_t tx_buf[OF_HEADER_BYTES + OF_MAX_PAYLOAD_BYTES + OF_CRC_BYTES];
    size_t n = of_pack_frame(tx_buf, sizeof(tx_buf), msg_type, (*seq)++, payload, len);
    if (n > 0u) {
        fwrite(tx_buf, 1u, n, stdout);
    }
}

int main(void)
{
    /* Fail-safe laser interlock initialization before any USB or peripheral bring-up */
    gpio_init(PIN_LASER_SAFETY_OK);
    gpio_set_dir(PIN_LASER_SAFETY_OK, GPIO_OUT);
    gpio_put(PIN_LASER_SAFETY_OK, 0);

    init_pwm_25khz(PIN_LASER_PWM);
    init_pwm_25khz(PIN_IR_LED_PWM);

    stdio_init_all();

    /* Release USB2514B-AEZC hub reset cleanly */
    gpio_init(PIN_HUB_RESET_N);
    gpio_set_dir(PIN_HUB_RESET_N, GPIO_OUT);
    gpio_put(PIN_HUB_RESET_N, 0);
    sleep_ms(5);
    gpio_put(PIN_HUB_RESET_N, 1);

    gpio_init(PIN_PWR_FAULT_N);
    gpio_set_dir(PIN_PWR_FAULT_N, GPIO_IN);
    gpio_pull_up(PIN_PWR_FAULT_N);

    gpio_init(PIN_BTN_SCAN_N);
    gpio_set_dir(PIN_BTN_SCAN_N, GPIO_IN);
    gpio_pull_up(PIN_BTN_SCAN_N);

    gpio_init(PIN_LED_BAR_DIN);
    gpio_set_dir(PIN_LED_BAR_DIN, GPIO_OUT);
    gpio_put(PIN_LED_BAR_DIN, 0);

    /* Enable 1.8V <-> 3.3V TXS0104 level shifter & VL53L8CX LPn */
    gpio_init(PIN_TXS_OE);
    gpio_set_dir(PIN_TXS_OE, GPIO_OUT);
    gpio_put(PIN_TXS_OE, 1);

    gpio_init(PIN_TOF_LPN);
    gpio_set_dir(PIN_TOF_LPN, GPIO_OUT);
    gpio_put(PIN_TOF_LPN, 1);

    gpio_init(PIN_TOF_INT);
    gpio_set_dir(PIN_TOF_INT, GPIO_IN);

    i2c_init(i2c0, 400u * 1000u);
    gpio_set_function(PIN_TOF_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_TOF_SCL, GPIO_FUNC_I2C);

    adc_init();
    adc_gpio_init(PIN_ADC_NTC_LASER);
    adc_gpio_init(PIN_ADC_LASER_ISNS);
    adc_gpio_init(PIN_ADC_NTC_PCB);
    adc_gpio_init(PIN_ADC_VBUS_SENSE);

    multicore_launch_core1(core1_imu_entry);
    watchdog_enable(1000u, true);

    of_interlock_ctx_t safety_ctx;
    of_interlock_init(&safety_ctx, to_ms_since_boot(get_absolute_time()));

    bool host_enable_req = false;
    uint8_t host_laser_pwm_pct = 0u;
    uint8_t host_ir_led_pwm_pct = 0u;
    uint16_t tx_seq = 0u;

    of_tof_frame_t last_tof = {0};
    bool tof_valid = false;
    uint32_t last_tof_poll_ms = 0u;
    uint32_t last_telem_ms = 0u;
    bool prev_btn_pressed = false;

    uint8_t rx_buf[OF_HEADER_BYTES + OF_MAX_PAYLOAD_BYTES + OF_CRC_BYTES];
    size_t rx_pos = 0u;

    while (true) {
        watchdog_update();
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        bool hb_rx = false;

        /* Non-blocking host frame ingestion synchronized on OF_FRAME_MAGIC LE */
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            uint8_t byte = (uint8_t)ch;
            if (rx_pos == 0u && byte != (uint8_t)(OF_FRAME_MAGIC & 0xFFu)) {
                continue;
            }
            if (rx_pos == 1u && byte != (uint8_t)((OF_FRAME_MAGIC >> 8) & 0xFFu)) {
                rx_pos = (byte == (uint8_t)(OF_FRAME_MAGIC & 0xFFu)) ? 1u : 0u;
                continue;
            }
            rx_buf[rx_pos++] = byte;
            if (rx_pos >= OF_HEADER_BYTES) {
                uint16_t plen = (uint16_t)rx_buf[6] | (uint16_t)((uint16_t)rx_buf[7] << 8);
                size_t expected = (size_t)OF_HEADER_BYTES + (size_t)plen + (size_t)OF_CRC_BYTES;
                if (plen > OF_MAX_PAYLOAD_BYTES) {
                    rx_pos = 0u;
                    continue;
                }
                if (rx_pos == expected) {
                    of_frame_hdr_t hdr;
                    const uint8_t *payload = NULL;
                    if (of_unpack_frame(rx_buf, rx_pos, &hdr, &payload) == 0 &&
                        (hdr.msg_type == OF_MSG_HEARTBEAT || hdr.msg_type == OF_MSG_SET_LASER) &&
                        hdr.payload_len == sizeof(of_cmd_heartbeat_t) && payload != NULL) {
                        of_cmd_heartbeat_t cmd;
                        memcpy(&cmd, payload, sizeof(cmd));
                        hb_rx = true;
                        host_enable_req = (cmd.enable_laser != 0u);
                        host_laser_pwm_pct = cmd.laser_pwm_pct;
                        host_ir_led_pwm_pct = cmd.ir_led_pwm_pct;
                        if ((cmd.reserved & 0x01u) != 0u) {
                            (void)of_interlock_clear_latch(&safety_ctx);
                        }
                        emit_frame(OF_MSG_ACK, &tx_seq, &hdr.seq, (uint16_t)sizeof(hdr.seq));
                    }
                    rx_pos = 0u;
                }
            }
        }

        if ((uint32_t)(now_ms - last_tof_poll_ms) >= 66u) {
            last_tof_poll_ms = now_ms;
            tof_valid = poll_vl53l8cx(&last_tof);
            if (tof_valid) {
                emit_frame(OF_MSG_TOF_FRAME, &tx_seq, &last_tof, (uint16_t)sizeof(last_tof));
            }
        }

        int16_t laser_cdeg = of_adc_to_ntc_cdeg(read_adc_avg(ADC_CH_NTC_LASER));
        int16_t pcb_cdeg   = of_adc_to_ntc_cdeg(read_adc_avg(ADC_CH_NTC_PCB));
        uint16_t current_ma = of_adc_to_laser_current_ma(read_adc_avg(ADC_CH_LASER_ISNS));
        uint16_t vbus_mv    = of_adc_to_vbus_mv(read_adc_avg(ADC_CH_VBUS_SENSE));

        bool pcb_overtemp = (pcb_cdeg >= PCB_TEMP_CUTOFF_CDEG);
        of_safety_inputs_t in = {
            .now_ms           = now_ms,
            .host_enable_req  = host_enable_req && !pcb_overtemp,
            .host_pwm_pct     = host_laser_pwm_pct,
            .tof_valid        = tof_valid,
            .min_tof_mm       = last_tof.min_valid_mm,
            .laser_temp_cdeg  = laser_cdeg,
            .laser_current_ma = current_ma,
            .pwr_fault_n      = gpio_get(PIN_PWR_FAULT_N),
            .heartbeat_rx     = hb_rx
        };

        of_safety_outputs_t out = of_interlock_step(&safety_ctx, &in);
        gpio_put(PIN_LASER_SAFETY_OK, out.safety_ok_gpio ? 1 : 0);
        write_pwm_pct(PIN_LASER_PWM, out.applied_pwm_pct);
        write_pwm_pct(PIN_IR_LED_PWM, (out.state == OF_STATE_ARMED) ? host_ir_led_pwm_pct : 0u);

        if (g_imu_sample_ready) {
            g_imu_sample_ready = false;
            of_imu_sample_t imu_pkt = {
                .t_us      = g_imu_t_us,
                .accel_lsb = {g_imu_accel[0], g_imu_accel[1], g_imu_accel[2]},
                .gyro_lsb  = {g_imu_gyro[0], g_imu_gyro[1], g_imu_gyro[2]},
                .temp_cdeg = g_imu_temp_cdeg
            };
            emit_frame(OF_MSG_IMU_SAMPLE, &tx_seq, &imu_pkt, (uint16_t)sizeof(imu_pkt));
        }

        bool btn_pressed = !gpio_get(PIN_BTN_SCAN_N);
        if (btn_pressed != prev_btn_pressed) {
            prev_btn_pressed = btn_pressed;
            uint8_t ev[2] = {btn_pressed ? 1u : 0u, (uint8_t)out.state};
            emit_frame(OF_MSG_SCAN_EVENT, &tx_seq, ev, (uint16_t)sizeof(ev));
        }

        if ((uint32_t)(now_ms - last_telem_ms) >= 50u) {
            last_telem_ms = now_ms;
            of_safety_telem_t telem = {
                .t_ms             = now_ms,
                .interlock_state  = (uint8_t)out.state,
                .fault_mask       = (uint8_t)(out.active_faults | out.latched_faults),
                .min_tof_mm       = last_tof.min_valid_mm,
                .laser_temp_cdeg  = laser_cdeg,
                .pcb_temp_cdeg    = pcb_cdeg,
                .laser_current_ma = current_ma,
                .vbus_mv          = vbus_mv,
                .applied_pwm_pct  = out.applied_pwm_pct,
                .scan_btn_pressed = btn_pressed ? 1u : 0u
            };
            emit_frame(OF_MSG_SAFETY_TELEM, &tx_seq, &telem, (uint16_t)sizeof(telem));

            uint32_t bar[OF_NUM_STATUS_LEDS];
            of_render_distance_led_bar(last_tof.min_valid_mm, tof_valid, telem.fault_mask, bar);
            ws2812b_push_5leds(bar);
            fflush(stdout);
        }
    }
    return 0;
}
