#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "interlock.h"
#include "protocol.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
            return 0;                                                                    \
        }                                                                                \
    } while (0)

typedef int (*test_fn_t)(void);

static of_safety_inputs_t nominal_armed_inputs(uint32_t now_ms)
{
    of_safety_inputs_t in = {
        .now_ms           = now_ms,
        .host_enable_req  = true,
        .host_pwm_pct     = 80u,
        .tof_valid        = true,
        .min_tof_mm       = 300u,
        .laser_temp_cdeg  = 3200,
        .laser_current_ma = 180u,
        .pwr_fault_n      = true,
        .heartbeat_rx     = false
    };
    return in;
}

static int test_01_crc16_vector(void)
{
    const uint8_t vec[] = "123456789";
    uint16_t crc = of_crc16_ccitt(vec, 9u);
    CHECK(crc == 0x29B1u);
    return 1;
}

static int test_02_pack_unpack_roundtrip(void)
{
    of_cmd_heartbeat_t cmd = {1u, 75u, 40u, 0u, 1234567u};
    uint8_t buf[64];
    size_t n = of_pack_frame(buf, sizeof(buf), OF_MSG_HEARTBEAT, 42u, &cmd, (uint16_t)sizeof(cmd));
    CHECK(n == OF_HEADER_BYTES + sizeof(cmd) + OF_CRC_BYTES);

    of_frame_hdr_t hdr;
    const uint8_t *pl = NULL;
    CHECK(of_unpack_frame(buf, n, &hdr, &pl) == 0);
    CHECK(hdr.magic == OF_FRAME_MAGIC);
    CHECK(hdr.version == OF_PROTO_VERSION);
    CHECK(hdr.msg_type == OF_MSG_HEARTBEAT);
    CHECK(hdr.seq == 42u);
    CHECK(hdr.payload_len == sizeof(cmd));

    of_cmd_heartbeat_t rx_cmd;
    memcpy(&rx_cmd, pl, sizeof(rx_cmd));
    CHECK(rx_cmd.enable_laser == 1u);
    CHECK(rx_cmd.laser_pwm_pct == 75u);
    CHECK(rx_cmd.ir_led_pwm_pct == 40u);
    CHECK(rx_cmd.host_ts_ms == 1234567u);
    return 1;
}

static int test_03_unpack_reject_bad_magic_ver_len_crc(void)
{
    uint8_t buf[32];
    uint8_t pl_byte = 0xAAu;
    size_t n = of_pack_frame(buf, sizeof(buf), OF_MSG_ACK, 7u, &pl_byte, 1u);
    CHECK(n == 11u);

    of_frame_hdr_t hdr;
    const uint8_t *pl = NULL;

    uint8_t bad_magic[32];
    memcpy(bad_magic, buf, n);
    bad_magic[0] ^= 0xFFu;
    CHECK(of_unpack_frame(bad_magic, n, &hdr, &pl) == -1);

    uint8_t bad_ver[32];
    memcpy(bad_ver, buf, n);
    bad_ver[2] = 99u;
    CHECK(of_unpack_frame(bad_ver, n, &hdr, &pl) == -2);

    CHECK(of_unpack_frame(buf, n - 1u, &hdr, &pl) == -3);
    CHECK(of_pack_frame(buf, 5u, OF_MSG_ACK, 1u, &pl_byte, 1u) == 0u);

    uint8_t bad_crc[32];
    memcpy(bad_crc, buf, n);
    bad_crc[n - 1u] ^= 0x01u;
    CHECK(of_unpack_frame(bad_crc, n, &hdr, &pl) == -4);
    return 1;
}

static int test_04_adc_ntc_conversion(void)
{
    int16_t t25 = of_adc_to_ntc_cdeg(2048u);
    CHECK(t25 >= 2490 && t25 <= 2510);

    int16_t t55 = of_adc_to_ntc_cdeg(939u);
    CHECK(t55 >= 5490 && t55 <= 5530);

    CHECK(of_adc_to_ntc_cdeg(10u) == INT16_MIN);
    CHECK(of_adc_to_ntc_cdeg(4080u) == INT16_MIN);
    return 1;
}

static int test_05_adc_current_and_vbus(void)
{
    CHECK(of_adc_to_laser_current_ma(0u) == 0u);
    CHECK(of_adc_to_laser_current_ma(4095u) == 3300u);
    uint16_t mid_ma = of_adc_to_laser_current_ma(2482u); /* ~2000 mV -> 2000 mA */
    CHECK(mid_ma >= 1998u && mid_ma <= 2002u);

    CHECK(of_adc_to_vbus_mv(0u) == 0u);
    CHECK(of_adc_to_vbus_mv(4095u) == 6600u);
    uint16_t v5 = of_adc_to_vbus_mv(3102u); /* 5000 mV across 1:2 divider */
    CHECK(v5 >= 4996u && v5 <= 5004u);
    return 1;
}

static int test_06_safe_idle_and_armed(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 100u);
    of_safety_inputs_t in = nominal_armed_inputs(110u);
    in.host_enable_req = false;

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_SAFE_IDLE);
    CHECK(out.safety_ok_gpio == false);
    CHECK(out.applied_pwm_pct == 0u);

    in.now_ms = 120u;
    in.host_enable_req = true;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK(out.safety_ok_gpio == true);
    CHECK(out.applied_pwm_pct == 80u);
    return 1;
}

static int test_07_tof_proximity_trip_and_hysteresis(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 1000u);
    of_safety_inputs_t in = nominal_armed_inputs(1010u);
    CHECK(of_interlock_step(&ctx, &in).state == OF_STATE_ARMED);

    /* Trip at < 120 mm */
    in.now_ms = 1020u;
    in.min_tof_mm = 119u;
    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_SAFE_IDLE);
    CHECK((out.active_faults & OF_FAULT_PROXIMITY) != 0u);
    CHECK(out.safety_ok_gpio == false);
    CHECK(out.applied_pwm_pct == 0u);

    /* Hold at 130 mm (< 140 mm hysteresis clear) */
    in.now_ms = 1030u;
    in.min_tof_mm = 130u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_SAFE_IDLE);
    CHECK((out.active_faults & OF_FAULT_PROXIMITY) != 0u);

    /* Clear at >= 140 mm */
    in.now_ms = 1040u;
    in.min_tof_mm = 140u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK((out.active_faults & OF_FAULT_PROXIMITY) == 0u);
    CHECK(out.safety_ok_gpio == true);
    return 1;
}

static int test_08_tof_invalid_fails_safe(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(50u);
    in.tof_valid = false;
    in.min_tof_mm = 500u;

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_SAFE_IDLE);
    CHECK((out.active_faults & OF_FAULT_PROXIMITY) != 0u);
    CHECK(out.safety_ok_gpio == false);
    CHECK(out.applied_pwm_pct == 0u);
    return 1;
}

static int test_09_temp_high_trip_and_hysteresis(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(10u);
    CHECK(of_interlock_step(&ctx, &in).state == OF_STATE_ARMED);

    /* Trip at >= 5500 cdeg */
    in.now_ms = 20u;
    in.laser_temp_cdeg = 5500;
    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_SAFE_IDLE);
    CHECK((out.active_faults & OF_FAULT_TEMP_HIGH) != 0u);
    CHECK(out.safety_ok_gpio == false);

    /* Hold at 5000 cdeg (> 4800 clear) */
    in.now_ms = 30u;
    in.laser_temp_cdeg = 5000;
    out = of_interlock_step(&ctx, &in);
    CHECK((out.active_faults & OF_FAULT_TEMP_HIGH) != 0u);
    CHECK(out.safety_ok_gpio == false);

    /* Clear at <= 4800 cdeg */
    in.now_ms = 40u;
    in.laser_temp_cdeg = 4800;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK(out.safety_ok_gpio == true);
    return 1;
}

static int test_10_therm_open_latch(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(10u);
    in.laser_temp_cdeg = INT16_MIN;

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED);
    CHECK((out.latched_faults & OF_FAULT_THERM_OPEN) != 0u);
    CHECK(!of_interlock_clear_latch(&ctx)); /* cannot clear while open */

    in.now_ms = 20u;
    in.laser_temp_cdeg = 2500;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED); /* remains latched */
    CHECK(of_interlock_clear_latch(&ctx));      /* now safe to clear */
    in.now_ms = 30u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    return 1;
}

static int test_11_overcurrent_latch_and_clear(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 500u);
    of_safety_inputs_t in = nominal_armed_inputs(510u);
    in.laser_current_ma = 266u; /* > OF_CURRENT_TRIP_MA (265 mA) */

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED);
    CHECK((out.latched_faults & OF_FAULT_OVERCURRENT) != 0u);
    CHECK(out.applied_pwm_pct == 0u);
    CHECK(!of_interlock_clear_latch(&ctx));

    in.now_ms = 520u;
    in.laser_current_ma = 180u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED);
    CHECK(of_interlock_clear_latch(&ctx));

    in.now_ms = 530u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    return 1;
}

static int test_12_usb_pwr_fault_latch(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(10u);
    in.pwr_fault_n = false;

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED);
    CHECK((out.latched_faults & OF_FAULT_USB_PWR) != 0u);
    CHECK(out.safety_ok_gpio == false);

    in.now_ms = 20u;
    in.pwr_fault_n = true;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_FAULT_LATCHED);
    CHECK(of_interlock_clear_latch(&ctx));
    return 1;
}

static int test_13_watchdog_timeout_and_recovery(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 1000u);
    of_safety_inputs_t in = nominal_armed_inputs(1500u); /* elapsed == 500 <= 500 */
    CHECK(of_interlock_step(&ctx, &in).state == OF_STATE_ARMED);

    in.now_ms = 1501u; /* elapsed == 501 > 500 */
    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK((out.active_faults & OF_FAULT_WATCHDOG) != 0u);
    CHECK(out.safety_ok_gpio == false);

    in.now_ms = 1600u;
    in.heartbeat_rx = true;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK(out.safety_ok_gpio == true);
    return 1;
}

static int test_14_watchdog_uint32_wraparound(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, UINT32_MAX - 100u);
    of_safety_inputs_t in = nominal_armed_inputs(100u); /* elapsed = 201 ms across wraparound */

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK((out.active_faults & OF_FAULT_WATCHDOG) == 0u);

    in.now_ms = 405u; /* elapsed = 506 ms across wraparound */
    out = of_interlock_step(&ctx, &in);
    CHECK((out.active_faults & OF_FAULT_WATCHDOG) != 0u);
    return 1;
}

static int test_15_pwm_clamp_and_zero_on_fault(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(10u);
    in.host_pwm_pct = 200u;

    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK(out.applied_pwm_pct == 100u);

    in.now_ms = 20u;
    in.min_tof_mm = 90u;
    out = of_interlock_step(&ctx, &in);
    CHECK(out.applied_pwm_pct == 0u);
    CHECK(out.safety_ok_gpio == false);
    return 1;
}

static int test_16_led_bar_mapping(void)
{
    uint32_t bar[5];

    /* Fault overrides everything with solid red across all 5 pixels */
    of_render_distance_led_bar(300u, true, OF_FAULT_PROXIMITY, bar);
    for (int i = 0; i < 5; ++i) {
        CHECK(bar[i] != 0u);
        CHECK(((bar[i] >> 8) & 0xFFu) > ((bar[i] >> 16) & 0xFFu)); /* R > G */
    }

    /* Invalid ToF shows center amber pixel only */
    of_render_distance_led_bar(300u, false, OF_FAULT_NONE, bar);
    CHECK(bar[0] == 0u && bar[4] == 0u && bar[2] != 0u);

    /* Optimal 300 mm zone lights green center bar (G > R) */
    of_render_distance_led_bar(300u, true, OF_FAULT_NONE, bar);
    CHECK(((bar[2] >> 16) & 0xFFu) > ((bar[2] >> 8) & 0xFFu));

    /* Watchdog alone with valid ToF still displays distance cue */
    of_render_distance_led_bar(300u, true, OF_FAULT_WATCHDOG, bar);
    CHECK(bar[2] != 0u);
    return 1;
}

static int test_17_boundary_exact_thresholds(void)
{
    of_interlock_ctx_t ctx;
    of_interlock_init(&ctx, 0u);
    of_safety_inputs_t in = nominal_armed_inputs(10u);

    in.min_tof_mm = OF_TOF_TRIP_MM;        /* 120 mm does NOT trip */
    in.laser_temp_cdeg = 5499;             /* < 5500 does NOT trip */
    in.laser_current_ma = OF_CURRENT_TRIP_MA; /* 265 mA does NOT trip (strict > 265) */
    of_safety_outputs_t out = of_interlock_step(&ctx, &in);
    CHECK(out.state == OF_STATE_ARMED);
    CHECK(out.active_faults == OF_FAULT_NONE);
    return 1;
}

static int test_18_null_pointer_resilience(void)
{
    uint8_t buf[32];
    of_frame_hdr_t hdr;
    const uint8_t *pl = NULL;
    CHECK(of_pack_frame(NULL, 32u, OF_MSG_ACK, 0u, NULL, 0u) == 0u);
    CHECK(of_pack_frame(buf, sizeof(buf), OF_MSG_ACK, 0u, NULL, 4u) == 0u);
    CHECK(of_unpack_frame(NULL, 10u, &hdr, &pl) < 0);
    CHECK(of_interlock_clear_latch(NULL) == false);
    return 1;
}

int main(void)
{
    struct {
        const char *name;
        test_fn_t   fn;
    } tests[] = {
        {"test_01_crc16_vector", test_01_crc16_vector},
        {"test_02_pack_unpack_roundtrip", test_02_pack_unpack_roundtrip},
        {"test_03_unpack_reject_bad_magic_ver_len_crc", test_03_unpack_reject_bad_magic_ver_len_crc},
        {"test_04_adc_ntc_conversion", test_04_adc_ntc_conversion},
        {"test_05_adc_current_and_vbus", test_05_adc_current_and_vbus},
        {"test_06_safe_idle_and_armed", test_06_safe_idle_and_armed},
        {"test_07_tof_proximity_trip_and_hysteresis", test_07_tof_proximity_trip_and_hysteresis},
        {"test_08_tof_invalid_fails_safe", test_08_tof_invalid_fails_safe},
        {"test_09_temp_high_trip_and_hysteresis", test_09_temp_high_trip_and_hysteresis},
        {"test_10_therm_open_latch", test_10_therm_open_latch},
        {"test_11_overcurrent_latch_and_clear", test_11_overcurrent_latch_and_clear},
        {"test_12_usb_pwr_fault_latch", test_12_usb_pwr_fault_latch},
        {"test_13_watchdog_timeout_and_recovery", test_13_watchdog_timeout_and_recovery},
        {"test_14_watchdog_uint32_wraparound", test_14_watchdog_uint32_wraparound},
        {"test_15_pwm_clamp_and_zero_on_fault", test_15_pwm_clamp_and_zero_on_fault},
        {"test_16_led_bar_mapping", test_16_led_bar_mapping},
        {"test_17_boundary_exact_thresholds", test_17_boundary_exact_thresholds},
        {"test_18_null_pointer_resilience", test_18_null_pointer_resilience},
    };

    const size_t n = sizeof(tests) / sizeof(tests[0]);
    for (size_t i = 0u; i < n; ++i) {
        if (tests[i].fn()) {
            printf("[PASS] %s\n", tests[i].name);
            ++g_pass;
        } else {
            printf("[FAIL] %s\n", tests[i].name);
            ++g_fail;
        }
    }
    printf("Firmware C11 Unit Tests: %d passed, %d failed (total %zu)\n", g_pass, g_fail, n);
    return (g_fail == 0) ? 0 : 1;
}
