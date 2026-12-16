#ifndef OPENFERRET_INTERLOCK_H
#define OPENFERRET_INTERLOCK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Safety Constants matching Hardware Rev 1.0 Analog BOM & IEC 60825-1 Class 1 */
#define OF_TOF_TRIP_MM            120u
#define OF_TOF_HYST_CLEAR_MM      140u
#define OF_TEMP_TRIP_CDEG         5500   /* 55.00 C */
#define OF_TEMP_HYST_CLEAR_CDEG   4800   /* 48.00 C */
#define OF_CURRENT_TRIP_MA        265u   /* > 254 mA hardware op-amp ceiling */
#define OF_HEARTBEAT_TIMEOUT_MS   500u

#define OF_FAULT_NONE             0x00u
#define OF_FAULT_PROXIMITY        (1u << 0)
#define OF_FAULT_TEMP_HIGH        (1u << 1)
#define OF_FAULT_OVERCURRENT      (1u << 2)
#define OF_FAULT_WATCHDOG         (1u << 3)
#define OF_FAULT_USB_PWR          (1u << 4)
#define OF_FAULT_THERM_OPEN       (1u << 5)

typedef enum {
    OF_STATE_SAFE_IDLE     = 0u,
    OF_STATE_ARMED         = 1u,
    OF_STATE_FAULT_LATCHED = 2u
} of_interlock_state_t;

typedef struct {
    of_interlock_state_t state;
    uint8_t              active_faults;
    uint8_t              latched_faults;
    uint32_t             last_heartbeat_ms;
    bool                 proximity_tripped;
    bool                 temp_tripped;
} of_interlock_ctx_t;

typedef struct {
    uint32_t now_ms;
    bool     host_enable_req;
    uint8_t  host_pwm_pct;
    bool     tof_valid;
    uint16_t min_tof_mm;
    int16_t  laser_temp_cdeg;
    uint16_t laser_current_ma;
    bool     pwr_fault_n;      /* active LOW: false = fault! */
    bool     heartbeat_rx;
} of_safety_inputs_t;

typedef struct {
    bool                 safety_ok_gpio;   /* drives U9 pin 2 (LASER_SAFETY_OK) */
    uint8_t              applied_pwm_pct;  /* drives U9 pin 1 (LASER_PWM) */
    of_interlock_state_t state;
    uint8_t              active_faults;
    uint8_t              latched_faults;
} of_safety_outputs_t;

void of_interlock_init(of_interlock_ctx_t *ctx, uint32_t init_ms);
of_safety_outputs_t of_interlock_step(of_interlock_ctx_t *ctx, const of_safety_inputs_t *in);
bool of_interlock_clear_latch(of_interlock_ctx_t *ctx);

/* Analog & Perceptual Status Conversions */
int16_t  of_adc_to_ntc_cdeg(uint16_t adc_12b);
uint16_t of_adc_to_laser_current_ma(uint16_t adc_12b);
uint16_t of_adc_to_vbus_mv(uint16_t adc_12b);

/* Maps ToF range (mm) & fault state to 5x 24-bit GRB pixels for WS2812B-2020 bar */
void of_render_distance_led_bar(uint16_t dist_mm, bool valid, uint8_t fault_mask, uint32_t out_grb[5]);

#ifdef __cplusplus
}
#endif

#endif /* OPENFERRET_INTERLOCK_H */
