#include "interlock.h"
#include "protocol.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define OF_PCB_TEMP_CUTOFF_ADC_MIN  32u
#define OF_PCB_TEMP_CUTOFF_ADC_MAX  4064u

uint16_t of_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    if (!data && len > 0u) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

size_t of_pack_frame(uint8_t *dst, size_t dst_cap, uint8_t msg_type, uint16_t seq,
                     const void *payload, uint16_t payload_len)
{
    if (!dst || payload_len > OF_MAX_PAYLOAD_BYTES) {
        return 0u;
    }
    if (payload_len > 0u && !payload) {
        return 0u;
    }
    const size_t total = (size_t)OF_HEADER_BYTES + (size_t)payload_len + (size_t)OF_CRC_BYTES;
    if (dst_cap < total) {
        return 0u;
    }

    dst[0] = (uint8_t)(OF_FRAME_MAGIC & 0xFFu);
    dst[1] = (uint8_t)((OF_FRAME_MAGIC >> 8) & 0xFFu);
    dst[2] = (uint8_t)OF_PROTO_VERSION;
    dst[3] = msg_type;
    dst[4] = (uint8_t)(seq & 0xFFu);
    dst[5] = (uint8_t)((seq >> 8) & 0xFFu);
    dst[6] = (uint8_t)(payload_len & 0xFFu);
    dst[7] = (uint8_t)((payload_len >> 8) & 0xFFu);

    const uint8_t *pbytes = (const uint8_t *)payload;
    for (uint16_t i = 0u; i < payload_len; ++i) {
        dst[(size_t)OF_HEADER_BYTES + (size_t)i] = pbytes[i];
    }

    const uint16_t crc = of_crc16_ccitt(dst, (size_t)OF_HEADER_BYTES + (size_t)payload_len);
    dst[(size_t)OF_HEADER_BYTES + (size_t)payload_len]      = (uint8_t)(crc & 0xFFu);
    dst[(size_t)OF_HEADER_BYTES + (size_t)payload_len + 1u] = (uint8_t)((crc >> 8) & 0xFFu);
    return total;
}

int of_unpack_frame(const uint8_t *src, size_t src_len, of_frame_hdr_t *out_hdr,
                    const uint8_t **out_payload)
{
    if (!src || !out_hdr || src_len < (size_t)OF_HEADER_BYTES + (size_t)OF_CRC_BYTES) {
        return -3;
    }

    const uint16_t magic = (uint16_t)src[0] | (uint16_t)((uint16_t)src[1] << 8);
    if (magic != OF_FRAME_MAGIC) {
        return -1;
    }

    const uint8_t version = src[2];
    if (version != OF_PROTO_VERSION) {
        return -2;
    }

    const uint16_t plen = (uint16_t)src[6] | (uint16_t)((uint16_t)src[7] << 8);
    if (plen > OF_MAX_PAYLOAD_BYTES ||
        src_len != (size_t)OF_HEADER_BYTES + (size_t)plen + (size_t)OF_CRC_BYTES) {
        return -3;
    }

    const size_t crc_off = (size_t)OF_HEADER_BYTES + (size_t)plen;
    const uint16_t rx_crc = (uint16_t)src[crc_off] | (uint16_t)((uint16_t)src[crc_off + 1u] << 8);
    const uint16_t calc_crc = of_crc16_ccitt(src, crc_off);
    if (rx_crc != calc_crc) {
        return -4;
    }

    out_hdr->magic       = magic;
    out_hdr->version     = version;
    out_hdr->msg_type    = src[3];
    out_hdr->seq         = (uint16_t)src[4] | (uint16_t)((uint16_t)src[5] << 8);
    out_hdr->payload_len = plen;

    if (out_payload) {
        *out_payload = (plen > 0u) ? (src + OF_HEADER_BYTES) : NULL;
    }
    return 0;
}

int16_t of_adc_to_ntc_cdeg(uint16_t adc_12b)
{
    if (adc_12b < OF_PCB_TEMP_CUTOFF_ADC_MIN || adc_12b > OF_PCB_TEMP_CUTOFF_ADC_MAX) {
        return (int16_t)INT16_MIN;
    }

    /* 10k upper pullup to +3V3_SENS, 10k B3950 NTC to GND: R_ntc / R25 = adc / (4095 - adc) */
    const double r_ratio = (double)adc_12b / (4095.0 - (double)adc_12b);
    const double inv_t = (1.0 / 298.15) + (1.0 / 3950.0) * log(r_ratio);
    const double temp_c = (1.0 / inv_t) - 273.15;
    double cdeg = temp_c * 100.0;
    if (cdeg < -4000.0) {
        cdeg = -4000.0;
    } else if (cdeg > 15000.0) {
        cdeg = 15000.0;
    }
    return (int16_t)lround(cdeg);
}

uint16_t of_adc_to_laser_current_ma(uint16_t adc_12b)
{
    uint32_t clamped = (adc_12b > 4095u) ? 4095u : (uint32_t)adc_12b;
    /* R38 = 1.0 ohm low-side shunt -> V_isense (mV) == I_laser (mA) */
    return (uint16_t)((clamped * 3300u + 2047u) / 4095u);
}

uint16_t of_adc_to_vbus_mv(uint16_t adc_12b)
{
    uint32_t clamped = (adc_12b > 4095u) ? 4095u : (uint32_t)adc_12b;
    /* R3 = 100k, R4 = 100k 1:2 divider -> full scale 6600 mV */
    return (uint16_t)((clamped * 6600u + 2047u) / 4095u);
}

void of_interlock_init(of_interlock_ctx_t *ctx, uint32_t init_ms)
{
    if (!ctx) {
        return;
    }
    ctx->state             = OF_STATE_SAFE_IDLE;
    ctx->active_faults     = OF_FAULT_NONE;
    ctx->latched_faults    = OF_FAULT_NONE;
    ctx->last_heartbeat_ms = init_ms;
    ctx->proximity_tripped = false;
    ctx->temp_tripped      = false;
}

of_safety_outputs_t of_interlock_step(of_interlock_ctx_t *ctx, const of_safety_inputs_t *in)
{
    of_safety_outputs_t out = {
        .safety_ok_gpio  = false,
        .applied_pwm_pct = 0u,
        .state           = OF_STATE_FAULT_LATCHED,
        .active_faults   = OF_FAULT_WATCHDOG,
        .latched_faults  = 0u
    };
    if (!ctx || !in) {
        return out;
    }

    if (in->heartbeat_rx) {
        ctx->last_heartbeat_ms = in->now_ms;
    }

    const uint32_t elapsed_ms = in->now_ms - ctx->last_heartbeat_ms;
    uint8_t active = OF_FAULT_NONE;

    /* 1. IEC 60825-1 Class 1 Proximity Interlock (hysteresis 120 mm trip / 140 mm clear; invalid fails safe) */
    if (!in->tof_valid || in->min_tof_mm < OF_TOF_TRIP_MM) {
        ctx->proximity_tripped = true;
    } else if (in->min_tof_mm >= OF_TOF_HYST_CLEAR_MM) {
        ctx->proximity_tripped = false;
    }
    if (ctx->proximity_tripped) {
        active |= OF_FAULT_PROXIMITY;
    }

    /* 2. Thermistor open/short check (latched hardware fault) + Thermal limit (55 C trip / 48 C clear) */
    if (in->laser_temp_cdeg == (int16_t)INT16_MIN) {
        active |= OF_FAULT_THERM_OPEN;
        ctx->latched_faults |= OF_FAULT_THERM_OPEN;
    } else {
        if (in->laser_temp_cdeg >= OF_TEMP_TRIP_CDEG) {
            ctx->temp_tripped = true;
        } else if (in->laser_temp_cdeg <= OF_TEMP_HYST_CLEAR_CDEG) {
            ctx->temp_tripped = false;
        }
        if (ctx->temp_tripped) {
            active |= OF_FAULT_TEMP_HIGH;
        }
    }

    /* 3. Overcurrent trip (> 265 mA software cutoff backing 254 mA analog CC clamp, latched) */
    if (in->laser_current_ma > OF_CURRENT_TRIP_MA) {
        active |= OF_FAULT_OVERCURRENT;
        ctx->latched_faults |= OF_FAULT_OVERCURRENT;
    }

    /* 4. USB2514B/AP2161 power switch active-LOW fault (latched) */
    if (!in->pwr_fault_n) {
        active |= OF_FAULT_USB_PWR;
        ctx->latched_faults |= OF_FAULT_USB_PWR;
    }

    /* 5. Host heartbeat watchdog (> 500 ms wraparound-safe) */
    if (elapsed_ms > OF_HEARTBEAT_TIMEOUT_MS) {
        active |= OF_FAULT_WATCHDOG;
    }

    ctx->active_faults = active;

    if (ctx->latched_faults != OF_FAULT_NONE) {
        ctx->state          = OF_STATE_FAULT_LATCHED;
        out.safety_ok_gpio  = false;
        out.applied_pwm_pct = 0u;
    } else if (active != OF_FAULT_NONE) {
        ctx->state          = OF_STATE_SAFE_IDLE;
        out.safety_ok_gpio  = false;
        out.applied_pwm_pct = 0u;
    } else if (in->host_enable_req) {
        ctx->state          = OF_STATE_ARMED;
        out.safety_ok_gpio  = true;
        out.applied_pwm_pct = (in->host_pwm_pct > 100u) ? 100u : in->host_pwm_pct;
    } else {
        ctx->state          = OF_STATE_SAFE_IDLE;
        out.safety_ok_gpio  = false;
        out.applied_pwm_pct = 0u;
    }

    out.state          = ctx->state;
    out.active_faults  = ctx->active_faults;
    out.latched_faults = ctx->latched_faults;
    return out;
}

bool of_interlock_clear_latch(of_interlock_ctx_t *ctx)
{
    if (!ctx) {
        return false;
    }
    if (ctx->active_faults != OF_FAULT_NONE) {
        return false;
    }
    ctx->latched_faults = OF_FAULT_NONE;
    ctx->state          = OF_STATE_SAFE_IDLE;
    return true;
}

static uint32_t pack_grb(uint8_t r, uint8_t g, uint8_t b)
{
    return ((uint32_t)g << 16) | ((uint32_t)r << 8) | (uint32_t)b;
}

void of_render_distance_led_bar(uint16_t dist_mm, bool valid, uint8_t fault_mask, uint32_t out_grb[5])
{
    if (!out_grb) {
        return;
    }
    const uint32_t off   = pack_grb(0u, 0u, 0u);
    const uint32_t red   = pack_grb(48u, 0u, 0u);
    const uint32_t amber = pack_grb(40u, 22u, 0u);
    const uint32_t green = pack_grb(0u, 44u, 8u);
    const uint32_t cyan  = pack_grb(0u, 32u, 36u);
    const uint32_t blue  = pack_grb(0u, 12u, 48u);

    for (int i = 0; i < 5; ++i) {
        out_grb[i] = off;
    }

    if ((fault_mask & (uint8_t)~OF_FAULT_WATCHDOG) != OF_FAULT_NONE || !valid) {
        if ((fault_mask & (OF_FAULT_THERM_OPEN | OF_FAULT_OVERCURRENT | OF_FAULT_USB_PWR | OF_FAULT_TEMP_HIGH | OF_FAULT_PROXIMITY)) != OF_FAULT_NONE) {
            for (int i = 0; i < 5; ++i) {
                out_grb[i] = red;
            }
        } else {
            out_grb[2] = amber;
        }
        return;
    }

    if (dist_mm < 150u) {
        out_grb[0] = red;
        out_grb[1] = amber;
    } else if (dist_mm < 250u) {
        out_grb[1] = cyan;
        out_grb[2] = green;
    } else if (dist_mm <= 450u) {
        /* Optimal 200-450 mm stereo + dToF scanning zone: full center emerald */
        out_grb[1] = green;
        out_grb[2] = green;
        out_grb[3] = green;
    } else if (dist_mm <= 700u) {
        out_grb[2] = green;
        out_grb[3] = cyan;
    } else {
        out_grb[3] = blue;
        out_grb[4] = blue;
    }
}
