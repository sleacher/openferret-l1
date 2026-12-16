#ifndef OPENFERRET_PINMAP_H
#define OPENFERRET_PINMAP_H

/* OpenFerret-L1 RP2040 Pin Assignment (Synchronized 1:1 with U2 in openferret_l1_main.kicad_sch) */

/* I2C0 -> TXS0104EPWR -> VL53L8CX Optical Sub-Board (400 kHz / 1 MHz Fast Mode+) */
#define PIN_TOF_SDA          0   /* QFN-56 pin 2  -> TOF_SDA_3V3 */
#define PIN_TOF_SCL          1   /* QFN-56 pin 3  -> TOF_SCL_3V3 */

/* SPI0 -> ICM-42688-P 6-Axis IMU (24 MHz max) */
#define PIN_IMU_SCK          2   /* QFN-56 pin 4  -> IMU_SCK */
#define PIN_IMU_MOSI         3   /* QFN-56 pin 5  -> IMU_MOSI */
#define PIN_IMU_MISO         4   /* QFN-56 pin 6  -> IMU_MISO */
#define PIN_IMU_CS_N         5   /* QFN-56 pin 7  -> IMU_CS_N */
#define PIN_IMU_INT1         6   /* QFN-56 pin 8  -> IMU_INT1 */
#define PIN_IMU_FSYNC        7   /* QFN-56 pin 9  -> IMU_FSYNC (32 kHz / camera sync) */

/* Optical Sub-Board Control */
#define PIN_TOF_LPN          8   /* QFN-56 pin 11 -> TOF_LPN_3V3 (active HIGH enable) */
#define PIN_TOF_INT          9   /* QFN-56 pin 12 -> TOF_INT_3V3 (data ready) */
#define PIN_TXS_OE          10   /* QFN-56 pin 13 -> TXS_OE (level-shifter enable) */
#define PIN_IR_LED_PWM      11   /* QFN-56 pin 14 -> IR_LED_PWM (850nm marker LED gate) */

/* IEC 60825-1 Class 1 Eye-Safety Interlock & Constant-Current Laser Control */
#define PIN_LASER_SAFETY_OK 12   /* QFN-56 pin 15 -> LASER_SAFETY_OK -> U9 SN74LVC1G08 input B */
#define PIN_LASER_PWM       13   /* QFN-56 pin 16 -> LASER_PWM       -> U9 SN74LVC1G08 input A */

/* Rear Ergonomic Status & User Input */
#define PIN_LED_BAR_DIN     14   /* QFN-56 pin 17 -> 330R -> 5x WS2812B-2020 DIN */
#define PIN_BTN_SCAN_N      15   /* QFN-56 pin 18 -> BTN_SCAN_N (active LOW with 10k pullup) */

/* USB2514B-AEZC Hub Management */
#define PIN_HUB_RESET_N     16   /* QFN-56 pin 27 -> HUB_RESET_N (active LOW) */
#define PIN_PWR_FAULT_N     17   /* QFN-56 pin 28 -> PWR_FAULT_N (Port 3 OC# fault) */

/* Analog Telemetry (12-bit SAR ADC, 3.30 V reference) */
#define PIN_ADC_NTC_LASER   26   /* ADC0, QFN-56 pin 38 -> NTC_LASER_ADC (10k/10k divider) */
#define PIN_ADC_LASER_ISNS  27   /* ADC1, QFN-56 pin 39 -> LASER_ISENSE_ADC (1.0 ohm shunt) */
#define PIN_ADC_NTC_PCB     28   /* ADC2, QFN-56 pin 40 -> NTC_PCB_ADC (RT2 10k/10k divider) */
#define PIN_ADC_VBUS_SENSE  29   /* ADC3, QFN-56 pin 41 -> VBUS_SENSE_ADC (100k/100k divider) */

#define ADC_CH_NTC_LASER     0
#define ADC_CH_LASER_ISNS    1
#define ADC_CH_NTC_PCB       2
#define ADC_CH_VBUS_SENSE    3

#define OF_NUM_STATUS_LEDS   5

#endif /* OPENFERRET_PINMAP_H */
