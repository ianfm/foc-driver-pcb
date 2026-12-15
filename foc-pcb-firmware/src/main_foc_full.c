#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "driver/mcpwm_prelude.h"
#include "driver/ledc.h"
#include "esp_adc/adc_continuous.h"
#include "web_ui.h"
#include "wifi_credentials.h"

#define TAG "FOC_DRIVER"
#define MAX_STA_CONN   4


// =========================================================================
// 1. PIN DEFINITIONS (ESP32-S3-WROOM-1 N16R8 PINOUT)
// =========================================================================
// SPI Interface (DRV8323S Gate Driver Configuration)
#define PIN_SPI_CS          14  // SPI Chip Select (Active LOW)
#define PIN_SPI_CLK         21  // SPI Serial Clock
#define PIN_SPI_MOSI        47  // Master Out Slave In (SDI on DRV8323)
#define PIN_SPI_MISO        48  // Master In Slave Out (SDO on DRV8323)

// I2C Interface (AS5600 Magnetic Encoder)
#define PIN_I2C_SDA         1   // I2C Data
#define PIN_I2C_SCL         2   // I2C Clock

// DRV8323 Driver Control & Status
#define PIN_DRV_EN          13  // Gate Driver Enable (Active HIGH)
#define PIN_DRV_FAULT       38  // Fault Status from DRV (Active LOW, pullup)

// 3-Phase MCPWM High-Side Gate Drive Pins (DRV8323 INHx)
#define PIN_INHA            12  // Phase A High-Side PWM
#define PIN_INHB            10  // Phase B High-Side PWM
#define PIN_INHC            46  // Phase C High-Side PWM

// DRV8323 Low-Side Phase Enable Lines (DRV8323 INLx)
// In 3x PWM Mode, holding INLx HIGH enables complementary switching with auto dead-time
#define PIN_INLA            11  // Phase A Low-Side Enable
#define PIN_INLB            9   // Phase B Low-Side Enable
#define PIN_INLC            3   // Phase C Low-Side Enable

// ADC1 Current Sensing Channels (ADC1 on ESP32-S3: GPIO 1..10)
#define PIN_SOA_GPIO        39  // NOTE: ESP32-S3 DOES NOT HAVE ADC ON GPIO 39
#define PIN_SOA_ADC_CH      ADC_CHANNEL_3

#define PIN_SOB_GPIO        40  // NOTE: ESP32-S3 DOES NOT HAVE ADC ON GPIO 40
#define PIN_SOB_ADC_CH      ADC_CHANNEL_4

#define PIN_SOC_GPIO        41  // NOTE: ESP32-S3 DOES NOT HAVE ADC ON GPIO 41
#define PIN_SOC_ADC_CH      ADC_CHANNEL_5

// =========================================================================
// 2. MOTOR & CONTROL LOOP PARAMETERS
// =========================================================================
#define POLE_PAIRS              5          // Number of magnetic pole pairs
#define SUPPLY_VOLTAGE          24.0f      // DC Bus Voltage (Volts)

// Current Sensing Constants
#define SHUNT_RESISTANCE_OHMS   0.015f     // 15 mOhm low-side current shunts
#define CSA_GAIN_V_PER_V        10.0f      // DRV8323 Current Sense Amp Gain (10 V/V)
#define CSA_BIAS_VOLTS          1.65f      // VREF/2 midpoint bias (1.65V at 3.3V VREF)

// Center-Aligned MCPWM Configuration (25 kHz switching frequency)
#define MCPWM_TIMER_RES_HZ      40000000   // 40 MHz MCPWM clock resolution
#define PWM_FREQ_HZ             25000      // 25 kHz PWM frequency
// Up-Down count mode: f_pwm = f_timer / (2 * period_ticks) => 40MHz / (2 * 25kHz) = 800 ticks
#define PWM_MAX_DUTY            (MCPWM_TIMER_RES_HZ / (2 * PWM_FREQ_HZ)) // 800 ticks

// =========================================================================
// 3. PERIPHERAL HANDLES & FOC STATE
// =========================================================================
static spi_device_handle_t      drv_spi;
static i2c_master_dev_handle_t  as5600_handle;
static mcpwm_cmpr_handle_t      comparators[3];
static adc_continuous_handle_t  adc_handle;

// FOC Targets, Measurements, and Runtime Tunable Parameters
volatile float    target_Vq                  = 0.0f;  // Torque voltage target (V) - Runtime adjustable
volatile float    target_Vd                  = 0.0f;  // Flux voltage target (V) - Runtime adjustable
volatile float    bus_voltage                = 12.0f; // DC Bus Voltage (V) - Used for PWM duty normalization
volatile float    current_limit_amps         = 4.0f;  // Max continuous phase current limit (A) - Runtime adjustable
volatile float    emergency_trip_amps        = 8.0f;  // Emergency shutdown trip threshold (A) - Runtime adjustable

volatile float    measured_Iq                = 0.0f;  // Measured torque current (Amps)
volatile float    measured_Id                = 0.0f;  // Measured flux current (Amps)
volatile float    measured_I_mag             = 0.0f;  // Total current magnitude (Amps)
volatile float    electrical_angle           = 0.0f;  // Electrical angle [0, 2*PI)
volatile float    electrical_zero_offset_rad = 0.0f;  // Calibrated rotor d-axis electrical zero offset [0, 2*PI)
volatile float    mechanical_angle_deg       = 0.0f;  // Mechanical angle [0, 360 deg) for UI dial
volatile uint16_t last_raw_angle             = 0;     // Raw 12-bit sensor counts (0..4095)
volatile uint16_t as5600_zero_offset         = 0;     // Calibrated zero angle offset (0..4095)
volatile bool     encoder_inverted           = false; // Direction inversion flag (default: standard)
volatile bool     motor_enabled              = false; // Strict motor output enable flag (default: OFF / SLEEP)

volatile float    spin_rpm                   = 0.0f;  // Target RPM for spin mode
volatile float    open_loop_angle            = 0.0f;  // Swept angle for open-loop spin mode
volatile bool     overcurrent_tripped        = false; // Latched overcurrent trip flag
volatile bool     uart_stream_enabled        = false; // Periodic UART telemetry streaming flag (default: OFF for zero overhead)

typedef enum {
    MODE_IDLE = 0,
    MODE_VOLTAGE,
    MODE_VELOCITY_OPEN,
    MODE_VELOCITY,
    MODE_POSITION,
    MODE_SPRING,
    MODE_DETENTS,
    MODE_DAMPING
} control_mode_t;
volatile control_mode_t ctrl_mode = MODE_IDLE;

static float target_position_deg = 0.0f;
static float position_integral = 0.0f;
static float position_prev_err = 0.0f;

static float spring_stiffness = 0.0f;
static float spring_zero_deg = 0.0f;

static float detent_steps = 12.0f;
static float detent_strength = 1.0f;

static float damping_strength = 0.0f;

static const char* get_mode_str(control_mode_t m) {
    switch (m) {
        case MODE_IDLE: return "IDLE";
        case MODE_VOLTAGE: return "VOLTAGE";
        case MODE_VELOCITY_OPEN: return "VELOCITY_OPEN";
        case MODE_VELOCITY: return "VELOCITY_CLOSED";
        case MODE_POSITION: return "POSITION";
        case MODE_SPRING: return "SPRING";
        case MODE_DETENTS: return "DETENTS";
        case MODE_DAMPING: return "DAMPING";
        default: return "UNKNOWN";
    }
}

static void load_calibration_nvs(void) {
    nvs_handle_t nvs;
    if (nvs_open("calib", NVS_READONLY, &nvs) == ESP_OK) {
        uint16_t offset = 0;
        if (nvs_get_u16(nvs, "zero_off", &offset) == ESP_OK) {
            as5600_zero_offset = offset;
            ESP_LOGI(TAG, "Loaded encoder zero offset: %u counts (%.1f deg)", offset, ((float)offset / 4096.0f) * 360.0f);
        }
        uint8_t inv = 0;
        if (nvs_get_u8(nvs, "inverted", &inv) == ESP_OK) {
            encoder_inverted = (inv != 0);
            ESP_LOGI(TAG, "Loaded encoder inverted state: %s", encoder_inverted ? "YES" : "NO");
        }
        uint32_t raw_elec = 0;
        if (nvs_get_u32(nvs, "elec_zero", &raw_elec) == ESP_OK) {
            memcpy((void*)&electrical_zero_offset_rad, &raw_elec, sizeof(float));
            ESP_LOGI(TAG, "Loaded electrical zero offset: %.3f rad (%.1f deg)",
                     electrical_zero_offset_rad, electrical_zero_offset_rad * (180.0f / (float)M_PI));
        }
        nvs_close(nvs);
    }
}

static void save_calibration_nvs(void) {
    nvs_handle_t nvs;
    if (nvs_open("calib", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_u16(nvs, "zero_off", as5600_zero_offset);
        nvs_set_u8(nvs, "inverted", encoder_inverted ? 1 : 0);
        uint32_t raw_elec = 0;
        float e_zero = electrical_zero_offset_rad;
        memcpy(&raw_elec, &e_zero, sizeof(float));
        nvs_set_u32(nvs, "elec_zero", raw_elec);
        nvs_commit(nvs);
        nvs_close(nvs);
        ESP_LOGI(TAG, "Persisted calibration to NVS: offset=%u counts, inv=%d, elec_zero=%.3f rad",
                 as5600_zero_offset, encoder_inverted, electrical_zero_offset_rad);
    }
}
#define LOG_BUFFER_SIZE 16384
static char log_ring_buffer[LOG_BUFFER_SIZE];
static size_t log_buf_head = 0;
static size_t log_buf_len = 0;
static portMUX_TYPE log_mux = portMUX_INITIALIZER_UNLOCKED;

static int custom_vprintf(const char *fmt, va_list args) {
    char temp[256];
    va_list args_copy;
    va_copy(args_copy, args);
    int len = vsnprintf(temp, sizeof(temp), fmt, args_copy);
    va_end(args_copy);

    if (len > 0) {
        taskENTER_CRITICAL(&log_mux);
        for (int i = 0; i < len; i++) {
            log_ring_buffer[log_buf_head] = temp[i];
            log_buf_head = (log_buf_head + 1) % LOG_BUFFER_SIZE;
            if (log_buf_len < LOG_BUFFER_SIZE) {
                log_buf_len++;
            }
        }
        taskEXIT_CRITICAL(&log_mux);
    }
    return vprintf(fmt, args);
}
// =========================================================================
// 4. DRV8323S BIT-BANGED SPI DRIVER & FAULT DIAGNOSTICS
// =========================================================================
void drv_spi_init(void) {
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << PIN_SPI_CS) | (1ULL << PIN_SPI_CLK) | (1ULL << PIN_SPI_MOSI),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));

    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << PIN_SPI_MISO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in_cfg));

    gpio_set_level(PIN_SPI_CS, 1);   // CS idle HIGH
    gpio_set_level(PIN_SPI_CLK, 0);  // SCLK idle LOW (Mode 1)
    gpio_set_level(PIN_SPI_MOSI, 0);
    ESP_LOGI(TAG, "DRV8323 Bit-Banged SPI driver initialized (CS=IO%d, SCLK=IO%d, MOSI=IO%d, MISO=IO%d).",
             PIN_SPI_CS, PIN_SPI_CLK, PIN_SPI_MOSI, PIN_SPI_MISO);
}

static uint16_t drv_spi_transfer_word(uint16_t tx) {
    gpio_set_level(PIN_SPI_CLK, 0);
    gpio_set_level(PIN_SPI_CS, 0); // Assert active-low CS
    esp_rom_delay_us(2);

    uint16_t rx = 0;
    for (int i = 15; i >= 0; i--) {
        // Mode 1: SDO shifts on SCLK rising edge, SDI latches on SCLK falling edge
        gpio_set_level(PIN_SPI_MOSI, (tx & (1 << i)) ? 1 : 0);
        esp_rom_delay_us(1);
        gpio_set_level(PIN_SPI_CLK, 1);
        esp_rom_delay_us(1);
        if (gpio_get_level(PIN_SPI_MISO)) {
            rx |= (1 << i);
        }
        gpio_set_level(PIN_SPI_CLK, 0);
        esp_rom_delay_us(1);
    }
    esp_rom_delay_us(2);
    gpio_set_level(PIN_SPI_CS, 1); // Deassert CS
    esp_rom_delay_us(3);
    return rx;
}

uint16_t drv_read_reg(uint8_t addr) {
    // Read command: MSB = 1, bits [14:11] = addr
    uint16_t tx = (1 << 15) | ((addr & 0x0F) << 11);
    return drv_spi_transfer_word(tx);
}

void drv_write_reg(uint8_t addr, uint16_t val) {
    // Write command: MSB = 0, bits [14:11] = addr, bits [10:0] = data
    uint16_t tx = ((addr & 0x0F) << 11) | (val & 0x7FF);
    drv_spi_transfer_word(tx);
}

static bool drv_is_coasting = true;

void drv_set_coast(bool coast) {
    if (drv_is_coasting == coast) return;
    drv_is_coasting = coast;
    uint16_t ctrl_val = (0x01 << 8) | (0x01 << 5); // OTW_REP=1, PWM_MODE=01b (3x PWM)
    if (coast) {
        ctrl_val |= (1 << 2); // Set COAST bit (all 6 MOSFET gates Hi-Z / OFF)
    }
    drv_write_reg(0x02, ctrl_val);
}

void drv_read_fault_diagnostics(char *out, size_t out_max) {
    uint16_t f1 = drv_read_reg(0x00);
    uint16_t f2 = drv_read_reg(0x01);
    ESP_LOGI(TAG, "DRV8323 Fault Registers: Reg 0x00=0x%04X, Reg 0x01=0x%04X", f1, f2);

    if (out && out_max > 0) {
        snprintf(out, out_max,
                 "Fault Reg 0x00: 0x%04X (FAULT=%d, VDS_OCP=%d, GVDD_UV=%d, UVLO=%d, OTSD=%d, VDS_HA=%d, VDS_LA=%d, VDS_HB=%d, VDS_LB=%d, VDS_HC=%d, VDS_LC=%d)\r\n"
                 "Fault Reg 0x01: 0x%04X (SA_OC=%d, SB_OC=%d, SC_OC=%d, OTW=%d, CPUV=%d, VGS_HA=%d, VGS_LA=%d, VGS_HB=%d, VGS_LB=%d, VGS_HC=%d, VGS_LC=%d)\r\n",
                 f1, (f1>>10)&1, (f1>>9)&1, (f1>>8)&1, (f1>>7)&1, (f1>>6)&1, (f1>>5)&1, (f1>>4)&1, (f1>>3)&1, (f1>>2)&1, (f1>>1)&1, f1&1,
                 f2, (f2>>10)&1, (f2>>9)&1, (f2>>8)&1, (f2>>7)&1, (f2>>6)&1, (f2>>5)&1, (f2>>4)&1, (f2>>3)&1, (f2>>2)&1, (f2>>1)&1, f2&1);
    }
}

bool drv_safety_configure(void) {
    ESP_LOGI(TAG, "Configuring DRV8323 hardware safety registers via Bit-Banged SPI...");

    // Reg 0x03: Unlock registers + HS Slew Rate (260mA Source / 520mA Sink)
    uint16_t hs_val = (0x03 << 8) | (0x07 << 4) | (0x07);
    drv_write_reg(0x03, hs_val);

    // Reg 0x04: LS Gate Drive (Latched Fault, 4000ns TDRIVE, 260mA Source / 520mA Sink)
    uint16_t ls_val = (0x00 << 10) | (0x03 << 8) | (0x07 << 4) | (0x07);
    drv_write_reg(0x04, ls_val);

    // Reg 0x05: OCP Control (200ns Dead-Time, Latched Fault Mode, 4us Deglitch, 0.75V VDS threshold)
    uint16_t ocp_val = (0x00 << 10) | (0x02 << 7) | (0x00 << 5) | (0x02 << 3) | (0x09);
    drv_write_reg(0x05, ocp_val);

    // Reg 0x06: CSA Control (0x0263: Bidirectional VREF/2, 10 V/V Gain, DIS_SEN=1, SEN_LVL=1.0V)
    uint16_t csa_val = (1 << 9) | (0x01 << 6) | (1 << 5) | (0x03 << 0);
    drv_write_reg(0x06, csa_val);

    // Reg 0x02: Driver Control (3x PWM Mode, COAST=1 to start with all gates Hi-Z)
    drv_is_coasting = false; // force write
    drv_set_coast(true);

    // Read back and log all configuration registers
    ESP_LOGI(TAG, "--- DRV8323 Register Audit ---");
    for (uint8_t reg = 0x00; reg <= 0x06; reg++) {
        uint16_t r = drv_read_reg(reg);
        ESP_LOGI(TAG, "  Reg 0x%02X: Readback = 0x%04X (Data=0x%03X)", reg, r, r & 0x7FF);
    }

    ESP_LOGI(TAG, "DRV8323 hardware safety configurations active (Dead Time: 200ns, OCP: Latched / 0.75V VDS, 3x PWM Mode, CSA: 0x%04X).", csa_val);
    return true;
}

static void calibrate_csa_offsets(void); // forward declaration

void drv_hardware_enable(void) {
    ESP_LOGI(TAG, "Unconditionally asserting DRV8323 ENABLE line (GPIO 8 = 1, DVDD LED ON)...");
    gpio_set_level(PIN_DRV_EN, 1); // Assert DRV8323 ENABLE line (DVDD LED ON)
    vTaskDelay(pdMS_TO_TICKS(20)); // Allow DVDD regulator & charge pump to stabilize
    drv_safety_configure();        // Configure 3x PWM mode and safety registers via SPI
    gpio_set_level(PIN_INLA, 1);   // Enable Phase A half-bridge in 3x mode
    gpio_set_level(PIN_INLB, 1);   // Enable Phase B half-bridge in 3x mode
    gpio_set_level(PIN_INLC, 1);   // Enable Phase C half-bridge in 3x mode
    drv_set_coast(false);          // Clear COAST bit so gate outputs are ACTIVE
    
    // Pulse CLR_FLT to ensure all status latches start clean (with PWM_100_DUTY=1)
    drv_write_reg(0x02, (0x01 << 8) | (0x01 << 7) | (0x01 << 5) | (1 << 0));
    esp_rom_delay_us(20);
    drv_write_reg(0x02, (0x01 << 8) | (0x01 << 7) | (0x01 << 5));

    motor_enabled = true;
    ESP_LOGI(TAG, ">>> DRV8323 HARDWARE ENABLED (3x PWM Mode, INLx=1, COAST Cleared, Faults Reset) <<<");
}

void drv_hardware_disable(void) {
    motor_enabled = false;
    if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
    target_Vq = 0.0f;
    target_Vd = 0.0f;
    drv_set_coast(true);           // Set COAST bit (all 6 MOSFET gates Hi-Z)
    mcpwm_comparator_set_compare_value(comparators[0], 0);
    mcpwm_comparator_set_compare_value(comparators[1], 0);
    mcpwm_comparator_set_compare_value(comparators[2], 0);
    gpio_set_level(PIN_INLA, 0);   // Disable Phase A half-bridge
    gpio_set_level(PIN_INLB, 0);   // Disable Phase B half-bridge
    gpio_set_level(PIN_INLC, 0);   // Disable Phase C half-bridge
    gpio_set_level(PIN_DRV_EN, 0); // Put DRV8323 into low-power hardware SLEEP mode
    ESP_LOGI(TAG, ">>> DRV8323 HARDWARE DISABLED (SLEEP MODE, INLx=0) <<<");
}

// =========================================================================
// 5. AS5600 I2C DRIVER
// =========================================================================
void as5600_i2c_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port                   = I2C_NUM_0,
        .sda_io_num                 = PIN_I2C_SDA,
        .scl_io_num                 = PIN_I2C_SCL,
        .clk_source                 = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt          = 7,
        .flags.enable_internal_pullup = true
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = 0x36,       // AS5600 default I2C 7-bit slave address
        .scl_speed_hz    = 50000       // 50 kHz robust Standard Mode for high-impedance lines
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &as5600_handle));
    ESP_LOGI(TAG, "AS5600 I2C master initialized at 50 kHz.");
}

static volatile uint32_t i2c_read_err_count = 0;
static volatile uint32_t i2c_read_success_count = 0;

int16_t read_as5600(void) {
    uint8_t reg = 0x0C; // Raw angle register
    uint8_t data[2] = {0};
    // 2ms timeout. If it fails, return -1 instantly to avoid blocking the 1kHz encoder loop.
    esp_err_t err = i2c_master_transmit_receive(as5600_handle, &reg, 1, data, 2, 2);
    if (err == ESP_OK) {
        i2c_read_success_count++;
        return (int16_t)(((data[0] & 0x0F) << 8) | data[1]);
    }
    i2c_read_err_count++;
    return -1;
}

// =========================================================================
// 6. MCPWM 3-PHASE GENERATOR (3x PWM MODE)
// =========================================================================
void pwm_init(void) {
    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t t_cfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MCPWM_TIMER_RES_HZ,
        .period_ticks  = MCPWM_TIMER_RES_HZ / PWM_FREQ_HZ,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP_DOWN // Center-aligned mode
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&t_cfg, &timer));

    const int pwm_pins[3] = { PIN_INHA, PIN_INHB, PIN_INHC };

    for (int i = 0; i < 3; i++) {
        mcpwm_oper_handle_t oper;
        mcpwm_operator_config_t o_cfg = { .group_id = 0 };
        ESP_ERROR_CHECK(mcpwm_new_operator(&o_cfg, &oper));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

        mcpwm_comparator_config_t c_cfg = { .flags.update_cmp_on_tez = true };
        ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &c_cfg, &comparators[i]));
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparators[i], 0));

        mcpwm_gen_handle_t gen;
        mcpwm_generator_config_t g_cfg = { .gen_gpio_num = pwm_pins[i] };
        ESP_ERROR_CHECK(mcpwm_new_generator(oper, &g_cfg, &gen));

        // Standard peak-centered active-HIGH center-aligned PWM:
        // Compare Register Value C = (1.0f - duty) * PWM_MAX_DUTY
        // On Compare Match UP: Output goes HIGH
        // On Compare Match DOWN: Output goes LOW
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
            gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparators[i], MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
            gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparators[i], MCPWM_GEN_ACTION_LOW)));
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
    ESP_LOGI(TAG, "MCPWM initialized: 25 kHz 3-Phase center-aligned (Active HIGH, Max Duty: %d ticks).",
             (int)PWM_MAX_DUTY);
}

// =========================================================================
// 7. ADC CONTINUOUS CURRENT SENSE
// =========================================================================
void adc_init(void) {
    adc_continuous_handle_cfg_t h_cfg = {
        .max_store_buf_size = 1024,
        .conv_frame_size    = 256
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&h_cfg, &adc_handle));

    adc_continuous_config_t c_cfg = {
        .pattern_num    = 3,
        .sample_freq_hz = 20000,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2
    };

    adc_digi_pattern_config_t p_cfg[3] = {
        { .atten = ADC_ATTEN_DB_12, .channel = PIN_SOA_ADC_CH, .unit = ADC_UNIT_1, .bit_width = ADC_BITWIDTH_12 },
        { .atten = ADC_ATTEN_DB_12, .channel = PIN_SOB_ADC_CH, .unit = ADC_UNIT_1, .bit_width = ADC_BITWIDTH_12 },
        { .atten = ADC_ATTEN_DB_12, .channel = PIN_SOC_ADC_CH, .unit = ADC_UNIT_1, .bit_width = ADC_BITWIDTH_12 }
    };
    c_cfg.adc_pattern = p_cfg;

    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &c_cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
    ESP_LOGI(TAG, "ADC Continuous current sensing initialized on ADC1.");
}

// =========================================================================
// 8. FOC MATHEMATICAL TRANSFORMS & DUTY UPDATE
// =========================================================================
// 2nd-Order PLL Angle & Velocity Tracking Observer
static volatile float pll_mech_angle = 0.0f;
static volatile float pll_velocity_rad_s = 0.0f;
static volatile float raw_sensor_mech_rad = 0.0f;
static volatile bool  has_new_sensor_sample = false;

static inline void update_electrical_angle(uint16_t raw_as5600) {
    last_raw_angle = raw_as5600;
    int32_t raw = encoder_inverted ? (((4096 - (int32_t)raw_as5600) % 4096 + 4096) % 4096) : (int32_t)raw_as5600;
    int32_t aligned_raw = raw - (int32_t)as5600_zero_offset;
    while (aligned_raw < 0) {
        aligned_raw += 4096;
    }
    aligned_raw %= 4096;

    raw_sensor_mech_rad = ((float)aligned_raw / 4096.0f) * (2.0f * (float)M_PI);
    has_new_sensor_sample = true;
}

static float csa_offset_a = 0.0f;
static float csa_offset_b = 0.0f;
static float csa_offset_c = 0.0f;
static bool csa_calibrated = false;

static void calibrate_csa_offsets(void) {
    float sum_a = 0.0f, sum_b = 0.0f, sum_c = 0.0f;
    int count_a = 0, count_b = 0, count_c = 0;
    uint8_t buf[256];
    uint32_t ret_num = 0;

    for (int iter = 0; iter < 50; iter++) {
        esp_err_t ret = adc_continuous_read(adc_handle, buf, sizeof(buf), &ret_num, 10);
        if (ret == ESP_OK && ret_num > 0) {
            for (int i = 0; i < ret_num; i += SOC_ADC_DIGI_RESULT_BYTES) {
                adc_digi_output_data_t *p = (adc_digi_output_data_t*)&buf[i];
                float v = ((float)p->type2.data / 4095.0f) * 3.3f;
                if (p->type2.channel == PIN_SOA_ADC_CH) { sum_a += v; count_a++; }
                else if (p->type2.channel == PIN_SOB_ADC_CH) { sum_b += v; count_b++; }
                else if (p->type2.channel == PIN_SOC_ADC_CH) { sum_c += v; count_c++; }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    csa_offset_a = (count_a > 0) ? (sum_a / count_a) : 1.65f;
    csa_offset_b = (count_b > 0) ? (sum_b / count_b) : 1.65f;
    csa_offset_c = (count_c > 0) ? (sum_c / count_c) : 1.65f;
    csa_calibrated = true;
    printf("[CSA] Calibrated Zero-Offsets: A=%.3fV, B=%.3fV, C=%.3fV\r\n",
           csa_offset_a, csa_offset_b, csa_offset_c);
    fflush(stdout);
}

static float current_spin_rpm = 0.0f;
static float current_v_mag = 0.0f;
static float target_velocity_rpm = 0.0f;
static float velocity_integral = 0.0f;



volatile bool direct_dc_mode = false;

static inline void foc_loop_tick(void) {
    if (direct_dc_mode) return;

    // 0. Update 2nd-Order PLL Tracking Observer (5 kHz continuous integration)
    static uint32_t missed_samples = 0;
    if (has_new_sensor_sample) {
        has_new_sensor_sample = false;
        missed_samples = 0;
        float angle_err = raw_sensor_mech_rad - pll_mech_angle;
        while (angle_err > (float)M_PI) angle_err -= (2.0f * (float)M_PI);
        while (angle_err < -(float)M_PI) angle_err += (2.0f * (float)M_PI);

        // 2nd-Order PLL tracking loop
        const float Kp = 60.0f;
        const float Ki = 600.0f;
        pll_velocity_rad_s += Ki * angle_err * 0.0002f;
        pll_mech_angle += Kp * angle_err * 0.0002f;
    } else {
        missed_samples++;
        // If we miss >10 FOC ticks (2ms) of I2C reads, the FOC angle is diverging from reality.
        // Decay the PLL velocity to zero so the magnetic field stops flying away.
        if (missed_samples > 10) {
            pll_velocity_rad_s *= 0.9f; 
        }
    }

    // Continuous 5 kHz velocity integration
    pll_mech_angle += pll_velocity_rad_s * 0.0002f;
    while (pll_mech_angle >= 2.0f * (float)M_PI) pll_mech_angle -= 2.0f * (float)M_PI;
    while (pll_mech_angle < 0.0f) pll_mech_angle += 2.0f * (float)M_PI;

    // Continuous mechanical and electrical angle
    mechanical_angle_deg = (pll_mech_angle / (2.0f * (float)M_PI)) * 360.0f;
    electrical_angle = fmodf(pll_mech_angle * (float)POLE_PAIRS, 2.0f * (float)M_PI);
    if (electrical_angle < 0.0f) electrical_angle += 2.0f * (float)M_PI;

    // Check if system is in emergency tripped state
    if (overcurrent_tripped) {
        mcpwm_comparator_set_compare_value(comparators[0], 0);
        mcpwm_comparator_set_compare_value(comparators[1], 0);
        mcpwm_comparator_set_compare_value(comparators[2], 0);
        return;
    }

    // 1. Read Phase Currents from ADC DMA
    uint8_t result_buf[256];
    uint32_t ret_num = 0;
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    int samples_a = 0, samples_b = 0, samples_c = 0;

    esp_err_t ret = adc_continuous_read(adc_handle, result_buf, sizeof(result_buf), &ret_num, 0);
    if (ret == ESP_OK && ret_num > 0 && csa_calibrated) {
        for (int i = 0; i < ret_num; i += SOC_ADC_DIGI_RESULT_BYTES) {
            adc_digi_output_data_t *p = (adc_digi_output_data_t*)&result_buf[i];
            uint32_t chan = p->type2.channel;
            uint32_t val  = p->type2.data;
            float v_sens = ((float)val / 4095.0f) * 3.3f;

            if (chan == PIN_SOA_ADC_CH) {
                ia += (v_sens - csa_offset_a) / (SHUNT_RESISTANCE_OHMS * CSA_GAIN_V_PER_V);
                samples_a++;
            } else if (chan == PIN_SOB_ADC_CH) {
                ib += (v_sens - csa_offset_b) / (SHUNT_RESISTANCE_OHMS * CSA_GAIN_V_PER_V);
                samples_b++;
            } else if (chan == PIN_SOC_ADC_CH) {
                ic += (v_sens - csa_offset_c) / (SHUNT_RESISTANCE_OHMS * CSA_GAIN_V_PER_V);
                samples_c++;
            }
        }
        if (samples_a > 0) ia /= (float)samples_a;
        if (samples_b > 0) ib /= (float)samples_b;
        if (samples_c > 0) ic /= (float)samples_c;
    }

    float i_alpha = ia;
    float i_beta  = 0.577350269f * (ia + 2.0f * ib);
    measured_I_mag = sqrtf(i_alpha * i_alpha + i_beta * i_beta);

    // Commutation / Voltage Vector Generation
    float v_alpha = 0.0f;
    float v_beta  = 0.0f;

    if (!motor_enabled || overcurrent_tripped || ctrl_mode == MODE_IDLE) {
        current_spin_rpm = 0.0f;
        current_v_mag = 0.0f;
        measured_Id = 0.0f;
        measured_Iq = 0.0f;
        measured_I_mag = 0.0f;
        mcpwm_comparator_set_compare_value(comparators[0], PWM_MAX_DUTY / 2);
        mcpwm_comparator_set_compare_value(comparators[1], PWM_MAX_DUTY / 2);
        mcpwm_comparator_set_compare_value(comparators[2], PWM_MAX_DUTY / 2);
        return;
    }

    if (ctrl_mode == MODE_VELOCITY_OPEN) {
        // 1. Smooth velocity ramp (0.005 RPM per 200us tick = 25 RPM/sec ramp)
        if (current_spin_rpm < spin_rpm) {
            current_spin_rpm += 0.005f;
            if (current_spin_rpm > spin_rpm) current_spin_rpm = spin_rpm;
        } else if (current_spin_rpm > spin_rpm) {
            current_spin_rpm -= 0.005f;
            if (current_spin_rpm < spin_rpm) current_spin_rpm = spin_rpm;
        }

        // 2. Smooth voltage ramp (0.001 V per 200us tick = 5.0 V/sec ramp to prevent current spikes)
        float target_v = fabsf(target_Vq) > 0.01f ? target_Vq : target_Vd;
        if (current_v_mag < target_v) {
            current_v_mag += 0.001f;
            if (current_v_mag > target_v) current_v_mag = target_v;
        } else if (current_v_mag > target_v) {
            current_v_mag -= 0.002f;
            if (current_v_mag < target_v) current_v_mag = target_v;
        }

        // 3. Direct synchronous rotating stator field (stator vector locks rotor magnets)
        open_loop_angle += (current_spin_rpm * 2.0f * (float)M_PI * (float)POLE_PAIRS / 60.0f) * 0.0002f;
        while (open_loop_angle >= 2.0f * (float)M_PI) open_loop_angle -= 2.0f * (float)M_PI;
        while (open_loop_angle < 0.0f) open_loop_angle += 2.0f * (float)M_PI;

        v_alpha = current_v_mag * cosf(open_loop_angle);
        v_beta  = current_v_mag * sinf(open_loop_angle);
    } else {
        current_spin_rpm = 0.0f;
        current_v_mag = 0.0f;
        // Closed-loop FOC using magnetic encoder minus calibrated electrical zero
        float comm_angle = electrical_angle - electrical_zero_offset_rad;
        while (comm_angle >= 2.0f * (float)M_PI) comm_angle -= 2.0f * (float)M_PI;
        while (comm_angle < 0.0f) comm_angle += 2.0f * (float)M_PI;

        float s = sinf(comm_angle);
        float c = cosf(comm_angle);

        float vq_cmd = target_Vq;
        float vd_cmd = target_Vd;
        float measured_rpm = (pll_velocity_rad_s / (2.0f * (float)M_PI)) * 60.0f;

        if (ctrl_mode == MODE_POSITION) {
            float pos_err = target_position_deg - mechanical_angle_deg;
            // Handle wrap-around for shortest path
            while (pos_err > 180.0f) pos_err -= 360.0f;
            while (pos_err < -180.0f) pos_err += 360.0f;

            const float Kp_p = 4.0f;  // RPM per degree of error
            const float Kd_p = 0.05f; // Damping on derivative
            
            float d_err = (pos_err - position_prev_err) / 0.0002f;
            position_prev_err = pos_err;

            target_velocity_rpm = (Kp_p * pos_err) + (Kd_p * d_err);
            
            // Limit max velocity
            if (target_velocity_rpm > 400.0f) target_velocity_rpm = 400.0f;
            if (target_velocity_rpm < -400.0f) target_velocity_rpm = -400.0f;
        }

        if (ctrl_mode == MODE_SPRING) {
            float pos_err = spring_zero_deg - mechanical_angle_deg;
            while (pos_err > 180.0f) pos_err -= 360.0f;
            while (pos_err < -180.0f) pos_err += 360.0f;
            
            vq_cmd = spring_stiffness * pos_err;
            // Add a little natural damping
            vq_cmd -= 0.01f * measured_rpm; 
        }

        if (ctrl_mode == MODE_DETENTS) {
            float step_deg = 360.0f / detent_steps;
            // Find nearest detent
            float nearest_detent = roundf(mechanical_angle_deg / step_deg) * step_deg;
            float err = nearest_detent - mechanical_angle_deg;
            
            while (err > 180.0f) err -= 360.0f;
            while (err < -180.0f) err += 360.0f;
            
            vq_cmd = detent_strength * err;
            // Add damping
            vq_cmd -= 0.01f * measured_rpm;
        }

        if (ctrl_mode == MODE_DAMPING) {
            vq_cmd = -damping_strength * measured_rpm;
        }

        if (ctrl_mode == MODE_VELOCITY || ctrl_mode == MODE_POSITION) {
            float vel_err = target_velocity_rpm - measured_rpm;
            const float Kp_v = 0.12f;
            const float Ki_v = 1.2f;
            velocity_integral += Ki_v * vel_err * 0.0002f;
            if (velocity_integral > 6.0f) velocity_integral = 6.0f;
            if (velocity_integral < -6.0f) velocity_integral = -6.0f;
            vq_cmd = Kp_v * vel_err + velocity_integral;
        }

        if (vq_cmd > 6.0f) vq_cmd = 6.0f;
        if (vq_cmd < -6.0f) vq_cmd = -6.0f;

        v_alpha = vd_cmd * c - vq_cmd * s;
        v_beta  = vd_cmd * s + vq_cmd * c;
    }

    // 6. Inverse Clarke Transform (alpha-beta -> a-b-c)
    // Aligned to physical hardware phase sequence (A -> B -> C)
    float v_a = v_alpha;
    float v_b = -0.5f * v_alpha - (0.8660254f * v_beta); // Hardware Phase B
    float v_c = -0.5f * v_alpha + (0.8660254f * v_beta); // Hardware Phase C

    // 7. Space Vector Modulation (SVM Midpoint Centering)
    float v_max = v_a > v_b ? (v_a > v_c ? v_a : v_c) : (v_b > v_c ? v_b : v_c);
    float v_min = v_a < v_b ? (v_a < v_c ? v_a : v_c) : (v_b < v_c ? v_b : v_c);
    float v_neutral = 0.5f * (v_max + v_min);

    float duty_a = ((v_a - v_neutral) / bus_voltage) + 0.5f;
    float duty_b = ((v_b - v_neutral) / bus_voltage) + 0.5f;
    float duty_c = ((v_c - v_neutral) / bus_voltage) + 0.5f;

    // 8. Clamp outputs within [0.0, 1.0]
    if (duty_a < 0.0f) duty_a = 0.0f; else if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f; else if (duty_b > 1.0f) duty_b = 1.0f;
    if (duty_c < 0.0f) duty_c = 0.0f; else if (duty_c > 1.0f) duty_c = 1.0f;

    // 9. Update MCPWM compare registers (compare = (1.0 - duty) * PWM_MAX_DUTY)
    uint32_t c_a = (uint32_t)((1.0f - duty_a) * (float)PWM_MAX_DUTY);
    uint32_t c_b = (uint32_t)((1.0f - duty_b) * (float)PWM_MAX_DUTY);
    uint32_t c_c = (uint32_t)((1.0f - duty_c) * (float)PWM_MAX_DUTY);
    
    if (c_a >= PWM_MAX_DUTY) c_a = PWM_MAX_DUTY - 1;
    if (c_b >= PWM_MAX_DUTY) c_b = PWM_MAX_DUTY - 1;
    if (c_c >= PWM_MAX_DUTY) c_c = PWM_MAX_DUTY - 1;
    
    mcpwm_comparator_set_compare_value(comparators[0], c_a);
    mcpwm_comparator_set_compare_value(comparators[1], c_b);
    mcpwm_comparator_set_compare_value(comparators[2], c_c);
}

// =========================================================================
// 9. ENCODER SAMPLING TASK & 5 kHz TIMER CALLBACK
// =========================================================================
static void encoder_task(void *pvParameters) {
    while (1) {
        int16_t raw_angle = read_as5600();
        if (raw_angle >= 0) {
            update_electrical_angle((uint16_t)raw_angle);
        }
        vTaskDelay(pdMS_TO_TICKS(1)); // 1 kHz angle tracking
    }
}

static void IRAM_ATTR foc_timer_callback(void* arg) {
    foc_loop_tick();
}

void align_motor_electrical_zero(char *out, size_t out_max) {
    if (!motor_enabled) {
        drv_hardware_enable();
    }
    direct_dc_mode = false;
    ctrl_mode = MODE_VELOCITY_OPEN;
    spin_rpm = 0.0f;

    // Step 1: Align to electrical angle 0 rad (Phase A axis) with 3.0V
    target_Vq = 0.0f;
    target_Vd = 3.0f;
    open_loop_angle = 0.0f;
    vTaskDelay(pdMS_TO_TICKS(1200));

    int16_t raw_0 = read_as5600();

    // Step 2: Step to electrical angle +PI/2 rad (+90 deg)
    open_loop_angle = (float)M_PI / 2.0f;
    vTaskDelay(pdMS_TO_TICKS(800));

    int16_t raw_90 = read_as5600();

    // Determine direction: delta = raw_90 - raw_0
    int32_t delta = (int32_t)raw_90 - (int32_t)raw_0;
    if (delta > 2048) delta -= 4096;
    if (delta < -2048) delta += 4096;

    if (delta > 0) {
        encoder_inverted = false;
    } else {
        encoder_inverted = true;
    }

    // Step 3: Return to angle 0 rad to lock electrical zero
    open_loop_angle = 0.0f;
    vTaskDelay(pdMS_TO_TICKS(1000));
    int16_t raw_settled = read_as5600();

    int32_t aligned_raw = encoder_inverted ? (((4096 - (int32_t)raw_settled) % 4096 + 4096) % 4096) : (int32_t)raw_settled;
    aligned_raw = (aligned_raw - (int32_t)as5600_zero_offset + 4096) % 4096;
    float mech_angle = ((float)aligned_raw / 4096.0f) * (2.0f * (float)M_PI);
    electrical_zero_offset_rad = fmodf(mech_angle * (float)POLE_PAIRS, 2.0f * (float)M_PI);
    if (electrical_zero_offset_rad < 0.0f) electrical_zero_offset_rad += 2.0f * (float)M_PI;

    save_calibration_nvs();

    target_Vd = 0.0f;
    if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;

    if (out && out_max > 0) {
        snprintf(out, out_max,
                 "=== FOC CALIBRATION COMPLETE ===\r\n"
                 "  Raw at 0 deg:    %4d counts\r\n"
                 "  Raw at +90 deg:  %4d counts (Delta: %+d counts)\r\n"
                 "  Direction:       %s\r\n"
                 "  Elec Zero Rad:   %.4f rad (%.1f deg)\r\n"
                 "Calibration saved to flash NVS.\r\n",
                 raw_0, raw_90, (int)delta,
                 encoder_inverted ? "INVERTED (CW/CCW aligned)" : "NORMAL",
                 electrical_zero_offset_rad, electrical_zero_offset_rad * (180.0f / (float)M_PI));
    }
}

static void start_hardware_ledc_wiggle(void) {
    drv_hardware_disable();
    direct_dc_mode = true;

    // Safe GPIOs only (Avoid GPIO 47/48 which are Octal PSRAM clock lines!)
    const int pins[5] = { PIN_INHA, PIN_INHB, PIN_INHC, PIN_INLA, PIN_INLB };
    const uint32_t freqs[4] = { 1000, 2000, 3300, 500 };
    const ledc_timer_t timers[4] = { LEDC_TIMER_0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3 };

    // Reset GPIOs and configure 4 hardware timers
    for (int t = 0; t < 4; t++) {
        ledc_timer_config_t t_cfg = {
            .speed_mode      = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_10_BIT,
            .timer_num       = timers[t],
            .freq_hz         = freqs[t],
            .clk_cfg         = LEDC_AUTO_CLK
        };
        ledc_timer_config(&t_cfg);
    }

    // Configure 5 LEDC hardware channels:
    // Ch 0 (HA - GPIO 15 / J1 Pin 8):  1.0 kHz, 50% duty
    // Ch 1 (HB - GPIO 16 / J1 Pin 9):  2.0 kHz, 50% duty
    // Ch 2 (HC - GPIO 17 / J1 Pin 10): 3.3 kHz, 50% duty
    // Ch 3 (LA - GPIO 18 / J1 Pin 11): 500 Hz,  50% duty
    // Ch 4 (LB - GPIO 21 / J3 Pin 18): 1.0 kHz, 25% duty (Timer 0)
    const ledc_timer_t ch_timers[5] = { LEDC_TIMER_0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3, LEDC_TIMER_0 };
    const uint32_t ch_duties[5] = { 512, 512, 512, 512, 256 };

    for (int i = 0; i < 5; i++) {
        gpio_reset_pin(pins[i]);
        ledc_channel_config_t ch_cfg = {
            .gpio_num   = pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = (ledc_channel_t)i,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = ch_timers[i],
            .duty       = ch_duties[i],
            .hpoint     = 0
        };
        ledc_channel_config(&ch_cfg);
    }
}

static void test_pin_isolation(int osc_pin, int hold_low_pin) {
    drv_hardware_disable();
    direct_dc_mode = true;

    gpio_reset_pin(osc_pin);
    gpio_reset_pin(hold_low_pin);

    gpio_set_direction(hold_low_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(hold_low_pin, 0);

    ledc_timer_config_t t_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = 1000,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ledc_timer_config(&t_cfg);

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = osc_pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 512,
        .hpoint     = 0
    };
    ledc_channel_config(&ch_cfg);
}

static void run_3phase_vector_test(char *out, size_t out_max, float voltage) {
    if (voltage < 1.0f) voltage = 1.0f;
    if (voltage > 8.0f) voltage = 8.0f;

    if (!motor_enabled) drv_hardware_enable();
    ctrl_mode = MODE_VELOCITY_OPEN;
    spin_rpm = 0.0f;
    target_Vq = 0.0f;
    target_Vd = voltage;

    char log_buf[800] = {0};
    int offset = snprintf(log_buf, sizeof(log_buf), "--- 6-Sector Stator Vector Field Test (V = %.2f V) ---\r\n", voltage);

    float angles_deg[6] = { 0.0f, 60.0f, 120.0f, 180.0f, 240.0f, 300.0f };
    uint16_t prev_angle = (uint16_t)read_as5600();

    for (int i = 0; i < 6; i++) {
        open_loop_angle = angles_deg[i] * ((float)M_PI / 180.0f);
        vTaskDelay(pdMS_TO_TICKS(800));

        int16_t raw = read_as5600();
        if (raw >= 0) last_raw_angle = (uint16_t)raw;
        int32_t delta = (int32_t)last_raw_angle - (int32_t)prev_angle;
        if (delta > 2048) delta -= 4096;
        if (delta < -2048) delta += 4096;
        prev_angle = last_raw_angle;

        offset += snprintf(log_buf + offset, sizeof(log_buf) - offset,
                           "  [%d/6] Sector %3.0f deg: Raw = %4u (Delta = %+4d counts / %+5.1f deg)\r\n",
                           i + 1, angles_deg[i], last_raw_angle, (int)delta, ((float)delta / 4096.0f) * 360.0f);
    }

    target_Vd = 0.0f;
    if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;

    if (out && out_max > 0) {
        snprintf(out, out_max, "%s", log_buf);
    }
}

// =========================================================================
// 10. INTERACTIVE RUNTIME CLI COMMAND EXECUTOR
// =========================================================================
void execute_cli_command(const char *cmd_line, char *out, size_t out_max) {
    if (!cmd_line || !out || out_max == 0) return;
    out[0] = '\0';

    char line[128];
    strncpy(line, cmd_line, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';

    char *cmd = line;
    while (isspace((unsigned char)*cmd)) cmd++;
    size_t l = strlen(cmd);
    while (l > 0 && (cmd[l - 1] == '\r' || cmd[l - 1] == '\n' || isspace((unsigned char)cmd[l - 1]))) {
        cmd[--l] = '\0';
    }

    if (strlen(cmd) == 0) return;

    if (strcmp(cmd, "enable") == 0 || strcmp(cmd, "e") == 0) {
        drv_hardware_enable();
        snprintf(out, out_max, "[OK] DRV8323 woken and Motor output ENABLED.\r\n");
    } else if (strcmp(cmd, "disable") == 0 || strcmp(cmd, "d") == 0) {
        drv_hardware_disable();
        snprintf(out, out_max, "[OK] Motor output DISABLED (DRV8323 in hardware sleep mode).\r\n");
    } else if (strcmp(cmd, "pins") == 0) {
        snprintf(out, out_max,
                 "Pins: DRV_EN(IO%d)=%d, INLA(IO%d)=%d, INLB(IO%d)=%d, INLC(IO%d)=%d, FAULT(IO%d)=%d\r\n",
                 PIN_DRV_EN, gpio_get_level(PIN_DRV_EN),
                 PIN_INLA, gpio_get_level(PIN_INLA),
                 PIN_INLB, gpio_get_level(PIN_INLB),
                 PIN_INLC, gpio_get_level(PIN_INLC),
                 PIN_DRV_FAULT, gpio_get_level(PIN_DRV_FAULT));
    } else if (strcmp(cmd, "adc") == 0) {
        snprintf(out, out_max,
                 "CSA Offsets: SOA=%.3fV, SOB=%.3fV, SOC=%.3fV | Total Current: %.2fA\r\n",
                 csa_offset_a, csa_offset_b, csa_offset_c, measured_I_mag);
    } else if (strncmp(cmd, "dc", 2) == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        mcpwm_comparator_set_compare_value(comparators[0],  799); // Phase A = 100% (12V)
        mcpwm_comparator_set_compare_value(comparators[1], 0);   // Phase B = 0% (GND)
        mcpwm_comparator_set_compare_value(comparators[2], 400); // Phase C = 50%
        snprintf(out, out_max, "[DC OK] Phase A=100%% (12V), Phase B=0%% (GND), Phase C=50%%. Test shaft resistance.\r\n");
    } else if (strncmp(cmd, "toggle", 6) == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;

        bool test_b = (strstr(cmd, "ab") != NULL) || (strstr(cmd, "bc") != NULL);
        bool test_c = (strstr(cmd, "ac") != NULL) || (strstr(cmd, "bc") != NULL) || (!strstr(cmd, "ab") && !strstr(cmd, "bc"));
        bool test_a = (strstr(cmd, "ab") != NULL) || (strstr(cmd, "ac") != NULL) || (!strstr(cmd, "ab") && !strstr(cmd, "bc"));

        // State 1
        gpio_set_level(PIN_INLA, test_a ? 1 : 0);
        gpio_set_level(PIN_INLB, test_b ? 1 : 0);
        gpio_set_level(PIN_INLC, test_c ? 1 : 0);
        mcpwm_comparator_set_compare_value(comparators[0], test_a ? 799 : 400);
        mcpwm_comparator_set_compare_value(comparators[1], test_b ? (test_a ? 0 : 799) : 400);
        mcpwm_comparator_set_compare_value(comparators[2], test_c ? 0 : 400);
        vTaskDelay(pdMS_TO_TICKS(800));
        int16_t ang1 = read_as5600();

        // State 2 (Invert)
        mcpwm_comparator_set_compare_value(comparators[0], test_a ? 0 : 400);
        mcpwm_comparator_set_compare_value(comparators[1], test_b ? (test_a ? 799 : 0) : 400);
        mcpwm_comparator_set_compare_value(comparators[2], test_c ? 799 : 400);
        vTaskDelay(pdMS_TO_TICKS(800));
        int16_t ang2 = read_as5600();

        // Safe neutral
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
        direct_dc_mode = false;

        int32_t delta = (int32_t)ang2 - (int32_t)ang1;
        if (delta > 2048) delta -= 4096;
        if (delta < -2048) delta += 4096;

        snprintf(out, out_max, "[TOGGLE %s] State 1: %d counts -> State 2: %d counts | Delta: %+d counts (%+.1f deg)\r\n",
                 test_b ? (test_a ? "A-B" : "B-C") : "A-C",
                 ang1, ang2, (int)delta, ((float)delta / 4096.0f) * 360.0f);
    } else if (strncmp(cmd, "revolve", 7) == 0) {
        float v = 5.0f;
        if (strlen(cmd) > 8) v = (float)atof(cmd + 8);
        if (v < 1.0f) v = 1.0f;
        if (v > 8.0f) v = 8.0f;

        if (!motor_enabled) drv_hardware_enable();
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        direct_dc_mode = true;

        char log[600] = {0};
        int off = snprintf(log, sizeof(log), "=== Continuous Synchronous Stator Revolution (V = %.1f V) ===\r\n", v);
        int16_t start_ang = read_as5600();

        // 1 Full Mechanical Revolution = POLE_PAIRS (7) * 2 * PI electrical radians
        // 140 steps @ 30ms = 4.2 seconds total rotation time (~14 RPM)
        int total_steps = 140;
        int16_t mid_ang[4] = {0};
        for (int s = 0; s <= total_steps; s++) {
            float theta_e = (float)s * (2.0f * (float)M_PI * (float)POLE_PAIRS) / (float)total_steps;
            float v_a = v * cosf(theta_e);
            float v_b = -0.5f * v_a + (0.8660254f * v * sinf(theta_e));
            float v_c = -0.5f * v_a - (0.8660254f * v * sinf(theta_e));

            float v_max = v_a > v_b ? (v_a > v_c ? v_a : v_c) : (v_b > v_c ? v_b : v_c);
            float v_min = v_a < v_b ? (v_a < v_c ? v_a : v_c) : (v_b < v_c ? v_b : v_c);
            float v_neutral = 0.5f * (v_max + v_min);

            float da = ((v_a - v_neutral) / bus_voltage) + 0.5f;
            float db = ((v_b - v_neutral) / bus_voltage) + 0.5f;
            float dc = ((v_c - v_neutral) / bus_voltage) + 0.5f;
            if (da < 0.0f) da = 0.0f; else if (da > 1.0f) da = 1.0f;
            if (db < 0.0f) db = 0.0f; else if (db > 1.0f) db = 1.0f;
            if (dc < 0.0f) dc = 0.0f; else if (dc > 1.0f) dc = 1.0f;

            mcpwm_comparator_set_compare_value(comparators[0], ((1.0f - da) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - da) * PWM_MAX_DUTY));
            mcpwm_comparator_set_compare_value(comparators[1], ((1.0f - db) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - db) * PWM_MAX_DUTY));
            mcpwm_comparator_set_compare_value(comparators[2], ((1.0f - dc) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - dc) * PWM_MAX_DUTY));

            vTaskDelay(pdMS_TO_TICKS(30));
            if (s == 35)  mid_ang[0] = read_as5600();
            if (s == 70)  mid_ang[1] = read_as5600();
            if (s == 105) mid_ang[2] = read_as5600();
        }

        int16_t end_ang = read_as5600();
        // Safe neutral
        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
        direct_dc_mode = false;

        off += snprintf(log + off, sizeof(log) - off,
                        "Start: %4d | 25%%: %4d | 50%%: %4d | 75%%: %4d | End: %4d counts\r\n[DONE] Full revolution completed.\r\n",
                        start_ang, mid_ang[0], mid_ang[1], mid_ang[2], end_ang);
        snprintf(out, out_max, "%s", log);
    } else if (strncmp(cmd, "crawl", 5) == 0) {
        float v = 6.0f;
        int dir = 1;
        char *p = cmd + 5;
        while (isspace((unsigned char)*p)) p++;
        if (*p) {
            float val = (float)atof(p);
            if (val < 0.0f) { dir = -1; v = -val; }
            else { v = val; }
        }
        if (v < 1.0f) v = 1.0f;
        if (v > 8.0f) v = 8.0f;

        if (!motor_enabled) drv_hardware_enable();
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        direct_dc_mode = true;

        char log[800] = {0};
        int off = snprintf(log, sizeof(log), "=== 42-Step Discrete Pole Walk (V = %.1f V, Dir: %+d) ===\r\n", v, dir);
        int16_t ang_history[8] = {0};

        for (int k = 0; k <= 42; k++) {
            float theta_e = (float)(dir * k) * (2.0f * (float)M_PI / 6.0f);
            float v_a = v * cosf(theta_e);
            float v_b = -0.5f * v_a + (0.8660254f * v * sinf(theta_e));
            float v_c = -0.5f * v_a - (0.8660254f * v * sinf(theta_e));

            float v_max = v_a > v_b ? (v_a > v_c ? v_a : v_c) : (v_b > v_c ? v_b : v_c);
            float v_min = v_a < v_b ? (v_a < v_c ? v_a : v_c) : (v_b < v_c ? v_b : v_c);
            float v_neutral = 0.5f * (v_max + v_min);

            float da = ((v_a - v_neutral) / bus_voltage) + 0.5f;
            float db = ((v_b - v_neutral) / bus_voltage) + 0.5f;
            float dc = ((v_c - v_neutral) / bus_voltage) + 0.5f;
            if (da < 0.0f) da = 0.0f; else if (da > 1.0f) da = 1.0f;
            if (db < 0.0f) db = 0.0f; else if (db > 1.0f) db = 1.0f;
            if (dc < 0.0f) dc = 0.0f; else if (dc > 1.0f) dc = 1.0f;

            mcpwm_comparator_set_compare_value(comparators[0], ((1.0f - da) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - da) * PWM_MAX_DUTY));
            mcpwm_comparator_set_compare_value(comparators[1], ((1.0f - db) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - db) * PWM_MAX_DUTY));
            mcpwm_comparator_set_compare_value(comparators[2], ((1.0f - dc) * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)((1.0f - dc) * PWM_MAX_DUTY));

            vTaskDelay(pdMS_TO_TICKS(100)); // 100ms dwell per pole state (4.2 sec total)
            if (k % 6 == 0 && (k / 6) <= 7) {
                ang_history[k / 6] = read_as5600();
            }
        }

        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
        direct_dc_mode = false;

        off += snprintf(log + off, sizeof(log) - off,
                        "Pole 0: %4d | P1: %4d | P2: %4d | P3: %4d | P4: %4d | P5: %4d | P6: %4d | P7: %4d\r\n",
                        ang_history[0], ang_history[1], ang_history[2], ang_history[3],
                        ang_history[4], ang_history[5], ang_history[6], ang_history[7]);
        snprintf(out, out_max, "%s", log);
    } else if (strcmp(cmd, "test_a") == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0], 400); // 50% PWM on Phase A
        mcpwm_comparator_set_compare_value(comparators[1], 0);
        mcpwm_comparator_set_compare_value(comparators[2], 0);
        snprintf(out, out_max, "[TEST A] Phase A = 50%% 25kHz PWM (INLA=1, INLB=0, INLC=0)\r\n");
    } else if (strcmp(cmd, "test_b") == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0], 0);
        mcpwm_comparator_set_compare_value(comparators[1], 400); // 50% PWM on Phase B
        mcpwm_comparator_set_compare_value(comparators[2], 0);
        snprintf(out, out_max, "[TEST B] Phase B = 50%% 25kHz PWM (INLA=0, INLB=1, INLC=0)\r\n");
    } else if (strcmp(cmd, "test_c") == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 0);
        mcpwm_comparator_set_compare_value(comparators[1], 0);
        mcpwm_comparator_set_compare_value(comparators[2], 400); // 50% PWM on Phase C
        snprintf(out, out_max, "[TEST C] Phase C = 50%% 25kHz PWM (INLA=0, INLB=0, INLC=1)\r\n");
    } else if (strcmp(cmd, "test_abc") == 0) {
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 160); // 20% on A
        mcpwm_comparator_set_compare_value(comparators[1], 400); // 50% on B
        mcpwm_comparator_set_compare_value(comparators[2], 640); // 80% on C
        snprintf(out, out_max, "[TEST ABC] Static PWM: A=20%%, B=50%%, C=80%% (INLA=1, INLB=1, INLC=1)\r\n");
    } else if (strncmp(cmd, "wiggle", 6) == 0) {
        start_hardware_ledc_wiggle();
        snprintf(out, out_max,
                 "=== HARDWARE LEDC OSCILLATING ALL 6 CONTROL PINS ===\r\n"
                 "  HA (GPIO 15 / J1 Pin 8):   1.000 kHz, 50%% Square Wave\r\n"
                 "  HB (GPIO 16 / J1 Pin 9):   2.000 kHz, 50%% Square Wave\r\n"
                 "  HC (GPIO 17 / J1 Pin 10):  3.300 kHz, 50%% Square Wave\r\n"
                 "  LA (GPIO 18 / J1 Pin 11):  500 Hz, 50%% Square Wave\r\n"
                 "  LB (GPIO 21 / J3 Pin 18):  1.000 kHz, 25%% Pulse\r\n"
                 "  LC (GPIO 47 / J3 Pin 17):  2.000 kHz, 75%% Pulse\r\n"
                 "Driver disabled. Pure silicon hardware PWM running continuously.\r\n");
    } else if (strcmp(cmd, "iso_a") == 0) {
        test_pin_isolation(PIN_INHA, PIN_INHB);
        snprintf(out, out_max, "[ISO A] HA (GPIO 15) = 1.0 kHz Square Wave | HB (GPIO 16) = FORCED 0V (LOW)\r\n");
    } else if (strcmp(cmd, "iso_b") == 0) {
        test_pin_isolation(PIN_INHB, PIN_INHA);
        snprintf(out, out_max, "[ISO B] HB (GPIO 16) = 1.0 kHz Square Wave | HA (GPIO 15) = FORCED 0V (LOW)\r\n");
    } else if (strncmp(cmd, "pwm_duty", 8) == 0) {
        float da = 0.5f, db = 0.5f, dc = 0.5f;
        sscanf(cmd + 8, "%f %f %f", &da, &db, &dc);
        if (!motor_enabled) drv_hardware_enable();
        direct_dc_mode = true;
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], (da * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)(da * PWM_MAX_DUTY));
        mcpwm_comparator_set_compare_value(comparators[1], (db * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)(db * PWM_MAX_DUTY));
        mcpwm_comparator_set_compare_value(comparators[2], (dc * PWM_MAX_DUTY) >= PWM_MAX_DUTY ? PWM_MAX_DUTY - 1 : (uint32_t)(dc * PWM_MAX_DUTY));
        snprintf(out, out_max, "[PWM DUTY] Set compares: A=%d (%.1f%%), B=%d (%.1f%%), C=%d (%.1f%%)\r\n",
                 (int)(da * 800), da * 100.0f, (int)(db * 800), db * 100.0f, (int)(dc * 800), dc * 100.0f);
    } else if (strncmp(cmd, "pairs", 5) == 0) {
        if (!motor_enabled) drv_hardware_enable();
        if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
        target_Vq = 0.0f;
        target_Vd = 0.0f;
        direct_dc_mode = true;

        char log[600] = {0};
        int off = snprintf(log, sizeof(log), "=== 3-Phase Pair Isolation Test ===\r\n");

        // Pair 1: A+ B- (C Hi-Z: INLC=0)
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0],  799); // A = +12V
        mcpwm_comparator_set_compare_value(comparators[1], 0);   // B = GND
        mcpwm_comparator_set_compare_value(comparators[2], 400); // C = Hi-Z
        vTaskDelay(pdMS_TO_TICKS(1200));
        int16_t ang_ab = read_as5600();

        // Pair 2: B+ C- (A Hi-Z: INLA=0)
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 400); // A = Hi-Z
        mcpwm_comparator_set_compare_value(comparators[1],  799); // B = +12V
        mcpwm_comparator_set_compare_value(comparators[2], 0);   // C = GND
        vTaskDelay(pdMS_TO_TICKS(1200));
        int16_t ang_bc = read_as5600();

        // Pair 3: C+ A- (B Hi-Z: INLB=0)
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 0);   // A = GND
        mcpwm_comparator_set_compare_value(comparators[1], 400); // B = Hi-Z
        mcpwm_comparator_set_compare_value(comparators[2],  799); // C = +12V
        vTaskDelay(pdMS_TO_TICKS(1200));
        int16_t ang_ca = read_as5600();

        // Safe neutral
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
        direct_dc_mode = false;

        int32_t d1 = (int32_t)ang_bc - (int32_t)ang_ab;
        if (d1 > 2048) d1 -= 4096; if (d1 < -2048) d1 += 4096;
        int32_t d2 = (int32_t)ang_ca - (int32_t)ang_bc;
        if (d2 > 2048) d2 -= 4096; if (d2 < -2048) d2 += 4096;

        off += snprintf(log + off, sizeof(log) - off,
                        "  [Pair A-B] Raw = %4d counts\r\n"
                        "  [Pair B-C] Raw = %4d counts (Delta from AB: %+4d counts / %+5.1f deg)\r\n"
                        "  [Pair C-A] Raw = %4d counts (Delta from BC: %+4d counts / %+5.1f deg)\r\n",
                        ang_ab, ang_bc, (int)d1, ((float)d1 / 4096.0f) * 360.0f,
                        ang_ca, (int)d2, ((float)d2 / 4096.0f) * 360.0f);
        snprintf(out, out_max, "%s", log);
    } else if (strncmp(cmd, "step", 4) == 0) {
        float val = 4.0f;
        if (strlen(cmd) > 5) val = (float)atof(cmd + 5);
        run_3phase_vector_test(out, out_max, val);
    } else if (strncmp(cmd, "spin", 4) == 0) {
        if (strstr(cmd, "off")) {
            if (ctrl_mode == MODE_VELOCITY_OPEN) ctrl_mode = MODE_IDLE;
            target_Vq = 0.0f;
            target_Vd = 0.0f;
            snprintf(out, out_max, "[SPIN] Open-loop spin mode OFF.\r\n");
        } else {
            float rpm = 120.0f;
            float vq = 2.0f;
            char *p = cmd + 4;
            while (isspace((unsigned char)*p)) p++;
            if (*p) {
                rpm = (float)atof(p);
                while (*p && !isspace((unsigned char)*p)) p++;
                while (isspace((unsigned char)*p)) p++;
                if (*p) vq = (float)atof(p);
            }
            if (!motor_enabled) drv_hardware_enable();
            open_loop_angle = fmodf(pll_mech_angle * (float)POLE_PAIRS, 2.0f * (float)M_PI);
            if (open_loop_angle < 0.0f) open_loop_angle += 2.0f * (float)M_PI;
            current_v_mag = vq;
            current_spin_rpm = 0.0f;
            spin_rpm = rpm;
            target_Vq = vq;
            target_Vd = 0.0f;
            ctrl_mode = MODE_VELOCITY_OPEN;
            snprintf(out, out_max, "[SPIN OK] Open-loop velocity spin: %.1f RPM @ Vq = %.2f V (Rotor Synchronized, Motor: ENABLED)\r\n", spin_rpm, target_Vq);
        }
    } else if (strcmp(cmd, "align") == 0 || strcmp(cmd, "cal") == 0) {
        align_motor_electrical_zero(out, out_max);
    } else if (strncmp(cmd, "bus", 3) == 0) {
        float val = (float)atof(cmd + 3);
        if (val >= 5.0f && val <= 48.0f) {
            bus_voltage = val;
            snprintf(out, out_max, "[OK] Bus voltage set to %4.1f V\r\n", bus_voltage);
        } else {
            snprintf(out, out_max, "[ERR] Bus voltage must be between 5.0V and 48.0V\r\n");
        }
    } else if (strncmp(cmd, "vel", 3) == 0) {
        float val = (float)atof(cmd + 3);
        if (!motor_enabled) drv_hardware_enable();
        ctrl_mode = MODE_VELOCITY;
        target_velocity_rpm = val;
        velocity_integral = 0.0f;
        target_Vd = 0.0f;
        target_Vq = 0.0f;
        snprintf(out, out_max, "[VEL OK] Closed-Loop Velocity Target: %.1f RPM (PI Controller Active, Motor: ENABLED)\r\n", target_velocity_rpm);
    } else if (strncmp(cmd, "pos", 3) == 0) {
        float val = (float)atof(cmd + 3);
        if (!motor_enabled) drv_hardware_enable();
        ctrl_mode = MODE_POSITION;
        target_position_deg = val;
        velocity_integral = 0.0f;
        position_prev_err = target_position_deg - mechanical_angle_deg;
        target_Vd = 0.0f;
        target_Vq = 0.0f;
        snprintf(out, out_max, "[POS OK] Position Target: %.1f deg (Cascade PID Active)\r\n", target_position_deg);
    } else if (strncmp(cmd, "spring", 6) == 0) {
        float val = (float)atof(cmd + 6);
        if (!motor_enabled) drv_hardware_enable();
        ctrl_mode = MODE_SPRING;
        spring_stiffness = val;
        spring_zero_deg = mechanical_angle_deg; // Set current position as spring zero
        target_Vd = 0.0f;
        target_Vq = 0.0f;
        snprintf(out, out_max, "[SPRING OK] Haptic Spring Stiffness: %.2f (Zero = %.1f deg)\r\n", spring_stiffness, spring_zero_deg);
    } else if (strncmp(cmd, "detents", 7) == 0) {
        float steps = 12.0f;
        float strength = 1.0f;
        char *p = cmd + 7;
        while (isspace((unsigned char)*p)) p++;
        if (*p) {
            steps = (float)atof(p);
            while (*p && !isspace((unsigned char)*p)) p++;
            while (isspace((unsigned char)*p)) p++;
            if (*p) strength = (float)atof(p);
        }
        if (!motor_enabled) drv_hardware_enable();
        ctrl_mode = MODE_DETENTS;
        detent_steps = steps;
        detent_strength = strength;
        target_Vd = 0.0f;
        target_Vq = 0.0f;
        snprintf(out, out_max, "[DETENTS OK] Haptic Detents: %.0f steps/rev, Strength: %.2f\r\n", detent_steps, detent_strength);
    } else if (strncmp(cmd, "damp", 4) == 0) {
        float val = (float)atof(cmd + 4);
        if (!motor_enabled) drv_hardware_enable();
        ctrl_mode = MODE_DAMPING;
        damping_strength = val;
        target_Vd = 0.0f;
        target_Vq = 0.0f;
        snprintf(out, out_max, "[DAMP OK] Viscous Damping Strength: %.2f\r\n", damping_strength);
    } else if (strncmp(cmd, "vq", 2) == 0) {
        float val = (float)atof(cmd + 2);
        ctrl_mode = MODE_VOLTAGE;
        target_Vq = val;
        snprintf(out, out_max, "[OK] target_Vq set to %4.2f V (Voltage Mode, Motor State: %s)\r\n", target_Vq, motor_enabled ? "ENABLED" : "SLEEP / DISABLED");
    } else if (strncmp(cmd, "vd", 2) == 0) {
        float val = (float)atof(cmd + 2);
        ctrl_mode = MODE_VOLTAGE;
        target_Vd = val;
        snprintf(out, out_max, "[OK] target_Vd set to %4.2f V (Voltage Mode, Motor State: %s)\r\n", target_Vd, motor_enabled ? "ENABLED" : "SLEEP / DISABLED");
    } else if (strncmp(cmd, "limit", 5) == 0) {
        float val = (float)atof(cmd + 5);
        if (val > 0.1f) {
            current_limit_amps = val;
            snprintf(out, out_max, "[OK] Current limit set to %4.2f A\r\n", current_limit_amps);
        } else {
            snprintf(out, out_max, "[ERR] Limit must be > 0.1 A\r\n");
        }
    } else if (strncmp(cmd, "trip", 4) == 0) {
        float val = (float)atof(cmd + 4);
        if (val > current_limit_amps) {
            emergency_trip_amps = val;
            snprintf(out, out_max, "[OK] Emergency trip set to %4.2f A\r\n", emergency_trip_amps);
        } else {
            snprintf(out, out_max, "[ERR] Trip must be greater than current limit (%4.2f A)\r\n", current_limit_amps);
        }
    } else if (strncmp(cmd, "stream", 6) == 0) {
        if (strstr(cmd, "on")) {
            uart_stream_enabled = true;
            snprintf(out, out_max, "[OK] Serial telemetry streaming enabled (1 Hz).\r\n");
        } else if (strstr(cmd, "off")) {
            uart_stream_enabled = false;
            snprintf(out, out_max, "[OK] Serial telemetry streaming disabled (0%% overhead).\r\n");
        } else {
            snprintf(out, out_max, "Stream is currently: %s. Use 'stream on' or 'stream off'.\r\n", uart_stream_enabled ? "ON" : "OFF");
        }
    } else if (strncmp(cmd, "fault", 5) == 0) {
        drv_read_fault_diagnostics(out, out_max);
    } else if (strncmp(cmd, "hold", 4) == 0) {
        float val = 3.0f;
        if (strlen(cmd) > 5) val = (float)atof(cmd + 5);
        if (!motor_enabled) drv_hardware_enable();
        target_Vq = 0.0f;
        target_Vd = val;
        ctrl_mode = MODE_VELOCITY_OPEN;
        spin_rpm = 0.0f;
        open_loop_angle = 0.0f;
        snprintf(out, out_max, "[HOLD OK] Motor locked to stator Phase A d-axis at Vd = %.2f V. Test shaft resistance.\r\n", target_Vd);
    } else if (strcmp(cmd, "stop") == 0 || strcmp(cmd, "s") == 0) {
        drv_hardware_disable();
        snprintf(out, out_max, "[OK] Motor stopped and DRV8323 put into hardware SLEEP mode.\r\n");
    } else if (strcmp(cmd, "reset") == 0 || strcmp(cmd, "r") == 0) {
        overcurrent_tripped = false;
        drv_hardware_disable();
        snprintf(out, out_max, "[OK] Trip cleared. DRV8323 in safe SLEEP mode. Type 'enable' to wake driver.\r\n");
    } else if (strcmp(cmd, "zero") == 0 || strcmp(cmd, "z") == 0) {
        int32_t raw = encoder_inverted ? (((4096 - (int32_t)last_raw_angle) % 4096 + 4096) % 4096) : (int32_t)last_raw_angle;
        as5600_zero_offset = (uint16_t)(raw % 4096);
        save_calibration_nvs();
        snprintf(out, out_max, "[OK] Current orientation set as 0.0 deg (Offset: %u counts / %.1f deg).\r\n", as5600_zero_offset, ((float)as5600_zero_offset / 4096.0f) * 360.0f);
    } else if (strcmp(cmd, "down") == 0) {
        int32_t raw = encoder_inverted ? (((4096 - (int32_t)last_raw_angle) % 4096 + 4096) % 4096) : (int32_t)last_raw_angle;
        as5600_zero_offset = (uint16_t)(((raw - 2048) % 4096 + 4096) % 4096);
        save_calibration_nvs();
        snprintf(out, out_max, "[OK] Current orientation set as 180.0 deg DOWN (Offset: %u counts / %.1f deg).\r\n", as5600_zero_offset, ((float)as5600_zero_offset / 4096.0f) * 360.0f);
    } else if (strncmp(cmd, "offset", 6) == 0) {
        if (strlen(cmd) > 7) {
            float off = (float)atof(cmd + 7);
            while (off < 0.0f) off += 360.0f;
            while (off >= 360.0f) off -= 360.0f;
            as5600_zero_offset = (uint16_t)((off / 360.0f) * 4096.0f) % 4096;
            save_calibration_nvs();
            snprintf(out, out_max, "[OK] Zero offset set to %5.1f deg (%u counts).\r\n", off, as5600_zero_offset);
        } else {
            snprintf(out, out_max, "Current Zero Offset: %5.1f deg (%u counts).\r\n", ((float)as5600_zero_offset / 4096.0f) * 360.0f, as5600_zero_offset);
        }
    } else if (strncmp(cmd, "invert", 6) == 0) {
        if (strstr(cmd, "on")) encoder_inverted = true;
        else if (strstr(cmd, "off")) encoder_inverted = false;
        else encoder_inverted = !encoder_inverted;
        save_calibration_nvs();
        snprintf(out, out_max, "[OK] Encoder direction inversion: %s\r\n", encoder_inverted ? "ON (Reversed)" : "OFF (Normal)");
    } else if (strncmp(cmd, "drv_read", 8) == 0) {
        uint8_t addr = (uint8_t)strtoul(cmd + 8, NULL, 0);
        uint16_t val = drv_read_reg(addr) & 0x7FF;
        snprintf(out, out_max, "[DRV] Reg 0x%02X = 0x%04X\r\n", addr, val);
    } else if (strncmp(cmd, "drv_write", 9) == 0) {
        char *p = cmd + 9;
        while (isspace((unsigned char)*p)) p++;
        uint8_t addr = (uint8_t)strtoul(p, &p, 0);
        while (isspace((unsigned char)*p)) p++;
        uint16_t val = (uint16_t)strtoul(p, NULL, 0);
        drv_write_reg(addr, val);
        snprintf(out, out_max, "[DRV] Written Reg 0x%02X = 0x%04X\r\n", addr, val);
    } else if (strcmp(cmd, "reboot") == 0) {
        snprintf(out, out_max, "[SYS] Rebooting ESP32 in 500ms...\r\n");
    } else if (strcmp(cmd, "status") == 0 || strcmp(cmd, "ip") == 0 || strcmp(cmd, "?") == 0 || strcmp(cmd, "help") == 0) {
        int fault = gpio_get_level(PIN_DRV_FAULT);
        esp_netif_ip_info_t ip_info;
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        char ip_str[64] = "http://192.168.4.1 (SoftAP)";
        if (netif && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
            snprintf(ip_str, sizeof(ip_str), "http://" IPSTR, IP2STR(&ip_info.ip));
        }
        bool hw_ok = !motor_enabled || (fault != 0);
        snprintf(out, out_max,
                 "--- System Status ---\r\n"
                 "  Web Dashboard: %s\r\n"
                 "  DRV8323 State: %s\r\n"
                 "  Mode:          %s\r\n"
                 "  Vq Target:     %4.2f V\r\n"
                 "  Vd Target:     %4.2f V\r\n"
                 "  Bus Voltage:   %4.1f V\r\n"
                 "  Mech Angle:    %6.1f deg (Dial Angle)\r\n"
                 "  Elec Offset:   %5.1f deg (%.3f rad)\r\n"
                 "  Raw Sensor:    %5u counts (Offset: %5.1f deg / %u counts, Inv: %s)\r\n"
                 "  I2C Errors:    %lu (Success: %lu)\r\n"
                 "  Current Limit: %4.2f A\r\n"
                 "  Trip Current:  %4.2f A\r\n"
                 "  State:         %s\r\n"
                 "  Serial Stream: %s\r\n",
                 ip_str,
                 motor_enabled ? "WAKED & ACTIVE (3x PWM)" : "HARDWARE SLEEP (0A)",
                 get_mode_str(ctrl_mode),
                 target_Vq, target_Vd,
                 bus_voltage,
                 mechanical_angle_deg,
                 electrical_zero_offset_rad * (180.0f / (float)M_PI), electrical_zero_offset_rad,
                 last_raw_angle, ((float)as5600_zero_offset / 4096.0f) * 360.0f, as5600_zero_offset, encoder_inverted ? "YES" : "NO",
                 i2c_read_err_count, i2c_read_success_count,
                 current_limit_amps, emergency_trip_amps,
                 overcurrent_tripped ? "TRIPPED" : (hw_ok ? "OK" : "HW_FAULT"),
                 uart_stream_enabled ? "ON" : "OFF");
    } else {
        snprintf(out, out_max, "[ERR] Unknown command: '%s'. Type 'help' for commands.\r\n", cmd);
    }
}

void cli_task(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(1000)); // Allow USB CDC enumeration
    printf("\r\n");
    printf("===============================================================\r\n");
    printf("        ESP32-S3 FOC MOTOR CONTROLLER RUNTIME CLI             \r\n");
    printf("===============================================================\r\n");
    printf(" Commands: status, enable, disable, vq <v>, vd <v>, limit <a>,\r\n");
    printf("           trip <a>, zero, down, offset <deg>, invert, stop, reboot\r\n");
    printf("===============================================================\r\n\r\n");
    printf("FOC> ");
    fflush(stdout);

    char line[128];
    char out_buf[1024];
    int pos = 0;

    while (1) {
        int ch = getchar();
        if (ch != EOF && ch >= 0) {
            if (ch == '\r' || ch == '\n') {
                if (pos > 0) {
                    line[pos] = '\0';
                    printf("\r\n");
                    bool do_reboot = (strcmp(line, "reboot") == 0);
                    execute_cli_command(line, out_buf, sizeof(out_buf));
                    printf("%s", out_buf);
                    pos = 0;
                    if (do_reboot) {
                        vTaskDelay(pdMS_TO_TICKS(500));
                        esp_restart();
                    }
                    printf("FOC> ");
                    fflush(stdout);
                }
            } else if (ch == '\b' || ch == 127) {
                if (pos > 0) {
                    pos--;
                    printf("\b \b");
                    fflush(stdout);
                }
            } else if (pos < (int)(sizeof(line) - 1) && ch >= 32 && ch <= 126) {
                line[pos++] = (char)ch;
                putchar(ch);
                fflush(stdout);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(10)); // Yield CPU0 to IDLE and HTTP web server
        }
    }
}

// =========================================================================
// 11. WEB SERVER & HTTP REST API HANDLERS
// =========================================================================
static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    
    size_t total_len = strlen(index_html);
    size_t sent = 0;
    while (sent < total_len) {
        size_t chunk_len = total_len - sent;
        if (chunk_len > 2048) {
            chunk_len = 2048;
        }
        esp_err_t err = httpd_resp_send_chunk(req, index_html + sent, chunk_len);
        if (err != ESP_OK) {
            return err;
        }
        sent += chunk_len;
    }
    return httpd_resp_send_chunk(req, NULL, 0); // End of chunked stream
}



static esp_err_t status_get_handler(httpd_req_t *req) {
    char resp_str[420];
    int fault = gpio_get_level(PIN_DRV_FAULT);
    // When motor is in sleep mode, nFAULT floating low is normal, not a hardware fault.
    bool hw_ok = !motor_enabled || (fault != 0);
    float offset_deg = ((float)as5600_zero_offset / 4096.0f) * 360.0f;

    snprintf(resp_str, sizeof(resp_str),
             "{\"enabled\":%s,\"mode\":\"%s\",\"spin_rpm\":%.1f,\"vq\":%.2f,\"vd\":%.2f,\"bus_v\":%.1f,\"current\":%.2f,\"iq\":%.2f,\"id\":%.2f,\"limit\":%.2f,\"trip\":%.2f,\"angle_deg\":%.1f,\"elec_deg\":%.1f,\"raw_angle\":%u,\"offset_deg\":%.1f,\"offset_counts\":%u,\"inverted\":%s,\"tripped\":%s,\"hw_ok\":%s,\"off_a\":%.3f,\"off_b\":%.3f,\"off_c\":%.3f,\"i2c_ok\":%lu,\"i2c_err\":%lu}",
             motor_enabled ? "true" : "false",
             get_mode_str(ctrl_mode),
             spin_rpm,
             target_Vq, target_Vd,
             bus_voltage,
             measured_I_mag, measured_Iq, measured_Id,
             current_limit_amps, emergency_trip_amps,
             mechanical_angle_deg,
             electrical_zero_offset_rad * (180.0f / (float)M_PI),
             last_raw_angle,
             offset_deg,
             as5600_zero_offset,
             encoder_inverted ? "true" : "false",
             overcurrent_tripped ? "true" : "false",
             hw_ok ? "true" : "false",
             csa_offset_a, csa_offset_b, csa_offset_c,
             (unsigned long)i2c_read_success_count,
             (unsigned long)i2c_read_err_count);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t set_post_handler(httpd_req_t *req) {
    char buf[160];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        return httpd_resp_send_500(req);
    }
    buf[ret] = '\0';

    char *p = strstr(buf, "\"enabled\":");
    if (p) {
        if (strstr(p, "true")) {
            drv_hardware_enable();
        } else if (strstr(p, "false")) {
            drv_hardware_disable();
        }
    }

    p = strstr(buf, "\"spin\":");
    if (p) {
        if (strstr(p, "false") || strstr(p, "\"off\"")) {
            ctrl_mode = MODE_IDLE;
            drv_hardware_disable();
        } else {
            ctrl_mode = MODE_VELOCITY_OPEN;
            drv_hardware_enable();
        }
    }

    p = strstr(buf, "\"spin_rpm\":");
    if (p) {
        spin_rpm = (float)atof(p + 11);
    }

    p = strstr(buf, "\"align\":");
    if (p && strstr(p, "true")) {
        align_motor_electrical_zero(NULL, 0);
    }

    p = strstr(buf, "\"bus_v\":");
    if (p) {
        float b = (float)atof(p + 8);
        if (b >= 5.0f && b <= 48.0f) bus_voltage = b;
    }

    p = strstr(buf, "\"vq\":");
    if (p) {
        target_Vq = (float)atof(p + 5);
    }

    p = strstr(buf, "\"vd\":");
    if (p) {
        target_Vd = (float)atof(p + 5);
    }

    p = strstr(buf, "\"limit\":");
    if (p) {
        float l = (float)atof(p + 8);
        if (l > 0.1f) current_limit_amps = l;
    }

    p = strstr(buf, "\"trip\":");
    if (p) {
        float t = (float)atof(p + 7);
        if (t > current_limit_amps) emergency_trip_amps = t;
    }

    p = strstr(buf, "\"set_zero\":");
    if (p) {
        float target_angle = (float)atof(p + 11);
        int32_t raw = encoder_inverted ? (((4096 - (int32_t)last_raw_angle) % 4096 + 4096) % 4096) : (int32_t)last_raw_angle;
        int32_t target_counts = (int32_t)((target_angle / 360.0f) * 4096.0f) % 4096;
        as5600_zero_offset = (uint16_t)(((raw - target_counts) % 4096 + 4096) % 4096);
        save_calibration_nvs();
    }

    p = strstr(buf, "\"offset_deg\":");
    if (p) {
        float off = (float)atof(p + 13);
        while (off < 0.0f) off += 360.0f;
        while (off >= 360.0f) off -= 360.0f;
        as5600_zero_offset = (uint16_t)((off / 360.0f) * 4096.0f) % 4096;
        save_calibration_nvs();
    }

    p = strstr(buf, "\"offset_counts\":");
    if (p) {
        int cnt = atoi(p + 16);
        while (cnt < 0) cnt += 4096;
        as5600_zero_offset = (uint16_t)(cnt % 4096);
        save_calibration_nvs();
    }

    p = strstr(buf, "\"inverted\":");
    if (p) {
        encoder_inverted = (strstr(p, "true") != NULL);
        save_calibration_nvs();
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t stop_post_handler(httpd_req_t *req) {
    drv_hardware_disable();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "{\"status\":\"stopped\"}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t reset_post_handler(httpd_req_t *req) {
    overcurrent_tripped = false;
    drv_hardware_disable();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "{\"status\":\"reset_ok\"}", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t drv_regs_get_handler(httpd_req_t *req) {
    uint16_t r0 = drv_read_reg(0x00) & 0x7FF;
    uint16_t r1 = drv_read_reg(0x01) & 0x7FF;
    uint16_t r2 = drv_read_reg(0x02) & 0x7FF;
    uint16_t r3 = drv_read_reg(0x03) & 0x7FF;
    uint16_t r4 = drv_read_reg(0x04) & 0x7FF;
    uint16_t r5 = drv_read_reg(0x05) & 0x7FF;
    uint16_t r6 = drv_read_reg(0x06) & 0x7FF;

    char resp_str[256];
    snprintf(resp_str, sizeof(resp_str),
             "{\"r0\":%u,\"r1\":%u,\"r2\":%u,\"r3\":%u,\"r4\":%u,\"r5\":%u,\"r6\":%u}",
             r0, r1, r2, r3, r4, r5, r6);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t drv_write_post_handler(httpd_req_t *req) {
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return httpd_resp_send_500(req);
    buf[ret] = '\0';

    char *pa = strstr(buf, "\"addr\":");
    char *pv = strstr(buf, "\"val\":");
    if (pa && pv) {
        uint8_t addr = (uint8_t)atoi(pa + 7);
        uint16_t val = (uint16_t)atoi(pv + 6);
        if (addr >= 0x02 && addr <= 0x06) {
            drv_write_reg(addr, val);
            ESP_LOGI(TAG, "DRV8323 Reg 0x%02X written with 0x%04X via Web Dashboard", addr, val);
        }
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
}

// -------------------------------------------------------------------------
// REMOTE DEBUGGING: Machine CLI Command API (POST /api/cmd)
// -------------------------------------------------------------------------
static esp_err_t cmd_post_handler(httpd_req_t *req) {
    char in_buf[256];
    int ret = httpd_req_recv(req, in_buf, sizeof(in_buf) - 1);
    if (ret <= 0) return httpd_resp_send_500(req);
    in_buf[ret] = '\0';

    char cmd_str[128] = {0};
    char *p = strstr(in_buf, "\"cmd\":");
    if (p) {
        char *start = strchr(p + 6, '\"');
        if (start) {
            start++;
            char *end = strchr(start, '\"');
            if (end) {
                size_t len = end - start;
                if (len < sizeof(cmd_str)) {
                    strncpy(cmd_str, start, len);
                    cmd_str[len] = '\0';
                }
            }
        }
    }

    if (strlen(cmd_str) == 0) {
        strncpy(cmd_str, in_buf, sizeof(cmd_str) - 1);
    }

    char out_buf[1024] = {0};
    bool do_reboot = (strcmp(cmd_str, "reboot") == 0);
    execute_cli_command(cmd_str, out_buf, sizeof(out_buf));

    // Build JSON response
    char json_resp[1536];
    char escaped_out[1200];
    size_t e = 0;
    for (size_t i = 0; i < strlen(out_buf) && e < sizeof(escaped_out) - 4; i++) {
        if (out_buf[i] == '\r') continue;
        if (out_buf[i] == '\n') {
            escaped_out[e++] = '\\';
            escaped_out[e++] = 'n';
        } else if (out_buf[i] == '\"') {
            escaped_out[e++] = '\\';
            escaped_out[e++] = '\"';
        } else if (out_buf[i] == '\\') {
            escaped_out[e++] = '\\';
            escaped_out[e++] = '\\';
        } else {
            escaped_out[e++] = out_buf[i];
        }
    }
    escaped_out[e] = '\0';

    snprintf(json_resp, sizeof(json_resp), "{\"status\":\"ok\",\"cmd\":\"%s\",\"output\":\"%s\"}", cmd_str, escaped_out);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, json_resp, HTTPD_RESP_USE_STRLEN);

    if (do_reboot) {
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
    return ESP_OK;
}

// -------------------------------------------------------------------------
// REMOTE DEBUGGING: Headless Log Ring-Buffer API (GET /api/logs)
// -------------------------------------------------------------------------
static esp_err_t logs_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char *chunk = malloc(2048);
    if (!chunk) return httpd_resp_send_500(req);

    taskENTER_CRITICAL(&log_mux);
    size_t total = log_buf_len;
    size_t start = (log_buf_head + LOG_BUFFER_SIZE - log_buf_len) % LOG_BUFFER_SIZE;
    taskEXIT_CRITICAL(&log_mux);

    size_t sent = 0;
    while (sent < total) {
        size_t chunk_len = 0;
        while (chunk_len < 2040 && sent < total) {
            chunk[chunk_len++] = log_ring_buffer[(start + sent) % LOG_BUFFER_SIZE];
            sent++;
        }
        chunk[chunk_len] = '\0';
        if (httpd_resp_send_chunk(req, chunk, chunk_len) != ESP_OK) {
            free(chunk);
            return ESP_FAIL;
        }
    }
    free(chunk);
    return httpd_resp_send_chunk(req, NULL, 0);
}

// -------------------------------------------------------------------------
// WIRELESS FIRMWARE UPGRADE: HTTP Dual-Bank OTA API (POST /api/ota)
// -------------------------------------------------------------------------
static esp_err_t ota_post_handler(httpd_req_t *req) {
    esp_ota_handle_t ota_handle = 0;
    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (!update_partition) {
        ESP_LOGE(TAG, "OTA Error: No update partition found");
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition found");
    }

    ESP_LOGI(TAG, "Writing OTA image to partition '%s' at offset 0x%lx (size 0x%lx)...",
             update_partition->label, update_partition->address, update_partition->size);

    esp_err_t err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA begin failed");
    }

    char buf[2048];
    int received = 0;
    int total_received = 0;

    while ((received = httpd_req_recv(req, buf, sizeof(buf))) > 0) {
        err = esp_ota_write(ota_handle, (const void *)buf, received);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            esp_ota_abort(ota_handle);
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA write failed");
        }
        total_received += received;
    }

    if (received < 0 && received != HTTPD_SOCK_ERR_TIMEOUT) {
        esp_ota_abort(ota_handle);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA transfer error");
    }

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end validation failed: %s", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA validation failed");
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA set boot failed");
    }

    ESP_LOGI(TAG, ">>> OTA SUCCESS! Flashed %d bytes. Rebooting into '%s' in 1 second... <<<",
             total_received, update_partition->label);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send(req, "{\"status\":\"ota_success\",\"rebooting\":true}", HTTPD_RESP_USE_STRLEN);

    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return ESP_OK;
}

// -------------------------------------------------------------------------
// REMOTE DEBUGGING: Interactive TCP Debug Server Task (Port 2323)
// -------------------------------------------------------------------------
static void tcp_debug_server_task(void *pvParameters) {
    int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (listen_sock < 0) {
        vTaskDelete(NULL);
        return;
    }
    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in dest_addr = {
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_family      = AF_INET,
        .sin_port        = htons(2323)
    };
    bind(listen_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    listen(listen_sock, 1);
    ESP_LOGI(TAG, "TCP Debug Server listening on port 2323");

    while (1) {
        struct sockaddr_in source_addr;
        socklen_t addr_len = sizeof(source_addr);
        int sock = accept(listen_sock, (struct sockaddr *)&source_addr, &addr_len);
        if (sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        const char *welcome = "\r\n=== FOC DRIVER REMOTE TCP DEBUG CONSOLE (Port 2323) ===\r\nType 'help' for commands.\r\nFOC> ";
        send(sock, welcome, strlen(welcome), 0);

        char rx_buf[128];
        char line_buf[128];
        int line_pos = 0;

        while (1) {
            int len = recv(sock, rx_buf, sizeof(rx_buf), 0);
            if (len <= 0) break;

            for (int i = 0; i < len; i++) {
                char c = rx_buf[i];
                if (c == '\r' || c == '\n') {
                    if (line_pos > 0) {
                        line_buf[line_pos] = '\0';
                        char out_buf[1024] = {0};
                        bool do_reboot = (strcmp(line_buf, "reboot") == 0);
                        execute_cli_command(line_buf, out_buf, sizeof(out_buf));
                        send(sock, out_buf, strlen(out_buf), 0);
                        line_pos = 0;
                        if (do_reboot) {
                            vTaskDelay(pdMS_TO_TICKS(500));
                            esp_restart();
                        }
                    }
                    send(sock, "\r\nFOC> ", 7, 0);
                } else if (c == '\b' || c == 127) {
                    if (line_pos > 0) line_pos--;
                } else if (line_pos < (int)(sizeof(line_buf) - 1) && c >= 32 && c <= 126) {
                    line_buf[line_pos++] = c;
                }
            }
        }
        close(sock);
    }
    vTaskDelete(NULL);
}

static httpd_handle_t web_server = NULL;

static void start_webserver(void) {
    if (web_server != NULL) return;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 15;
    config.stack_size = 12288;
    config.lru_purge_enable = true;
    config.max_open_sockets = 7;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 10;

    if (httpd_start(&web_server, &config) == ESP_OK) {
        httpd_uri_t root_uri = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler };
        httpd_uri_t status_uri = { .uri = "/api/status", .method = HTTP_GET, .handler = status_get_handler };
        httpd_uri_t set_uri = { .uri = "/api/set", .method = HTTP_POST, .handler = set_post_handler };
        httpd_uri_t stop_uri = { .uri = "/api/stop", .method = HTTP_POST, .handler = stop_post_handler };
        httpd_uri_t reset_uri = { .uri = "/api/reset", .method = HTTP_POST, .handler = reset_post_handler };
        httpd_uri_t drv_regs_uri = { .uri = "/api/drv_regs", .method = HTTP_GET, .handler = drv_regs_get_handler };
        httpd_uri_t drv_write_uri = { .uri = "/api/drv_write", .method = HTTP_POST, .handler = drv_write_post_handler };
        httpd_uri_t ota_uri = { .uri = "/api/ota", .method = HTTP_POST, .handler = ota_post_handler };
        httpd_uri_t logs_uri = { .uri = "/api/logs", .method = HTTP_GET, .handler = logs_get_handler };
        httpd_uri_t cmd_uri = { .uri = "/api/cmd", .method = HTTP_POST, .handler = cmd_post_handler };

        httpd_register_uri_handler(web_server, &root_uri);
        httpd_register_uri_handler(web_server, &status_uri);
        httpd_register_uri_handler(web_server, &set_uri);
        httpd_register_uri_handler(web_server, &stop_uri);
        httpd_register_uri_handler(web_server, &reset_uri);
        httpd_register_uri_handler(web_server, &drv_regs_uri);
        httpd_register_uri_handler(web_server, &drv_write_uri);
        httpd_register_uri_handler(web_server, &ota_uri);
        httpd_register_uri_handler(web_server, &logs_uri);
        httpd_register_uri_handler(web_server, &cmd_uri);
        printf("[HTTPD] Web Server started and listening on port 80 (OTA, Logs, CLI enabled).\r\n");
        fflush(stdout);
    } else {
        printf("[HTTPD ERR] Failed to start HTTP Web Server.\r\n");
        fflush(stdout);
    }
}

// =========================================================================
// 12. WIFI DUAL-MODE (STATION & SOFTAP FALLBACK) INITIALIZATION
// =========================================================================
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        printf("[WIFI] Connecting to '%s'...\r\n", STA_WIFI_SSID);
        fflush(stdout);
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t* dis = (wifi_event_sta_disconnected_t*) event_data;
        printf("[WIFI] Disconnected (reason: %d). Retrying...\r\n", dis->reason);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        printf("\r\n==========================================================\r\n");
        printf(">>> CONNECTED TO WI-FI: http://" IPSTR " <<<\r\n", IP2STR(&event->ip_info.ip));
        printf("==========================================================\r\n\r\n");
        fflush(stdout);
        start_webserver();
    }
}

static void wifi_init_network(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));

    wifi_config_t sta_config = {
        .sta = {
            .ssid = STA_WIFI_SSID,
            .password = STA_WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .capable = true, .required = false },
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); // Disable Wi-Fi power saving for instant HTTP response
}

// =========================================================================
// 13. MAIN ENTRY POINT
// =========================================================================
void app_main(void) {
    // 1. Hook custom log capture for headless remote diagnostics
    esp_log_set_vprintf(custom_vprintf);

    // 2. Initialize NVS Flash (required for Wi-Fi storage and calibration persistence)
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    load_calibration_nvs(); // Restore calibrated zero offset & inversion from flash

    // 3. Configure DRV8323 Enable & 3x PWM Phase Enable pins (initially LOW / SLEEP)
    const gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_DRV_EN) | (1ULL << PIN_INLA) | (1ULL << PIN_INLB) | (1ULL << PIN_INLC),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_conf));

    // Fault pin configuration (Input with internal pullup)
    const gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << PIN_DRV_FAULT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in_conf));

    // 4. Initialize Hardware Peripherals
    drv_spi_init();
    as5600_i2c_init();
    pwm_init();
    adc_init();

    // 5. Automatically enable DRV8323 (Assert PIN_DRV_EN=1, light DVDD LED, configure SPI)
    drv_hardware_enable();

    // 6. Automatically start steady 20 RPM synchronous rotation at 3.5V
    ctrl_mode = MODE_VELOCITY_OPEN;
    spin_rpm = 20.0f;
    target_Vq = 3.5f;
    target_Vd = 0.0f;

    const esp_timer_create_args_t foc_timer_args = {
        .callback              = &foc_timer_callback,
        .name                  = "foc_5khz_loop",
        .skip_unhandled_events = true
    };
    esp_timer_handle_t foc_timer;
    ESP_ERROR_CHECK(esp_timer_create(&foc_timer_args, &foc_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(foc_timer, 200));

    // 6. Initialize Wi-Fi Network (Web Dashboard Server starts automatically on IP acquisition)
    wifi_init_network();

    // 7. Launch AS5600 Magnetic Encoder Polling Task on Core 1
    xTaskCreatePinnedToCore(encoder_task, "encoder_task", 4096, NULL, 6, NULL, 1);

    // 8. Launch Interactive UART CLI Task on Core 0
    xTaskCreatePinnedToCore(cli_task, "cli_task", 8192, NULL, 5, NULL, 0);

    // 9. Launch TCP Debug Server on Core 0 (Port 2323)
    xTaskCreatePinnedToCore(tcp_debug_server_task, "tcp_debug", 8192, NULL, 4, NULL, 0);

    ESP_LOGI(TAG, "5 kHz FOC Loop and 1 kHz Encoder tracking running. CLI active.");

    // 8. Background Idle Loop (Zero overhead when stream is disabled)
    while (1) {
        if (uart_stream_enabled) {
            int fault = gpio_get_level(PIN_DRV_FAULT);
            ESP_LOGI(TAG, "Status | Angle: %6.2f deg | Vq: %4.2f V | Current: %4.2f A | Limit: %3.1f A | State: %s",
                     electrical_angle * (180.0f / (float)M_PI), target_Vq, measured_I_mag,
                     current_limit_amps,
                     overcurrent_tripped ? "TRIPPED" : (fault ? "OK" : "HW_FAULT"));
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
