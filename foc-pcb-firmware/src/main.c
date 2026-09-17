#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "driver/mcpwm_prelude.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define PIN_DRV_EN     13  // Gate Driver Enable (LOW at boot)
#define PIN_DRV_FAULT  38  // Fault Status (Active LOW)
#define PIN_SPI_CS     14
#define PIN_SPI_CLK    21
#define PIN_SPI_MOSI   47
#define PIN_SPI_MISO   48

#define PIN_INLA       11
#define PIN_INLB       9
#define PIN_INLC       3

#define PIN_INHA       12
#define PIN_INHB       10
#define PIN_INHC       46

#define PIN_I2C_SDA    1
#define PIN_I2C_SCL    2

#define PIN_SOA        39
#define PIN_SOB        40
#define PIN_SOC        41

#define PWM_TIMER_RES_HZ  40000000
#define PWM_FREQ_HZ       25000
#define PWM_PERIOD_TICKS  (PWM_TIMER_RES_HZ / PWM_FREQ_HZ)      // 1600 ticks for 25 kHz
#define PWM_MAX_DUTY      (PWM_PERIOD_TICKS / 2)                // 800 peak count
#define POLE_PAIRS        7
#define V_SUPPLY          12.0f
#define TARGET_VOLTAGE    1.6f     // Safe drive (~200 mA phase peak, well within 500 mA PSU limit)
#define TARGET_RPM        20.0f    // Target 20.0 RPM

static spi_device_handle_t drv_spi;
static mcpwm_cmpr_handle_t comparators[3];
static i2c_master_dev_handle_t as5600_handle;
static adc_oneshot_unit_handle_t adc1_handle;
static adc_cali_handle_t adc1_cali_handle = NULL;

static volatile bool running = false;
static float elec_angle = 0.0f;
static float current_v_mag = 0.0f;

static void drv_spi_write_reg(uint8_t addr, uint16_t val) {
    uint16_t tx = ((addr & 0x07) << 11) | (val & 0x07FF);
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 16,
        .tx_data = { (uint8_t)(tx >> 8), (uint8_t)(tx & 0xFF) },
    };
    spi_device_polling_transmit(drv_spi, &t);
}

static uint16_t drv_read_reg(uint8_t addr) {
    uint16_t tx = (1 << 15) | ((addr & 0x07) << 11);
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 16,
        .tx_data = { (uint8_t)(tx >> 8), (uint8_t)(tx & 0xFF) },
    };
    if (spi_device_polling_transmit(drv_spi, &t) == ESP_OK) {
        return (((uint16_t)t.rx_data[0] << 8) | t.rx_data[1]) & 0x07FF;
    }
    return 0xFFFF;
}

static void as5600_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x36,
        .scl_speed_hz = 50000
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &as5600_handle));
}

static int16_t read_as5600(void) {
    uint8_t reg = 0x0C;
    uint8_t data[2] = {0};
    if (i2c_master_transmit_receive(as5600_handle, &reg, 1, data, 2, 50) == ESP_OK) {
        return (int16_t)(((data[0] & 0x0F) << 8) | data[1]);
    }
    return -1;
}

static void pwm_init_3phase(void) {
    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t t_cfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_TIMER_RES_HZ,
        .period_ticks  = PWM_PERIOD_TICKS,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP_DOWN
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

        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparators[i], MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparators[i], MCPWM_GEN_ACTION_LOW)));
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
}

static volatile bool driver_enabled = false;
static volatile int active_pair = 0; // 0 = Float/Neutral, 1 = A+B-, 2 = B+C-, 3 = C+A-
static volatile uint32_t fault_blanking_ms = 0;

static void apply_pair_drive(int pair) {
    if (!driver_enabled) {
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
        return;
    }

    if (pair == 0) { // Neutral Float
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0], 400);
        mcpwm_comparator_set_compare_value(comparators[1], 400);
        mcpwm_comparator_set_compare_value(comparators[2], 400);
    } else if (pair == 1) { // Pair 1: A+ B-, C Float
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 0);
        mcpwm_comparator_set_compare_value(comparators[0], 320); // A High
        mcpwm_comparator_set_compare_value(comparators[1], 480); // B Low
        mcpwm_comparator_set_compare_value(comparators[2], 400); // C Neutral
    } else if (pair == 2) { // Pair 2: B+ C-, A Float
        gpio_set_level(PIN_INLA, 0);
        gpio_set_level(PIN_INLB, 1);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 400); // A Neutral
        mcpwm_comparator_set_compare_value(comparators[1], 320); // B High
        mcpwm_comparator_set_compare_value(comparators[2], 480); // C Low
    } else if (pair == 3) { // Pair 3: C+ A-, B Float
        gpio_set_level(PIN_INLA, 1);
        gpio_set_level(PIN_INLB, 0);
        gpio_set_level(PIN_INLC, 1);
        mcpwm_comparator_set_compare_value(comparators[0], 480); // A Low
        mcpwm_comparator_set_compare_value(comparators[1], 400); // B Neutral
        mcpwm_comparator_set_compare_value(comparators[2], 320); // C High
    }
}

static void motor_control_tick(void* arg) {
    if (!driver_enabled) {
        return;
    }

    if (fault_blanking_ms > 0) {
        fault_blanking_ms--;
        return;
    }

    if (gpio_get_level(PIN_DRV_FAULT) == 0) {
        driver_enabled = false;
        active_pair = 0;
        gpio_set_level(PIN_DRV_EN, 0);
        apply_pair_drive(0);
        return;
    }
}

void app_main(void) {
    const int out_pins[] = { PIN_DRV_EN, PIN_INLA, PIN_INLB, PIN_INLC };
    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(out_pins[i]);
        gpio_set_direction(out_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(out_pins[i], 0);
    }

    gpio_reset_pin(PIN_DRV_FAULT);
    gpio_set_direction(PIN_DRV_FAULT, GPIO_MODE_INPUT);
    gpio_pullup_en(PIN_DRV_FAULT);

    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_SPI_MOSI, .miso_io_num = PIN_SPI_MISO,
        .sclk_io_num = PIN_SPI_CLK, .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t devcfg = {
        .mode = 1, .clock_speed_hz = 1000000, .spics_io_num = PIN_SPI_CS, .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg, &drv_spi));

    as5600_init();
    pwm_init_3phase();

    const esp_timer_create_args_t timer_args = {
        .callback = &motor_control_tick,
        .name     = "foc_tick"
    };
    esp_timer_handle_t timer_handle;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer_handle, 1000));

    printf("\n===========================================================\n");
    printf(">>> INDEPENDENT DRIVER & PHASE CONTROL DIAGNOSTIC <<<\n");
    printf("Commands:\n");
    printf("  'e' : Enable Gate Driver Power (DVDD LED ON)\n");
    printf("  'd' : Disable Gate Driver Power (DVDD LED OFF)\n");
    printf("  '1' : Drive Pair 1 (A+ B-, Phase C Float)\n");
    printf("  '2' : Drive Pair 2 (B+ C-, Phase A Float)\n");
    printf("  '3' : Drive Pair 3 (C+ A-, Phase B Float)\n");
    printf("  '0' / 's' : Float all phases (Neutral 0V)\n");
    printf("===========================================================\n");

    int64_t last_telemetry_us = esp_timer_get_time();

    const char* pair_names[] = {
        "COAST (FLOAT)",
        "PAIR 1: A+ B- (C Float)",
        "PAIR 2: B+ C- (A Float)",
        "PAIR 3: C+ A- (B Float)"
    };

    while (1) {
        int c = getchar();
        if (c == 'e' || c == 'E') {
            if (!driver_enabled) {
                printf("\n>>> [CMD 'e']: ENABLING GATE DRIVER (DVDD LED ON) <<<\n");
                gpio_set_level(PIN_DRV_EN, 1);
                vTaskDelay(pdMS_TO_TICKS(50));
                drv_spi_write_reg(0x02, 0x0020); // 3x PWM mode
                drv_spi_write_reg(0x06, 0x0283); // CSA config
                fault_blanking_ms = 50;
                driver_enabled = true;
                active_pair = 0;
                apply_pair_drive(0);
            }
        } else if (c == 'd' || c == 'D') {
            if (driver_enabled) {
                printf("\n>>> [CMD 'd']: DISABLING GATE DRIVER (DVDD LED OFF) <<<\n");
                driver_enabled = false;
                active_pair = 0;
                gpio_set_level(PIN_DRV_EN, 0);
                apply_pair_drive(0);
            }
        } else if (c == '1') {
            if (driver_enabled) {
                printf("\n>>> [CMD '1']: ENERGIZING PAIR 1 (A+ B-, Phase C Float) <<<\n");
                active_pair = 1;
                apply_pair_drive(1);
            } else {
                printf("\n>>> WARNING: Driver is disabled! Press 'e' first to enable. <<<\n");
            }
        } else if (c == '2') {
            if (driver_enabled) {
                printf("\n>>> [CMD '2']: ENERGIZING PAIR 2 (B+ C-, Phase A Float) <<<\n");
                active_pair = 2;
                apply_pair_drive(2);
            } else {
                printf("\n>>> WARNING: Driver is disabled! Press 'e' first to enable. <<<\n");
            }
        } else if (c == '3') {
            if (driver_enabled) {
                printf("\n>>> [CMD '3']: ENERGIZING PAIR 3 (C+ A-, Phase B Float) <<<\n");
                active_pair = 3;
                apply_pair_drive(3);
            } else {
                printf("\n>>> WARNING: Driver is disabled! Press 'e' first to enable. <<<\n");
            }
        } else if (c == 't' || c == 'T') {
            printf("\n>>> [CMD 't']: DC PIN PROBE TEST - Phase A (GPIO 12 & 11) HIGH 3.3V for 3s <<<\n");
            gpio_set_level(PIN_INLA, 1);
            mcpwm_comparator_set_compare_value(comparators[0], 0); // 100% High
            vTaskDelay(pdMS_TO_TICKS(3000));
            gpio_set_level(PIN_INLA, 0);
            mcpwm_comparator_set_compare_value(comparators[0], 400); // Neutral
            printf(">>> DC PIN PROBE TEST COMPLETE (Returned to 0V) <<<\n");
        } else if (c == '0' || c == 's' || c == 'q') {
            printf("\n>>> [CMD '0']: FLOATING PHASES (NEUTRAL) <<<\n");
            active_pair = 0;
            apply_pair_drive(0);
        }

        int64_t now_us = esp_timer_get_time();
        if (now_us - last_telemetry_us >= 250000) {
            last_telemetry_us = now_us;

            int16_t cur_raw = read_as5600();
            float cur_deg = (cur_raw >= 0) ? ((float)cur_raw / 4096.0f) * 360.0f : 0.0f;
            int nfault = gpio_get_level(PIN_DRV_FAULT);
            uint16_t stat0 = drv_read_reg(0x00);
            uint16_t stat1 = drv_read_reg(0x01);

            printf("[DRV: %s | %-23s] Angle: %5.1f deg | nFLT: %d | Stat0: 0x%04X Stat1: 0x%04X\n",
                   driver_enabled ? "ON" : "OFF",
                   pair_names[active_pair], cur_deg, nfault, stat0, stat1);
            if (stat0 != 0 && stat0 != 0xFFFF) {
                printf("    >>> STAT0 FAULT: 0x%04X (VDS_HA:%d VDS_LA:%d VDS_HB:%d VDS_LB:%d VDS_HC:%d VDS_LC:%d)\n",
                       stat0, (stat0>>5)&1, (stat0>>4)&1, (stat0>>3)&1, (stat0>>2)&1, (stat0>>1)&1, stat0&1);
            }
            if (stat1 != 0 && stat1 != 0xFFFF) {
                printf("    >>> STAT1 FAULT: 0x%04X (VGS_HA:%d VGS_LA:%d VGS_HB:%d VGS_LB:%d VGS_HC:%d VGS_LC:%d)\n",
                       stat1, (stat1>>5)&1, (stat1>>4)&1, (stat1>>3)&1, (stat1>>2)&1, (stat1>>1)&1, stat1&1);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
