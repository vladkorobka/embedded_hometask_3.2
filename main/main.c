#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_err.h"

#define POT_PIN             GPIO_NUM_4
#define POT_ATTEN           ADC_ATTEN_DB_12
#define POT_BITWIDTH        ADC_BITWIDTH_12
#define ADC_RAW_MAX         4095
#define VREF_MANUAL_MV      3300.0f

#define SAMPLE_PERIOD_MS    100
#define RAW_STEP_MIN        100
#define ROWS_PER_TABLE      10

_Static_assert(SAMPLE_PERIOD_MS >= 10, "при CONFIG_FREERTOS_HZ=100 менше 10 мс = 0 тіків");

static const char *TAG = "cal";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static adc_channel_t             s_chan;
static const char               *s_cali_name = "немає";

static void adc_init(void)
{
    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(POT_PIN, &unit, &s_chan));
    ESP_ERROR_CHECK(unit == ADC_UNIT_1 ? ESP_OK : ESP_ERR_INVALID_ARG);

    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&ucfg, &s_adc));

    adc_oneshot_chan_cfg_t ccfg = { .atten = POT_ATTEN, .bitwidth = POT_BITWIDTH };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_chan, &ccfg));

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .chan = s_chan, .atten = POT_ATTEN, .bitwidth = POT_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal, &s_cali) == ESP_OK) {
        s_cali_name = "curve fitting (eFuse)";
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .atten = POT_ATTEN, .bitwidth = POT_BITWIDTH,
    };
    if (adc_cali_create_scheme_line_fitting(&cal, &s_cali) == ESP_OK) {
        s_cali_name = "line fitting (eFuse)";
    }
#endif
    if (s_cali == NULL) {
        ESP_LOGE(TAG, "калібрування недоступне - стовпчик U_cali буде порожній");
    }
}

static void print_params(void)
{
    printf("\nПараметри АЦП\n");
    printf("  Канал              : ADC1_CH%d (GPIO%d)\n", s_chan, POT_PIN);
    printf("  Розрядність        : 12 біт (0..%d)\n", ADC_RAW_MAX);
    printf("  Атенюація          : 12 дБ (вхід до ~3100 мВ)\n");
    printf("  Опорна у формулі   : %.0f мВ\n", VREF_MANUAL_MV);
    printf("  Внутрішня Vref     : ~1100 мВ (поправка з eFuse)\n");
    printf("  Калібрування       : %s\n", s_cali_name);
    printf("  Формула            : U = RAW * %.0f / %d\n", VREF_MANUAL_MV, ADC_RAW_MAX);
    printf("  Похибка            : (U_manual - U_cali) / U_cali * 100%%\n");
}

static void print_header(void)
{
    printf("\n RAW   U_manual(mV)   U_cali(mV)   Error(%%)\n");
    printf("------------------------------------------\n");
}

static void adc_task(void *arg)
{
    int   last_raw = -RAW_STEP_MIN;
    int   rows = 0, valid = 0;
    float sum_abs_err = 0.0f, max_abs_err = 0.0f;

    print_params();
    print_header();

    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

        int raw;
        if (adc_oneshot_read(s_adc, s_chan, &raw) != ESP_OK) {
            continue;
        }
        if (abs(raw - last_raw) < RAW_STEP_MIN) {
            continue;               /* повзунок не рухали — рядок не друкуємо */
        }
        last_raw = raw;

        /* Обидві напруги — з ОДНОГО RAW: порівнюємо формулу з калібруванням, а не шум */
        float u_manual = raw * VREF_MANUAL_MV / ADC_RAW_MAX;
        int   u_cali = -1;
        if (s_cali) {
            adc_cali_raw_to_voltage(s_cali, raw, &u_cali);
        }

        if (u_cali > 0) {
            float err = (u_manual - u_cali) / u_cali * 100.0f;
            printf("%4d   %10.1f   %10d   %8.2f\n", raw, u_manual, u_cali, err);
            sum_abs_err += err < 0 ? -err : err;
            if ((err < 0 ? -err : err) > max_abs_err) {
                max_abs_err = err < 0 ? -err : err;
            }
            valid++;
        } else {
            printf("%4d   %10.1f   %10s   %8s\n", raw, u_manual, u_cali < 0 ? "-" : "0", "-");
        }

        if (++rows == ROWS_PER_TABLE) {
            printf("------------------------------------------\n");
            if (valid) {
                printf("Середня |похибка|: %.2f %%, максимальна: %.2f %% (%d вимірювань)\n",
                       sum_abs_err / valid, max_abs_err, valid);
            }
            rows = valid = 0;
            sum_abs_err = max_abs_err = 0.0f;
            print_header();
        }
    }
}

void app_main(void)
{
    adc_init();
    xTaskCreate(adc_task, "adc_task", 4096, NULL, 5, NULL);
}