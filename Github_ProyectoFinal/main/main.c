
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "led_strip.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"

// ==========================================
// CONFIGURACION
// ==========================================

static const char *TAG = "AQUACONTROL";

// Pines SHT3X
#define SDA_PIN GPIO_NUM_0
#define SCL_PIN GPIO_NUM_1
#define I2C_PORT I2C_NUM_0

// Pines HC-SR04
#define TRIG_PIN GPIO_NUM_2
#define ECHO_PIN GPIO_NUM_3

// Bombas
#define FILL_PIN GPIO_NUM_22
#define DRAIN_PIN GPIO_NUM_23

// LED RGB integrado (ESP32-C6-DevKitC-1)
#define LED_RGB_GPIO GPIO_NUM_8

// Dimensiones del tanque
#define TANK_HEIGHT_CM       23.0f
#define OPERATING_HEIGHT_CM  18.0f

// Limites del nivel objetivo
#define TARGET_MIN_CM         3.5f
#define TARGET_MAX_CM        18.0f

// Histeresis
#define HYST_CM               0.5f
#define DRAIN_GUARD_CM        4.0f
#define FILL_GUARD_CM        17.5f


// Seguridad
#define MAX_PUMP_SECONDS 60
#define ECHO_TIMEOUT_US 10000
#define MAX_BAD_LEVEL_READS 3
#define SENSOR_STALE_US 5000000LL

// WiFi
#define WIFI_SSID "AquaControl-C6"
#define WIFI_PASSWORD "Tanque2026"

// ==========================================
// VARIABLES GLOBALES
// ==========================================

static SemaphoreHandle_t lock;

static uint8_t sht_addr = 0x44;
static bool sht_detected = false;

static bool sht_ok = false;
static bool ultrasonic_ok = false;

static bool auto_enabled = false;
static bool fault = false;
static bool timeout_fault = false;

static bool fill_on = false;
static bool drain_on = false;

static float target_cm = 7.0f;

static float temp_c = 0.0f;
static float humidity = 0.0f;
static float sound_speed = 343.0f;

static int64_t tof_us = 0;
static float distance_cm = 0.0f;
static float level_cm = 0.0f;
static float percent = 0.0f;

static int bad_level_reads = 0;

static int64_t last_level_us = 0;
static int64_t pump_started_us = 0;

static char fault_reason[96] = "";

typedef enum
{
    IDLE,
    FILLING,
    DRAINING
} pump_state_t;

static pump_state_t pump_state = IDLE;

// HTML embebido
extern const uint8_t index_html_start[]
    asm("_binary_index_html_start");

extern const uint8_t index_html_end[]
    asm("_binary_index_html_end");

// ==========================================
// FUNCIONES AUXILIARES
// ==========================================

static float clampf_local(
    float value,
    float minimum,
    float maximum
)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

// ==========================================
// CONTROL DE BOMBAS
// ==========================================

static void pumps_off(void)
{
    gpio_set_level(FILL_PIN, 0);
    gpio_set_level(DRAIN_PIN, 0);

    fill_on = false;
    drain_on = false;

    pump_state = IDLE;
    pump_started_us = 0;
}

static void set_pump(pump_state_t desired)
{
    if (desired == pump_state)
        return;

    // Apagar ambas antes de cualquier cambio
    pumps_off();

    if (desired == IDLE)
        return;

    pump_started_us = esp_timer_get_time();

    if (desired == FILLING)
    {
        gpio_set_level(FILL_PIN, 1);
        fill_on = true;
        pump_state = FILLING;
    }
    else if (desired == DRAINING)
    {
        gpio_set_level(DRAIN_PIN, 1);
        drain_on = true;
        pump_state = DRAINING;
    }
}

static void latch_fault(const char *reason)
{
    pumps_off();
    auto_enabled = false;
    fault = true;
    timeout_fault = false;

    snprintf(
        fault_reason,
        sizeof(fault_reason),
        "%s",
        reason
    );

    ESP_LOGE(TAG, "FALLA: %s", fault_reason);
}

// ==========================================
// GPIO
// ==========================================

static void init_pins(void)
{
    // Primero configurar las salidas
    // de las bombas y dejarlas apagadas.
    gpio_config_t pumps = {
        .pin_bit_mask =
            (1ULL << FILL_PIN) |
            (1ULL << DRAIN_PIN),

        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&pumps));

    gpio_set_level(FILL_PIN, 0);
    gpio_set_level(DRAIN_PIN, 0);

    gpio_config_t trig = {
        .pin_bit_mask = (1ULL << TRIG_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&trig));
    gpio_set_level(TRIG_PIN, 0);

    gpio_config_t echo = {
        .pin_bit_mask = (1ULL << ECHO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&echo));
}

// ==========================================
// I2C
// ==========================================

static void init_i2c(void)
{
    i2c_config_t cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000
    };

    ESP_ERROR_CHECK(
        i2c_param_config(I2C_PORT, &cfg)
    );

    ESP_ERROR_CHECK(
        i2c_driver_install(
            I2C_PORT,
            I2C_MODE_MASTER,
            0,
            0,
            0
        )
    );
}

static bool probe(uint8_t addr)
{
    i2c_cmd_handle_t cmd =
        i2c_cmd_link_create();

    if (!cmd)
        return false;

    i2c_master_start(cmd);

    i2c_master_write_byte(
        cmd,
        (addr << 1) | I2C_MASTER_WRITE,
        true
    );

    i2c_master_stop(cmd);

    esp_err_t err = i2c_master_cmd_begin(
        I2C_PORT,
        cmd,
        pdMS_TO_TICKS(100)
    );

    i2c_cmd_link_delete(cmd);

    return err == ESP_OK;
}

// ==========================================
// CRC SHT3X
// ==========================================

static uint8_t crc8(const uint8_t *data)
{
    uint8_t crc = 0xFF;

    for (int i = 0; i < 2; i++)
    {
        crc ^= data[i];

        for (int j = 0; j < 8; j++)
        {
            if (crc & 0x80)
                crc = (uint8_t)((crc << 1) ^ 0x31);
            else
                crc = (uint8_t)(crc << 1);
        }
    }

    return crc;
}

// ==========================================
// LECTURA SHT3X INDEPENDIENTE
// ==========================================

static bool read_sht(
    float *temperature,
    float *rh
)
{
    const uint8_t cmd[2] = {0x24, 0x00};
    uint8_t data[6];

    esp_err_t err = i2c_master_write_to_device(
        I2C_PORT,
        sht_addr,
        cmd,
        2,
        pdMS_TO_TICKS(100)
    );

    if (err != ESP_OK)
        return false;

    vTaskDelay(pdMS_TO_TICKS(20));

    err = i2c_master_read_from_device(
        I2C_PORT,
        sht_addr,
        data,
        6,
        pdMS_TO_TICKS(100)
    );

    if (err != ESP_OK)
        return false;

    if (crc8(data) != data[2] ||
        crc8(data + 3) != data[5])
    {
        return false;
    }

    uint16_t raw_t =
        ((uint16_t)data[0] << 8) | data[1];

    uint16_t raw_h =
        ((uint16_t)data[3] << 8) | data[4];

    *temperature =
        -45.0f +
        175.0f * (float)raw_t / 65535.0f;

    *rh =
        100.0f * (float)raw_h / 65535.0f;

    return (
        isfinite(*temperature) &&
        isfinite(*rh) &&
        *temperature > -20.0f &&
        *temperature < 80.0f &&
        *rh >= 0.0f &&
        *rh <= 100.0f
    );
}

// ==========================================
// HC-SR04
// ==========================================

static bool read_echo_us(int64_t *duration)
{
    gpio_set_level(TRIG_PIN, 0);
    esp_rom_delay_us(5);

    int64_t start = esp_timer_get_time();

    while (gpio_get_level(ECHO_PIN))
    {
        if (esp_timer_get_time() - start >
            ECHO_TIMEOUT_US)
        {
            return false;
        }
    }

    gpio_set_level(TRIG_PIN, 1);
    esp_rom_delay_us(10);
    gpio_set_level(TRIG_PIN, 0);

    start = esp_timer_get_time();

    while (!gpio_get_level(ECHO_PIN))
    {
        if (esp_timer_get_time() - start >
            ECHO_TIMEOUT_US)
        {
            return false;
        }
    }

    int64_t rising = esp_timer_get_time();

    while (gpio_get_level(ECHO_PIN))
    {
        if (esp_timer_get_time() - rising >
            ECHO_TIMEOUT_US)
        {
            return false;
        }
    }

    *duration = esp_timer_get_time() - rising;

    return true;
}

// ==========================================
// DISTANCIA CON FILTRO DE MEDIANA
// ==========================================

static bool read_distance(
    float speed,
    float *distance, int64_t *tof
)
{
    int64_t samples[5];
    int valid_count = 0;

    for (int i = 0; i < 5; i++)
    {
        int64_t us = 0;

        if (read_echo_us(&us))
        {
            float d =
                speed * (float)us / 20000.0f;

            if (d >= 2.0f && d <= TANK_HEIGHT_CM + 0.7f)
            {
                samples[valid_count++] = us;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(65));
    }

    if (valid_count < 3)
        return false;

    for (int i = 0; i < valid_count - 1; i++)
    {
        for (int j = i + 1;
             j < valid_count; j++)
        {
            if (samples[j] < samples[i])
            {
                int64_t tmp = samples[i];
                samples[i] = samples[j];
                samples[j] = tmp;
            }
        }
    }

    *tof = samples[valid_count / 2];
    *distance = speed * (float)*tof / 20000.0f;

    return true;
}

// ==========================================
// TAREA DE SENSORES Y CONTROL
// ==========================================

static void control_task(void *arg)
{
    (void)arg;

    while (true)
    {
        float t = 0.0f;
        float h = 0.0f;
        float d = 0.0f;
        int64_t tof = 0;

        // SHT3X: lectura independiente
        bool temperature_valid =
            read_sht(&t, &h);

        // Si falla el SHT3X, usar velocidad
        // aproximada para seguir midiendo nivel.
        float v = temperature_valid
            ? 331.3f + 0.606f * t
            : 343.0f;

        // HC-SR04: lectura independiente
        bool level_valid =
            read_distance(v, &d, &tof);

        xSemaphoreTake(lock, portMAX_DELAY);

        // Actualizar SHT3X independientemente
        sht_ok = temperature_valid;

        if (temperature_valid)
        {
            temp_c = t;
            humidity = h;
            sound_speed = v;
        }
        else
        {
            sound_speed = 343.0f;
        }

        // Actualizar HC-SR04 independientemente
        ultrasonic_ok = level_valid;

        if (level_valid)
        {
            distance_cm = d;
            tof_us = tof;

            level_cm = clampf_local(
                TANK_HEIGHT_CM - d,
                0.0f,
                TANK_HEIGHT_CM
            );

            percent = clampf_local(
                100.0f * level_cm /
                OPERATING_HEIGHT_CM,
                0.0f,
                100.0f
            );

            last_level_us = esp_timer_get_time();
            bad_level_reads = 0;
        }
        else
        {
            bad_level_reads++;
        }

        // ==================================
        // PROTECCION POR SENSOR DE NIVEL
        // ==================================

        if (
            !fault &&
            auto_enabled &&
            bad_level_reads >= MAX_BAD_LEVEL_READS
        )
        {
            latch_fault(
                "HC-SR04 sin lecturas validas"
            );
        }

        // Evitar control con lectura antigua
        if (
            !fault &&
            auto_enabled &&
            (
                last_level_us == 0 ||
                esp_timer_get_time() -
                last_level_us > SENSOR_STALE_US
            )
        )
        {
            latch_fault(
                "Medicion de nivel desactualizada"
            );
        }

        // ==================================
        // TIEMPO MAXIMO DE BOMBA
        // ==================================

        if (
            !fault &&
            pump_state != IDLE &&
            esp_timer_get_time() -
            pump_started_us >=
            (int64_t)MAX_PUMP_SECONDS * 1000000LL
        )
        {
            latch_fault(
                "Tiempo maximo de bomba: 60 s"
            );
            timeout_fault = true;
        }

        // ==================================
        // CONTROL AUTOMATICO
        // ==================================

        if (
            !fault &&
            auto_enabled &&
            ultrasonic_ok &&
            sht_ok
        )
        {
            // Margenes provisionales contra sobrellenado y marcha en seco.
            float effective_target = clampf_local(target_cm,
                DRAIN_GUARD_CM, FILL_GUARD_CM);
            if (level_cm > OPERATING_HEIGHT_CM)
                set_pump(DRAINING);
            else if (pump_state == FILLING)
            {
                if (level_cm >= effective_target || level_cm >= FILL_GUARD_CM)
                    set_pump(IDLE);
            }
            else if (pump_state == DRAINING)
            {
                if (level_cm <= effective_target || level_cm <= DRAIN_GUARD_CM)
                    set_pump(IDLE);
            }
            else if (level_cm <= effective_target - HYST_CM && level_cm < FILL_GUARD_CM)
                set_pump(FILLING);
            else if (level_cm >= effective_target + HYST_CM && level_cm > DRAIN_GUARD_CM)
                set_pump(DRAINING);
        }
        else
        {
            pumps_off();
        }

        // ==================================
        // MONITOR SERIAL
        // ==================================

        if (temperature_valid)
        {
            ESP_LOGI(
                TAG,
                "SHT3X: %.2f C | HR: %.2f %%",
                temp_c,
                humidity
            );
        }
        else
        {
            ESP_LOGW(
                TAG,
                "SHT3X: lectura no valida"
            );
        }

        if (level_valid)
        {
            ESP_LOGI(
                TAG,
                "HC-SR04: distancia %.2f cm | "
                "nivel %.2f cm | %.1f %%",
                distance_cm,
                level_cm,
                percent
            );
        }
        else
        {
            ESP_LOGW(
                TAG,
                "HC-SR04: lectura no valida"
            );
        }

        ESP_LOGI(
            TAG,
            "Objetivo: %.1f cm | "
            "Auto: %s | "
            "Llenado: %s | Drenaje: %s",

            target_cm,
            auto_enabled ? "ON" : "OFF",
            fill_on ? "ON" : "OFF",
            drain_on ? "ON" : "OFF"
        );

        xSemaphoreGive(lock);

        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

// ==========================================
// SERVIDOR WEB: PAGINA PRINCIPAL
// ==========================================

static esp_err_t root_get(httpd_req_t *req)
{
    httpd_resp_set_type(
        req,
        "text/html; charset=utf-8"
    );

    return httpd_resp_send(
        req,
        (const char *)index_html_start,
        index_html_end - index_html_start
    );
}

// ==========================================
// API: ESTADO DEL SISTEMA
// ==========================================

static esp_err_t status_get(httpd_req_t *req)
{
    char json[768];

    xSemaphoreTake(lock, portMAX_DELAY);

    const char *state =
        fault ? "FALLA" :
        !auto_enabled ? "DETENIDO" :
        fill_on ? "LLENANDO" :
        drain_on ? "DRENANDO" :
        (!sht_ok || !ultrasonic_ok) ? "ESPERANDO SENSOR" :
        "ESTABLE";

    snprintf(
        json,
        sizeof(json),

        "{"
        "\"temperature\":%.2f,"
        "\"humidity\":%.2f,"
        "\"speed\":%.2f,"
        "\"distance\":%.2f,"
        "\"level\":%.2f,"
        "\"percent\":%.1f,"
        "\"target\":%.1f,"
        "\"tof_us\":%lld,"
        "\"tank_height\":%.1f,"
        "\"operating_height\":%.1f,"
        "\"target_min\":%.1f,"
        "\"target_max\":%.1f,"
        "\"sensor_ok\":%s,"
        "\"sht_ok\":%s,"
        "\"ultrasonic_ok\":%s,"
        "\"auto\":%s,"
        "\"fill\":%s,"
        "\"drain\":%s,"
        "\"state\":\"%s\","
        "\"can_restart\":%s,"
        "\"fault\":\"%s\""
        "}",

        temp_c,
        humidity,
        sound_speed,
        distance_cm,
        level_cm,
        percent,
        target_cm,
        (long long)tof_us,
        TANK_HEIGHT_CM, OPERATING_HEIGHT_CM, TARGET_MIN_CM, TARGET_MAX_CM,

        (sht_ok && ultrasonic_ok)
            ? "true" : "false",

        sht_ok ? "true" : "false",
        ultrasonic_ok ? "true" : "false",

        auto_enabled ? "true" : "false",
        fill_on ? "true" : "false",
        drain_on ? "true" : "false",

        state,
        (fault && timeout_fault && sht_ok && ultrasonic_ok &&
         last_level_us > 0 && esp_timer_get_time() - last_level_us <= SENSOR_STALE_US) ? "true" : "false",
        fault_reason
    );

    xSemaphoreGive(lock);

    httpd_resp_set_type(
        req,
        "application/json"
    );

    httpd_resp_set_hdr(
        req,
        "Cache-Control",
        "no-store"
    );

    return httpd_resp_sendstr(req, json);
}

// ==========================================
// API: CAMBIAR OBJETIVO
// ==========================================

static esp_err_t target_post(httpd_req_t *req)
{
    char buf[32];

    if (
        req->content_len <= 0 ||
        req->content_len >= sizeof(buf)
    )
    {
        httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Objetivo invalido"
        );

        return ESP_FAIL;
    }

    int n = httpd_req_recv(
        req,
        buf,
        req->content_len
    );

    if (n != req->content_len)
    {
        httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Lectura incompleta"
        );

        return ESP_FAIL;
    }

    buf[n] = '\0';

    char *end = NULL;
    float value = strtof(buf, &end);

    if (
        end == buf ||
        *end != '\0' ||
        !isfinite(value) ||
        value < TARGET_MIN_CM ||
        value > TARGET_MAX_CM
    )
    {
        httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Rango permitido: 3.5 a 18 cm"
        );

        return ESP_FAIL;
    }

    xSemaphoreTake(lock, portMAX_DELAY);

    target_cm = value;
    pumps_off();

    xSemaphoreGive(lock);

    return httpd_resp_sendstr(
        req,
        "Objetivo actualizado"
    );
}

// ==========================================
// API: ACTIVAR AUTOMATICO
// ==========================================

static esp_err_t auto_post(httpd_req_t *req)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    if (
        fault ||
        !sht_ok ||
        !ultrasonic_ok ||
        last_level_us == 0 ||
        esp_timer_get_time() -
        last_level_us > SENSOR_STALE_US
    )
    {
        xSemaphoreGive(lock);

        httpd_resp_send_err(
            req,
            HTTPD_400_BAD_REQUEST,
            "Sensores invalidos o sistema en falla"
        );

        return ESP_FAIL;
    }

    pumps_off();
    auto_enabled = true;

    xSemaphoreGive(lock);

    return httpd_resp_sendstr(
        req,
        "Modo automatico activado"
    );
}

// ==========================================
// API: DETENER BOMBAS
// ==========================================

// Rearme manual exclusivo de la falla por tiempo maximo.
static esp_err_t restart_post(httpd_req_t *req)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (!fault || !timeout_fault || !sht_ok || !ultrasonic_ok ||
        last_level_us == 0 ||
        esp_timer_get_time() - last_level_us > SENSOR_STALE_US)
    {
        xSemaphoreGive(lock);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
            "Rearme no permitido: revise sensores y tipo de falla");
    }
    pumps_off();
    fault = false;
    timeout_fault = false;
    fault_reason[0] = '\0';
    bad_level_reads = 0;
    auto_enabled = true;
    // La tarea de control decide si debe bombear con una nueva medicion.
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "Rearme manual por usuario");
    return httpd_resp_sendstr(req, "Sistema reactivado; control automatico habilitado");
}

static esp_err_t stop_post(httpd_req_t *req)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    auto_enabled = false;
    pumps_off();

    xSemaphoreGive(lock);

    return httpd_resp_sendstr(
        req,
        "Bombas detenidas"
    );
}

// ==========================================
// WIFI ACCESS POINT
// ==========================================

static void init_wifi_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());

    ESP_ERROR_CHECK(
        esp_event_loop_create_default()
    );

    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg =
        WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(
        esp_wifi_init(&cfg)
    );

    wifi_config_t ap = {0};

    snprintf(
        (char *)ap.ap.ssid,
        sizeof(ap.ap.ssid),
        "%s",
        WIFI_SSID
    );

    snprintf(
        (char *)ap.ap.password,
        sizeof(ap.ap.password),
        "%s",
        WIFI_PASSWORD
    );

    ap.ap.ssid_len = strlen(WIFI_SSID);
    ap.ap.channel = 1;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(
        esp_wifi_set_mode(WIFI_MODE_AP)
    );

    ESP_ERROR_CHECK(
        esp_wifi_set_config(
            WIFI_IF_AP,
            &ap
        )
    );

    ESP_ERROR_CHECK(
        esp_wifi_start()
    );

    ESP_LOGI(
        TAG,
        "WiFi: %s | http://192.168.4.1",
        WIFI_SSID
    );
}

// ==========================================
// INICIAR SERVIDOR WEB
// ==========================================

static void start_web(void)
{
    httpd_handle_t server = NULL;

    httpd_config_t config =
        HTTPD_DEFAULT_CONFIG();

    config.max_uri_handlers = 8;

    ESP_ERROR_CHECK(
        httpd_start(&server, &config)
    );

    httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_get
    };

    httpd_uri_t status = {
        .uri = "/api/status",
        .method = HTTP_GET,
        .handler = status_get
    };

    httpd_uri_t target = {
        .uri = "/api/target",
        .method = HTTP_POST,
        .handler = target_post
    };

    httpd_uri_t automatic = {
        .uri = "/api/auto",
        .method = HTTP_POST,
        .handler = auto_post
    };

    httpd_uri_t restart = {
        .uri = "/api/restart",
        .method = HTTP_POST,
        .handler = restart_post
    };

    httpd_uri_t stop = {
        .uri = "/api/stop",
        .method = HTTP_POST,
        .handler = stop_post
    };

    ESP_ERROR_CHECK(
        httpd_register_uri_handler(
            server,
            &root
        )
    );

    ESP_ERROR_CHECK(
        httpd_register_uri_handler(
            server,
            &status
        )
    );

    ESP_ERROR_CHECK(
        httpd_register_uri_handler(
            server,
            &target
        )
    );

    ESP_ERROR_CHECK(
        httpd_register_uri_handler(
            server,
            &automatic
        )
    );

    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &restart));

    ESP_ERROR_CHECK(
        httpd_register_uri_handler(
            server,
            &stop
        )
    );
}

// ==========================================
// APP MAIN
// ==========================================

// ==========================================
// LED RGB INDICADOR DE ENCENDIDO
// ==========================================

static led_strip_handle_t power_led;

static void init_power_led(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_RGB_GPIO,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000,
    };

    esp_err_t err = led_strip_new_rmt_device(
        &strip_config, &rmt_config, &power_led);
    if (err == ESP_OK) {
        err = led_strip_set_pixel(power_led, 0, 0, 50, 0);
    }
    if (err == ESP_OK) {
        err = led_strip_refresh(power_led);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LED RGB: %s", esp_err_to_name(err));
    }
}

void app_main(void)
{
    init_pins();

    lock = xSemaphoreCreateMutex();
    configASSERT(lock != NULL);

    esp_err_t nvs = nvs_flash_init();

    if (
        nvs == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs == ESP_ERR_NVS_NEW_VERSION_FOUND
    )
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs = nvs_flash_init();
    }

    ESP_ERROR_CHECK(nvs);

    init_i2c();

    if (probe(0x44))
    {
        sht_addr = 0x44;
        sht_detected = true;
    }
    else if (probe(0x45))
    {
        sht_addr = 0x45;
        sht_detected = true;
    }

    if (sht_detected)
    {
        ESP_LOGI(
            TAG,
            "SHT3X detectado en 0x%02X",
            sht_addr
        );
    }
    else
    {
        ESP_LOGE(
            TAG,
            "SHT3X no detectado en 0x44 ni 0x45"
        );
    }

    init_wifi_ap();
    start_web();

    BaseType_t created = xTaskCreate(
        control_task,
        "control_task",
        6144,
        NULL,
        5,
        NULL
    );

    configASSERT(created == pdPASS);

    // Indicador verde: inicializacion completada.
    init_power_led();

    ESP_LOGI(
        TAG,
        "Sistema iniciado. Bombas apagadas."
    );
}
