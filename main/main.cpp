#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "MPU6050.h"
#include "iot_servo.h"

static const char *TAG_GYRO  = "GYRO";
static const char *TAG_SERVO = "SERVO";
static const char *TAG_MAIN  = "MAIN";

// ── Configuración de ángulos (ajusta estos valores en pruebas) ──
#define ANGULO_CENTRO     90.0f   // Posición neutral de todos los servos
#define ANGULO_PASO       20.0f   // Cuánto avanza el servo1 desde el centro
#define ANGULO_SUBE       30.0f   // Cuánto sube el servo2 desde el centro
#define DELAY_PASO_MS     300     // Duración de cada fase del paso
#define DELAY_SERVO_MS    10      // Delay entre actualizaciones de servo

// ── Pines de los 8 servos ──
// Servo1 = adelante/atrás   Servo2 = sube/baja
#define PIN_TI_S1   GPIO_NUM_13   // Trasera izquierda - adelante/atrás
#define PIN_TI_S2   GPIO_NUM_12   // Trasera izquierda - sube/baja
#define PIN_DI_S1   GPIO_NUM_14   // Delantera izquierda - adelante/atrás
#define PIN_DI_S2   GPIO_NUM_27   // Delantera izquierda - sube/baja
#define PIN_TD_S1   GPIO_NUM_26   // Trasera derecha - adelante/atrás
#define PIN_TD_S2   GPIO_NUM_25   // Trasera derecha - sube/baja
#define PIN_DD_S1   GPIO_NUM_33   // Delantera derecha - adelante/atrás
#define PIN_DD_S2   GPIO_NUM_32   // Delantera derecha - sube/baja

// Canales LEDC
#define CH_TI_S1    LEDC_CHANNEL_0
#define CH_TI_S2    LEDC_CHANNEL_1
#define CH_DI_S1    LEDC_CHANNEL_2
#define CH_DI_S2    LEDC_CHANNEL_3
#define CH_TD_S1    LEDC_CHANNEL_4
#define CH_TD_S2    LEDC_CHANNEL_5
#define CH_DD_S1    LEDC_CHANNEL_6
#define CH_DD_S2    LEDC_CHANNEL_7

// ── Giroscopio ──
#define GYRO_SCALE  131.0f
#define CAL_SAMPLES 1500
#define WINDOW_SIZE 10
#define DEAD_ZONE   0.15f

static MPU6050  mpu;
static float    gz_offset    = 0.0f;
static float    angle_z      = 0.0f;
static float    gyro_window[WINDOW_SIZE] = {0};
static int      window_index = 0;
static float    window_sum   = 0.0f;
static uint64_t last_time    = 0;
static SemaphoreHandle_t angle_mutex;

// ────────────────────────────────────────────
//  GIROSCOPIO
// ────────────────────────────────────────────
void gyro_init(void)
{
    I2Cdev::initialize();
    vTaskDelay(pdMS_TO_TICKS(500));
    mpu.initialize(400000);
    ESP_LOGI(TAG_GYRO, "Device ID: 0x%02X", mpu.getDeviceID());

    ESP_LOGI(TAG_GYRO, "Calibrando... NO MUEVAS EL SENSOR");
    for (int i = 0; i < CAL_SAMPLES; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        gz_offset += gz;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    gz_offset /= CAL_SAMPLES;
    ESP_LOGI(TAG_GYRO, "Offset Z: %.4f — Listo!", gz_offset);
    last_time = esp_timer_get_time();
}

float gyro_get_angle_z(void)
{
    float angulo = 0.0f;
    if (xSemaphoreTake(angle_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        angulo = angle_z;
        xSemaphoreGive(angle_mutex);
    }
    return angulo;
}

void gyro_reset_angle(void)
{
    if (xSemaphoreTake(angle_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        angle_z = 0.0f;
        xSemaphoreGive(angle_mutex);
    }
}

void gyro_task(void *pvParameters)
{
    while (1) {
        int16_t ax, ay, az, gx, gy, gz;
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

        float gz_dps = ((float)gz - gz_offset) / GYRO_SCALE;

        window_sum -= gyro_window[window_index];
        gyro_window[window_index] = gz_dps;
        window_sum += gyro_window[window_index];
        window_index = (window_index + 1) % WINDOW_SIZE;
        float gz_filtrado = window_sum / WINDOW_SIZE;

        if (fabs(gz_filtrado) < DEAD_ZONE) gz_filtrado = 0.0f;

        uint64_t now = esp_timer_get_time();
        float dt = (float)(now - last_time) / 1000000.0f;
        last_time = now;

        if (xSemaphoreTake(angle_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            angle_z += gz_filtrado * dt;
            if (angle_z >  180.0f) angle_z -= 360.0f;
            if (angle_z < -180.0f) angle_z += 360.0f;
            xSemaphoreGive(angle_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ────────────────────────────────────────────
//  SERVOS
// ────────────────────────────────────────────
void servo_init(void)
{
    servo_config_t config = {
        .max_angle    = 180,
        .min_width_us = 500,
        .max_width_us = 2500,
        .freq         = 50,
        .timer_number = LEDC_TIMER_0,
        .channels = {
            .servo_pin = {
                PIN_TI_S1, PIN_TI_S2,
                PIN_DI_S1, PIN_DI_S2,
                PIN_TD_S1, PIN_TD_S2,
                PIN_DD_S1, PIN_DD_S2
            },
            .ch = {
                CH_TI_S1, CH_TI_S2,
                CH_DI_S1, CH_DI_S2,
                CH_TD_S1, CH_TD_S2,
                CH_DD_S1, CH_DD_S2
            },
        },
        .channel_number = 8,
    };
    iot_servo_init(LEDC_LOW_SPEED_MODE, &config);
    ESP_LOGI(TAG_SERVO, "8 servos inicializados");
}

// Lleva todos los servos al centro
void servo_posicion_inicial(void)
{
    for (int ch = 0; ch < 8; ch++) {
        iot_servo_write_angle(LEDC_LOW_SPEED_MODE, ch, ANGULO_CENTRO);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGI(TAG_SERVO, "Posicion inicial OK");
}

// Mover una pata completa: sube+avanza → baja → empuja
void mover_pata(ledc_channel_t ch_s1, ledc_channel_t ch_s2, float direccion)
{
    float angulo_paso = ANGULO_CENTRO + (ANGULO_PASO * direccion);
    float angulo_sube = ANGULO_CENTRO - ANGULO_SUBE;

    // Fase 1: sube y avanza al mismo tiempo
    iot_servo_write_angle(LEDC_LOW_SPEED_MODE, ch_s1, angulo_paso);
    iot_servo_write_angle(LEDC_LOW_SPEED_MODE, ch_s2, angulo_sube);
    vTaskDelay(pdMS_TO_TICKS(DELAY_PASO_MS));

    // Fase 2: baja la pata primero
    iot_servo_write_angle(LEDC_LOW_SPEED_MODE, ch_s2, ANGULO_CENTRO);
    vTaskDelay(pdMS_TO_TICKS(DELAY_PASO_MS));

    // Fase 3: empuja el cuerpo regresando al centro
    iot_servo_write_angle(LEDC_LOW_SPEED_MODE, ch_s1, ANGULO_CENTRO);
    vTaskDelay(pdMS_TO_TICKS(DELAY_PASO_MS));
}

void caminar_task(void *pvParameters)
{
    // Secuencia: TI → DI → TD → DD
    while (1) {
        ESP_LOGI(TAG_SERVO, "Paso: Trasera Izquierda");
        mover_pata(CH_TI_S1, CH_TI_S2, 1.0f);

        ESP_LOGI(TAG_SERVO, "Paso: Delantera Izquierda");
        mover_pata(CH_DI_S1, CH_DI_S2, 1.0f);

        ESP_LOGI(TAG_SERVO, "Paso: Trasera Derecha");
        mover_pata(CH_TD_S1, CH_TD_S2, 1.0f);

        ESP_LOGI(TAG_SERVO, "Paso: Delantera Derecha");
        mover_pata(CH_DD_S1, CH_DD_S2, 1.0f);
    }
}

// ────────────────────────────────────────────
//  MAIN
// ────────────────────────────────────────────
extern "C" void app_main(void)
{
    ESP_LOGI(TAG_MAIN, "Iniciando sistema...");

    angle_mutex = xSemaphoreCreateMutex();

    gyro_init();
    servo_init();
    servo_posicion_inicial();

    xTaskCreatePinnedToCore(gyro_task,   "gyro_task",   4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(caminar_task, "caminar_task", 4096, NULL, 4, NULL, 1);

    ESP_LOGI(TAG_MAIN, "Sistema listo");
}