/*
 * Spider Robot — ESP-IDF port
 * Lógica de movimiento adaptada de SunFounder/RegisHsu Arduino Crawling Robot
 * Mantiene los pines y estructura LEDC del proyecto ESP-IDF original.
 *
 * Mapeo de conceptos Arduino → ESP-IDF:
 *   servo[leg][joint]  → angulo_objetivo[leg * 3 + joint]
 *   set_site()         → set_site_esp()
 *   wait_all_reach()   → esperar_movimiento()
 *   FlexiTimer2 ISR    → servo_service_task() (FreeRTOS, 50 Hz)
 *
 * Piernas (legs):
 *   0 = PIZ  (Pata Izquierda delantera)  — servo_pin[leg][0]=cadera, [1]=hombro, [2]=rodilla
 *   1 = PID  (Pata Izquierda trasera)
 *   2 = PDD  (Pata Derecha  delantera)
 *   3 = PDT  (Pata Derecha  trasera)
 *
 * Joint index:
 *   0 = cadera (gamma en cartesian_to_polar → yaw del hombro)
 *   1 = hombro (alpha)
 *   2 = rodilla (beta)
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "iot_servo.h"
#include "esp_task_wdt.h"

static const char *TAG = "SPIDER";

/* ─────────────────────────────────────────────────────────────────────────────
 * Pines GPIO (sin cambios respecto al código original)
 * ───────────────────────────────────────────────────────────────────────────*/
#define SERVO_PIZ_HOMBRO_PIN GPIO_NUM_13
#define SERVO_PID_HOMBRO_PIN GPIO_NUM_12
#define SERVO_PDD_HOMBRO_PIN GPIO_NUM_14
#define SERVO_PDT_HOMBRO_PIN GPIO_NUM_27

#define SERVO_PIZ_RODILLA_PIN GPIO_NUM_26
#define SERVO_PID_RODILLA_PIN GPIO_NUM_25
#define SERVO_PDD_RODILLA_PIN GPIO_NUM_33
#define SERVO_PDT_RODILLA_PIN GPIO_NUM_32

#define SERVO_PIZ_CADERA_PIN GPIO_NUM_4
#define SERVO_PID_CADERA_PIN GPIO_NUM_5
#define SERVO_PDD_CADERA_PIN GPIO_NUM_18
#define SERVO_PDT_CADERA_PIN GPIO_NUM_19

/* ─────────────────────────────────────────────────────────────────────────────
 * Índices flat 0-11:  leg*3+0=cadera, leg*3+1=hombro, leg*3+2=rodilla
 * leg 0=PIZ  1=PID  2=PDD  3=PDT
 * ───────────────────────────────────────────────────────────────────────────*/
#define IDX(leg, joint) ((leg) * 3 + (joint))
#define NUM_SERVOS 12

typedef struct
{
    ledc_mode_t mode;
    uint8_t ch;
} ledc_map_t;
static const ledc_map_t LEDC_MAP[NUM_SERVOS] = {
    {LEDC_LOW_SPEED_MODE, 0},  // PIZ cadera
    {LEDC_LOW_SPEED_MODE, 1},  // PIZ hombro
    {LEDC_LOW_SPEED_MODE, 2},  // PIZ rodilla
    {LEDC_LOW_SPEED_MODE, 3},  // PID cadera
    {LEDC_LOW_SPEED_MODE, 4},  // PID hombro
    {LEDC_LOW_SPEED_MODE, 5},  // PID rodilla
    {LEDC_LOW_SPEED_MODE, 6},  // PDD cadera
    {LEDC_LOW_SPEED_MODE, 7},  // PDD hombro
    {LEDC_HIGH_SPEED_MODE, 0}, // PDD rodilla
    {LEDC_HIGH_SPEED_MODE, 1}, // PDT cadera
    {LEDC_HIGH_SPEED_MODE, 2}, // PDT hombro
    {LEDC_HIGH_SPEED_MODE, 3}, // PDT rodilla
};

/* ─────────────────────────────────────────────────────────────────────────────
 * Geometría del robot (igual que Arduino, en mm)
 * ───────────────────────────────────────────────────────────────────────────*/
static const float length_a = 55.0f;
static const float length_b = 77.5f;
static const float length_c = 27.5f;
static const float length_side = 71.0f;
static const float z_absolute = -28.0f;

/* ─────────────────────────────────────────────────────────────────────────────
 * Constantes de movimiento
 * ───────────────────────────────────────────────────────────────────────────*/
static const float z_default = -60.0f;
static const float z_up = 0.0f;
static const float z_boot = -28.0f; // = z_absolute

static const float x_default = 62.0f;
static const float x_offset = 20.0f;
static const float y_start = 0.0f;
static const float y_step = 40.0f;

static const float spot_turn_speed = 4.0f;
static const float leg_move_speed = 12.0f;
static const float body_move_speed = 6.0f;
static const float stand_seat_speed = 1.0f;

static const float KEEP = 255.0f;
static const float pi = 3.1415926f;

/* Constantes de giro (precalculadas, igual que Arduino) */
static float temp_a, temp_b_turn, temp_c_turn, temp_alpha;
static float turn_x1, turn_y1, turn_x0, turn_y0;

/* ─────────────────────────────────────────────────────────────────────────────
 * Estado global de movimiento
 *   site_now[4][3]    — posición cartesiana actual de cada extremo de pata
 *   site_expect[4][3] — posición objetivo
 *   temp_speed[4][3]  — velocidad por eje (calculada en set_site_esp)
 *   move_speed        — velocidad de movimiento (cambia por función)
 * ───────────────────────────────────────────────────────────────────────────*/
static volatile float site_now[4][3];
static volatile float site_expect[4][3];
static float temp_speed[4][3];
static float move_speed = 1.0f;

#define SERVO_STEP_MS 20

// Offsets de calibración — ajusta estos valores hasta que queden bien
static const float cadera_offset[4] = {
    0.0f,  // PIZ — no tocar
    0.0f,  // PID — no tocar
    -20.0f, // PDD — ajusta hasta que quede bien
    -50.0f // PDT — ajusta hasta que quede bien
};

/* ─────────────────────────────────────────────────────────────────────────────
 * Cinemática inversa: cartesiano → polar → ángulos de servo
 * (Traducción directa del Arduino)
 * ───────────────────────────────────────────────────────────────────────────*/
static void cartesian_to_polar(float *alpha, float *beta, float *gamma,
                               float x, float y, float z)
{
    float v, w;
    w = (x >= 0.0f ? 1.0f : -1.0f) * sqrtf(x * x + y * y);
    v = w - length_c;
    *alpha = atan2f(z, v) + acosf(
                                (length_a * length_a - length_b * length_b + v * v + z * z) / (2.0f * length_a * sqrtf(v * v + z * z)));
    *beta = acosf(
        (length_a * length_a + length_b * length_b - v * v - z * z) / (2.0f * length_a * length_b));
    *gamma = (w >= 0.0f) ? atan2f(y, x) : atan2f(-y, -x);

    *alpha = *alpha / pi * 180.0f;
    *beta = *beta / pi * 180.0f;
    *gamma = *gamma / pi * 180.0f;
}

static void polar_to_servo(int leg, float alpha, float beta, float gamma)
{
    float a = alpha, b = beta, g = gamma;

    if (leg == 0)
    { // PIZ
        a = 90.0f - alpha;
        b = beta;
        g = gamma + 90.0f;
    }
    else if (leg == 1)
    { // PID
        a = alpha + 90.0f;
        b = 180.0f - beta;
        g = 90.0f - gamma;
    }
    else if (leg == 2)
    { // PDD
        a = 90.0f - alpha;
        b = beta;
        g = 90.0f - gamma; // era: 90.0f - gamma  → swap con PDT
    }
    else if (leg == 3)
    { // PDT
        a = alpha + 90.0f;
        b = 180.0f - beta;
        g = 90.0f + gamma; // era: 90.0f + gamma  → swap con PDD
    }

    g += cadera_offset[leg];

    g = fmaxf(0.0f, fminf(180.0f, g)); // clamp entre 0 y 180
    a = fmaxf(0.0f, fminf(180.0f, a)); // por si acaso también hombro
    b = fmaxf(0.0f, fminf(180.0f, b));

    // joint 0 = cadera (gamma), joint 1 = hombro (alpha), joint 2 = rodilla (beta)
    iot_servo_write_angle(LEDC_MAP[IDX(leg, 0)].mode, LEDC_MAP[IDX(leg, 0)].ch, g);
    iot_servo_write_angle(LEDC_MAP[IDX(leg, 1)].mode, LEDC_MAP[IDX(leg, 1)].ch, a);
    iot_servo_write_angle(LEDC_MAP[IDX(leg, 2)].mode, LEDC_MAP[IDX(leg, 2)].ch, b);
}

/* ─────────────────────────────────────────────────────────────────────────────
 * Tarea servo_service — 50 Hz (reemplaza FlexiTimer2 ISR del Arduino)
 * ───────────────────────────────────────────────────────────────────────────*/
static void servo_service_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    float alpha, beta, gamma;
    int log_counter = 0;

    while (1)
    {
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                float diff = site_expect[i][j] - site_now[i][j];
                if (fabsf(diff) >= fabsf(temp_speed[i][j]))
                    site_now[i][j] += temp_speed[i][j];
                else
                    site_now[i][j] = site_expect[i][j];
            }
            
            cartesian_to_polar(&alpha, &beta, &gamma,
                               site_now[i][0], site_now[i][1], site_now[i][2]);
            polar_to_servo(i, alpha, beta, gamma);
        }

        if (++log_counter >= 50)
        {
            log_counter = 0;
            ESP_LOGI(TAG, "Leg2 site_now: x=%.1f y=%.1f z=%.1f | expect: x=%.1f y=%.1f z=%.1f",
                     site_now[2][0], site_now[2][1], site_now[2][2],
                     site_expect[2][0], site_expect[2][1], site_expect[2][2]);
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SERVO_STEP_MS));
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * set_site_esp — equivalente a set_site() del Arduino
 * ───────────────────────────────────────────────────────────────────────────*/
static void set_site_esp(int leg, float x, float y, float z)
{
    float lx = 0, ly = 0, lz = 0;
    if (x != KEEP)
        lx = x - site_now[leg][0];
    if (y != KEEP)
        ly = y - site_now[leg][1];
    if (z != KEEP)
        lz = z - site_now[leg][2];

    float length = sqrtf(lx * lx + ly * ly + lz * lz);
    if (length < 0.001f)
        length = 0.001f; // evitar división por cero

    temp_speed[leg][0] = lx / length * move_speed;
    temp_speed[leg][1] = ly / length * move_speed;
    temp_speed[leg][2] = lz / length * move_speed;

    if (x != KEEP)
        site_expect[leg][0] = x;
    if (y != KEEP)
        site_expect[leg][1] = y;
    if (z != KEEP)
        site_expect[leg][2] = z;
}

/* ─────────────────────────────────────────────────────────────────────────────
 * Funciones de espera — equivalentes a wait_reach / wait_all_reach
 * ───────────────────────────────────────────────────────────────────────────*/
static void wait_reach(int leg)
{
    while (1)
    {
        if (fabsf(site_now[leg][0] - site_expect[leg][0]) < 0.1f &&
            fabsf(site_now[leg][1] - site_expect[leg][1]) < 0.1f &&
            fabsf(site_now[leg][2] - site_expect[leg][2]) < 0.1f)
            break;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

static void wait_all_reach(void)
{
    for (int i = 0; i < 4; i++)
        wait_reach(i);
}

/* ─────────────────────────────────────────────────────────────────────────────
 * Movimientos básicos del cuerpo
 * ───────────────────────────────────────────────────────────────────────────*/
static void body_left(int i)
{
    set_site_esp(0, site_now[0][0] + i, KEEP, KEEP);
    set_site_esp(1, site_now[1][0] + i, KEEP, KEEP);
    set_site_esp(2, site_now[2][0] - i, KEEP, KEEP);
    set_site_esp(3, site_now[3][0] - i, KEEP, KEEP);
    wait_all_reach();
}

static void body_right(int i)
{
    set_site_esp(0, site_now[0][0] - i, KEEP, KEEP);
    set_site_esp(1, site_now[1][0] - i, KEEP, KEEP);
    set_site_esp(2, site_now[2][0] + i, KEEP, KEEP);
    set_site_esp(3, site_now[3][0] + i, KEEP, KEEP);
    wait_all_reach();
}

/* ─────────────────────────────────────────────────────────────────────────────
 * sit / stand
 * ───────────────────────────────────────────────────────────────────────────*/
static void sit(void)
{
    ESP_LOGI(TAG, "sit");
    move_speed = stand_seat_speed;
    for (int leg = 0; leg < 4; leg++)
        set_site_esp(leg, KEEP, KEEP, z_boot);
    wait_all_reach();
}

static void stand(void)
{
    ESP_LOGI(TAG, "stand");
    move_speed = stand_seat_speed;
    for (int leg = 0; leg < 4; leg++)
        set_site_esp(leg, KEEP, KEEP, z_default);
    wait_all_reach();
}

/* ─────────────────────────────────────────────────────────────────────────────
 * step_forward
 * ───────────────────────────────────────────────────────────────────────────*/
static void step_forward(unsigned int step)
{
    ESP_LOGI(TAG, "step_forward(%d)", step);
    move_speed = leg_move_speed;
    while (step-- > 0)
    {
        if (site_now[2][1] == y_start)
        {
            // leg 2 & 1 move
            set_site_esp(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(2, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(2, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site_esp(0, x_default + x_offset, y_start, z_default);
            set_site_esp(1, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site_esp(2, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();
            move_speed = leg_move_speed;

            set_site_esp(1, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(1, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
        else
        {
            // leg 0 & 3 move
            set_site_esp(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site_esp(0, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(1, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(2, x_default + x_offset, y_start, z_default);
            set_site_esp(3, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();
            move_speed = leg_move_speed;

            set_site_esp(3, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * step_back
 * ───────────────────────────────────────────────────────────────────────────*/
static void step_back(unsigned int step)
{
    ESP_LOGI(TAG, "step_back(%d)", step);
    move_speed = leg_move_speed;
    while (step-- > 0)
    {
        if (site_now[3][1] == y_start)
        {
            // leg 3 & 0 move
            set_site_esp(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(3, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(3, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site_esp(0, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site_esp(1, x_default + x_offset, y_start, z_default);
            set_site_esp(2, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();
            move_speed = leg_move_speed;

            set_site_esp(0, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
        else
        {
            // leg 1 & 2 move
            set_site_esp(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(1, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(1, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site_esp(0, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(1, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(2, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site_esp(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
            move_speed = leg_move_speed;

            set_site_esp(2, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site_esp(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(2, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * turn_left
 * ───────────────────────────────────────────────────────────────────────────*/
static void turn_left(unsigned int step)
{
    ESP_LOGI(TAG, "turn_left(%d)", step);
    move_speed = spot_turn_speed;
    while (step-- > 0)
    {
        if (site_now[3][1] == y_start)
        {
            set_site_esp(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(1, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(2, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(3, turn_x0 + x_offset, turn_y0, z_up);
            wait_all_reach();

            set_site_esp(3, turn_x0 + x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(1, turn_x0 + x_offset, turn_y0, z_default);
            set_site_esp(2, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(3, turn_x0 - x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(1, turn_x0 + x_offset, turn_y0, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start, z_default);
            set_site_esp(1, x_default + x_offset, y_start, z_up);
            set_site_esp(2, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();
            set_site_esp(1, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
        else
        {
            set_site_esp(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, turn_x0 + x_offset, turn_y0, z_up);
            set_site_esp(1, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(2, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(3, turn_x1 - x_offset, turn_y1, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x0 + x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(1, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(2, turn_x0 + x_offset, turn_y0, z_default);
            set_site_esp(3, turn_x1 + x_offset, turn_y1, z_default);
            wait_all_reach();

            set_site_esp(2, turn_x0 + x_offset, turn_y0, z_up);
            wait_all_reach();
            set_site_esp(0, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(1, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(2, x_default + x_offset, y_start, z_up);
            set_site_esp(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
            set_site_esp(2, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * turn_right
 * ───────────────────────────────────────────────────────────────────────────*/
static void turn_right(unsigned int step)
{
    ESP_LOGI(TAG, "turn_right(%d)", step);
    move_speed = spot_turn_speed;
    while (step-- > 0)
    {
        if (site_now[2][1] == y_start)
        {
            set_site_esp(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(1, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(2, turn_x0 + x_offset, turn_y0, z_up);
            set_site_esp(3, turn_x1 + x_offset, turn_y1, z_default);
            wait_all_reach();

            set_site_esp(2, turn_x0 + x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x0 + x_offset, turn_y0, z_default);
            set_site_esp(1, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(2, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(3, turn_x1 - x_offset, turn_y1, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x0 + x_offset, turn_y0, z_up);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start, z_up);
            set_site_esp(1, x_default + x_offset, y_start, z_default);
            set_site_esp(2, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();
            set_site_esp(0, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
        else
        {
            set_site_esp(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(0, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(1, turn_x0 + x_offset, turn_y0, z_up);
            set_site_esp(2, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(3, turn_x0 - x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(1, turn_x0 + x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(0, turn_x1 - x_offset, turn_y1, z_default);
            set_site_esp(1, turn_x0 - x_offset, turn_y0, z_default);
            set_site_esp(2, turn_x1 + x_offset, turn_y1, z_default);
            set_site_esp(3, turn_x0 + x_offset, turn_y0, z_default);
            wait_all_reach();

            set_site_esp(3, turn_x0 + x_offset, turn_y0, z_up);
            wait_all_reach();
            set_site_esp(0, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(1, x_default - x_offset, y_start + y_step, z_default);
            set_site_esp(2, x_default + x_offset, y_start, z_default);
            set_site_esp(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site_esp(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * hand_wave  (usa pierna 2=PDD  o  0=PIZ según posición actual)
 * ───────────────────────────────────────────────────────────────────────────*/
static void hand_wave(int i)
{
    ESP_LOGI(TAG, "hand_wave(%d)", i);
    float x_tmp, y_tmp, z_tmp;
    move_speed = 1.0f;

    if (site_now[3][1] == y_start)
    {
        body_right(15);
        x_tmp = site_now[2][0];
        y_tmp = site_now[2][1];
        z_tmp = site_now[2][2];
        move_speed = body_move_speed;
        for (int j = 0; j < i; j++)
        {
            set_site_esp(2, turn_x1, turn_y1, 50.0f);
            wait_all_reach();
            set_site_esp(2, turn_x0, turn_y0, 50.0f);
            wait_all_reach();
        }
        set_site_esp(2, x_tmp, y_tmp, z_tmp);
        wait_all_reach();
        move_speed = 1.0f;
        body_left(15);
    }
    else
    {
        body_left(15);
        x_tmp = site_now[0][0];
        y_tmp = site_now[0][1];
        z_tmp = site_now[0][2];
        move_speed = body_move_speed;
        for (int j = 0; j < i; j++)
        {
            set_site_esp(0, turn_x1, turn_y1, 50.0f);
            wait_all_reach();
            set_site_esp(0, turn_x0, turn_y0, 50.0f);
            wait_all_reach();
        }
        set_site_esp(0, x_tmp, y_tmp, z_tmp);
        wait_all_reach();
        move_speed = 1.0f;
        body_right(15);
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * hand_shake
 * ───────────────────────────────────────────────────────────────────────────*/
static void hand_shake(int i)
{
    ESP_LOGI(TAG, "hand_shake(%d)", i);
    float x_tmp, y_tmp, z_tmp;
    move_speed = 1.0f;

    if (site_now[3][1] == y_start)
    {
        body_right(15);
        x_tmp = site_now[2][0];
        y_tmp = site_now[2][1];
        z_tmp = site_now[2][2];
        move_speed = body_move_speed;
        for (int j = 0; j < i; j++)
        {
            set_site_esp(2, x_default - 30, y_start + 2 * y_step, 55.0f);
            wait_all_reach();
            set_site_esp(2, x_default - 30, y_start + 2 * y_step, 10.0f);
            wait_all_reach();
        }
        set_site_esp(2, x_tmp, y_tmp, z_tmp);
        wait_all_reach();
        move_speed = 1.0f;
        body_left(15);
    }
    else
    {
        body_left(15);
        x_tmp = site_now[0][0];
        y_tmp = site_now[0][1];
        z_tmp = site_now[0][2];
        move_speed = body_move_speed;
        for (int j = 0; j < i; j++)
        {
            set_site_esp(0, x_default - 30, y_start + 2 * y_step, 55.0f);
            wait_all_reach();
            set_site_esp(0, x_default - 30, y_start + 2 * y_step, 10.0f);
            wait_all_reach();
        }
        set_site_esp(0, x_tmp, y_tmp, z_tmp);
        wait_all_reach();
        move_speed = 1.0f;
        body_right(15);
    }
}

/* ─────────────────────────────────────────────────────────────────────────────
 * Inicialización de servos (sin cambios en pines ni LEDC_MAP)
 * ───────────────────────────────────────────────────────────────────────────*/
static esp_err_t init_servos(void)
{
    // Low speed: índices 0-7
    servo_config_t cfg_low = {};
    cfg_low.max_angle = 180;
    cfg_low.min_width_us = 500;
    cfg_low.max_width_us = 2500;
    cfg_low.freq = 50;
    cfg_low.timer_number = LEDC_TIMER_0;
    cfg_low.channel_number = 8;

    cfg_low.channels.servo_pin[0] = SERVO_PIZ_CADERA_PIN;
    cfg_low.channels.servo_pin[1] = SERVO_PIZ_HOMBRO_PIN;
    cfg_low.channels.servo_pin[2] = SERVO_PIZ_RODILLA_PIN;
    cfg_low.channels.servo_pin[3] = SERVO_PID_CADERA_PIN;
    cfg_low.channels.servo_pin[4] = SERVO_PID_HOMBRO_PIN;
    cfg_low.channels.servo_pin[5] = SERVO_PID_RODILLA_PIN;
    cfg_low.channels.servo_pin[6] = SERVO_PDD_CADERA_PIN;
    cfg_low.channels.servo_pin[7] = SERVO_PDD_HOMBRO_PIN;

    cfg_low.channels.ch[0] = LEDC_CHANNEL_0;
    cfg_low.channels.ch[1] = LEDC_CHANNEL_1;
    cfg_low.channels.ch[2] = LEDC_CHANNEL_2;
    cfg_low.channels.ch[3] = LEDC_CHANNEL_3;
    cfg_low.channels.ch[4] = LEDC_CHANNEL_4;
    cfg_low.channels.ch[5] = LEDC_CHANNEL_5;
    cfg_low.channels.ch[6] = LEDC_CHANNEL_6;
    cfg_low.channels.ch[7] = LEDC_CHANNEL_7;

    esp_err_t ret = iot_servo_init(LEDC_LOW_SPEED_MODE, &cfg_low);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Fallo low speed: %s", esp_err_to_name(ret));
        return ret;
    }

    // High speed: índices 8-11
    servo_config_t cfg_high = {};
    cfg_high.max_angle = 180;
    cfg_high.min_width_us = 500;
    cfg_high.max_width_us = 2500;
    cfg_high.freq = 50;
    cfg_high.timer_number = LEDC_TIMER_1;
    cfg_high.channel_number = 4;

    cfg_high.channels.servo_pin[0] = SERVO_PDD_RODILLA_PIN;
    cfg_high.channels.servo_pin[1] = SERVO_PDT_CADERA_PIN;
    cfg_high.channels.servo_pin[2] = SERVO_PDT_HOMBRO_PIN;
    cfg_high.channels.servo_pin[3] = SERVO_PDT_RODILLA_PIN;

    cfg_high.channels.ch[0] = LEDC_CHANNEL_0;
    cfg_high.channels.ch[1] = LEDC_CHANNEL_1;
    cfg_high.channels.ch[2] = LEDC_CHANNEL_2;
    cfg_high.channels.ch[3] = LEDC_CHANNEL_3;

    ret = iot_servo_init(LEDC_HIGH_SPEED_MODE, &cfg_high);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Fallo high speed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "12 servos inicializados (8 low + 4 high speed).");
    return ESP_OK;
}

/* ─────────────────────────────────────────────────────────────────────────────
 * app_main — replica el loop() del Arduino
 * ───────────────────────────────────────────────────────────────────────────*/
extern "C" void app_main(void)
{
    esp_task_wdt_delete(xTaskGetCurrentTaskHandle());
    // ── Precalcular constantes de giro (igual que en el Arduino) ─────────────
    temp_a = sqrtf(powf(2 * x_default + length_side, 2) + powf(y_step, 2));
    temp_b_turn = 2 * (y_start + y_step) + length_side;
    temp_c_turn = sqrtf(powf(2 * x_default + length_side, 2) + powf(2 * y_start + y_step + length_side, 2));
    temp_alpha = acosf((powf(temp_a, 2) + powf(temp_b_turn, 2) - powf(temp_c_turn, 2)) / (2 * temp_a * temp_b_turn));
    turn_x1 = (temp_a - length_side) / 2;
    turn_y1 = y_start + y_step / 2;
    turn_x0 = turn_x1 - temp_b_turn * cosf(temp_alpha);
    turn_y0 = temp_b_turn * sinf(temp_alpha) - turn_y1 - length_side;

    // ── Inicializar servos ────────────────────────────────────────────────────
    if (init_servos() != ESP_OK)
        return;

    // ── Posición de arranque (equivalente al setup() del Arduino) ─────────────
    site_expect[0][0] = x_default - x_offset;
    site_expect[0][1] = y_start + y_step;
    site_expect[0][2] = z_boot;
    site_expect[1][0] = x_default - x_offset;
    site_expect[1][1] = y_start + y_step;
    site_expect[1][2] = z_boot;
    site_expect[2][0] = x_default + x_offset;
    site_expect[2][1] = y_start;
    site_expect[2][2] = z_boot;
    site_expect[3][0] = x_default + x_offset;
    site_expect[3][1] = y_start;
    site_expect[3][2] = z_boot;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++)
            site_now[i][j] = site_expect[i][j];

    // ── Arrancar tarea de servicio (reemplaza FlexiTimer2) ───────────────────
    xTaskCreatePinnedToCore(servo_service_task, "servo_service", 8192, NULL, 10, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(TAG, "Spider robot listo.");

    // ── Loop principal (equivalente al loop() del Arduino) ───────────────────

    stand();
    vTaskDelay(pdMS_TO_TICKS(2000));

    while (1)
    {
            step_forward(1);  
    }
}