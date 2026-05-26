#include "servo.h"
#include <math.h>
#include <stdlib.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"

static const char *TAG = "SERVO";

// ── Estructura interna ────────────────────────────────────────────────────────
struct servo_dev_t {
    servo_config_t cfg;
    float          current_angle;   // último ángulo enviado
};

// ── Helpers internos ──────────────────────────────────────────────────────────

/** Clamp de un float entre [lo, hi] */
static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/** Convierte ángulo → pulso µs (interpolación lineal) */
static uint32_t angle_to_us(const struct servo_dev_t *dev, float angle)
{
    float t  = (angle - dev->cfg.angle_min) /
               (dev->cfg.angle_max - dev->cfg.angle_min);
    t = clampf(t, 0.0f, 1.0f);
    return (uint32_t)(dev->cfg.pulse_min_us +
                      t * (float)(dev->cfg.pulse_max_us - dev->cfg.pulse_min_us));
}

// ── API pública ───────────────────────────────────────────────────────────────
esp_err_t servo_new(const servo_config_t *cfg, servo_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(cfg && out_handle, ESP_ERR_INVALID_ARG, TAG, "arg nulo");
    ESP_RETURN_ON_FALSE(cfg->pca,          ESP_ERR_INVALID_ARG, TAG, "handle PCA nulo");

    struct servo_dev_t *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "sin memoria");

    dev->cfg           = *cfg;
    dev->current_angle = -1.0f; // desconocido hasta el primer set

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t servo_del(servo_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    free(handle);
    return ESP_OK;
}

esp_err_t servo_set_angle(servo_handle_t handle, float angle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle nulo");

    angle = clampf(angle, handle->cfg.angle_min, handle->cfg.angle_max);
    uint32_t us = angle_to_us(handle, angle);

    esp_err_t ret = pca9685_set_channel_us(handle->cfg.pca,
                                            handle->cfg.channel,
                                            us);
    if (ret == ESP_OK) {
        handle->current_angle = angle;
        ESP_LOGD(TAG, "ch%d → %.1f° (%lu µs)", handle->cfg.channel, angle, (unsigned long)us);
    }
    return ret;
}

esp_err_t servo_move_smooth(servo_handle_t handle,
                             float target_angle,
                             float deg_per_sec,
                             uint32_t step_ms)
{
    ESP_RETURN_ON_FALSE(handle,          ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    ESP_RETURN_ON_FALSE(deg_per_sec > 0, ESP_ERR_INVALID_ARG, TAG, "velocidad debe ser > 0");
    ESP_RETURN_ON_FALSE(step_ms > 0,     ESP_ERR_INVALID_ARG, TAG, "step_ms debe ser > 0");

    target_angle = clampf(target_angle, handle->cfg.angle_min, handle->cfg.angle_max);

    // Si no tenemos posición actual, ir directo al destino
    if (handle->current_angle < 0.0f) {
        return servo_set_angle(handle, target_angle);
    }

    float current = handle->current_angle;
    float delta   = target_angle - current;

    if (fabsf(delta) < 0.1f) return ESP_OK; // ya estamos ahí

    // Cuántos grados avanzamos por paso
    float step_deg = deg_per_sec * ((float)step_ms / 1000.0f);
    int   steps    = (int)ceilf(fabsf(delta) / step_deg);
    float inc      = delta / (float)steps;   // con signo correcto

    ESP_LOGD(TAG, "ch%d: %.1f° → %.1f° | %d pasos | %.2f°/paso",
             handle->cfg.channel, current, target_angle, steps, inc);

    for (int i = 1; i <= steps; i++) {
        float angle = (i == steps) ? target_angle : current + inc * i;
        esp_err_t ret = servo_set_angle(handle, angle);
        if (ret != ESP_OK) return ret;
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }

    return ESP_OK;
}

float servo_get_angle(servo_handle_t handle)
{
    if (!handle || handle->current_angle < 0.0f) return 0.0f;
    return handle->current_angle;
}


