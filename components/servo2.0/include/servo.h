#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "pca9685.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── Límites de pulso por defecto (µs) ────────────────────────────────────────
#define SERVO_PULSE_MIN_US   500
#define SERVO_PULSE_MAX_US  2500
#define SERVO_ANGLE_MIN      0.0f
#define SERVO_ANGLE_MAX    180.0f

/**
 * @brief Configuración de un servo individual
 */
typedef struct {
    pca9685_handle_t pca;          ///< Handle del PCA9685 donde está conectado
    uint8_t          channel;      ///< Canal del PCA9685 (0–15)
    uint32_t         pulse_min_us; ///< Pulso en µs para 0°
    uint32_t         pulse_max_us; ///< Pulso en µs para 180°
    float            angle_min;    ///< Ángulo mínimo (normalmente 0)
    float            angle_max;    ///< Ángulo máximo (normalmente 180)
} servo_config_t;

/**
 * @brief Handle opaco de servo
 */
typedef struct servo_dev_t *servo_handle_t;

/**
 * @brief Crea un handle de servo
 *
 * @param[in]  cfg     Configuración del servo
 * @param[out] handle  Handle resultante
 */
esp_err_t servo_new(const servo_config_t *cfg, servo_handle_t *handle);

/**
 * @brief Libera recursos del servo
 */
esp_err_t servo_del(servo_handle_t handle);

/**
 * @brief Mueve el servo directamente al ángulo indicado (sin suavizado)
 *
 * @param handle  Handle del servo
 * @param angle   Ángulo destino en grados
 */
esp_err_t servo_set_angle(servo_handle_t handle, float angle);

/**
 * @brief Mueve el servo suavemente hasta el ángulo destino
 *
 * Usa interpolación lineal con una velocidad angular configurable.
 * La función es bloqueante hasta completar el movimiento.
 *
 * @param handle       Handle del servo
 * @param target_angle Ángulo destino en grados
 * @param deg_per_sec  Velocidad de movimiento en grados/segundo (>0)
 * @param step_ms      Intervalo de actualización en ms (recomendado 10–20 ms)
 */
esp_err_t servo_move_smooth(servo_handle_t handle,
                             float target_angle,
                             float deg_per_sec,
                             uint32_t step_ms);

/**
 * @brief Retorna el último ángulo enviado al servo
 */
float servo_get_angle(servo_handle_t handle);

#ifdef __cplusplus
}
#endif
