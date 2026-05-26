#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── Dirección I2C por defecto ─────────────────────────────────────────────────
#define PCA9685_ADDR_DEFAULT  0x40

// ── Handle opaco ─────────────────────────────────────────────────────────────
typedef struct pca9685_dev_t *pca9685_handle_t;

/**
 * @brief Configuración del dispositivo PCA9685
 */
typedef struct {
    i2c_master_bus_handle_t bus;       ///< Bus I2C ya inicializado
    uint8_t                 addr;      ///< Dirección I2C (0x40 por defecto)
    uint32_t                freq_hz;   ///< Frecuencia PWM en Hz (50 para servos)
} pca9685_config_t;

/**
 * @brief Crea e inicializa un handle PCA9685
 *
 * @param[in]  cfg     Configuración del dispositivo
 * @param[out] handle  Handle resultante
 * @return ESP_OK en éxito
 */
esp_err_t pca9685_new(const pca9685_config_t *cfg, pca9685_handle_t *handle);

/**
 * @brief Libera recursos del handle
 */
esp_err_t pca9685_del(pca9685_handle_t handle);

/**
 * @brief Escribe el ciclo de trabajo (ticks 0–4095) en un canal
 *
 * @param handle   Handle del dispositivo
 * @param channel  Canal (0–15)
 * @param on_tick  Tick de encendido (normalmente 0)
 * @param off_tick Tick de apagado (0–4095)
 */
esp_err_t pca9685_set_channel_raw(pca9685_handle_t handle,
                                   uint8_t  channel,
                                   uint16_t on_tick,
                                   uint16_t off_tick);

/**
 * @brief Escribe el ancho de pulso en microsegundos en un canal
 */
esp_err_t pca9685_set_channel_us(pca9685_handle_t handle,
                                  uint8_t  channel,
                                  uint32_t pulse_us);


// ... (resto del header sin cambios)

/**
 * @brief Escribe todos los canales en UNA sola transacción I2C.
 *        Requiere que MODE1_AI esté activo (lo activa pca9685_new).
 *
 * @param handle      Handle del dispositivo
 * @param off_ticks   Array de 16 valores OFF (0–4095). ON siempre = 0.
 * @param n_channels  Número de canales a escribir (1–16)
 */
esp_err_t pca9685_write_bulk(pca9685_handle_t handle,
                             const uint16_t  *off_ticks,
                             uint8_t          n_channels);

#ifdef __cplusplus
}
#endif
