#include "pca9685.h"
#include <math.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "PCA9685";

#define REG_MODE1        0x00
#define REG_PRESCALE     0xFE
#define REG_LED0_ON_L    0x06
#define MODE1_RESTART    (1 << 7)
#define MODE1_AI         (1 << 5)
#define MODE1_SLEEP      (1 << 4)
#define PCA9685_OSC_FREQ 25000000UL
#define PCA9685_STEPS    4096

struct pca9685_dev_t {
    i2c_master_dev_handle_t i2c_dev;
    uint32_t                pwm_freq_hz;
    uint32_t                period_us;
};

static esp_err_t reg_write(pca9685_handle_t h, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(h->i2c_dev, buf, sizeof(buf), pdMS_TO_TICKS(100));
}

static esp_err_t reg_read(pca9685_handle_t h, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(h->i2c_dev,
                                       &reg, 1, val, 1,
                                       pdMS_TO_TICKS(100));
}

esp_err_t pca9685_new(const pca9685_config_t *cfg, pca9685_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(cfg && out_handle, ESP_ERR_INVALID_ARG, TAG, "arg nulo");

    struct pca9685_dev_t *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "sin memoria");

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address  = cfg->addr;
    dev_cfg.scl_speed_hz = 400000;

    esp_err_t ret = i2c_master_bus_add_device(cfg->bus, &dev_cfg, &dev->i2c_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "bus_add_device falló: %s", esp_err_to_name(ret));
        free(dev);
        return ret;
    }

    dev->pwm_freq_hz = cfg->freq_hz;
    dev->period_us   = 1000000UL / cfg->freq_hz;

    vTaskDelay(pdMS_TO_TICKS(100));

    // Reset
    ret = reg_write(dev, REG_MODE1, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 no responde: %s", esp_err_to_name(ret));
        i2c_master_bus_rm_device(dev->i2c_dev);
        free(dev);
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Prescaler para 50 Hz
    uint8_t prescale = (uint8_t)roundf((float)PCA9685_OSC_FREQ /
                       ((float)PCA9685_STEPS * cfg->freq_hz)) - 1;
    ESP_LOGI(TAG, "Prescaler = %d", prescale);

    uint8_t mode1_val = 0;
    reg_read(dev, REG_MODE1, &mode1_val);

    reg_write(dev, REG_MODE1, (mode1_val & ~MODE1_RESTART) | MODE1_SLEEP);
    reg_write(dev, REG_PRESCALE, prescale);
    reg_write(dev, REG_MODE1, (mode1_val & ~MODE1_SLEEP) | MODE1_AI);
    vTaskDelay(pdMS_TO_TICKS(5));
    reg_write(dev, REG_MODE1, (mode1_val & ~MODE1_SLEEP) | MODE1_AI | MODE1_RESTART);

    ESP_LOGI(TAG, "PCA9685 OK a %lu Hz", (unsigned long)cfg->freq_hz);

    *out_handle = dev;   // ← handle válido, sin free
    return ESP_OK;
}

esp_err_t pca9685_del(pca9685_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    i2c_master_bus_rm_device(handle->i2c_dev);
    free(handle);
    return ESP_OK;
}

esp_err_t pca9685_set_channel_raw(pca9685_handle_t handle,
                                   uint8_t channel,
                                   uint16_t on_tick,
                                   uint16_t off_tick)
{
    ESP_RETURN_ON_FALSE(handle,       ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    ESP_RETURN_ON_FALSE(channel < 16, ESP_ERR_INVALID_ARG, TAG, "canal inválido");

    uint8_t buf[5] = {
        (uint8_t)(REG_LED0_ON_L + channel * 4),
        (uint8_t)( on_tick        & 0xFF),
        (uint8_t)((on_tick  >> 8) & 0x0F),
        (uint8_t)( off_tick       & 0xFF),
        (uint8_t)((off_tick >> 8) & 0x0F),
    };
    return i2c_master_transmit(handle->i2c_dev, buf, sizeof(buf), pdMS_TO_TICKS(100));
}

esp_err_t pca9685_set_channel_us(pca9685_handle_t handle,
                                  uint8_t channel,
                                  uint32_t pulse_us)
{
    uint16_t ticks = (uint16_t)(((uint64_t)pulse_us * PCA9685_STEPS) /
                                  handle->period_us);
    if (ticks >= PCA9685_STEPS) ticks = PCA9685_STEPS - 1;
    return pca9685_set_channel_raw(handle, channel, 0, ticks);
}

esp_err_t pca9685_write_bulk(pca9685_handle_t handle,
                             const uint16_t  *off_ticks,
                             uint8_t          n_channels)
{
    ESP_RETURN_ON_FALSE(handle,    ESP_ERR_INVALID_ARG, TAG, "handle nulo");
    ESP_RETURN_ON_FALSE(off_ticks, ESP_ERR_INVALID_ARG, TAG, "puntero nulo");
    ESP_RETURN_ON_FALSE(n_channels >= 1 && n_channels <= 16,
                        ESP_ERR_INVALID_ARG, TAG, "n_channels inválido");

    // ── Máximo 6 canales por transacción (25 bytes < 32 byte FIFO del ESP32) ──
    const uint8_t CHUNK = 6;
    esp_err_t ret = ESP_OK;

    for (uint8_t start = 0; start < n_channels && ret == ESP_OK; start += CHUNK)
    {
        uint8_t count = n_channels - start;
        if (count > CHUNK) count = CHUNK;

        // 1 byte registro + count × 4 bytes
        uint8_t buf[1 + CHUNK * 4];
        buf[0] = REG_LED0_ON_L + start * 4;  // Registro del canal inicial del chunk

        for (uint8_t i = 0; i < count; i++)
        {
            uint16_t off = off_ticks[start + i];
            if (off >= PCA9685_STEPS) off = PCA9685_STEPS - 1;

            int base       = 1 + i * 4;
            buf[base + 0]  = 0x00;
            buf[base + 1]  = 0x00;
            buf[base + 2]  = (uint8_t)( off        & 0xFF);
            buf[base + 3]  = (uint8_t)((off >> 8)  & 0x0F);
        }

        ret = i2c_master_transmit(handle->i2c_dev,
                                  buf, 1 + count * 4,
                                  pdMS_TO_TICKS(50));  // ← timeout más holgado
    }

    return ret;
}