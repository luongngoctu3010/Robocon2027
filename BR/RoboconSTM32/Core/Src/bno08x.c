/* BNO08x SH-2 I2C host port for STM32F767.  Uses CEVA's SH-2 API. */
#include "bno08x.h"

#include "main.h"
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"
#include <math.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

#define BNO08X_I2C_ADDR_7BIT       0x4AU
#define BNO08X_RX_MAX              SH2_HAL_MAX_TRANSFER_IN
#define BNO08X_TX_MAX              SH2_HAL_MAX_TRANSFER_OUT
#define BNO08X_I2C_TIMEOUT_MS      20U
#define BNO08X_ROTATION_PERIOD_US  10000U
#define BNO08X_INT_PORT            GPIOG
#define BNO08X_INT_PIN             GPIO_PIN_10

typedef enum {
    BNO_BUS_INIT = 0,
    BNO_BUS_IDLE,
    BNO_BUS_READ_LENGTH,
    BNO_BUS_HAVE_LENGTH,
    BNO_BUS_READ_TRANSFER,
    BNO_BUS_WRITE
} BNO_BusState;

static sh2_Hal_t sh2_hal;
static volatile BNO_BusState bus_state;
static volatile uint8_t rx_ready;
static volatile uint8_t header_ready;
static volatile uint16_t transfer_ready;
static volatile uint32_t irq_time_us;
static volatile uint8_t configured;
static volatile uint8_t sh2_started;
static volatile uint8_t yaw_valid;
static volatile uint8_t yaw_rate_valid;
static volatile uint16_t yaw_centideg;
static volatile int16_t yaw_rate_mrad_s;
static volatile uint32_t yaw_rate_tick_ms;
static float filtered_yaw_rate_mrad_s;
static uint8_t header[4];
static uint8_t rx_buffer[BNO08X_RX_MAX];
static uint8_t tx_buffer[BNO08X_TX_MAX];
static uint16_t rx_length;
static uint16_t tx_length;
static uint16_t i2c_address = (uint16_t)(BNO08X_I2C_ADDR_7BIT << 1);

static uint32_t micros_now(void)
{
    return HAL_GetTick() * 1000U;
}

static void configure_rotation_report(void)
{
    sh2_SensorConfig_t cfg;
    int rotation_status;
    int gyro_status;
    memset(&cfg, 0, sizeof(cfg));
    cfg.reportInterval_us = BNO08X_ROTATION_PERIOD_US;
    rotation_status = sh2_setSensorConfig(SH2_ROTATION_VECTOR, &cfg);
    gyro_status = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &cfg);
    if ((rotation_status == SH2_OK) && (gyro_status == SH2_OK)) {
        configured = 1U;
    }
}

static void sh2_event(void *cookie, sh2_AsyncEvent_t *event)
{
    (void)cookie;
    if ((event != NULL) && (event->eventId == SH2_RESET)) {
        configured = 0U;
        yaw_valid = 0U;
        yaw_rate_valid = 0U;
        configure_rotation_report();
    }
}

static void sh2_sensor(void *cookie, sh2_SensorEvent_t *event)
{
    sh2_SensorValue_t value;
    float x, y, z, w, yaw;
    int32_t centideg;
    float raw_rate;
    (void)cookie;

    if ((event == NULL) ||
        ((event->reportId != SH2_ROTATION_VECTOR) &&
         (event->reportId != SH2_GYROSCOPE_CALIBRATED)) ||
        (sh2_decodeSensorEvent(&value, event) != SH2_OK)) {
        return;
    }

    if (value.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        raw_rate = value.un.gyroscope.z * 1000.0f;
        filtered_yaw_rate_mrad_s += 0.25f *
            (raw_rate - filtered_yaw_rate_mrad_s);
        if (filtered_yaw_rate_mrad_s > 6000.0f)
            filtered_yaw_rate_mrad_s = 6000.0f;
        if (filtered_yaw_rate_mrad_s < -6000.0f)
            filtered_yaw_rate_mrad_s = -6000.0f;
        yaw_rate_mrad_s = (int16_t)lroundf(filtered_yaw_rate_mrad_s);
        yaw_rate_tick_ms = HAL_GetTick();
        yaw_rate_valid = 1U;
        return;
    }

    if (value.sensorId != SH2_ROTATION_VECTOR) return;

    x = value.un.rotationVector.i;
    y = value.un.rotationVector.j;
    z = value.un.rotationVector.k;
    w = value.un.rotationVector.real;
    yaw = atan2f(2.0f * ((w * z) + (x * y)),
                 1.0f - (2.0f * ((y * y) + (z * z))));
    centideg = (int32_t)lroundf(yaw * 5729.57795f);
    while (centideg < 0) centideg += 36000;
    while (centideg >= 36000) centideg -= 36000;

    yaw_centideg = (uint16_t)centideg;
    yaw_valid = 1U;
}

static int hal_open(sh2_Hal_t *self)
{
    GPIO_InitTypeDef gpio = {0};
    (void)self;

    bus_state = BNO_BUS_INIT;
    rx_ready = 0U;
    header_ready = 0U;
    transfer_ready = 0U;
    rx_length = 0U;
    tx_length = 0U;
    configured = 0U;
    yaw_valid = 0U;
    yaw_rate_valid = 0U;
    filtered_yaw_rate_mrad_s = 0.0f;

    __HAL_RCC_GPIOG_CLK_ENABLE();
    gpio.Pin = BNO08X_INT_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BNO08X_INT_PORT, &gpio);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 5U, 0U);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

    bus_state = BNO_BUS_IDLE;
    if (HAL_GPIO_ReadPin(BNO08X_INT_PORT, BNO08X_INT_PIN) == GPIO_PIN_RESET) {
        rx_ready = 1U;
        irq_time_us = micros_now();
    }
    if (HAL_I2C_IsDeviceReady(&hi2c1, i2c_address, 2U,
                              BNO08X_I2C_TIMEOUT_MS) == HAL_OK) {
        return SH2_OK;
    }
    i2c_address = (uint16_t)((0x4BU) << 1);
    if (HAL_I2C_IsDeviceReady(&hi2c1, i2c_address, 2U,
                              BNO08X_I2C_TIMEOUT_MS) == HAL_OK) {
        return SH2_OK;
    }
    i2c_address = (uint16_t)(BNO08X_I2C_ADDR_7BIT << 1);
    return SH2_ERR;
}

static void hal_close(sh2_Hal_t *self)
{
    (void)self;
    bus_state = BNO_BUS_INIT;
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
}

static int hal_read(sh2_Hal_t *self, uint8_t *buffer, unsigned length, uint32_t *timestamp)
{
    HAL_StatusTypeDef status;
    int result = 0;
    (void)self;

    if ((buffer == NULL) || (timestamp == NULL)) return SH2_ERR_BAD_PARAM;

    if (header_ready != 0U) {
        if (length < sizeof(header)) return SH2_ERR_BAD_PARAM;
        memcpy(buffer, header, sizeof(header));
        header_ready = 0U;
        *timestamp = irq_time_us;
        result = (int)sizeof(header);
        if (bus_state == BNO_BUS_HAVE_LENGTH) {
            if ((rx_length < sizeof(header)) || (rx_length > sizeof(rx_buffer))) {
                bus_state = BNO_BUS_IDLE;
                rx_length = 0U;
            } else {
                bus_state = BNO_BUS_READ_TRANSFER;
                status = HAL_I2C_Master_Receive_IT(&hi2c1,
                    i2c_address, rx_buffer, rx_length);
                if (status != HAL_OK) bus_state = BNO_BUS_IDLE;
            }
        }
        return result;
    }

    if (transfer_ready != 0U) {
        if (length < transfer_ready) return SH2_ERR_BAD_PARAM;
        memcpy(buffer, rx_buffer, transfer_ready);
        result = (int)transfer_ready;
        transfer_ready = 0U;
        *timestamp = irq_time_us;
        return result;
    }

    if ((bus_state == BNO_BUS_HAVE_LENGTH) && (header_ready == 0U)) {
        bus_state = BNO_BUS_READ_TRANSFER;
        status = HAL_I2C_Master_Receive_IT(&hi2c1,
            i2c_address, rx_buffer, rx_length);
        if (status != HAL_OK) bus_state = BNO_BUS_IDLE;
        return 0;
    }

    if ((rx_ready != 0U) && (bus_state == BNO_BUS_IDLE)) {
        rx_ready = 0U;
        irq_time_us = micros_now();
        bus_state = BNO_BUS_READ_LENGTH;
        status = HAL_I2C_Master_Receive_IT(&hi2c1,
            i2c_address, header, sizeof(header));
        if (status != HAL_OK) bus_state = BNO_BUS_IDLE;
        return 0;
    }

    return 0;
}

static int hal_write(sh2_Hal_t *self, uint8_t *buffer, unsigned length)
{
    HAL_StatusTypeDef status;
    (void)self;
    if ((buffer == NULL) || (length == 0U) || (length > sizeof(tx_buffer)))
        return SH2_ERR_BAD_PARAM;
    if (bus_state != BNO_BUS_IDLE) return 0;
    memcpy(tx_buffer, buffer, length);
    tx_length = (uint16_t)length;
    bus_state = BNO_BUS_WRITE;
    status = HAL_I2C_Master_Transmit_IT(&hi2c1,
        i2c_address, tx_buffer, tx_length);
    if (status != HAL_OK) {
        bus_state = BNO_BUS_IDLE;
        tx_length = 0U;
        return 0;
    }
    return (int)length;
}

static uint32_t hal_time_us(sh2_Hal_t *self)
{
    (void)self;
    return micros_now();
}

void BNO08x_Init(void)
{
    int status;
    sh2_hal.open = hal_open;
    sh2_hal.close = hal_close;
    sh2_hal.read = hal_read;
    sh2_hal.write = hal_write;
    sh2_hal.getTimeUs = hal_time_us;
    status = sh2_open(&sh2_hal, sh2_event, NULL);
    if (status != SH2_OK) {
        sh2_started = 0U;
        bus_state = BNO_BUS_INIT;
        return;
    }
    sh2_started = 1U;
    (void)sh2_setSensorCallback(sh2_sensor, NULL);
    configure_rotation_report();
}

void BNO08x_Task(void)
{
    if (sh2_started == 0U) return;
    if ((bus_state != BNO_BUS_INIT) && (bus_state != BNO_BUS_WRITE) &&
        (HAL_GPIO_ReadPin(BNO08X_INT_PORT, BNO08X_INT_PIN) == GPIO_PIN_RESET)) {
        rx_ready = 1U;
    }
    sh2_service();
}

void BNO08x_NotifyInterrupt(void)
{
    rx_ready = 1U;
    irq_time_us = micros_now();
}

uint8_t BNO08x_GetYawCentideg(uint16_t *value)
{
    if ((value == NULL) || (yaw_valid == 0U)) return 0U;
    *value = yaw_centideg;
    return 1U;
}

uint8_t BNO08x_GetYawRateMradS(int16_t *value)
{
    if ((value == NULL) || (yaw_rate_valid == 0U) ||
        ((uint32_t)(HAL_GetTick() - yaw_rate_tick_ms) > 100U)) {
        return 0U;
    }
    *value = yaw_rate_mrad_s;
    return 1U;
}

uint8_t BNO08x_IsReady(void)
{
    return (uint8_t)((sh2_started != 0U) && (configured != 0U) &&
                     (yaw_valid != 0U));
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != &hi2c1) return;
    if (bus_state == BNO_BUS_READ_LENGTH) {
        uint16_t raw = (uint16_t)(header[0] | ((uint16_t)header[1] << 8));
        rx_length = (uint16_t)(raw & 0x7FFFU);
        header_ready = 1U;
        bus_state = BNO_BUS_HAVE_LENGTH;
    } else if (bus_state == BNO_BUS_READ_TRANSFER) {
        transfer_ready = rx_length;
        bus_state = BNO_BUS_IDLE;
    }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if ((hi2c == &hi2c1) && (bus_state == BNO_BUS_WRITE)) {
        tx_length = 0U;
        bus_state = BNO_BUS_IDLE;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) {
        header_ready = 0U;
        transfer_ready = 0U;
        rx_length = 0U;
        tx_length = 0U;
        bus_state = BNO_BUS_IDLE;
    }
}

void I2C1_EV_IRQHandler(void)
{
    HAL_I2C_EV_IRQHandler(&hi2c1);
}

void I2C1_ER_IRQHandler(void)
{
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

void EXTI15_10_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BNO08X_INT_PIN);
}
