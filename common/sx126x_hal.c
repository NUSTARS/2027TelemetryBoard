/**
* @brief implementation of HAL functions for us
*
* @note These are specific to our MCU family (STM32 HAL), not to one chip:
*       the SPI handle and pins come in through sx126x_ctx_t, so the test
*       boards and the U575 board share this file.
*
* SX126x SPI rules this follows (datasheet DS_SX1261-2 §8.3):
*   - BUSY must be low before NSS goes low for any command.
*   - A command is one NSS-low window: opcode/params, then data.
*   - For reads, the chip clocks data out while we send NOPs (0x00).
*   - After SetSleep the chip stays BUSY until woken, so don't wait on it.
* */
#include <string.h>
#include "sx126x_hal.h"
#include "sx126x_hal_stm32.h"

// static functions and structs

#define SPI_TIMEOUT_MS  100
#define BUSY_TIMEOUT_MS 100
#define SX126X_OPCODE_SET_SLEEP 0x84

static sx126x_hal_status_t wait_busy(const sx126x_ctx_t* c) {
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(c->busy_port, c->busy_pin) == GPIO_PIN_SET)
        if (HAL_GetTick() - t0 > BUSY_TIMEOUT_MS) return SX126X_HAL_STATUS_ERROR;
    return SX126X_HAL_STATUS_OK;
}

static inline void nss_low(const sx126x_ctx_t* c)  { HAL_GPIO_WritePin(c->nss_port, c->nss_pin, GPIO_PIN_RESET); }
static inline void nss_high(const sx126x_ctx_t* c) { HAL_GPIO_WritePin(c->nss_port, c->nss_pin, GPIO_PIN_SET); }


/**
 * Radio data transfer - write
 *
 * @remark Shall be implemented by the user
 *
 * @param [in] context          Radio implementation parameters
 * @param [in] command          Pointer to the buffer to be transmitted
 * @param [in] command_length   Buffer size to be transmitted
 * @param [in] data             Pointer to the buffer to be transmitted
 * @param [in] data_length      Buffer size to be transmitted
 *
 * @returns Operation status
 */
sx126x_hal_status_t sx126x_hal_write( const void* context, const uint8_t* command, const uint16_t command_length,
                                      const uint8_t* data, const uint16_t data_length ) {
    const sx126x_ctx_t* c = (const sx126x_ctx_t*) context;

    if (wait_busy(c) != SX126X_HAL_STATUS_OK) return SX126X_HAL_STATUS_ERROR;

    nss_low(c);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(c->spi, (uint8_t*) command, command_length, SPI_TIMEOUT_MS);
    if (st == HAL_OK && data_length > 0)
        st = HAL_SPI_Transmit(c->spi, (uint8_t*) data, data_length, SPI_TIMEOUT_MS);
    nss_high(c);

    if (st != HAL_OK) return SX126X_HAL_STATUS_ERROR;

    // The chip goes BUSY while it executes the command. SetSleep keeps BUSY
    // high until wakeup, so skip the wait for that one.
    if (command[0] == SX126X_OPCODE_SET_SLEEP) {
        HAL_Delay(1);
        return SX126X_HAL_STATUS_OK;
    }
    return wait_busy(c);
}

/**
 * Radio data transfer - read
 *
 * @remark Shall be implemented by the user
 *
 * @param [in] context          Radio implementation parameters
 * @param [in] command          Pointer to the buffer to be transmitted
 * @param [in] command_length   Buffer size to be transmitted
 * @param [in] data             Pointer to the buffer to be received
 * @param [in] data_length      Buffer size to be received
 *
 * @returns Operation status
 */
sx126x_hal_status_t sx126x_hal_read( const void* context, const uint8_t* command, const uint16_t command_length,
                                     uint8_t* data, const uint16_t data_length ) {
    const sx126x_ctx_t* c = (const sx126x_ctx_t*) context;

    if (wait_busy(c) != SX126X_HAL_STATUS_OK) return SX126X_HAL_STATUS_ERROR;

    // Send NOPs (0x00) while clocking the reply in. TransmitReceive with the
    // same buffer for TX and RX is fine: each byte is sent before it is overwritten.
    memset(data, 0x00, data_length);

    nss_low(c);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(c->spi, (uint8_t*) command, command_length, SPI_TIMEOUT_MS);
    if (st == HAL_OK && data_length > 0)
        st = HAL_SPI_TransmitReceive(c->spi, data, data, data_length, SPI_TIMEOUT_MS);
    nss_high(c);

    return (st == HAL_OK) ? SX126X_HAL_STATUS_OK : SX126X_HAL_STATUS_ERROR;
}

/**
 * Reset the radio
 *
 * @remark Shall be implemented by the user
 *
 * @param [in] context Radio implementation parameters
 *
 * @returns Operation status
 */
sx126x_hal_status_t sx126x_hal_reset( const void* context ) {
    const sx126x_ctx_t* c = (const sx126x_ctx_t*) context;

    nss_high(c);
    HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_RESET);
    HAL_Delay(2);   // datasheet: hold NRESET low > 100 us
    HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_SET);
    HAL_Delay(5);   // let it boot; BUSY goes low when it reaches STDBY_RC

    return wait_busy(c);
}

/**
 * Wake the radio up.
 *
 * @remark Shall be implemented by the user
 *
 * @param [in] context Radio implementation parameters
 *
 * @returns Operation status
 */
sx126x_hal_status_t sx126x_hal_wakeup( const void* context ) {
    const sx126x_ctx_t* c = (const sx126x_ctx_t*) context;

    // A falling edge on NSS wakes the chip. Sending GetStatus (0xC0, NOP) is
    // the usual harmless command to do it with. Don't wait on BUSY first: it
    // stays high while the chip sleeps.
    uint8_t get_status[2] = { 0xC0, 0x00 };
    nss_low(c);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(c->spi, get_status, sizeof get_status, SPI_TIMEOUT_MS);
    nss_high(c);

    if (st != HAL_OK) return SX126X_HAL_STATUS_ERROR;
    return wait_busy(c);
}



/* STM32 SPI Blocking Mode HAL Functions

//three functions in total

HAL_SPI_Transmit(SPI_HandleTypeDef * hspi, uint8_t * pData, uint16_t Size, uint32_t Timeout);

HAL_SPI_Receive(SPI_HandleTypeDef * hspi, uint8_t * pData, uint16_t Size, uint32_t Timeout);

HAL_SPI_TransmitReceive(SPI_HandleTypeDef * hspi, uint8_t * pTxData, uint8_t * pRxData, uint16_t Size, uint32_t Timeout);

//has following return type

typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

*/

/*
typedef enum sx126x_hal_status_e
{
    SX126X_HAL_STATUS_OK    = 0,
    SX126X_HAL_STATUS_ERROR = 3,
} sx126x_hal_status_t;
*/
