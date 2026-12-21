/**
 * @brief STM32 context for the Semtech sx126x driver.
 *
 * The Semtech driver passes an opaque `const void* context` to every
 * sx126x_hal_* call. On our boards that context is a pointer to one of these
 * structs, so the same HAL works on any STM32 (test boards, U575 board):
 * only the handle and pins you put in here change.
 */
#ifndef SX126X_HAL_STM32_H
#define SX126X_HAL_STM32_H

#include "main.h"  // CubeMX: pulls in the right stm32xxxx_hal.h for the target

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    SPI_HandleTypeDef* spi;
    GPIO_TypeDef* nss_port;   uint16_t nss_pin;
    GPIO_TypeDef* busy_port;  uint16_t busy_pin;
    GPIO_TypeDef* reset_port; uint16_t reset_pin;
} sx126x_ctx_t;

#ifdef __cplusplus
}
#endif

#endif  // SX126X_HAL_STM32_H
