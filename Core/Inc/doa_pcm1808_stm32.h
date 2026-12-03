#ifndef DOA_PCM1808_STM32_H
#define DOA_PCM1808_STM32_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void doa_start(I2S_HandleTypeDef *hi2s);   // запуск приёма по DMA
void doa_poll(void);                       // вызывать в главном цикле

#ifdef HAL_UART_MODULE_ENABLED
void doa_set_uart(UART_HandleTypeDef *huart);   // вывод результатов в UART
#endif

// Результаты (читать в отладчике или в своём коде)
extern volatile float    doa_angle_deg;    // угол, градусы
extern volatile float    doa_lag_samples;  // задержка, отсчёты
extern volatile float    doa_energy;       // мощность сигнала в окне
extern volatile uint32_t doa_count;        // число обновлений угла

#ifdef __cplusplus
}
#endif

#endif /* DOA_PCM1808_STM32_H */