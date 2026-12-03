/* Определение направления на источник звука: STM32F4 (HAL) + PCM1808
 *
 * Схема: PCM1808 работает в MASTER-режиме (сам формирует BCK и LRCK),
 * STM32 принимает по I2S2 в режиме SLAVE. SCKI берётся с MCO1 (PA8):
 * кварц 25 МГц / 2 = 12.5 МГц = 256*fs  =>  fs = 48828.125 Гц.
 *
 * Подключение (I2S2, все пины AF5; проверено по даташиту PCM1808 SLES177A):
 *   PCM1808 pin 6  SCKI  <- PA8   (MCO1: HSE/2 = 12.5 МГц)
 *   PCM1808 pin 7  LRCK  -> PB12  (I2S2_WS)
 *   PCM1808 pin 8  BCK   -> PB13  (I2S2_CK)
 *   PCM1808 pin 9  DOUT  -> PB15  (I2S2_SD)
 *   PCM1808 pin 10 MD0, pin 11 MD1 -> 3V3  (master, 256*fs)
 *   PCM1808 pin 12 FMT -> GND (I2S, 24 бита)
 *   pin 13 VINL <- микрофон 1, pin 14 VINR <- микрофон 2
 *   pin 1 VREF: 0.1 мкФ + 10 мкФ на AGND; pin 3 VCC = 5 В; pin 4 VDD = 3.3 В
 *   pin 2 AGND, pin 5 DGND -> GND (общий с платой STM32)
 *
 * CubeMX: I2S2 Half-Duplex Slave, Slave Receive, Philips, 24 bit data on
 * 32 bit frame; DMA SPI2_RX: Circular, Half Word / Half Word.
 * Clock: HSE 25 МГц, MCO1 = HSE, делитель /2, пин PA8 скорость Very High.
 *
 * В main.c:  #include "doa_pcm1808_stm32.h"
 *            doa_start(&hi2s2);            // перед while(1)
 *            doa_poll();                   // внутри while(1), без HAL_Delay!
 * Результаты: переменные doa_angle_deg, doa_lag_samples, doa_energy, doa_count
 * (смотреть в IAR: View -> Live Watch). Вывод в UART включается ниже через
 * DOA_USE_UART (нужен USART в CubeMX и вызов doa_set_uart(&huart2)).
 *
 * Для F7/H7: DMA-буфер нужно поместить в некешируемую область или делать
 * SCB_InvalidateDCache_by_Addr() перед чтением.
 */

#include "main.h"
#include "doa_pcm1808_stm32.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

// Вывод в UART включается автоматически, если в CubeMX включён USART
// (тогда HAL_UART_MODULE_ENABLED определён). Нужно вызвать doa_set_uart(&huartX).
#ifdef HAL_UART_MODULE_ENABLED
#define DOA_USE_UART
#endif
// #define USE_CMSIS_DSP        // раскомментируйте, если подключена CMSIS-DSP
#ifdef USE_CMSIS_DSP
#include "arm_math.h"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---------- Параметры ----------
#define FS_HZ           48828.125f // = 25 МГц / 2 (MCO1) / 256; при другом кварце пересчитайте
#define N               1024       // стерео-кадров в блоке (21.3 мс при 48 кГц)
#define MIC_DIST_M      0.20f      // расстояние между микрофонами, м
#define SOUND_SPEED     343.0f
#define MAX_LAG_CAP     64         // верхняя граница поиска задержки, отсчётов
#define ENERGY_THRESH   1.0e10f    // порог громкости, подберите по факту
#define CAL_LAG         0.0f       // калибровочная задержка, отсчёты
#define STARTUP_BLOCKS  20         // ~430 мс: PCM1808 выходит из reset + fade-in

// Один стерео-кадр = L(старшие 16 бит), L(младшие 16), R(старшие), R(младшие)
#define HW_PER_FRAME    4
#define HW_PER_BLOCK    (N * HW_PER_FRAME)

static uint16_t dma_buf[2 * HW_PER_BLOCK];   // ping-pong: два полублока
static volatile int8_t  ready   = -1;        // индекс готового полублока, -1 = нет
static volatile uint8_t overrun = 0;

static float L[N], R[N];
static float corr[2 * MAX_LAG_CAP + 1];

#ifdef DOA_USE_UART
static UART_HandleTypeDef *uart;
void doa_set_uart(UART_HandleTypeDef *huart) { uart = huart; }
#endif

// Результаты для просмотра в отладчике (View -> Live Watch)
volatile float    doa_angle_deg   = 0.0f;
volatile float    doa_lag_samples = 0.0f;
volatile float    doa_energy      = 0.0f;
volatile uint32_t doa_count       = 0;

// ---------- DMA-колбэки ----------
void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) { if (ready >= 0) overrun = 1; ready = 0; }
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) { if (ready >= 0) overrun = 1; ready = 1; }
}

// ---------- Вспомогательное ----------
static inline float dot(const float *a, const float *b, int n)
{
#ifdef USE_CMSIS_DSP
    float r;
    arm_dot_prod_f32(a, b, n, &r);
    return r;
#else
    float r = 0.0f;
    for (int i = 0; i < n; i++) r += a[i] * b[i];
    return r;
#endif
}

// Взаимная корреляция R относительно L в диапазоне ±max_lag.
// Возвращает задержку в отсчётах (с параболической интерполяцией) и энергию.
// lag > 0: сигнал пришёл в L раньше, чем в R.
static float estimate_delay(float *energy)
{
    float mL = 0.0f, mR = 0.0f;
    for (int i = 0; i < N; i++) { mL += L[i]; mR += R[i]; }
    mL /= N; mR /= N;

    float e = 0.0f;
    for (int i = 0; i < N; i++) {
        L[i] -= mL; R[i] -= mR;
        e += L[i] * L[i];
    }
    *energy = e / N;

    int max_lag = (int)ceilf(MIC_DIST_M / SOUND_SPEED * FS_HZ) + 2;
    if (max_lag > MAX_LAG_CAP) max_lag = MAX_LAG_CAP;
    const int M = 2 * max_lag + 1;

    int best = 0;
    float bestv = -1e30f;
    for (int lag = -max_lag; lag <= max_lag; lag++) {
        int i0  = (lag > 0) ? 0 : -lag;
        int len = N - ((lag > 0) ? lag : -lag);
        float s = dot(&L[i0], &R[i0 + lag], len);
        corr[lag + max_lag] = s;
        if (s > bestv) { bestv = s; best = lag + max_lag; }
    }

    float delta = 0.0f;
    if (best > 0 && best < M - 1) {          // параболическая интерполяция
        float y0 = corr[best - 1], y1 = corr[best], y2 = corr[best + 1];
        float den = y0 - 2.0f * y1 + y2;
        if (fabsf(den) > 1e-12f) delta = 0.5f * (y0 - y2) / den;
    }
    return (float)(best - max_lag) + delta;
}

// ---------- Публичный интерфейс ----------
void doa_start(I2S_HandleTypeDef *hi2s)
{
    // Size = число 32-битных отсчётов (L и R считаются отдельно):
    // 2 полублока * N кадров * 2 канала. HAL сам удвоит для half-word DMA.
    HAL_I2S_Receive_DMA(hi2s, dma_buf, 2 * N * 2);
}

void doa_poll(void)
{
    static int skip = STARTUP_BLOCKS;

    if (ready < 0) return;
    int blk = ready;
    ready = -1;

    if (skip > 0) { skip--; return; }         // пропускаем нули и fade-in

    if (overrun) {
        overrun = 0;
#ifdef DOA_USE_UART
        if (uart) HAL_UART_Transmit(uart, (uint8_t *)"overrun\r\n", 9, 100);
#endif
    }

    const uint16_t *p = &dma_buf[blk * HW_PER_BLOCK];
    for (int i = 0; i < N; i++) {
        int32_t l = (int32_t)(((uint32_t)p[4 * i + 0] << 16) | p[4 * i + 1]);
        int32_t r = (int32_t)(((uint32_t)p[4 * i + 2] << 16) | p[4 * i + 3]);
        L[i] = (float)(l >> 8);               // 24 бита в старших разрядах слова
        R[i] = (float)(r >> 8);
    }

    float energy;
    float lag = estimate_delay(&energy) - CAL_LAG;
    doa_energy = energy;                      // видно и в тишине (для подбора порога)
    if (energy < ENERGY_THRESH) return;       // тишина

    float tau = lag / FS_HZ;                  // секунды
    float s = SOUND_SPEED * tau / MIC_DIST_M;
    if (s >  1.0f) s =  1.0f;
    if (s < -1.0f) s = -1.0f;
    float angle_deg = asinf(s) * 180.0f / (float)M_PI;

    doa_lag_samples = lag;
    doa_angle_deg   = angle_deg;
    doa_count++;

#ifdef DOA_USE_UART
    if (uart) {
        char msg[96];
        // %f не используем (не требует настройки printf в IAR/GCC):
        // знак + целая часть + дробная часть
        float tau_us = tau * 1e6f;
        int n = snprintf(msg, sizeof(msg),
                         "lag=%s%d.%02d smp  tau=%s%d.%d us  angle=%s%d.%d deg\r\n",
                         lag < 0 ? "-" : "", (int)fabsf(lag), (int)(fabsf(lag) * 100.0f) % 100,
                         tau_us < 0 ? "-" : "", (int)fabsf(tau_us), (int)(fabsf(tau_us) * 10.0f) % 10,
                         angle_deg < 0 ? "-" : "", (int)fabsf(angle_deg), (int)(fabsf(angle_deg) * 10.0f) % 10);
        HAL_UART_Transmit(uart, (uint8_t *)msg, (uint16_t)n, 100);
    }
#endif
}
