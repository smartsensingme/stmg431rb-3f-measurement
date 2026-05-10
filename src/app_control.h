#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

// Constants for conditioning
#define OFFSET_R -2.9f
#define OFFSET_S -2.9f
#define OFFSET_T -2.9f

// Constants for Outgoing Control Effort (Telemetry)
#define RMS_BUFFER_SIZE 1200 // 3 ciclos de 60Hz @ 20 kHz

// Ganho do amplificador de condicionamento do sinal do DAC
#define OUT_GAIN 2.0f
// Offset do amplificador de condicionamento do sinal do DAC
#define OUT_OFFSET -3.3f
// Carga (Ohms) que transforma a tensão do condicionador em corrente.
#define R_LOAD 150.0f
// Números de espiras da bobina
#define N_COIN_TURNS 2000.0f

// PR Controller Constants (Calculated via Octave for Bits Domain)
#define PR_B0 12.532f
#define PR_B1 -24.115f
#define PR_B2 11.601f
#define PR_A1 -1.995f
#define PR_A2 0.998f
#define PR_OFFSET -1.650f

// SINE LUT configurations for DDS (Direct Digital Synthesis)
#define SINE_POINTS 1024

// DDS Phase Auto-Calibration sample count
#define CALIB_SAMPLES 20000

// PWM resolution (12 bits = 4095)
#define PWM_PERIOD 4095

// Phase Skew Compensation factor (delta_t / T_sample = 1/3)
#define SKEW_FACTOR (1.0f / 3.0f)

// Phase lead compensation for PWM filter delay (tau * f_loop)
#define TAU_SEC 139e-6f
#define FILTER_TAU_SAMPLES (TAU_SEC * 20000.0f)

/* ============================================================================
 * PINOUT CONFIGURATION (NUCLEO-G431RB):
 * ----------------------------------------------------------------------------
 * PHASE | SENSOR INPUT (ADC)        | CONTROL OUTPUT (DAC / PWM)
 * ----------------------------------------------------------------------------
 *   R   | PA0 (ADC1_IN1  / Ardu A0) | PA4 (DAC1_OUT1 / Ardu A2)
 *   S   | PA1 (ADC1_IN2  / Ardu A1) | PA5 (DAC1_OUT2 / Ardu D13)
 *   T   | PB0 (ADC1_IN15 / Ardu A3) | PA8 (TIM1_CH1  / Ardu D7)
 * ============================================================================ */

typedef struct {
  float e[3]; // Histórico de erros: [0]=atual, [1]=k-1, [2]=k-2
  float u[3]; // Histórico de ações: [0]=atual, [1]=k-1, [2]=k-2
} PR_Estado_t;

// State exposed to main.c
extern PR_Estado_t pr_fase_r;
extern PR_Estado_t pr_fase_s;
extern PR_Estado_t pr_fase_t;

// Dummy Sine Wave LUT (used for DDS tests)
extern uint16_t sine_lut[SINE_POINTS];

// Telemetry state
extern volatile bool capture_requested;
extern volatile int capture_idx;

// Initializes the PR states and pre-computes the Sine LUT
void app_control_init(void);

// Encapsulates the PR equation (called from control ISR)
float calcular_controle_PR(PR_Estado_t *estado, float erro_atual);

// Encapsulates telemetry storage (returns true when buffer is full)
bool app_control_store_telemetry(uint16_t val_r, uint16_t val_s, uint16_t val_t);

// RMS mathematical loop for background thread
void app_control_calc_rms(float *rms_r, float *rms_s, float *rms_t);