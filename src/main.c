#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys_clock.h>
#include <zephyr/irq.h>

#include <stm32g4xx.h>
#include <stm32g4xx_ll_bus.h>
#include <stm32g4xx_ll_gpio.h>
#include <stm32g4xx_ll_adc.h>
#include <stm32g4xx_ll_tim.h>

#include "app_control.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* ============================================================================
 * Hardware definitions (NUCLEO-G431RB)
 * ============================================================================
 * 
 * PINOUT CONFIGURATION:
 * ----------------------------------------------------------------------------
 * PHASE | SENSOR INPUT (ADC)        | CONTROL OUTPUT (DAC / PWM)
 * ----------------------------------------------------------------------------
 *   R   | PA0 (ADC1_IN1  / Ardu A0) | PA4 (DAC1_OUT1 / Ardu A2)
 *   S   | PA1 (ADC1_IN2  / Ardu A1) | PA5 (DAC1_OUT2 / Ardu D13)
 *   T   | PB0 (ADC1_IN15 / Ardu A3) | PA8 (TIM1_CH1  / Ardu D7)
 * ----------------------------------------------------------------------------
 * 
 * NOTE: Phase T input was moved to PB0 to avoid conflicts with ST-Link (PA2).
 * ============================================================================ */

// DAC
#define DAC_NODE DT_NODELABEL(dac1)
static const struct device *dac_dev = DEVICE_DT_GET(DAC_NODE);

// PWM (TIM1_CH1)
#define PWM_NODE DT_NODELABEL(pwm1)
static const struct device *pwm_dev = DEVICE_DT_GET(PWM_NODE);

/* ============================================================================
 * Control Loop State (ISR Context)
 * ============================================================================ */

// DDS
static uint32_t phase_acc = 0;
static uint32_t phase_inc = 18775813; // will be auto-calibrated


// PWM filter phase-lead predictor
static float prev_ctrl_t = 0.0f;

// DDS auto-calibration
static uint32_t calib_sample_count = 0;
static uint32_t calib_start_ms = 0;
static bool dds_calibrated = false;

// Safe variables to print from background thread
static bool dds_print_pending = false;
static float calib_elapsed_sec = 0.0f;
static float calib_real_f_loop = 0.0f;

/* ============================================================================
 * Background Tasks
 * ============================================================================ */

static K_THREAD_STACK_DEFINE(rms_stack, 4096);
static struct k_thread rms_thread_data;

static void rms_task_entry(void *p1, void *p2, void *p3);

/* ============================================================================
 * Bare-Metal ADC ISR — Hard Real-Time Context
 * ============================================================================ */

static void adc1_2_isr(const void *arg) {
    ARG_UNUSED(arg);

    // Check if interrupt is from Injected End Of Sequence (JEOS)
    if (LL_ADC_IsActiveFlag_JEOS(ADC1)) {
        LL_ADC_ClearFlag_JEOS(ADC1);

        // ---- 1. Raw ADC values (Atomic read from Injected Data Registers) ----
        int raw_r = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1);
        int raw_s = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_2);
        int raw_t = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_3);

        // ---- 2. Physical error (Volts) via direct math ----
        // STM32G4 has hardware FPU.
        // Constant: 3.3f / 4095.0f = 0.0008058608f
        float err_r = (raw_r * 0.0008058608f) - OFFSET_R;
        float err_s = (raw_s * 0.0008058608f) - OFFSET_S;
        float err_t = (raw_t * 0.0008058608f) - OFFSET_T;

        // ---- 4. Proportional-Resonant Controller ----
        float ctrl_r = calcular_controle_PR(&pr_fase_r, err_r);
        float ctrl_s = calcular_controle_PR(&pr_fase_s, err_s);
        float ctrl_t = calcular_controle_PR(&pr_fase_t, err_t);

        // ---- Compensação Phase-Lead para a Fase T ----
        // Anula o atraso do Filtro RC de 3ª Ordem "prevendo o futuro"
        float ctrl_t_compensado = ctrl_t + ((ctrl_t - prev_ctrl_t) * FILTER_TAU_SAMPLES);
        prev_ctrl_t = ctrl_t;

        // Como o controlador PR não está conectado às saídas físicas neste teste Dummy,
        // silenciamos os alertas de "unused variable" do compilador com (void).
        (void)ctrl_r;
        (void)ctrl_s;
        (void)ctrl_t_compensado;

        // ---- 5/6. Saída Dummy (DDS 3-Fases para testes de DAC/PWM) ----
        // O controlador roda, mas jogamos as senóides puras nas saídas físicas
        uint32_t acc_r = phase_acc;
        uint32_t acc_s = phase_acc + 1431655765; // Defasagem 120 graus (2^32 / 3)
        
        // O Filtro RC de 3ª ordem atrasa o sinal em ~477us.
        // Em 60 Hz (16.66ms de período), 477us equivalem a um avanço no acumulador de:
        // (477us / 16666us) * 2^32 = 122920701
        uint32_t acc_t = phase_acc + 2863311530 + 122920701; // Defasagem 240 graus + Avanço do Filtro

        // SINE_POINTS = 1024 (10 bits). Pegamos os 10 bits mais significativos (32 - 10 = 22)
        uint16_t out_r = sine_lut[acc_r >> 22];
        uint16_t out_s = sine_lut[acc_s >> 22];
        uint16_t out_t = sine_lut[acc_t >> 22];

        DAC1->DHR12R1 = out_r;  // PA4 (Phase R)
        DAC1->DHR12R2 = out_s;  // PA5 (Phase S)
        TIM1->CCR1 = out_t;     // PA8 (Phase T)

        // ---- 7. DDS Phase Accumulator ----
        phase_acc += phase_inc;

        // ---- 8. DDS Auto-Calibration ----
        if (!dds_calibrated) {
            if (calib_sample_count == 0) {
                calib_start_ms = k_uptime_get_32();
            }
            calib_sample_count++;

            if (calib_sample_count == CALIB_SAMPLES) {
                uint32_t delta_ms = k_uptime_get_32() - calib_start_ms;
                calib_elapsed_sec = (float)delta_ms / 1000.0f;
                calib_real_f_loop = CALIB_SAMPLES / calib_elapsed_sec;

                phase_inc = (uint32_t)((60.0f * 4294967296.0f) / calib_real_f_loop);

                dds_print_pending = true;
                dds_calibrated = true;
            }
        }

        // ---- 9. Telemetry -----
        uint16_t v_r = (uint16_t)(ctrl_r + 0.5f);
        uint16_t v_s = (uint16_t)(ctrl_s + 0.5f);
        uint16_t v_t = (uint16_t)(ctrl_t + 0.5f);

        if (app_control_store_telemetry(v_r, v_s, v_t)) {
            // buffer full — RMS thread will process in background
        }
    }
}

/* ============================================================================
 * Background RMS Calculation Thread
 * ============================================================================ */

static void rms_task_entry(void *p1, void *p2, void *p3) {
    (void)p1; (void)p2; (void)p3;
    LOG_INF("RMS Thread started");

    while (1) {
        if (dds_print_pending) {
            LOG_INF("--- DDS CALIBRATED ---");
            LOG_INF("Samples: %u, Elapsed: %.4f s", CALIB_SAMPLES, (double)calib_elapsed_sec);
            LOG_INF("Real F_loop: %.2f Hz", (double)calib_real_f_loop);
            LOG_INF("Phase Increment: %u", phase_inc);
            dds_print_pending = false;
        }

        k_sleep(K_MSEC(4000));

        capture_idx = 0;
        capture_requested = true;

        while (capture_requested) {
            k_sleep(K_USEC(100));
        }

        float rms_r, rms_s, rms_t;
        app_control_calc_rms(&rms_r, &rms_s, &rms_t);
        LOG_INF("RMS: R=%.3f A  S=%.3f A  T=%.3f A", (double)rms_r, (double)rms_s, (double)rms_t);
    }
}

/* ============================================================================
 * DAC + PWM Initialization
 * ============================================================================ */

static int init_dac_and_pwm(void) {
    if (!device_is_ready(dac_dev)) {
        LOG_ERR("DAC not ready");
        return -1;
    }

    struct dac_channel_cfg dac_cfg = {
        .channel_id = 1,
        .resolution = 12,
        .buffered = true,
    };
    if (dac_channel_setup(dac_dev, &dac_cfg) != 0) {
        LOG_ERR("DAC ch1 fail");
        return -1;
    }
    dac_cfg.channel_id = 2;
    if (dac_channel_setup(dac_dev, &dac_cfg) != 0) {
        LOG_ERR("DAC ch2 fail");
        return -1;
    }
    LOG_INF("DAC ready: PA4 (OUT1), PA5 (OUT2)");

    /* PWM */
    if (!device_is_ready(pwm_dev)) {
        LOG_ERR("PWM not ready");
        return -1;
    }
    
    // Inicializa o driver do Zephyr passando um período dummy (~24000 ns) 
    // apenas para garantir que os clocks, GPIO (AF) e MOE sejam ativados corretamente.
    if (pwm_set(pwm_dev, 1, 24000, 0, PWM_POLARITY_NORMAL) != 0) {
        LOG_ERR("PWM set fail");
        return -1;
    }
    
    // Força o hardware (TIM1) a ter o ARR exato de 4095 (12-bits) em Bare-Metal.
    // Isso garante que o valor de out_t (0-4095) encaixe perfeitamente no período.
    LL_TIM_SetPrescaler(TIM1, 0);
    LL_TIM_SetAutoReload(TIM1, PWM_PERIOD);
    
    LOG_INF("PWM ready: PA8 (TIM1_CH1), ARR forced to %u steps", PWM_PERIOD);
    return 0;
}

/* ============================================================================
 * Bare-Metal Timer + ADC Initialization (Injected Channels)
 * ============================================================================ */

static int init_timer_and_adc_baremetal(void) {
    LOG_INF("Initializing Bare-Metal ADC1 (Injected) & TIM2...");

    // 1. Enable Hardware Clocks
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);

    // 2. Configure GPIOs to Analog Mode
    // PA0 (ADC1_IN1 - R), PA1 (ADC1_IN2 - S)
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_0, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_1, LL_GPIO_MODE_ANALOG);
    // PB0 (ADC1_IN15 - T)
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_0, LL_GPIO_MODE_ANALOG);

    // 3. Configure ADC Common Clock (Sync HCLK/4 to ensure stability @ 170MHz)
    LL_ADC_SetCommonClock(__LL_ADC_COMMON_INSTANCE(ADC1), LL_ADC_CLOCK_SYNC_PCLK_DIV4);

    // 4. Power up and Calibrate ADC1
    LL_ADC_DisableDeepPowerDown(ADC1);
    LL_ADC_EnableInternalRegulator(ADC1);
    k_busy_wait(20); // Wait for regulator to stabilize

    LL_ADC_StartCalibration(ADC1, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(ADC1)) {
        // Wait for calibration to finish
    }

    // 5. Configure ADC Injected Channels
    // Rank 1: PA0 (ADC1_IN1)
    LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_1);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    
    // Rank 2: PA1 (ADC1_IN2)
    LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_2, LL_ADC_CHANNEL_2);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_2, LL_ADC_SAMPLINGTIME_12CYCLES_5);

    // Rank 3: PB0 (ADC1_IN15)
    LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_3, LL_ADC_CHANNEL_15);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_15, LL_ADC_SAMPLINGTIME_12CYCLES_5);

    // Sequence length = 3
    LL_ADC_INJ_SetSequencerLength(ADC1, LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS);

    // Trigger on TIM2 TRGO (Hardware Trigger Rising Edge)
    LL_ADC_INJ_SetTriggerSource(ADC1, LL_ADC_INJ_TRIG_EXT_TIM2_TRGO);
    LL_ADC_INJ_SetTriggerEdge(ADC1, LL_ADC_INJ_TRIG_EXT_RISING);

    // 6. Connect Hard-Real-Time Interrupt
    // Since we disabled Zephyr's ADC driver, ADC1_2_IRQn is completely free.
    IRQ_CONNECT(ADC1_2_IRQn, 0, adc1_2_isr, NULL, 0);
    irq_enable(ADC1_2_IRQn);
    LL_ADC_EnableIT_JEOS(ADC1); // Enable Injected End Of Sequence Interrupt

    // 7. Enable ADC
    LL_ADC_ClearFlag_ADRDY(ADC1);
    LL_ADC_Enable(ADC1);
    while (!LL_ADC_IsActiveFlag_ADRDY(ADC1)) {
        // Wait for ADC to be ready
    }

    // 8. Start Injected Conversions (it will pause and wait for TIM2 TRGO)
    LL_ADC_INJ_StartConversion(ADC1);

    // 9. Configure TIM2 using LL
    // Core Clock is 170MHz. Target: 20kHz. Auto-Reload = (170M / 20k) - 1 = 8499.
    // Isso garante que a malha PR (que foi projetada para Ts = 1/20000) rode na frequência correta.
    LL_TIM_SetPrescaler(TIM2, 0);
    LL_TIM_SetAutoReload(TIM2, 8499);
    
    // Enable TRGO generation on Update Event
    LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_UPDATE);
    
    // Start TIM2
    LL_TIM_EnableCounter(TIM2);

    LOG_INF("Bare-Metal ADC/TIM2 running @ 20kHz!");
    return 0;
}

/* ============================================================================
 * main()
 * ============================================================================ */

int main(void) {
    LOG_INF("=== Digital Control PR - NUCLEO-G431RB (Zephyr Bare-Metal) ===");
    LOG_INF("Loop: 20 kHz | DAC: PA4,PA5 | PWM: PA8 | ADC: PA0(R), PA1(S), PB0(T)");

    app_control_init();
    
    if (init_dac_and_pwm() != 0) {
        return -1;
    }
    
    if (init_timer_and_adc_baremetal() != 0) {
        return -1;
    }

    k_thread_create(&rms_thread_data, rms_stack,
                    K_THREAD_STACK_SIZEOF(rms_stack),
                    rms_task_entry, NULL, NULL, NULL,
                    K_PRIO_PREEMPT(5), 0, K_NO_WAIT);

    LOG_INF("System running. Control loop active.");
    
    while (1) { 
        k_sleep(K_FOREVER); 
    }
    
    return 0;
}
