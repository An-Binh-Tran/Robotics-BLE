/**
 ****************************************************************************************
 *
 * @file user_periph_setup.c
 *
 * @brief Peripherals setup and initialization.
 *
 * Copyright (C) 2015. Dialog Semiconductor Ltd, unpublished work.
 *
 ****************************************************************************************
 */
#include <stdbool.h>                 // Standard boolean types (true/false)
#include "rwip_config.h"             // SW configuration
#include "user_periph_setup.h"       // Peripheral configuration
#include "global_io.h"
#include "gpio.h"
#include "uart.h"                    // UART initialization
#include "pwm.h"
#include "app_easy_timer.h"          //Required for Software PWM (< 31 Hz)

// Global variables for 1 ms Hardware-Interrupt PWM (< 31 Hz)
volatile uint8_t  sw_pwm_pin      = 0;
volatile uint16_t sw_pwm_high_ms  = 0;
volatile uint16_t sw_pwm_low_ms   = 0;
volatile uint16_t sw_pwm_tick_cnt = 0;
volatile bool     sw_pwm_is_high  = false;

// Define 4 physically exposed pins on the HJ-580XP module
#define PORT_A GPIO_PORT_0
#define PIN_A  GPIO_PIN_4    // Physical pad P04

#define PORT_B GPIO_PORT_0
#define PIN_B  GPIO_PIN_5    // Physical pad P05

#define PORT_C GPIO_PORT_0
#define PIN_C  GPIO_PIN_6    // Physical pad P06

#define PORT_D GPIO_PORT_1
#define PIN_D  GPIO_PIN_3    // Physical pad P13

// Define the Status LED pin (Physical pad P11)
#define PORT_LED GPIO_PORT_1
#define PIN_LED  GPIO_PIN_1

#ifdef CFG_DEVELOPMENT_DEBUG
void GPIO_reservations(void)
{
#ifdef CFG_PRINTF_UART2
    RESERVE_GPIO(UART2_TX, UART2_TX_GPIO_PORT, UART2_TX_GPIO_PIN, PID_UART2_TX);
    RESERVE_GPIO(UART2_RX, UART2_RX_GPIO_PORT, UART2_RX_GPIO_PIN, PID_UART2_RX);
#endif
    // Reserve stimulation pads and status LED
    RESERVE_GPIO(STIM_A, PORT_A, PIN_A, PID_GPIO);
    RESERVE_GPIO(STIM_B, PORT_B, PIN_B, PID_GPIO);
    RESERVE_GPIO(STIM_C, PORT_C, PIN_C, PID_GPIO);
    RESERVE_GPIO(STIM_D, PORT_D, PIN_D, PID_GPIO);
    RESERVE_GPIO(STATUS_LED, PORT_LED, PIN_LED, PID_GPIO);
}
#endif // CFG_DEVELOPMENT_DEBUG

void set_pad_functions(void)
{
#ifdef CFG_PRINTF_UART2
    GPIO_ConfigurePin(UART2_TX_GPIO_PORT, UART2_TX_GPIO_PIN, OUTPUT, PID_UART2_TX, false);
    GPIO_ConfigurePin(UART2_RX_GPIO_PORT, UART2_RX_GPIO_PIN, INPUT, PID_UART2_RX, false);
#endif
    // Boot: set stimulation pads and status LED LOW
    GPIO_ConfigurePin(PORT_A, PIN_A, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_B, PIN_B, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_C, PIN_C, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_D, PIN_D, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_LED, PIN_LED, OUTPUT, PID_GPIO, false);
}

void periph_init(void)
{
    // Power up peripherals power domain
    SetBits16(PMU_CTRL_REG, PERIPH_SLEEP, 0);
    while (!(GetWord16(SYS_STAT_REG) & PER_IS_UP));

    SetBits16(CLK_16M_REG, XTAL16_BIAS_SH_ENABLE, 1);

    // ROM patch
    patch_func();

    // Init pads
    set_pad_functions();

#ifdef CFG_PRINTF_UART2
    SetBits16(CLK_PER_REG, UART2_ENABLE, 1);
    uart2_init(UART_BAUDRATE_115K2, 3);
#endif

    // Enable pads
    SetBits16(SYS_CTRL_REG, PAD_LATCH_EN, 1);
}

// ===============================================================================
// 3. STIMULATION CONTROL FUNCTIONS
// ===============================================================================
// 1 ms HARDWARE TIMER0 ISR CALLBACK (For Frequencies < 31 Hz)
void software_pwm_cb(void) {
    if (sw_pwm_tick_cnt > 1) {
        sw_pwm_tick_cnt--;
        return;
    }

    if (sw_pwm_is_high) {
        // Pull active pin LOW
        switch (sw_pwm_pin) {
            case 0: GPIO_SetInactive(PORT_A, PIN_A); break;
            case 1: GPIO_SetInactive(PORT_B, PIN_B); break;
            case 2: GPIO_SetInactive(PORT_C, PIN_C); break;
            case 3: GPIO_SetInactive(PORT_D, PIN_D); break;
            case 4:
                GPIO_SetInactive(PORT_C, PIN_C);
                GPIO_SetInactive(PORT_A, PIN_A);
                break;
        }
        sw_pwm_is_high  = false;
        sw_pwm_tick_cnt = sw_pwm_low_ms;
    } else {
        // Push active pin HIGH
        switch (sw_pwm_pin) {
            case 0: GPIO_SetActive(PORT_A, PIN_A); break;
            case 1: GPIO_SetActive(PORT_B, PIN_B); break;
            case 2: GPIO_SetActive(PORT_C, PIN_C); break;
            case 3: GPIO_SetActive(PORT_D, PIN_D); break;
            case 4:
                GPIO_SetActive(PORT_C, PIN_C);
                GPIO_SetActive(PORT_A, PIN_A);
                break;
        }
        sw_pwm_is_high  = true;
        sw_pwm_tick_cnt = sw_pwm_high_ms;
    }
}

void pwm_output_OFF();

// TURN ON FUNCTION (1 ms Timer0 ISR < 31 Hz | Direct Hardware PWM >= 31 Hz)
void pwm_output_ON(uint8_t pin_no, uint16_t freq, uint8_t duty) {
    // 1. Intercept OFF or invalid zero-frequency command
    if (duty == 0 || freq == 0) {
        pwm_output_OFF();
        return;
    }
		if (duty > 100) duty = 100;

    // 2. Cleanly stop any active Timer0 PWM or ISR
    timer0_disable_irq();
    timer0_stop();
    SetBits16(CLK_PER_REG, TMR_ENABLE, 0);

    // 3. Reset ALL target pins to standard GPIO Output LOW (prevents pin bleeding)
    GPIO_ConfigurePin(PORT_A, PIN_A, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_B, PIN_B, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_C, PIN_C, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_D, PIN_D, OUTPUT, PID_GPIO, false);

    // 4. Route based on frequency
    if (freq < 31) {
        // --- 1 ms TIMER0 INTERRUPT PWM (1 Hz to 30 Hz) ---
        uint16_t total_ms = 1000 / freq;
        if (total_ms < 2) total_ms = 2;

        sw_pwm_high_ms = (total_ms * duty + 50) / 100;
        sw_pwm_low_ms  = total_ms - sw_pwm_high_ms;

        // Safety bounds (1 ms minimum)
        if (sw_pwm_high_ms == 0) sw_pwm_high_ms = 1;
        if (sw_pwm_low_ms  == 0) sw_pwm_low_ms  = 1;

        sw_pwm_pin      = pin_no;
        sw_pwm_is_high  = true;
        sw_pwm_tick_cnt = sw_pwm_high_ms;

        // Start HIGH immediately
        switch (pin_no) {
            case 0: GPIO_SetActive(PORT_A, PIN_A); break;
            case 1: GPIO_SetActive(PORT_B, PIN_B); break;
            case 2: GPIO_SetActive(PORT_C, PIN_C); break;
            case 3: GPIO_SetActive(PORT_D, PIN_D); break;
            case 4:
                GPIO_SetActive(PORT_C, PIN_C);
                GPIO_SetActive(PORT_A, PIN_A);
                break;
        }

        // Configure Timer0 ON-counter for exact 1.0 ms interrupt (200 kHz / 200)
        SetBits16(CLK_PER_REG, TMR_ENABLE, 1);
        set_tmr_div(CLK_PER_REG_TMR_DIV_8);                           // 16 MHz / 8 = 2 MHz
        timer0_init(TIM0_CLK_FAST, PWM_MODE_ONE, TIM0_CLK_DIV_BY_10); // 2 MHz / 10 = 200 kHz (5 us/tick)
        timer0_set_pwm_high_counter(0);
        timer0_set_pwm_low_counter(0);
        timer0_set_pwm_on_counter(200);                               // 200 * 5 us = 1.0 ms
        timer0_register_callback(software_pwm_cb);
        timer0_enable_irq();
        timer0_start();

    } else {
        // --- DIRECT HARDWARE PWM (2 MHz Fast Clock, >= 31 Hz) ---
        switch (pin_no) {
            case 0: GPIO_ConfigurePin(PORT_A, PIN_A, OUTPUT, PID_PWM0, false); break;
            case 1: GPIO_ConfigurePin(PORT_B, PIN_B, OUTPUT, PID_PWM0, false); break;
            case 2: GPIO_ConfigurePin(PORT_C, PIN_C, OUTPUT, PID_PWM0, false); break;
            case 3: GPIO_ConfigurePin(PORT_D, PIN_D, OUTPUT, PID_PWM0, false); break;
            case 4:
                GPIO_ConfigurePin(PORT_C, PIN_C, OUTPUT, PID_PWM0, false);
                GPIO_ConfigurePin(PORT_A, PIN_A, OUTPUT, PID_PWM0, false);
                break;
        }

        uint32_t total_ticks = 2000000 / freq;
        uint16_t high_ticks  = (total_ticks * duty) / 100;
        uint16_t low_ticks   = total_ticks - high_ticks;

        if (high_ticks == 0) high_ticks = 1;
        if (low_ticks  == 0) low_ticks  = 1;

        SetBits16(CLK_PER_REG, TMR_ENABLE, 1);
        set_tmr_div(CLK_PER_REG_TMR_DIV_8);
        timer0_init(TIM0_CLK_FAST, PWM_MODE_ONE, TIM0_CLK_NO_DIV);
        timer0_set_pwm_high_counter(high_ticks);
        timer0_set_pwm_low_counter(low_ticks);
        timer0_start();
    }

    // 5. Turn ON Status LED
    GPIO_SetActive(PORT_LED, PIN_LED);
}

// TURN OFF FUNCTION
void pwm_output_OFF(void) {
    // 1. Disable ISR and stop Timer0
    timer0_disable_irq();
    timer0_stop();
    SetBits16(CLK_PER_REG, TMR_ENABLE, 0);

    // 2. Disconnect PWM and pull all stimulation pads strictly LOW
    GPIO_ConfigurePin(PORT_A, PIN_A, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_B, PIN_B, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_C, PIN_C, OUTPUT, PID_GPIO, false);
    GPIO_ConfigurePin(PORT_D, PIN_D, OUTPUT, PID_GPIO, false);

    // 3. Turn OFF Status LED
    GPIO_SetInactive(PORT_LED, PIN_LED);
}
