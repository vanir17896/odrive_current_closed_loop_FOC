#ifndef BRAKE_RESISTOR_H
#define BRAKE_RESISTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BR_FAULT_NONE = 0U,
    BR_FAULT_CONFIG = 1U << 0,
    BR_FAULT_VBUS = 1U << 1,
    BR_FAULT_UNDERVOLTAGE = 1U << 2,
    BR_FAULT_OVERVOLTAGE = 1U << 3,
    BR_FAULT_GATE_SUPPLY = 1U << 4,
    BR_FAULT_PULSE_CURRENT = 1U << 5
} brake_resistor_fault_t;

typedef struct
{
    float off_v;
    float on_v;
    float full_v;
    float undervoltage_v;
    float overvoltage_v;
    /* Minimum resistance including tolerance: 0.47 * 0.95 for a J resistor. */
    float resistance_min_ohm;
    /* Approved for the ACTUAL resistor mounting; not inferred from its label. */
    float power_limit_w;
    float pulse_current_limit_a;
    /* Must leave enough low-side time to recharge the bootstrap capacitor. */
    float duty_limit;
} brake_resistor_config_t;

typedef struct
{
    float vbus;
    float duty;
    float estimated_power_w; /* Upper estimate using minimum resistance. */
    uint32_t faults;
    bool enabled;
    bool bootstrap_ready;
} brake_resistor_state_t;

/* Owns TIM2 CH3/CH4 exclusively. Call once AFTER MX_TIM2_Init(), motor OFF.
 * Requires the existing PWM2 CH3 active-low / CH4 active-high configuration.
 * A successful init leaves both gate commands LOW. No hardware is automatically enabled.
 */
bool brake_resistor_init(const brake_resistor_config_t *config);

/* Call from main with motor OFF and ADC running. Never clears a latched fault.
 * gate_supply_ready refers to U6's GVDD supply, NOT simply nFAULT == HIGH.
 */
bool brake_resistor_enable(float vbus, bool gate_supply_ready);

/* Stop motor first. Both gate commands go LOW at the next TIM2 update.
 * Do not disable merely because motor stopped: regeneration may continue.
 */
void brake_resistor_disable(void);

/* One call per fresh Vbus sample (~8 kHz). Returns motor permission.
 * Caller MUST turn motor PWM off on false. Keep calling after motor faults:
 * an overvoltage fault stops the motor but keeps the dump path operating.
 * No SPI, delay, GPIO switching or thermal model in this fast path.
 */
bool brake_resistor_update(float vbus, bool gate_supply_ready);

/* Read a consistent snapshot from main or ISR. */
brake_resistor_state_t brake_resistor_get_state(void);

/* Motor permission: enabled, bootstrap primed and no latched brake faults. */
bool brake_resistor_is_ready(void);

/* Explicit reset: motor OFF, disabled, Vbus in idle range, GVDD ready.
 * Does NOT assert the resistor is cool; caller must establish that physically.
 */
bool brake_resistor_clear_faults(float vbus, bool gate_supply_ready);

#endif
