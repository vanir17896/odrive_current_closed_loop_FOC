#ifndef POWER_CONFIG_H
#define POWER_CONFIG_H

/* Bench setup: 12 V supply, ODrive v3.6 56 V, 0.47 ohm J resistor.
 * These voltage/current limits are initial software settings for testing,
 * NOT verified SK120 protection thresholds or power-stage ratings.
 * The resistor has no heatsink: do not use its 50 W label as a power budget.
 * The 5 W cap below is a provisional test limit, not a thermal rating.
 */
#define POWER_VBUS_MIN_V                  9.0f
#define POWER_VBUS_MAX_V                 14.0f
#define POWER_BRAKE_OFF_V                12.5f
#define POWER_BRAKE_ON_V                 13.0f
#define POWER_BRAKE_FULL_V               13.5f
#define POWER_BRAKE_RESISTANCE_MIN_OHM   (0.47f * 0.95f)
#define POWER_BRAKE_LIMIT_W               5.0f
#define POWER_BRAKE_PULSE_LIMIT_A        35.0f
#define POWER_BRAKE_DUTY_LIMIT            0.9f

#endif
