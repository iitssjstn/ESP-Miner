#include <math.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "global_state.h"
#include "nvs_config.h"
#include "asic.h"
#include "autotune_task.h"

// Deliberately independent from power_management_task's hardware throttle
// constants: this is a soft, conservative comfort limit that should trip
// well before the hardware safety cutoff ever gets involved.
#define POLL_RATE_MS 2500
#define AUTOTUNE_TEMP_LIMIT_C 68.0f
#define AUTOTUNE_MAX_USER_TEMP_C 74.0f      // not a comfort limit: power_management stops mining above 75C, so reacting any later is useless
#define DOMAIN_SHORTFALL_LIMIT 0.50f       // a single hash domain running below 50% of its expected share counts as unstable
#define ERROR_RATE_LIMIT_PCT 2.0f          // >2% ASIC error rate counts as unstable
#define PERFORMANCE_MAX_ERROR_PCT 1.75f    // Performance mode climbs past 1% when it yields more valid hashes, but keeps this margin below the 2% instability cutoff
#define PROACTIVE_ERROR_RATE_PCT 1.0f      // stop climbing and shave voltage once error rate reaches this, before the harder instability cutoff

// Check-counts below are scaled to POLL_RATE_MS so the real-world durations
// stay the same as before (poll rate went 10s -> 2.5s for faster settings
// pickup, so counts went up 4x to compensate) - only the responsiveness to
// settings changes improved, none of the actual safety timing changed.
#define STABLE_CHECKS_BEFORE_ACTION 24       // ~60s of stability in Eco mode before an adjustment
#define PERFORMANCE_STABLE_CHECKS_BEFORE_ACTION 12 // ~30s in Performance mode; temperature and instability checks remain unchanged
#define PERFORMANCE_HOLD_CHECKS 1440              // ~1 hour at the 2.5s poll rate
#define RESCUE_COOLDOWN_CHECKS 72             // ~180s hold after a rescue before the next climb/shave - a rescue means the lower voltage genuinely failed, not noise, so prove real stability before retesting that same edge
#define RETREAT_COOLDOWN_CHECKS 12            // ~30s cooldown between frequency retreats - lets each step actually prove itself instead of cascading down every poll
#define OVERTEMP_COOLDOWN_CHECKS 48           // ~120s cooldown after an overtemp-triggered reduction - thermal mass takes longer to actually settle than a voltage/power reading does
#define UNSTABLE_CONFIRM_CHECKS 4             // ~10s on top of the averaged error rate before reacting
#define CEILING_RETEST_CHECKS 8640            // ~6h: a learned frequency ceiling expires, conditions (ambient temperature) change
#define MAX_CONSECUTIVE_RESCUES 3

#define VENDOR_VOLTAGE_STEP_MV 25
#define OVERCLOCK_VOLTAGE_STEP_MV 10
#define OVERCLOCK_VOLTAGE_HEADROOM_MV 150 // soft ceiling above vendor max when custom settings are unlocked

#define VENDOR_FREQUENCY_STEP_MHZ 10.0f
#define OVERCLOCK_FREQUENCY_STEP_MHZ 5.0f
#define BEYOND_VENDOR_NO_FREQUENCY_CAP 65535.0f // beyond-vendor with Max Frequency 0: no fixed cap, temp/power/stability decide
#define USER_TEMP_MARGIN_C 1.0f                 // stop climbing this far below the user's Max Temp, so it settles instead of bouncing off the limit
#define HOT_OVERSHOOT_C 2.0f                    // further above the temp limit than this: reduce every ~30s instead of every ~120s
#define VR_TEMP_CEILING_C 94.0f                 // stop climbing; power_management shuts down hard at 105C
#define VR_TEMP_LIMIT_C 99.0f                   // actively reduce
#define INPUT_VOLTAGE_MARGIN 0.95f              // supply sagging below 95% of nominal: no further climbing
#define SAFETY_FREQUENCY_STEP 0.025f            // safety reductions drop at least 2.5% frequency, a 5MHz step barely cools
#define BEYOND_VENDOR_TEMP_MARGIN_C 2.0f        // beyond-vendor without a user Max Temp: stop climbing this far below the overtemp limit
#define UNSTABLE_FLOOR_RELEASE_MHZ 25.0f        // the learned voltage floor only lapses after a real frequency drop, not a small ease
#define MAX_CUSTOM_VOLTAGE_STEP_MV 50       // a typo in the custom step must not turn into a huge voltage jump
#define MAX_CUSTOM_FREQUENCY_STEP_MHZ 50.0f
#define ECO_EFFICIENCY_TOLERANCE 0.98f // allow 2% noise before treating a climb as an efficiency regression
#define PROACTIVE_POWER_MARGIN 0.95f // stop climbing at 95% of the global power limit, before the cap is actually hit
// ~20s time constant: after the 60s stable window following a climb the average
// has caught up ~95% of the step, so Eco efficiency comparisons aren't skewed by lag.
#define POWER_AVERAGE_ALPHA ((float) POLL_RATE_MS / 20000.0f)
#define ERROR_AVERAGE_ALPHA ((float) POLL_RATE_MS / 20000.0f) // ~20s time constant: decisions use a smoothed error rate, not one noisy reading
#define ERROR_SAMPLE_MAX_PCT 10.0f // one extreme sample must not dominate the average
#define CLEAN_ERROR_PCT 0.5f // below this a climb cannot have lost valid hashrate, no need to wait for the full evaluation
#define VALID_EVAL_CHECKS 24 // ~60s after a climb (or boost) before judging whether it raised the valid hashrate

static const char * TAG = "autotune";

static uint16_t voltage_table_min(const AsicConfig * asic)
{
    return asic->voltage_options[0];
}

static uint16_t voltage_table_max(const AsicConfig * asic)
{
    uint16_t max = asic->voltage_options[0];
    for (int i = 0; asic->voltage_options[i] != 0; i++) {
        max = asic->voltage_options[i];
    }
    return max;
}

static uint16_t frequency_table_max(const AsicConfig * asic)
{
    uint16_t max = asic->frequency_options[0];
    for (int i = 0; asic->frequency_options[i] != 0; i++) {
        max = asic->frequency_options[i];
    }
    return max;
}

// Finer 5MHz steps once climbing beyond the vendor table (same idea as the
// voltage step split below): precise adjustments matter more when you're
// already outside the tested/validated range. In Performance mode, a user-set
// custom step (>0) overrides both of these entirely - full manual control.
static float frequency_step(const AsicConfig * asic, float current_frequency, bool overclock_enabled, bool performance_mode)
{
    if (performance_mode) {
        float custom_step = nvs_config_get_float(NVS_CONFIG_AUTOTUNE_FREQUENCY_STEP);
        if (custom_step > 0.0f) {
            return custom_step < MAX_CUSTOM_FREQUENCY_STEP_MHZ ? custom_step : MAX_CUSTOM_FREQUENCY_STEP_MHZ;
        }
    }
    return (overclock_enabled && current_frequency >= (float) frequency_table_max(asic))
           ? OVERCLOCK_FREQUENCY_STEP_MHZ : VENDOR_FREQUENCY_STEP_MHZ;
}

// Same idea, for voltage: a user-set custom step (>0) in Performance mode
// overrides the vendor/overclock split below entirely.
static uint16_t voltage_step(const AsicConfig * asic, uint16_t current_voltage, bool overclock_enabled, bool performance_mode)
{
    if (performance_mode) {
        uint16_t custom_step = nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_VOLTAGE_STEP);
        if (custom_step > 0) {
            return custom_step < MAX_CUSTOM_VOLTAGE_STEP_MV ? custom_step : MAX_CUSTOM_VOLTAGE_STEP_MV;
        }
    }
    return (overclock_enabled && current_voltage >= voltage_table_max(asic))
           ? OVERCLOCK_VOLTAGE_STEP_MV : VENDOR_VOLTAGE_STEP_MV;
}

// Performance mode raises and shaves in fine steps, so it doesn't spend more
// heat and power than the frequency needs. A custom step still wins.
static uint16_t fine_voltage_step(const AsicConfig * asic, uint16_t current_voltage, bool overclock_enabled, bool performance_mode)
{
    uint16_t step = voltage_step(asic, current_voltage, overclock_enabled, performance_mode);
    if (performance_mode && nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_VOLTAGE_STEP) == 0 && step > OVERCLOCK_VOLTAGE_STEP_MV) {
        return OVERCLOCK_VOLTAGE_STEP_MV;
    }
    return step;
}

// Effective ceilings: a user-set value (>0) wins, otherwise fall back to the
// vendor table max. A user value beyond the vendor table only applies when
// Custom Settings (overclock) is unlocked - same "understand the risks" gate
// used everywhere else in the settings UI.
static uint16_t effective_max_voltage(const AsicConfig * asic, bool overclock_enabled)
{
    uint16_t vendor_max = voltage_table_max(asic);
    uint16_t base_ceiling = overclock_enabled ? (vendor_max + OVERCLOCK_VOLTAGE_HEADROOM_MV) : vendor_max;
    uint16_t user_max = nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_MAX_VOLTAGE);

    if (user_max == 0) {
        return base_ceiling;
    }
    // Never above the overclock headroom either: the user value only lowers the ceiling.
    return user_max < base_ceiling ? user_max : base_ceiling;
}

static float effective_max_frequency(const AsicConfig * asic, bool overclock_enabled, bool beyond_vendor)
{
    float vendor_max = (float) frequency_table_max(asic);
    float user_max = nvs_config_get_float(NVS_CONFIG_AUTOTUNE_MAX_FREQUENCY);

    if (user_max <= 0.0f) {
        // 0 really means "no fixed limit" once the user opted into beyond-vendor
        // tuning: climbing is then stopped only by temperature, power and stability.
        return beyond_vendor ? BEYOND_VENDOR_NO_FREQUENCY_CAP : vendor_max;
    }
    return overclock_enabled ? user_max : (user_max < vendor_max ? user_max : vendor_max);
}

// Checks every individual hash domain against its expected share of the total
// hashrate. Catches a single degraded/failing domain that an aggregate-only
// check could mask (e.g. 3 healthy domains hiding one dead one on a 4-domain ASIC).
static bool any_domain_underperforming(GlobalState * GLOBAL_STATE)
{
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    int asic_count = GLOBAL_STATE->DEVICE_CONFIG.family.asic_count;
    int hash_domains = GLOBAL_STATE->DEVICE_CONFIG.family.asic.hash_domains;

    if (hash_domains <= 1 || pm->expected_hashrate <= 0.0f) {
        return false; // nothing to compare per-domain on single-domain ASICs
    }

    float expected_per_domain = pm->expected_hashrate / (float)(asic_count * hash_domains);

    for (int asic_nr = 0; asic_nr < asic_count; asic_nr++) {
        for (int domain_nr = 0; domain_nr < hash_domains; domain_nr++) {
            asic_domain_measurement_t measurement = {0};
            if (ASIC_get_domain_measurement(GLOBAL_STATE, asic_nr, domain_nr, &measurement) != ESP_OK) {
                continue;
            }
            if (measurement.hashrate < expected_per_domain * DOMAIN_SHORTFALL_LIMIT) {
                ESP_LOGW(TAG, "ASIC %d domain %d underperforming: %.2f Gh/s (expected ~%.2f)",
                         asic_nr, domain_nr, measurement.hashrate, expected_per_domain);
                return true;
            }
        }
    }
    return false;
}

// Performance-mode temp ceiling set by the user (0 = not set), clamped so it
// always trips before the hardware overheat shutdown in power_management_task.
static float user_max_temp_c(void)
{
    float user_max_temp = nvs_config_get_float(NVS_CONFIG_AUTOTUNE_MAX_TEMP);
    if (user_max_temp <= 0.0f) {
        return 0.0f;
    }
    return user_max_temp < AUTOTUNE_MAX_USER_TEMP_C ? user_max_temp : AUTOTUNE_MAX_USER_TEMP_C;
}

static int16_t step_delta_mhz(float new_frequency, float old_frequency)
{
    return (int16_t) lroundf(new_frequency - old_frequency);
}

static bool read_is_unstable(GlobalState * GLOBAL_STATE, float error_avg_pct, float * out_temp, bool * out_overtemp,
                             bool * out_very_hot, const char ** out_reason)
{
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;

    float temp = pm->chip_temp_avg > pm->chip_temp2_avg ? pm->chip_temp_avg : pm->chip_temp2_avg;
    *out_temp = temp;
    *out_overtemp = false;
    *out_very_hot = false;
    *out_reason = "stable";

    // In Performance mode, the user's own temp ceiling (if set) IS the real
    // limit - not just a soft "stop climbing" marker. Otherwise a custom
    // ceiling above the 68C default would never actually be reachable: this
    // check would keep calling it unstable and retreating well below it.
    float temp_limit = AUTOTUNE_TEMP_LIMIT_C;
    if (nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_PROFILE)) {
        float user_max_temp = user_max_temp_c();
        if (user_max_temp > 0.0f) {
            temp_limit = user_max_temp;
        }
    }

    if (temp > temp_limit) {
        *out_overtemp = true;
        *out_very_hot = temp > temp_limit + HOT_OVERSHOOT_C || temp >= AUTOTUNE_MAX_USER_TEMP_C;
        *out_reason = "overtemp";
        return true;
    }
    if (pm->vr_temp > VR_TEMP_LIMIT_C) {
        *out_overtemp = true;
        *out_very_hot = true;
        *out_reason = "vr_temp";
        return true;
    }

    // Deliberately not using instantaneous current_hashrate vs expected here:
    // it's noisy enough (job-timing variance) that it can flag "unstable" on
    // pure noise even at 0% hash error, which stalls climbing indefinitely.
    // The ASIC-reported error rate below is a much cleaner, direct signal of
    // real instability, and the per-domain check below still catches a fully
    // dead domain that error rate alone wouldn't (no errors from a domain
    // producing nothing).
    // Averaged on purpose: a one-second sample only holds a handful of error
    // counts, so at a true 1.5% roughly one in four samples reads above 2%.
    if (error_avg_pct > ERROR_RATE_LIMIT_PCT) {
        *out_reason = "error_rate";
        return true;
    }

    if (any_domain_underperforming(GLOBAL_STATE)) {
        *out_reason = "domain_underperforming";
        return true;
    }

    return false;
}

static void mark_action_time(AutotuneModule * at)
{
    at->last_action_time_s = (uint32_t)(esp_timer_get_time() / 1000000);
}

void autotune_task(void *pvParameters)
{
    GlobalState * GLOBAL_STATE = (GlobalState *) pvParameters;
    AutotuneModule * at = &GLOBAL_STATE->AUTOTUNE_MODULE;
    const AsicConfig * asic = &GLOBAL_STATE->DEVICE_CONFIG.family.asic;

    uint16_t vendor_min_mv = voltage_table_min(asic);
    float floor_freq_mhz = asic->default_frequency_mhz;

    at->state = AUTOTUNE_STATE_IDLE;
    at->reason = "disabled";
    at->stable_checks = 0;
    at->unstable_checks = 0;
    at->backoff_remaining = 0;
    at->performance_hold_remaining = 0;
    at->rescue_attempts = 0;
    at->last_step_mv = 0;
    at->last_step_mhz = 0;
    at->last_action_time_s = 0;
    at->last_efficiency_ghs_w = 0.0f;
    at->temperature_c = 0.0f;
    at->power_w = 0.0f;
    at->power_1m_w = 0.0f;
    at->error_rate_pct = 0.0f;
    at->efficiency_ghs_w = 0.0f;
    at->unstable_ceiling_mhz = 0.0f;
    at->eco_peak_found = false;
    bool rescue_limit_warned = false;

    // Countdowns for reactions, independent of backoff_remaining (which only
    // gates climbing/shaving). A long rescue cooldown must never delay a
    // safety reduction, and a fresh rescue must not immediately trigger the
    // next one while the error rate is still catching up.
    int safety_backoff = 0;
    int reaction_backoff = 0;

    // Lowest voltage known to fail at (or above) unstable_floor_freq_mhz. Voltage
    // shaving never goes back down to it, which breaks the shave -> unstable ->
    // rescue -> shave cycle. Only meaningful while the frequency is not lower.
    uint16_t unstable_floor_mv = 0;
    float unstable_floor_freq_mhz = 0.0f;

    bool last_performance_mode = nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_PROFILE);

    // True while the most recent autotune action was an efficiency voltage shave:
    // a rising error rate right after it means the shave went one step too far.
    bool last_action_was_shave = false;

    // Performance mode judges every climb by valid hashrate: frequency x (1 - error
    // rate). That is what actually produces shares (and so high-difficulty ones);
    // a step that adds more errors than hashes is undone. eval_from_mhz > 0 means a
    // climb is waiting to be judged against eval_base_valid.
    float error_avg_pct = -1.0f;
    float eval_base_valid = 0.0f;
    float eval_from_mhz = 0.0f;
    int eval_wait = 0;

    const char * hold_reason = "performance_hold"; // what stopped the climb, shown while holding
    float last_ceiling_mhz = 0.0f;
    int ceiling_age = 0;

    ESP_LOGI(TAG, "Starting (voltage floor %umV, frequency floor %g MHz)", vendor_min_mv, floor_freq_mhz);

    TickType_t taskWakeTime = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&taskWakeTime, POLL_RATE_MS / portTICK_PERIOD_MS);

        if (!nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_ENABLED)) {
            at->state = AUTOTUNE_STATE_IDLE;
            at->reason = "disabled";
            at->stable_checks = 0;
            at->unstable_checks = 0;
            at->backoff_remaining = 0;
            at->performance_hold_remaining = 0;
            at->rescue_attempts = 0;
            at->eco_peak_found = false;
            at->last_efficiency_ghs_w = 0.0f;
            at->power_1m_w = 0.0f;
            at->unstable_ceiling_mhz = 0.0f;
            rescue_limit_warned = false;
            safety_backoff = 0;
            reaction_backoff = 0;
            unstable_floor_mv = 0;
            unstable_floor_freq_mhz = 0.0f;
            last_action_was_shave = false;
            error_avg_pct = -1.0f;
            eval_from_mhz = 0.0f;
            continue;
        }

        if (!GLOBAL_STATE->ASIC_initalized || GLOBAL_STATE->SELF_TEST_MODULE.is_active) {
            at->power_1m_w = 0.0f;
            at->performance_hold_remaining = 0;
            error_avg_pct = -1.0f;
            eval_from_mhz = 0.0f;
            continue;
        }

        if (safety_backoff > 0) {
            safety_backoff--;
        }
        if (reaction_backoff > 0) {
            reaction_backoff--;
        }
        if (eval_wait > 0) {
            eval_wait--;
        }

        bool performance_mode = nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_PROFILE);
        // "Beyond Vendor Limit" (Performance mode only) is its own opt-in to tune past
        // the vendor tables, and implies the overclock ceilings/steps for autotune.
        bool beyond_vendor = performance_mode && nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_BEYOND_VENDOR);
        bool overclock_enabled = nvs_config_get_bool(NVS_CONFIG_OVERCLOCK_ENABLED) || beyond_vendor;
        if (!performance_mode) {
            at->performance_hold_remaining = 0;
        }
        if (performance_mode != last_performance_mode) {
            // Efficiency baselines from the other mode don't apply: start the Eco search fresh.
            at->eco_peak_found = false;
            at->last_efficiency_ghs_w = 0.0f;
            eval_from_mhz = 0.0f;
            last_performance_mode = performance_mode;
        }
        uint16_t core_voltage = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
        float core_frequency = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);

        if (unstable_floor_mv > 0 && core_frequency < unstable_floor_freq_mhz - UNSTABLE_FLOOR_RELEASE_MHZ) {
            // Running clearly slower than where the floor was learned - lower voltage may be fine again.
            unstable_floor_mv = 0;
            unstable_floor_freq_mhz = 0.0f;
        }

        uint16_t max_voltage = effective_max_voltage(asic, overclock_enabled);
        float max_frequency = effective_max_frequency(asic, overclock_enabled, beyond_vendor);

        float current_power = GLOBAL_STATE->POWER_MANAGEMENT_MODULE.power;
        float vendor_max_frequency = (float) frequency_table_max(asic);
        float max_power_limit = nvs_config_get_float(NVS_CONFIG_MAX_POWER_LIMIT);
        if (beyond_vendor && max_power_limit <= 0.0f) {
            // No user power limit: the board's own design limit is the reactive ceiling.
            max_power_limit = (float) GLOBAL_STATE->DEVICE_CONFIG.family.max_power;
        }
        bool over_power_limit = max_power_limit > 0.0f && current_power > max_power_limit;

        float error_sample = GLOBAL_STATE->SYSTEM_MODULE.error_percentage;
        if (error_sample > ERROR_SAMPLE_MAX_PCT) {
            error_sample = ERROR_SAMPLE_MAX_PCT;
        }
        if (error_avg_pct < 0.0f) {
            error_avg_pct = error_sample;
        } else {
            error_avg_pct += (error_sample - error_avg_pct) * ERROR_AVERAGE_ALPHA;
        }

        if (at->unstable_ceiling_mhz != last_ceiling_mhz) {
            last_ceiling_mhz = at->unstable_ceiling_mhz;
            ceiling_age = 0;
        } else if (last_ceiling_mhz > 0.0f && ++ceiling_age >= CEILING_RETEST_CHECKS) {
            ESP_LOGI(TAG, "Learned ceiling of %g MHz expired - allowing one retest", last_ceiling_mhz);
            at->unstable_ceiling_mhz = 0.0f;
        }

        float temp = 0.0f;
        bool overtemp = false;
        bool very_hot = false;
        const char * instability_reason = "stable";
        bool unstable = read_is_unstable(GLOBAL_STATE, error_avg_pct, &temp, &overtemp, &very_hot, &instability_reason);

        // Temperature at which climbing stops (Performance mode). Beyond-vendor
        // without a user Max Temp still gets one, just below the overtemp limit,
        // so climbing settles instead of bouncing off overtemp.
        float max_temp_c = user_max_temp_c();
        if (max_temp_c > 0.0f) {
            max_temp_c -= USER_TEMP_MARGIN_C;
        } else if (beyond_vendor) {
            max_temp_c = AUTOTUNE_TEMP_LIMIT_C - BEYOND_VENDOR_TEMP_MARGIN_C;
        }
        PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
        float min_input_mv = GLOBAL_STATE->DEVICE_CONFIG.family.nominal_voltage * 1000.0f * INPUT_VOLTAGE_MARGIN;
        bool vr_ceiling_reached = pm->vr_temp >= VR_TEMP_CEILING_C;
        bool input_sagging = pm->voltage > 0.0f && pm->voltage < min_input_mv;
        bool temp_ceiling_reached = (performance_mode && max_temp_c > 0.0f && temp >= max_temp_c)
                                    || vr_ceiling_reached || input_sagging;
        // Past the vendor table the only limits are reactive, so they need live readings.
        bool sensors_valid = temp > 0.0f && current_power > 0.0f;
        if (over_power_limit || overtemp) {
            // A safety event invalidates the previous Performance target. After
            // recovery, require a fresh stable climb before starting another hold.
            at->performance_hold_remaining = 0;
        }
        if (at->power_1m_w <= 0.0f) {
            at->power_1m_w = current_power;
        } else {
            at->power_1m_w += (current_power - at->power_1m_w) * POWER_AVERAGE_ALPHA;
        }
        // Use the existing one-minute hashrate average for efficiency decisions.
        // Pair it with averaged power so transient readings do not reject a good step.
        float efficiency = (at->power_1m_w > 0.0f) ? GLOBAL_STATE->SYSTEM_MODULE.hashrate_1m / at->power_1m_w : 0.0f;
        at->temperature_c = temp;
        at->power_w = current_power;
        at->error_rate_pct = error_avg_pct;
        at->efficiency_ghs_w = efficiency;

        if (overtemp) {
            at->reason = instability_reason;
        } else if (over_power_limit) {
            at->reason = "power_limit";
        } else if (unstable) {
            at->reason = instability_reason;
        } else if (performance_mode && at->performance_hold_remaining > 0) {
            at->reason = hold_reason;
        } else if (at->backoff_remaining > 0) {
            at->reason = "cooldown";
        } else {
            at->reason = "seeking";
        }
        if (over_power_limit || overtemp) {
            // Distinct from the general instability path on purpose: instability
            // there means "needs more voltage", which would only make an
            // over-power or overtemp situation worse. This always reduces -
            // voltage first, then frequency - and never rescues. Overtemp gets
            // a longer cooldown than a plain power/retreat step: thermal mass
            // takes real time to actually settle, so climbing right back up
            // after 30s just retriggers the same cycle.
            at->stable_checks = 0;
            at->unstable_checks = 0;
            eval_from_mhz = 0.0f; // readings during a safety event can't judge the last climb
            int cooldown = (overtemp && !very_hot) ? OVERTEMP_COOLDOWN_CHECKS : RETREAT_COOLDOWN_CHECKS;
            uint16_t safety_step_mv = voltage_step(asic, core_voltage, overclock_enabled, performance_mode);
            // Going back to a voltage that already failed only trades heat for errors
            // (and a rescue that brings the heat back): lower the frequency instead.
            bool voltage_known_bad = unstable_floor_mv > 0 && core_voltage <= unstable_floor_mv + safety_step_mv
                                     && core_frequency > floor_freq_mhz;

            if (safety_backoff > 0) {
                at->state = AUTOTUNE_STATE_HELD;
            } else if (core_voltage > vendor_min_mv && !voltage_known_bad) {
                uint16_t new_voltage = (core_voltage > vendor_min_mv + safety_step_mv) ? core_voltage - safety_step_mv : vendor_min_mv;

                if (overtemp) {
                    ESP_LOGI(TAG, "Overtemp (%.1fC) - reducing voltage %umV -> %umV, cooling down for %ds",
                             temp, core_voltage, new_voltage, cooldown * POLL_RATE_MS / 1000);
                } else {
                    ESP_LOGI(TAG, "Over power limit (%.1fW > %.1fW) - reducing voltage %umV -> %umV",
                             current_power, max_power_limit, core_voltage, new_voltage);
                }
                nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, new_voltage);
                safety_backoff = cooldown;
                if (at->backoff_remaining < cooldown) {
                    at->backoff_remaining = cooldown;
                }
                at->last_efficiency_ghs_w = 0.0f;
                at->state = AUTOTUNE_STATE_SHAVING;
                at->last_step_mv = (int16_t)(new_voltage - core_voltage);
                mark_action_time(at);
                last_action_was_shave = false;
            } else if (core_frequency > floor_freq_mhz) {
                float step = frequency_step(asic, core_frequency, overclock_enabled, performance_mode);
                if (step < core_frequency * SAFETY_FREQUENCY_STEP) {
                    step = roundf(core_frequency * SAFETY_FREQUENCY_STEP);
                }
                float new_frequency = core_frequency - step;
                if (new_frequency < floor_freq_mhz) {
                    new_frequency = floor_freq_mhz;
                }

                if (overtemp) {
                    ESP_LOGI(TAG, "Overtemp (%.1fC, %s) - reducing frequency %g -> %g MHz, cooling down for %ds",
                             temp, instability_reason, core_frequency, new_frequency, cooldown * POLL_RATE_MS / 1000);
                } else {
                    ESP_LOGI(TAG, "Over power limit (%.1fW > %.1fW) - reducing frequency %g -> %g MHz",
                             current_power, max_power_limit, core_frequency, new_frequency);
                }
                nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, new_frequency);
                safety_backoff = cooldown;
                if (at->backoff_remaining < cooldown) {
                    at->backoff_remaining = cooldown;
                }
                at->last_efficiency_ghs_w = 0.0f;
                at->state = AUTOTUNE_STATE_RETREATING;
                at->last_step_mhz = step_delta_mhz(new_frequency, core_frequency);
                mark_action_time(at);
                last_action_was_shave = false;
            } else {
                at->state = AUTOTUNE_STATE_HELD;
                if (overtemp) {
                    ESP_LOGW(TAG, "Overtemp (%.1fC) but already at voltage and frequency floor - cannot reduce further", temp);
                } else {
                    ESP_LOGW(TAG, "Over power limit (%.1fW > %.1fW) but already at voltage and frequency floor - cannot reduce further",
                             current_power, max_power_limit);
                }
            }
        } else if (unstable) {
            at->stable_checks = 0;
            at->unstable_checks++;
            if (at->unstable_checks >= UNSTABLE_CONFIRM_CHECKS) {
                at->performance_hold_remaining = 0;
                eval_from_mhz = 0.0f; // the instability path takes over judging this frequency
            }

            if (at->unstable_checks < UNSTABLE_CONFIRM_CHECKS) {
                // Single noisy reading - wait for it to repeat before reacting.
                // Leave state as-is so the UI doesn't flicker on a one-off blip.
                ESP_LOGI(TAG, "Unstable reading (%d/%d) - waiting for confirmation before reacting",
                         at->unstable_checks, UNSTABLE_CONFIRM_CHECKS);
            } else if (reaction_backoff > 0) {
                // The previous rescue/retreat hasn't had time to show its effect yet -
                // the error rate lags behind, so reacting again now would stack steps.
                at->state = AUTOTUNE_STATE_HELD;
            } else if (at->rescue_attempts < MAX_CONSECUTIVE_RESCUES && core_voltage < max_voltage
                       && !temp_ceiling_reached
                       && !(max_power_limit > 0.0f && current_power >= max_power_limit * PROACTIVE_POWER_MARGIN)) {
                // The power-limit and temp checks above matter: rescuing (raising
                // voltage) while already near the power cap or temp ceiling would
                // just push power/heat back up and undo the reason a prior shave
                // brought voltage down in the first place - a real oscillation
                // risk. Skip straight to frequency retreat in that case instead.
                uint16_t step = voltage_step(asic, core_voltage, overclock_enabled, performance_mode);
                uint16_t new_voltage = core_voltage + step;
                if (new_voltage > max_voltage) {
                    new_voltage = max_voltage;
                }

                ESP_LOGI(TAG, "Unstable (%.1fC) - rescuing voltage %umV -> %umV", temp, core_voltage, new_voltage);
                nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, new_voltage);
                // Remember the failing voltage so shaving never walks back into it at this frequency.
                // An existing higher floor still applies (we're at or above its frequency), so keep the stricter one.
                if (core_voltage >= unstable_floor_mv) {
                    unstable_floor_mv = core_voltage;
                    unstable_floor_freq_mhz = core_frequency;
                }
                at->rescue_attempts++;
                at->unstable_checks = 0;
                at->unstable_ceiling_mhz = 0.0f; // a ceiling found at the lower voltage no longer applies
                reaction_backoff = RETREAT_COOLDOWN_CHECKS;
                at->backoff_remaining = RESCUE_COOLDOWN_CHECKS;
                at->state = AUTOTUNE_STATE_RESCUING;
                at->last_step_mv = (int16_t)(new_voltage - core_voltage);
                mark_action_time(at);
                last_action_was_shave = false;
            } else if (core_frequency > floor_freq_mhz) {
                // Voltage is maxed out or we've exhausted rescue attempts at this
                // frequency. Retreat is gated by reaction_backoff above so a single
                // rough patch can't cascade multiple steps down before the previous
                // step even gets a chance to prove whether it's actually stable.
                float new_frequency = core_frequency - frequency_step(asic, core_frequency, overclock_enabled, performance_mode);
                if (new_frequency < floor_freq_mhz) {
                    new_frequency = floor_freq_mhz;
                }

                // Remember this failure point so the next climb approaches it more carefully.
                at->unstable_ceiling_mhz = core_frequency;

                ESP_LOGI(TAG, "Unstable at voltage ceiling (%umV) - retreating frequency %g -> %g MHz",
                         core_voltage, core_frequency, new_frequency);
                nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, new_frequency);
                at->rescue_attempts = 0;
                at->unstable_checks = 0;
                rescue_limit_warned = false;
                reaction_backoff = RETREAT_COOLDOWN_CHECKS;
                if (at->backoff_remaining < RETREAT_COOLDOWN_CHECKS) {
                    at->backoff_remaining = RETREAT_COOLDOWN_CHECKS;
                }
                at->last_efficiency_ghs_w = 0.0f;
                at->state = AUTOTUNE_STATE_RETREATING;
                at->last_step_mhz = step_delta_mhz(new_frequency, core_frequency);
                mark_action_time(at);
                last_action_was_shave = false;
            } else {
                at->state = AUTOTUNE_STATE_HELD;
                if (!rescue_limit_warned) {
                    ESP_LOGW(TAG, "Unstable at voltage ceiling (%umV) and frequency floor (%g MHz) - holding, needs manual attention",
                             core_voltage, core_frequency);
                    rescue_limit_warned = true;
                }
            }
        } else {
            if (at->unstable_checks > 0) {
                // Decay instead of a hard reset - a setting that flaps between unstable
                // and stable readings should still accumulate toward the confirmation
                // threshold instead of resetting to 0 on every single good reading.
                at->unstable_checks--;
            }
            if (performance_mode && at->performance_hold_remaining > 0) {
                at->stable_checks = 0;
                at->state = AUTOTUNE_STATE_HOLDING;
                at->performance_hold_remaining--;
                continue;
            }

            rescue_limit_warned = false;
            at->stable_checks++;
            at->state = AUTOTUNE_STATE_STABLE;

            if (at->backoff_remaining > 0) {
                at->backoff_remaining--;
            } else if (at->stable_checks >= (performance_mode
                                             ? PERFORMANCE_STABLE_CHECKS_BEFORE_ACTION
                                             : STABLE_CHECKS_BEFORE_ACTION)) {
                if (performance_mode && eval_from_mhz > 0.0f && eval_wait > 0 && error_avg_pct >= CLEAN_ERROR_PCT) {
                    // The averaged error rate hasn't caught up with the last step yet -
                    // check again next poll instead of judging it on stale numbers.
                    continue;
                }

                // Only a full stable window clears the rescue budget - a single good
                // reading between rough patches must not reset it.
                at->rescue_attempts = 0;

                SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
                efficiency = (at->power_1m_w > 0.0f) ? sys->hashrate_1m / at->power_1m_w : 0.0f;

                bool eco_regressed = !performance_mode && at->eco_peak_found == false
                                      && at->last_efficiency_ghs_w > 0.0f
                                      && efficiency < at->last_efficiency_ghs_w * ECO_EFFICIENCY_TOLERANCE
                                      && core_frequency > floor_freq_mhz;

                bool power_ceiling_near = max_power_limit > 0.0f && current_power >= max_power_limit * PROACTIVE_POWER_MARGIN;
                bool error_rate_near_limit = error_avg_pct >= PROACTIVE_ERROR_RATE_PCT;
                bool can_boost = core_voltage < max_voltage && !temp_ceiling_reached && !power_ceiling_near;

                // Valid hashrate is proportional to frequency x share of error-free results.
                float valid_now = core_frequency * (1.0f - error_avg_pct / 100.0f);
                bool valid_regressed = false;
                if (performance_mode && eval_from_mhz > 0.0f) {
                    // A step that lands above the error margin doesn't pay either: it sits
                    // right at the instability cutoff, where one noisy reading undoes it.
                    if (core_frequency > eval_from_mhz
                        && (valid_now < eval_base_valid || error_avg_pct >= PERFORMANCE_MAX_ERROR_PCT)) {
                        valid_regressed = true;
                    } else {
                        eval_from_mhz = 0.0f; // the step paid off (or the frequency changed elsewhere)
                    }
                }

                // Within ~1 MHz of a frequency that already proved unstable: that's the
                // chip's own ceiling, settle here instead of re-testing it every cycle.
                bool at_unstable_ceiling = at->unstable_ceiling_mhz > 0.0f
                                           && core_frequency + 1.0f >= at->unstable_ceiling_mhz;
                bool beyond_blocked = core_frequency >= vendor_max_frequency && !sensors_valid;

                // A rising error rate stops climbing, except in Performance mode when no
                // more voltage is available: then each step is judged on valid hashrate
                // instead, so it only goes as far as it actually yields more good hashes.
                bool climbing_allowed = !temp_ceiling_reached && (performance_mode || !at->eco_peak_found) && !power_ceiling_near
                                        && !(error_rate_near_limit && (!performance_mode || can_boost))
                                        && !(performance_mode && error_avg_pct >= PERFORMANCE_MAX_ERROR_PCT)
                                        && !valid_regressed && !at_unstable_ceiling && !beyond_blocked;

                if (eco_regressed) {
                    // Eco mode: the last climb step made hash/watt worse - that step
                    // wasn't worth it. Undo it and lock in the previous point as the
                    // efficiency peak; from here on only shave voltage.
                    float new_frequency = core_frequency - frequency_step(asic, core_frequency, overclock_enabled, performance_mode);
                    if (new_frequency < floor_freq_mhz) {
                        new_frequency = floor_freq_mhz;
                    }
                    ESP_LOGI(TAG, "Eco: climb regressed efficiency (%.3f -> %.3f Gh/s/W) - reverting to %g MHz and locking peak",
                             at->last_efficiency_ghs_w, efficiency, new_frequency);
                    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, new_frequency);
                    at->eco_peak_found = true;
                    at->last_efficiency_ghs_w = 0.0f;
                    at->state = AUTOTUNE_STATE_RETREATING;
                    at->last_step_mhz = step_delta_mhz(new_frequency, core_frequency);
                    mark_action_time(at);
                    last_action_was_shave = false;
                } else if (climbing_allowed && core_frequency < max_frequency) {
                    if (at->unstable_ceiling_mhz > 0.0f && core_frequency >= at->unstable_ceiling_mhz) {
                        // Already proven stable at/above the last known failure point - it's stale.
                        at->unstable_ceiling_mhz = 0.0f;
                    }

                    float step = frequency_step(asic, core_frequency, overclock_enabled, performance_mode);
                    if (at->unstable_ceiling_mhz > 0.0f && core_frequency + step >= at->unstable_ceiling_mhz) {
                        // Approaching a known-unstable frequency - creep up in half steps instead
                        // of repeatedly hitting the same failure point at full stride.
                        step = (step / 2.0f > 1.0f) ? step / 2.0f : 1.0f;
                    }
                    float new_frequency = core_frequency + step;
                    if (new_frequency > max_frequency) {
                        new_frequency = max_frequency;
                    }
                    if (at->unstable_ceiling_mhz > 0.0f && new_frequency > at->unstable_ceiling_mhz - 1.0f) {
                        // Never step onto a frequency that already failed - settle just below it.
                        new_frequency = at->unstable_ceiling_mhz - 1.0f;
                    }

                    ESP_LOGI(TAG, "Stable - climbing frequency %g -> %g MHz", core_frequency, new_frequency);
                    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, new_frequency);
                    if (performance_mode) {
                        eval_base_valid = valid_now;
                        eval_from_mhz = core_frequency;
                        eval_wait = VALID_EVAL_CHECKS;
                    }
                    at->last_efficiency_ghs_w = efficiency; // baseline to judge this climb against next time
                    at->state = AUTOTUNE_STATE_CLIMBING;
                    at->last_step_mhz = step_delta_mhz(new_frequency, core_frequency);
                    mark_action_time(at);
                    last_action_was_shave = false;
                } else if ((error_rate_near_limit || valid_regressed) && (performance_mode || last_action_was_shave) && can_boost) {
                    // Performance mode with temp/power headroom: a rising error rate means
                    // this frequency wants a bit more voltage. Add one step now instead of
                    // giving the frequency up - that's how it gets past the point where the
                    // default voltage runs out. In Eco mode this only happens right after a
                    // shave, i.e. it undoes a shave that went one step too far. The current
                    // voltage becomes the floor so shaving never walks back into it.
                    uint16_t step = fine_voltage_step(asic, core_voltage, overclock_enabled, performance_mode);
                    uint16_t new_voltage = core_voltage + step;
                    if (new_voltage > max_voltage) {
                        new_voltage = max_voltage;
                    }

                    if (valid_regressed) {
                        ESP_LOGI(TAG, "Climb to %g MHz lost valid hashrate (%.1f -> %.1f, errors %.2f%%) - raising voltage %umV -> %umV",
                                 core_frequency, eval_base_valid, valid_now, error_avg_pct, core_voltage, new_voltage);
                    } else {
                        ESP_LOGI(TAG, "Stable but error rate rising (%.2f%% >= %.2f%%) - raising voltage %umV -> %umV to keep climbing",
                                 error_avg_pct, PROACTIVE_ERROR_RATE_PCT, core_voltage, new_voltage);
                    }
                    if (eval_from_mhz > 0.0f) {
                        eval_wait = VALID_EVAL_CHECKS; // judge the pending climb again once this voltage has settled
                    }
                    nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, new_voltage);
                    if (core_voltage >= unstable_floor_mv) {
                        unstable_floor_mv = core_voltage;
                        unstable_floor_freq_mhz = core_frequency;
                    }
                    at->unstable_ceiling_mhz = 0.0f; // any ceiling found at the lower voltage no longer applies
                    at->backoff_remaining = RETREAT_COOLDOWN_CHECKS; // let the error rate settle before judging
                    at->last_efficiency_ghs_w = 0.0f;
                    at->state = AUTOTUNE_STATE_RESCUING;
                    at->last_step_mv = (int16_t)(new_voltage - core_voltage);
                    mark_action_time(at);
                    last_action_was_shave = false;
                } else if (valid_regressed) {
                    // The last climb produced fewer valid hashes than before and there's no
                    // voltage headroom left to fix that: undo it and settle below it.
                    ESP_LOGI(TAG, "Climb to %g MHz lost valid hashrate (%.1f -> %.1f, errors %.2f%%) - back to %g MHz",
                             core_frequency, eval_base_valid, valid_now, error_avg_pct, eval_from_mhz);
                    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, eval_from_mhz);
                    at->unstable_ceiling_mhz = core_frequency;
                    at->last_efficiency_ghs_w = 0.0f;
                    at->state = AUTOTUNE_STATE_RETREATING;
                    at->last_step_mhz = step_delta_mhz(eval_from_mhz, core_frequency);
                    eval_from_mhz = 0.0f;
                    mark_action_time(at);
                    last_action_was_shave = false;
                } else if (error_rate_near_limit && !performance_mode && core_frequency > floor_freq_mhz) {
                    // Eco mode (Performance mode judges this on valid hashrate instead and
                    // leaves real instability above 2% to the rescue/retreat path).
                    // Rising error rate means this frequency is marginal at the current
                    // voltage - ease frequency down instead of lowering voltage, which
                    // would only reduce the stability margin further and risk a real
                    // instability event (and the rescue that follows it).
                    float new_frequency = core_frequency - frequency_step(asic, core_frequency, overclock_enabled, performance_mode);
                    if (new_frequency < floor_freq_mhz) {
                        new_frequency = floor_freq_mhz;
                    }

                    ESP_LOGI(TAG, "Stable but error rate rising (%.2f%% >= %.2f%%) - easing frequency %g -> %g MHz",
                             error_avg_pct, PROACTIVE_ERROR_RATE_PCT, core_frequency, new_frequency);
                    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, new_frequency);
                    at->unstable_ceiling_mhz = core_frequency; // climb back to this point carefully next time
                    at->last_efficiency_ghs_w = 0.0f;
                    at->state = AUTOTUNE_STATE_RETREATING;
                    at->last_step_mhz = step_delta_mhz(new_frequency, core_frequency);
                    mark_action_time(at);
                    last_action_was_shave = false;
                } else {
                    // Climbing has stopped: at the frequency ceiling, at the Eco
                    // efficiency peak, or (Performance mode) at the user's temp
                    // ceiling - safe to shave voltage down for efficiency, unless
                    // the error rate is already rising (less voltage would only make
                    // that worse) or the next step would reach a voltage that has
                    // already failed at this frequency.
                    uint16_t step = fine_voltage_step(asic, core_voltage, overclock_enabled, performance_mode);
                    uint16_t new_voltage = (core_voltage > vendor_min_mv + step) ? core_voltage - step : vendor_min_mv;
                    bool hits_unstable_floor = unstable_floor_mv > 0 && new_voltage <= unstable_floor_mv;

                    if (new_voltage < core_voltage && !error_rate_near_limit && !hits_unstable_floor) {
                        if (power_ceiling_near) {
                            ESP_LOGI(TAG, "Stable but near power limit (%.1fW >= %.1fW) - shaving voltage %umV -> %umV instead of climbing",
                                     current_power, max_power_limit * PROACTIVE_POWER_MARGIN, core_voltage, new_voltage);
                        } else if (temp_ceiling_reached) {
                            ESP_LOGI(TAG, "Stable but at temp ceiling (%.1fC >= %.1fC) - shaving voltage %umV -> %umV instead of climbing",
                                     temp, max_temp_c, core_voltage, new_voltage);
                        } else {
                            ESP_LOGI(TAG, "Stable, no more climbing - shaving voltage %umV -> %umV", core_voltage, new_voltage);
                        }
                        nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, new_voltage);
                        at->last_efficiency_ghs_w = 0.0f;
                        at->state = AUTOTUNE_STATE_SHAVING;
                        at->last_step_mv = (int16_t)(new_voltage - core_voltage);
                        mark_action_time(at);
                        last_action_was_shave = true;
                    } else if (performance_mode
                               && (core_frequency >= max_frequency || temp_ceiling_reached || power_ceiling_near || error_rate_near_limit
                                   || at_unstable_ceiling || beyond_blocked)) {
                        at->performance_hold_remaining = PERFORMANCE_HOLD_CHECKS;
                        at->state = AUTOTUNE_STATE_HOLDING;
                        hold_reason = power_ceiling_near ? "hold_power_limit"
                                      : vr_ceiling_reached ? "hold_vr_temp"
                                      : input_sagging ? "hold_input_voltage"
                                      : temp_ceiling_reached ? "hold_max_temp"
                                      : core_frequency >= max_frequency ? "hold_max_frequency"
                                      : beyond_blocked ? "hold_sensor_missing"
                                      : at_unstable_ceiling ? "hold_chip_limit" : "hold_error_rate";
                        at->reason = hold_reason;
                        ESP_LOGI(TAG, "Performance target reached at %g MHz / %umV (%s) - holding for 1 hour",
                                 core_frequency, core_voltage, hold_reason);
                    }
                }
                at->stable_checks = 0;
            }
        }
    }
}
