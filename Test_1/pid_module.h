#pragma once

#include <PID_v1.h>
#include "current_module.h"
#include "esc_module.h"
#include "battery_module.h"
#include "load_cell_module.h"

class Stand_PID {

public:

    Stand_PID(double Kp, double Ki, double Kd);

    void start(Stand_ACS* stand_acs);
    void monitor_and_compute(Stand_ESC* esc, Stand_ACS* acs, Stand_Loadcell* loadcell);
    void set_setpoint(double setpoint);
    void set_setpoint_from_serial();
    void csv_log(unsigned long max_log_count = 0);
    bool is_locked();

    // --- LED blink control ---
    bool is_logging_done() { return log_finished; }
    unsigned long get_last_toggle() { return led_last_toggle; }
    void set_last_toggle(unsigned long t) { led_last_toggle = t; }
    void toggle_led();
    
    float current_windowed_average = 0.0f;

private:

    void reset_bools();
    float update_windowed_average(float new_value);
    void update_current_stats(Stand_ACS* stand_acs);

    // Lock / Unlock
    int nearCount;
    int farCount;
    const int FAR_REQUIRED;
    bool pwmLocked = false;
    int lockedAngle = ESC_MIN_ANGLE;
    bool preSeek = true;

    // Moving window filter
    static constexpr uint8_t WINDOW_SIZE = 5;
    float values_in_window[WINDOW_SIZE] = {};
    uint8_t window_index = 0;
    uint8_t window_count = 0;
    float window_sum = 0.0f;

    // PID
    double current_input;
    double current_output;
    double current_setpoint;
    PID current_pid;

    // Penalty system
    double penalty_integral = 0.0;
    double penalty_points = 100.0;
    const float PENALTY_COEFFICIENT;
    const float LOOP_DT;

    // Runtime data
    float current_instant = 0.0f;
    float current_long_time_average = 0.0f;
    float loadcell_thrust = 0.0f;
    unsigned long now_ms = 0;
    unsigned long log_count = 0;
    unsigned long max_log = 0;

    // LED + blink after logging
    const int LED_PIN;
    bool log_finished = false;
    unsigned long led_last_toggle = 0;
};
