#include "pid_module.h"

Stand_PID::Stand_PID(double Kp, double Ki, double Kd)
: current_pid(&current_input, &current_output, &current_setpoint, Kp, Ki, Kd, DIRECT),
  PENALTY_COEFFICIENT{0.002f},
  LOOP_DT{0.1f},
  LED_PIN{10},
  nearCount(0),
  farCount(0),
  FAR_REQUIRED(10)
{
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
}

void Stand_PID::toggle_led(){
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
}

void Stand_PID::start(Stand_ACS* stand_acs) {
    current_pid.SetOutputLimits(0, ESC_MAX_ANGLE - ESC_MIN_ANGLE);
    current_pid.SetSampleTime(100);
    current_pid.SetMode(AUTOMATIC);

    current_instant = stand_acs->get_current_instant();
    current_windowed_average = update_windowed_average(current_instant);
}

void Stand_PID::reset_bools() {
    pwmLocked = false;
    nearCount = 0;
    preSeek = false;
    digitalWrite(LED_PIN, LOW);
}

float Stand_PID::update_windowed_average(float new_value) {
    if (window_count < WINDOW_SIZE) {
        values_in_window[window_count] = new_value;
        window_sum += new_value;
        window_count++;
    } else {
        window_sum -= values_in_window[window_index];
        values_in_window[window_index] = new_value;
        window_sum += new_value;
        window_index = (window_index + 1) % WINDOW_SIZE;
    }
    return window_sum / (float)window_count;
}

void Stand_PID::update_current_stats(Stand_ACS* acs) {
    current_instant = acs->get_current_instant();
    current_windowed_average = update_windowed_average(current_instant);
}

void Stand_PID::monitor_and_compute(Stand_ESC* esc, Stand_ACS* acs, Stand_Loadcell* loadcell) {

    now_ms = millis();
    update_current_stats(acs);

    if (current_setpoint <= 0.0) {
        esc->write(ESC_MIN_ANGLE);
        reset_bools();
        return;
    }

    if (!pwmLocked) {

        if (preSeek && current_windowed_average < (current_setpoint - 0.20))
            esc->increment_throttle_by(5);
        else {
            preSeek = false;
            current_input = current_windowed_average;
            current_pid.Compute();
            esc->write(ESC_MIN_ANGLE + current_output);
        }

        if (current_windowed_average >= (current_setpoint - 0.15) &&
            current_windowed_average <= current_setpoint + 0.05)
        {
            if (++nearCount >= 10) {
                pwmLocked = true;
                lockedAngle = esc->get_throttle_angle();
                digitalWrite(LED_PIN, HIGH);
            }
        } else nearCount = 0;
    }

    else {

        if (current_windowed_average < (current_setpoint - 0.50)) {
            if (++farCount >= FAR_REQUIRED) {
                pwmLocked = false;
                preSeek = true;
                return;
            }
        } else farCount = 0;

        esc->write(lockedAngle);
        loadcell_thrust = loadcell->get_thrust();
    }

    if (pwmLocked) {
        penalty_points = 100.0;
        float over = current_windowed_average - current_setpoint;
        if (over > 0) {
            penalty_integral += over * LOOP_DT;
            penalty_points -= PENALTY_COEFFICIENT * penalty_integral;
            if (penalty_points < 0) penalty_points = 0;
        }
    }
}

void Stand_PID::csv_log(unsigned long max_log_count) {

    max_log = max_log_count;

    if (log_count >= max_log && pwmLocked) {
        log_finished = true;
        return;
    }

    if (pwmLocked) {
        Serial.print(now_ms); Serial.print(", ");
        Serial.print(lockedAngle); Serial.print(", ");
        Serial.print(current_windowed_average, 3); Serial.print(", ");
        Serial.print(current_long_time_average, 3); Serial.print(", ");
        Serial.print(loadcell_thrust, 2); Serial.print(", ");
        Serial.println(penalty_points, 3);
        log_count++;
    }
}

bool Stand_PID::is_locked(){
    return pwmLocked;
}