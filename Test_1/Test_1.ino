#include "pid_module.h"

Stand_ESC stand_esc(9);
Stand_ACS stand_acs(A1, ACS712_30A);

double Kp = 6.5, Ki = 2.9, Kd = 0.08;
Stand_PID stand_pid(Kp, Ki, Kd);
Stand_Loadcell stand_loadcell;

void setup() {
  Serial.begin(115200);
  wait_on_pullup_button();

  stand_esc.start();
  stand_loadcell.start();
  stand_acs.start();
  stand_pid.start(&stand_acs);
  stand_pid.set_setpoint(15);

  Serial.println("READY.");
}

void loop() {

  stand_pid.monitor_and_compute(&stand_esc, &stand_acs, &stand_loadcell);
  stand_loadcell.update();
  stand_pid.csv_log(500UL);

  if (stand_pid.is_logging_done()) {
      unsigned long now = millis();
      if (now - stand_pid.get_last_toggle() >= 500) {
          stand_pid.toggle_led();
          stand_pid.set_last_toggle(now);
      }
  }

  delay(100);
}

void wait_on_pullup_button() {
  pinMode(2, INPUT_PULLUP);
  Serial.println("Hold button to arm ESC...");
  while (digitalRead(2) == HIGH) delay(50);
  Serial.println("ESC armed.");
}