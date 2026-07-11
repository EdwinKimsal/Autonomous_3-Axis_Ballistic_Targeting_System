float calc_curr_rpm (int hall_pin) {
  // Initiate vars for function
  int count = 0;
  unsigned long start_time = millis();
  unsigned long curr_time = millis();

  // Iterate for the given time span
  int last_read = 0;
  while ((curr_time - start_time) < TIME_DIFF_HALL) {
    if (digitalRead(hall_pin) == LOW && last_read == 0) { // The magnet is above the sensor and was not above last read
      count = count + 1;
      last_read = 1;
    }
    if (digitalRead(hall_pin) == HIGH && last_read == 1) { // The magnet is not above the sensor and was above last read
      last_read = 0;
    }

    // Time
    curr_time = millis();
  }

  // Calculate rpm
  float rpm = (count / (2 * TIME_DIFF_HALL)) * 1000 * 60; // 1000 * 60 comes from 1000ms in 1s and 60s in 1m

  Serial.print("RPM: "); Serial.println(rpm);
  return rpm;
}