void set_rpm(float needed_rpm){
  float curr_rpm_diff_left;
  float curr_rpm_diff_right;

  // Calculate the initial step
  float curr_step_left = init_step(needed_rpm);
  float curr_step_right = init_step(needed_rpm);

  while (true) {
    // Set new step
    analogWrite(DC_CONTROL_PIN_LEFT, curr_step_left);
    analogWrite(DC_CONTROL_PIN_RIGHT, curr_step_right);

    curr_rpm.left = step_rpm(curr_step_left, HALL_PIN_LEFT);
    curr_rpm.right = step_rpm(curr_step_right, HALL_PIN_RIGHT);

    // Get RPM differnce
    curr_rpm_diff_left = curr_rpm.left - needed_rpm;
    curr_rpm_diff_right = curr_rpm.right - needed_rpm;

    // Correct speed
    if (curr_rpm_diff_left >= 0 && curr_rpm_diff_left <= RPM_DIFF && curr_rpm_diff_right >= 0 && curr_rpm_diff_right <= RPM_DIFF) {
      break;
    }

    // Current step is over max step
    if (curr_step_left >= (TOTAL_STEPS-1) || curr_step_right >= (TOTAL_STEPS-1)) { // Current step is over max step
      break;
    }

    // Left
    if (fabs(curr_rpm_diff_left) < RPM_DIFF) {
      if (curr_rpm_diff_left < 0) {
        curr_step_left = curr_step_left + 1;
      } else {
        curr_step_left = curr_step_left - 1;
      }
    }

    // Right
    if (fabs(curr_rpm_diff_right) < RPM_DIFF) {
      if (curr_rpm_diff_right < 0) {
        curr_step_right = curr_step_right + 1;
      } else {
        curr_step_right = curr_step_right - 1;
      }
    }

    // Show step and RPM Diff
    Serial.print("Left: "); Serial.print(curr_step_left); Serial.print(", "); Serial.println(curr_rpm_diff_left);
    Serial.print("Right: "); Serial.print(curr_step_right); Serial.print(", "); Serial.println(curr_rpm_diff_right);
  }
  Serial.println();
}


float step_rpm(int step, int hall_pin) {
  // Set variables
  float last_rpm_read = 0;
  float curr_rpm_read = calc_curr_rpm(hall_pin);

  // Read until stable
  while (abs(curr_rpm_read - last_rpm_read) > STABLE_RPM_DIFF) {
    last_rpm_read = curr_rpm_read;
    curr_rpm_read = calc_curr_rpm(hall_pin);
  }

  return curr_rpm_read;
}