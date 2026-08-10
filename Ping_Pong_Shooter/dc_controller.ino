void set_rpm(float needed_rpm){
  float curr_rpm_diff_left;
  float curr_rpm_diff_right;

  // Calculate the initial step
  int curr_step_left = init_step(needed_rpm);
  int curr_step_right = init_step(needed_rpm);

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
    if (fabs(curr_rpm_diff_left) <= RPM_DIFF && fabs(curr_rpm_diff_right) <= RPM_DIFF) {
      break;
    }

    // Left
    if (fabs(curr_rpm_diff_left) > RPM_DIFF) {
      if (curr_rpm_diff_left < 0) {
        curr_step_left = curr_step_left + max(1, (int)floor(fabs(curr_rpm_diff_left) / AVERAGE_STEP_CHANGE));
      } else {
        curr_step_left = curr_step_left - max(1, (int)floor(fabs(curr_rpm_diff_left) / AVERAGE_STEP_CHANGE));
      }
    }

    // Right
    if (fabs(curr_rpm_diff_right) > RPM_DIFF) {
      if (curr_rpm_diff_right < 0) {
        curr_step_right = curr_step_right + max(1, (int)floor(fabs(curr_rpm_diff_right) / AVERAGE_STEP_CHANGE));
      } else {
        curr_step_right = curr_step_right - max(1, (int)floor(fabs(curr_rpm_diff_right) / AVERAGE_STEP_CHANGE));
      }
    }

    // Constrain steps
    curr_step_left = constrain(curr_step_left, 0, TOTAL_STEPS - 1);
    curr_step_right = constrain(curr_step_right, 0, TOTAL_STEPS - 1);
  }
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