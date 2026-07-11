// Returns the max tangental velocity of the fly wheel
float calc_max_tan_vel() {
  float max_tan_vel = (PI / 30) * FACTORY_MAX_RPM * (SUPP_VOLT / MAX_VOLT) * FLYWHEEL_R;
  return max_tan_vel;
}


// Calculates and stores pos_xy
void calc_pos_xz() {
  pos.delta_xz = sqrt(pow(pos.delta_x, 2) + pow(pos.delta_z, 2));
}


// Completes binary search for the extrema theta calculations
int angle_binary_search(float vi_max, int min, int max, bool is_min) {
  int curr_extrema = -1;
  while (min <= max) {
    int mid = (min + max) / 2;

    bool is_curr_valid = (get_drag_path_info(vi_max, mid, TIME_DIFF_ANGLE) - DELTA_GOAL) <= 0;

    // Set min, max, and curr_extrema based on extrema type
    if (is_min) {
      if (is_curr_valid) {
        max = mid-1;
        curr_extrema = mid;
      } else {
        min = mid+1;
      }
    } else {
      if (is_curr_valid) {
        min = mid+1;
        curr_extrema = mid;
      } else {
        max = mid-1;
      }
    }
  }

  return curr_extrema;
}


// Returns the RPM needed to shoot ball
float calc_needed_rpm(float vi) {
  float needed_rps = vi / FLYWHEEL_R;
  float needed_rpm = (30 / PI) * needed_rps;

  return needed_rpm;
}


// Find and return the initial step value
int init_step(float needed_rpm) {
  const int rpm_values[] = {
    2790, 3570, 4140, 4650, 5070, 5490, 5790, 5880,
    6300, 6510, 6630, 6780, 6930, 7080, 7170, 7230,
    7290, 7380, 7470, 7530, 7560, 7650, 7680, 7740,
    7800, 7830, 7860, 7890, 7920, 7950, 7980, 8010,
    8010, 8040, 8040, 8070, 8070, 8100, 8130, 8160,
    8160, 8220, 8190, 8250
  };

  const int steps[] = {
    40, 45, 50, 55, 60, 65, 70, 75,
    80, 85, 90, 95, 100, 105, 110, 115,
    120, 125, 130, 135, 140, 145, 150, 155,
    160, 165, 170, 175, 180, 185, 190, 195,
    200, 205, 210, 215, 220, 225, 230, 235,
    240, 245, 250, 255
  };

  int i_lowest_diff = 0;
  for (int i=1; i<sizeof(rpm_values); i++) {
    if (fabs(needed_rpm-rpm_values[i]) < fabs(needed_rpm-rpm_values[i_lowest_diff])) {
      i_lowest_diff = i;
    }
  }

  return steps[i_lowest_diff];
}