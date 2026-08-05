// Returns the max tangental velocity of the fly wheel
float calc_max_tan_vel() {
  float max_tan_vel = (PI / 30) * FACTORY_MAX_RPM * (SUPP_VOLT / MAX_VOLT) * FLYWHEEL_R;
  return max_tan_vel;
}


// Calculates and stores pos_xy
void calc_pos_xz() {
  pos.delta_xz = sqrt(pow(pos.delta_x, 2) + pow(pos.delta_z, 2));
}


// Returns the RPM needed to shoot ball
float calc_needed_rpm(float vi) {
  float needed_rps = vi / FLYWHEEL_R;
  float needed_rpm = (30 / PI) * needed_rps;

  return needed_rpm;
}


// Find and return the initial step value
int init_step(float needed_rpm, bool is_overclk, int measurement_count) {
  const int rpm_values[measurement_count];
  const int steps[measurement_count];

  if (is_overclk == true) {
    const int temp_rpm_values[measurement_count] = {
      3270, 3390, 3780, 4050, 4380, 4620, 4800, 4950, 5070,
      5310, 5460, 5610, 5880, 5910, 6120, 6180, 6270, 6420,
      6510, 6630, 6750, 6870, 6930, 7110, 7260, 7590, 8430
    };

     const int temp_steps[measurement_count] = {
      500, 520, 540, 560, 580, 600, 620, 640, 660,
      680, 700, 720, 740, 760, 780, 800, 820, 840,
      860, 880, 900, 920, 940, 960, 980, 1000, 1020
    };

    memcpy(rpm_values, temp_rpm_values, measurement_count);
    memcpy(steps, temp_steps, measurement_count);
  } else {
    const int temp_rpm_values[measurement_count] = {
      2790, 3570
    };

     const int temp_steps[measurement_count] = {
      40, 45
    };

    memcpy(rpm_values, temp_rpm_values, measurement_count);
    memcpy(steps, temp_steps, measurement_count);
  }

  int i_lowest_diff = 0;
  for (int i=1; i<measurement_count; i++) {
    if (fabs(needed_rpm-rpm_values[i]) < fabs(needed_rpm-rpm_values[i_lowest_diff])) {
      i_lowest_diff = i;
    }
  }

  return steps[i_lowest_diff];
}

void set_correct_position() {
  pos.delta_x = pos.delta_x + BASE_FRONT_TO_LAUNCH_POINT + ((GEAR_TO_BARREL + BALL_RADIUS) * sin(angles.theta));
  pos.delta_y = pos.delta_y + GROUND_TO_TARGET - GROUND_TO_GEAR - ((GEAR_TO_BARREL + BALL_RADIUS) * cos(angles.theta));
}