// Get info about path for given velocity
float get_drag_path_info(float vel, float angle, float local_time_diff) {
  // Initialize position at the origin
  float pos_x = 0;
  float pos_y = 0;

  // Calculate directional velocities
  float vel_x = vel * cos(angle);
  float vel_y = vel * sin(angle);

  // Iterate until by target or on downward stretch
  while ((pos_y >= pos.delta_y || vel_y >= 0) && pos_x < pos.delta_xz) {
    // Calcuate speed
    float speed = sqrt(vel_x*vel_x + vel_y*vel_y);

    // Calculate accelerations
    float acc_x = -DRAG_FACTOR * speed * vel_x;
    float acc_y = -GRAVITY - DRAG_FACTOR * speed * vel_y;

    // Update velocities
    vel_x = vel_x + (acc_x * local_time_diff);
    vel_y = vel_y + (acc_y * local_time_diff);

    // Update positions
    pos_x = pos_x + (vel_x * local_time_diff);
    pos_y = pos_y + (vel_y * local_time_diff);
  }

  // Find and return final distance
  float dist;
  if (pos_x < pos.delta_xz) {
    dist = pos_x - pos.delta_xz;
  } else {
    dist = pos_y - pos.delta_y;
  }
  return dist;
}


// Update velocity function
float update_shot(float vel, float dist) {
  vel = vel - (dist * DIFF_FACTOR);
  return vel;
}


// Function to get the needed initial velocity
float get_init_velocity() {
  // Locally convert theta to radians
  float theta_rad = angles.theta * PI / 180.0;

  // Initial velocity guess based on ideal situations
  float vel = (pos.delta_xz / cos(theta_rad)) * sqrt(GRAVITY / (2 * (pos.delta_xz * tan(theta_rad) - pos.delta_y)));
  vel = vel*vel;
  
  // Iterate until good enough or reach max iterations
  for (int i = 0; i < MAX_ITER; i++) {
    float dist = get_drag_path_info(vel, theta_rad, TIME_DIFF);
    if (fabs(dist) > DELTA_GOAL) {
      vel = update_shot(vel, dist);
    }
    else {
      break;
    }
  }

  // Return init velocity
  return vel;
}