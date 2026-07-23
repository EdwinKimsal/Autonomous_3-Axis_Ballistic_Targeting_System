void move_servo(Servo &servo, float angle) {
  float current_servo_angle = servo.read();
  int step = (angle > current_servo_angle) ? 1 : -1;

  while (abs(angle - current_servo_angle) > 1) {
    current_servo_angle = step + current_servo_angle;
    servo.write(round(current_servo_angle));
    delay(MS_PER_DEGREE);
  }
  servo.write(angle);
}

void launch_ball(Servo servo) {
  move_servo(servo, 180); // Update to correct value
}