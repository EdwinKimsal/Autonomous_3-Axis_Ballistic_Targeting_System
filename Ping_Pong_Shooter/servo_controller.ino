void move_servo(ServoTimer2Plus &servo, float angle) {
  float current_servo_angle = servo.read();
  int step = (angle > current_servo_angle) ? 1 : -1;

  while (abs(angle - current_servo_angle) > 1) {
    current_servo_angle = step + current_servo_angle;
    servo.writeAngle(round(current_servo_angle));
    delay(MS_PER_DEGREE);
  }
  servo.writeAngle(angle);
}