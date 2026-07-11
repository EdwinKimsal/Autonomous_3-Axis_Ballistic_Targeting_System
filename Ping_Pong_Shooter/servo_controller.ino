void move_servo(Servo servo, float deg) {
  servo.write(deg);
}

void launch_ball(Servo servo) {
  servo.write(180); // Update to correct value
}