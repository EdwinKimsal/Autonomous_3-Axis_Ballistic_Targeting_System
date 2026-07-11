#include <Servo.h>

// Global structs and variables
// Pins
const int HALL_PIN_LEFT = 2;
const int HALL_PIN_RIGHT = 3;

const int PHI_SERVO_PIN = 5;
const int THETA_SERVO_PIN = 6;
const int LAUNCH_SERVO_PIN = 7;

const int DC_CONTROL_PIN_LEFT = 9;
const int DC_CONTROL_PIN_RIGHT = 10;

// Structs
struct Pos {
  float delta_x;
  float delta_y;
  float delta_z;
  float delta_xz;
};
Pos pos = {3.0, 0.15};

struct Angles {
  float theta;
  float phi;
};
Angles angles =  {10};

struct Curr_RPM {
  float left;
  float right;
};
Curr_RPM curr_rpm;

// struct ThetaExtrema {
//   float max_theta;
//   float min_theta;
// };
// ThetaExtrema theta_extrema;

// Ints
const int TOTAL_STEPS = 256;  // Define 0-255 steps per revolution
const int FACTORY_MAX_RPM = 20000;
const int NUM_MAGNETS_PER_WHEEL = 2;
const int SYSTEM_MIN_THETA = 15; // Cannot be greater than 45 deg
const int SYSTEM_MAX_THETA = 75; // Cannot be less than 45 deg
const int MAX_ITER = 1000;
const int RPM_DIFF = 100;
const int STABLE_RPM_DIFF = 20;
const float TIME_DIFF_HALL = 200; // Miliseconds for Hall Sensor readings

// Floats
const float MASS = 0.0027; // Kilograms
const float BALL_RADIUS = 0.02; // Meters
const float AIR_DENSITY = 1.225; // kg/m^3
const float DRAG_COEF = 0.50;
const float GRAVITY = 9.81; // m/s^2
const float TIME_DIFF = 0.005; // Difference in points for main calls
const float TIME_DIFF_ANGLE = 0.100; // Difference in points for angle calls
const float DELTA_GOAL = 0.01;
const float DIFF_FACTOR = 0.75;
const float SUPP_VOLT = 9.6;
const float MAX_VOLT = 24.0;
const float FLYWHEEL_R = 0.035;

// Calculations for global variables
const float AREA = PI * BALL_RADIUS*BALL_RADIUS;
const float DRAG_FACTOR = (0.5 * AIR_DENSITY * DRAG_COEF * AREA) / MASS;

// Setup
void setup () {
  // Start time
  unsigned long start_time = millis();

  // Begin Serial
  Serial.begin(9600); 
  Serial.println();

  // Setup pins
  pinMode(HALL_PIN_LEFT, INPUT_PULLUP);
  pinMode(HALL_PIN_RIGHT, INPUT_PULLUP);

  pinMode(DC_CONTROL_PIN_LEFT, OUTPUT);
  pinMode(DC_CONTROL_PIN_RIGHT, OUTPUT);

  // Calculate and set pos.xz
  calc_pos_xz();
  Serial.print("Pos X: "); Serial.println(pos.delta_x);
  Serial.print("Pos Y: "); Serial.println(pos.delta_y);
  Serial.print("Pos Z: "); Serial.println(pos.delta_z);
  Serial.print("Pos XZ: "); Serial.println(pos.delta_xz);
  Serial.println();

  // Set angles
  if (pos.delta_x == 0) {
    angles.phi = 90;
  } else {
    angles.phi = atan(pos.delta_z / pos.delta_x);
  }
  Serial.print("Theta: "); Serial.println(angles.theta);
  Serial.print("Phi: "); Serial.println(angles.phi);
  Serial.println();

  // Calculate and set max tangental velocity
  float max_tan_vel = calc_max_tan_vel();
  Serial.print("Max Tangental Velocity: "); Serial.println(max_tan_vel);
  Serial.println();

  // Calculate if the shot is possible
  bool is_possible = get_drag_path_info(max_tan_vel, angles.theta * PI / 180, TIME_DIFF_ANGLE) >= 0;
  if (!is_possible) { // End if shot is impossible
    Serial.println("Shot is impossible");
    Serial.println("Ending Execution");
    
    return;
  }

  Serial.println("Shot is possible");
  Serial.println("Continuing Execution...");
  Serial.println();

  // Move system to calculated angles
  // move_servo(theta_servo, angles.theta);
  // move_servo(phi_servo, angles.phi);

  // Calculate needed velocity
  float vi = get_init_velocity();
  Serial.print("Initial Velocity: "); Serial.println(vi);
  Serial.println();

  // Calculate needed RPM
  float needed_rpm = calc_needed_rpm(vi);
  Serial.print("Needed RPM: "); Serial.println(needed_rpm);

  // Make sure step is not too small
  int initial_step_check = init_step(needed_rpm);
  if (initial_step_check < 40) {
    Serial.println("Initial step is too small");
    Serial.print(initial_step_check); Serial.println(" is not greater than or equal to 40");
    Serial.println();

    Serial.println("Shot is impossible");
    Serial.println("Ending Execution");

    return;
  }

  // Set RPM
  set_rpm(needed_rpm);
  Serial.print("Set Left RPM: "); Serial.println(curr_rpm.left);
  Serial.print("Set Right RPM: "); Serial.println(curr_rpm.right);
  Serial.println();

  // Launch
  // launch_ball()
  Serial.println("Ready to launch!");
  Serial.println();

  // Turn off motors
  analogWrite(DC_CONTROL_PIN_LEFT, 0);
  analogWrite(DC_CONTROL_PIN_RIGHT, 0);
  Serial.println("Motors are turned off"); Serial.println();

  unsigned long end_time = millis();
  unsigned long total_time = (end_time - start_time) / 1000; 

  Serial.print("Program completed successfully in "); Serial.print(total_time); Serial.println(" seconds");
}


// Main loop
void loop() {
}