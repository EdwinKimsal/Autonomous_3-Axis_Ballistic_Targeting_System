#include <ServoTimer2Plus.h>

// Global structs and variables
// Custom Parameters
const float X_DIST = 6.0452; // meters; Distance from center of target to base edge of system
const float Y_DIST = 0.0; // meters; Distance from center of target to base edge of system
const float Z_DIST = 0.0; // meters; Distance from center of target to base edge of system
const float THETA = 20; // degrees; Desired tilt angle

// Constant Measurable Parameters
const float GROUND_TO_GEAR = 0.0825;
const float GEAR_TO_BARREL = 0.1675;
const float GROUND_TO_TARGET = 0.20;
const float BASE_FRONT_TO_LAUNCH_POINT = 0.0675;

// Constant Max Parameters
const int SYSTEM_MIN_THETA = 5;
const int SYSTEM_MAX_THETA = 40;
const int SYSTEM_MAX_PHI = 90;

// Constant Homes Values
const float PHI_HOME = 85.0;
const float THETA_HOME = 0.0;
const float LAUNCH_HOME = 0.0;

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
Pos pos = {X_DIST, Y_DIST, 0.0, 0.0};

struct Angles {
  float theta;
  float phi;
};
Angles angles =  {THETA, 0.0};

struct Curr_RPM {
  float left;
  float right;
};
Curr_RPM curr_rpm;

// Ints
const int TOTAL_STEPS = 256;  // Define 0-255 steps per revolution
const int FACTORY_MAX_RPM = 20000;
const int NUM_MAGNETS_PER_WHEEL = 2;
const int MAX_ITER = 1000;
const int RPM_DIFF = 150;
const int STABLE_RPM_DIFF = 20;

// Floats
const float MASS = 0.0027; // Kilograms
const float BALL_RADIUS = 0.02; // Meters
const float AIR_DENSITY = 1.1762; // kg/m^3
const float DRAG_COEF = 0.49;
const float GRAVITY = 9.8054; // m/s^2
const float VERTICAL_TILT_GEAR_RATIO = 2.1875;
const float TIME_DIFF_HALL = 150; // Miliseconds for Hall Sensor readings
const float MS_PER_DEGREE = 20; // Difference in physical degree tilt
const float TIME_DIFF = 0.005; // Difference in points for main calls
const float TIME_DIFF_ANGLE = 0.100; // Difference in points for angle calls
const float DELTA_GOAL = 0.01;
const float DIFF_FACTOR = 0.75;
const float SUPP_VOLT = 9.6;
const float MAX_VOLT = 24.0;
const float FLYWHEEL_R = 0.036;
const float AVERAGE_STEP_CHANGE = 10.0;

// Calculations for global variables
const float AREA = PI * BALL_RADIUS*BALL_RADIUS;
const float DRAG_FACTOR = (0.5 * AIR_DENSITY * DRAG_COEF * AREA) / MASS;

// Servos
ServoTimer2Plus LAUNCH_SERVO;
ServoTimer2Plus THETA_SERVO;
ServoTimer2Plus PHI_SERVO;


// Setup
void setup () {
  // Overclock
  // Set 1024 step
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;

  TCCR1A |= (1 << WGM11);
  TCCR1B |= (1 << WGM13);
  ICR1 = 1024;

  TCCR1B |= (1 << CS10);
  TCCR1A |= (1 << COM1A1) | (1 << COM1B1);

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

  // Calculate, set, and show correct positions
  set_correct_position();
  calc_pos_xz();

  Serial.print("Pos X: "); Serial.println(pos.delta_x);
  Serial.print("Pos Y: "); Serial.println(pos.delta_y);
  Serial.print("Pos Z: "); Serial.println(pos.delta_z);
  Serial.print("Pos XZ: "); Serial.println(pos.delta_xz);
  Serial.println();

  // Set and show angles
  if (pos.delta_x == 0) {
    angles.phi = 90;
  } else {
    angles.phi = atan(pos.delta_z / pos.delta_x) + PHI_HOME;
  }

  Serial.print("Theta: "); Serial.println(angles.theta);
  Serial.print("Phi: "); Serial.println(angles.phi);
  Serial.println();

  // Calculate, set, and show max tangental velocity
  float max_tan_vel = calc_max_tan_vel();
  Serial.print("Max Tangental Velocity: "); Serial.println(max_tan_vel);
  Serial.println();

  // Calculate if the shot is possible
  bool is_possible = get_drag_path_info(max_tan_vel, angles.theta * PI / 180, TIME_DIFF_ANGLE) >= 0;
  if (!is_possible || angles.theta < SYSTEM_MIN_THETA || angles.theta > SYSTEM_MAX_THETA || fabs(angles.phi) > SYSTEM_MAX_PHI) { // End if shot is impossible
    if (!is_possible) {
      Serial.println("Shot is impossible based on tangental velocity");
    }

    if (angles.theta < SYSTEM_MIN_THETA) {
      Serial.print(angles.theta); Serial.print(" degrees is less than the min theta of "); Serial.print(SYSTEM_MIN_THETA); Serial.println(" degrees");
    }
    
    if (angles.theta > SYSTEM_MAX_THETA) {
      Serial.print(angles.theta); Serial.print(" degrees is greater than the max theta of "); Serial.print(SYSTEM_MAX_THETA); Serial.println(" degrees");
    }

    if (fabs(angles.phi) > SYSTEM_MAX_PHI) {
      Serial.print(fabs(angles.phi)); Serial.print(" degrees is greater than the max phi of "); Serial.print(SYSTEM_MAX_PHI); Serial.println(" degrees");
    }

    Serial.println("Execution Terminated");
    return;
  }

  Serial.println("Shot is possible");
  Serial.println("Continuing Execution...");
  Serial.println();

  // Calculate needed velocity
  float vi = get_init_velocity();
  Serial.print("Initial Velocity: "); Serial.println(vi);
  Serial.println();

  // Calculate needed RPM
  float needed_rpm = calc_needed_rpm(vi);
  Serial.print("Needed RPM: "); Serial.println(needed_rpm);
  Serial.println();

  // Check for too small rpm
  if (needed_rpm < 3400) {
    Serial.println("Initial RPM  is too small");
    Serial.print(needed_rpm); Serial.println(" RPM is not greater than or equal to 3400 RPM");
    Serial.println("Ending Execution");
    return;
  }

  // Attach servos
  THETA_SERVO.attach(THETA_SERVO_PIN, 500, 2500);
  PHI_SERVO.attach(PHI_SERVO_PIN, 500, 2500);
  LAUNCH_SERVO.attach(LAUNCH_SERVO_PIN, 500, 2500);

  // Default servo positions
  THETA_SERVO.writeAngle(THETA_HOME);
  PHI_SERVO.writeAngle(PHI_HOME);
  LAUNCH_SERVO.writeAngle(LAUNCH_HOME);

  // Show angles
  Serial.print("Theta: "); Serial.println(angles.theta);
  Serial.print("Phi: "); Serial.println(angles.phi);

  // Move system to calculated angles
  move_servo(THETA_SERVO, angles.theta*VERTICAL_TILT_GEAR_RATIO);
  move_servo(PHI_SERVO, angles.phi);

  // Delay (TEMPORARLY)
  delay(3000);
  

  move_servo(PHI_SERVO, PHI_HOME);
  move_servo(THETA_SERVO, THETA_HOME);

  // Set RPM
  set_rpm(needed_rpm);
  Serial.print("Set Left RPM: "); Serial.println(curr_rpm.left);
  Serial.print("Set Right RPM: "); Serial.println(curr_rpm.right);

  // Launch
  Serial.println("Launching..."); Serial.println();
  delay(3000); // launch here
  Serial.println("Launching Complete"); Serial.println();

  // Reset servos
  move_servo(THETA_SERVO, THETA_HOME);
  move_servo(PHI_SERVO, PHI_HOME);
  move_servo(LAUNCH_SERVO, LAUNCH_HOME);

  // Calculate and display elapsed time
  unsigned long end_time = millis();
  unsigned long total_time = (end_time - start_time) / 1000.0; 

  Serial.print("Program completed successfully in "); Serial.print(total_time); Serial.println(" seconds");
}


// Main loop
void loop() {
}