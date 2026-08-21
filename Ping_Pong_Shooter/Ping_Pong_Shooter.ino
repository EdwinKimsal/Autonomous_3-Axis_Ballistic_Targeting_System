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

// Constant Homes Values
const float PHI_HOME = 84.0;
const float THETA_HOME = 20.0;
const float LAUNCH_HOME = 0.0;

// Constant Max Parameters
const int SYSTEM_MIN_THETA = 10;
const int SYSTEM_MAX_THETA = 40;
const int SYSTEM_MAX_PHI = PHI_HOME;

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
Pos pos = {X_DIST, Y_DIST, Z_DIST, 0.0};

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
const int TOTAL_STEPS = 1025;  // Define 0-255 steps per revolution
const int FACTORY_MAX_RPM = 20000;
const int NUM_MAGNETS_PER_WHEEL = 2;
const int MAX_ITER = 1000;
const int RPM_DIFF = 150;
const int STABLE_RPM_DIFF = 20;
const int WAIT_TIME = 500; // ms of wait time between motor actions
const int LAUNCH_DRIVE_ANGLE = 70; // angle for servo needed to launch ping pong ball

// Floats
const float MASS = 0.0027; // Kilograms
const float BALL_RADIUS = 0.02; // Meters
const float AIR_DENSITY = 1.20; // kg/m^3
const float DRAG_COEF = 0.48;
const float GRAVITY = 9.801; // m/s^2
const float VERTICAL_TILT_GEAR_RATIO = 2.1875;
const float TIME_DIFF_HALL = 150; // Miliseconds for Hall Sensor readings
const float MS_PER_DEGREE = 50; // Difference in physical degree tilt
const float TIME_DIFF = 0.005; // Difference in points for main calls
const float TIME_DIFF_ANGLE = 0.100; // Difference in points for angle calls
const float DELTA_GOAL = 0.01;
const float DIFF_FACTOR = 0.75;
const float SUPP_VOLT = 9.6;
const float MAX_VOLT = 24.0;
const float FLYWHEEL_R = 0.036;
const float AVERAGE_STEP_CHANGE = 100.0;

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

  // Set and show angles
  angles.phi = PHI_HOME - (atan2(pos.delta_z,  pos.delta_x)*180/PI);

  Serial.print("Theta: "); Serial.println(angles.theta);
  Serial.print("Phi: "); Serial.println(angles.phi);
  Serial.println();

  // Calculate, set, and show correct positions
  calc_pos_xz();
  set_correct_position();

  Serial.print("Pos X: "); Serial.println(pos.delta_x);
  Serial.print("Pos Y: "); Serial.println(pos.delta_y);
  Serial.print("Pos Z: "); Serial.println(pos.delta_z);
  Serial.print("Pos XZ: "); Serial.println(pos.delta_xz);
  Serial.println();

  // Calculate, set, and show max tangental velocity
  float max_tan_vel = calc_max_tan_vel();
  Serial.print("Max Tangental Velocity: "); Serial.println(max_tan_vel);
  Serial.println();

  // Calculate if the shot is possible
  bool is_possible = get_drag_path_info(max_tan_vel, angles.theta * PI / 180, TIME_DIFF_ANGLE) >= 0;
  if (!is_possible || angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO) < SYSTEM_MIN_THETA || angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO) > SYSTEM_MAX_THETA || fabs(angles.phi)-PHI_HOME > SYSTEM_MAX_PHI) { // End if shot is impossible
    if (!is_possible) {
      Serial.println("Shot is impossible based on tangental velocity");
    }

    if (angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO) < SYSTEM_MIN_THETA) {
      Serial.print(angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO)); Serial.print(" degrees is less than the min theta of "); Serial.print(SYSTEM_MIN_THETA); Serial.println(" degrees");
    }
    
    if (angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO) > SYSTEM_MAX_THETA) {
      Serial.print(angles.theta+(THETA_HOME/VERTICAL_TILT_GEAR_RATIO)); Serial.print(" degrees is greater than the max theta of "); Serial.print(SYSTEM_MAX_THETA); Serial.println(" degrees");
    }

    if (fabs(angles.phi)-PHI_HOME > SYSTEM_MAX_PHI) {
      Serial.print(fabs(fabs(angles.phi)-PHI_HOME)); Serial.print(" degrees is greater than the max phi of "); Serial.print(SYSTEM_MAX_PHI); Serial.println(" degrees");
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

  // Show angles
  Serial.print("Theta: "); Serial.println(angles.theta);
  Serial.print("Phi: "); Serial.println(angles.phi);

  // Attach the servos
  THETA_SERVO.attach(THETA_SERVO_PIN, 500, 2500);
  PHI_SERVO.attach(PHI_SERVO_PIN, 500, 2500);
  LAUNCH_SERVO.attach(LAUNCH_SERVO_PIN, 500, 2500);

  // Establish homes
  THETA_SERVO.writeAngle(THETA_HOME);
  PHI_SERVO.writeAngle(PHI_HOME);
  LAUNCH_SERVO.writeAngle(LAUNCH_HOME);

  // Set theta angle to min (prevent misfire)
  move_servo(THETA_SERVO, (SYSTEM_MIN_THETA*VERTICAL_TILT_GEAR_RATIO)+THETA_HOME); delay(WAIT_TIME);

  // Set RPM
  set_rpm(needed_rpm);
  Serial.print("Set Left RPM: "); Serial.println(curr_rpm.left);
  Serial.print("Set Right RPM: "); Serial.println(curr_rpm.right);
  delay(WAIT_TIME);

  // Move system to calculated angles
  move_servo(PHI_SERVO, angles.phi); delay(WAIT_TIME);
  move_servo(THETA_SERVO, ((angles.theta)*VERTICAL_TILT_GEAR_RATIO)+THETA_HOME); delay(WAIT_TIME);
  
  // Launch
  Serial.println("Launching..."); Serial.println();
  move_servo(LAUNCH_SERVO, LAUNCH_DRIVE_ANGLE); delay(WAIT_TIME);
  Serial.println("Launching Complete"); Serial.println();
  
  // Reset motors
  analogWrite(DC_CONTROL_PIN_LEFT, 0);
  analogWrite(DC_CONTROL_PIN_RIGHT, 0);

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