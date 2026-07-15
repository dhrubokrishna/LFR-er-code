// --- Motor Driver Pins (Adjust to match your wiring) ---
//bismillah..la ilaha illa anta subhanaka inni kuntu minaj jawlamin
#define ENA 5   // Left Motor Speed (PWM)
#define IN1 6   // Left Motor Direction 1
#define IN2 7   // Left Motor Direction 2
#define IN3 8   // Right Motor Direction 1
#define IN4 9   // Right Motor Direction 2
#define ENB 10  // Right Motor Speed (PWM)

// --- Sensor Pins ---
const int sensorPins[6] = {A0, A1, A2, A3, A4, A5};

// --- PID Constants  ---
float Kp = 5.5;  
float Ki = 0;   
float Kd = 3.4;  

// --- Global Variables ---
int P, I, D, previousError = 0;
int PID_value = 0;

// Base speed of the robot when going straight (0 - 255)
const int baseSpeed = 70; 
const int maxSpeed = 150;

//sensor threshold
const int THRESHOLD = 175;

// Weights for the 6 sensors to calculate position error
// Left sensors are negative, right sensors are positive
const int weights[6] = {-250, -200, -150, 150, 200, 250};

void setup() {
  Serial.begin(9600);
  
  // Set motor pins as outputs
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  // Set sensor pins as inputs
  for (int i = 0; i < 6; i++) {
    pinMode(sensorPins[i], INPUT);
  }
}

void loop() {
  int error = calculateError();
  calculatePID(error);
  motorControl();
}

// --- 1. Calculate the Error based on the 175 Threshold ---
int calculateError() {
  int errorSum = 0;
  int activeSensors = 0;
int rawvalue=0;
  for (int i = 0; i < 6; i++) {
    int sensorValue = analogRead(sensorPins[i]);
    rawvalue+=sensorValue;
    
    if (sensorValue > THRESHOLD) {
      errorSum= weights[i];
      activeSensors++;
    }
  }
//stop on black box
  if(rawvalue>=1400) stop();
  Serial.println(rawvalue);

  // If no sensors see the line, remember the last known error direction 
  // to force the robot to spin back towards the line.
  if (activeSensors == 0) {
    if (previousError > 0) return 240;  // Line was lost to the right
    else return -240;                   // Line was lost to the left
  }
  // Return the average error
  return errorSum / activeSensors;
}

// --- 2. Calculate the PID Value ---
void calculatePID(int error) {
  P = error;
  I = I + error;
  D = error - previousError;
  PID_value = (Kp * P) + (Ki * I) + (Kd * D);
  previousError = error;
}

// --- 3. Apply PID to Motors ---
void motorControl() {
  // Left motor speeds up if line is to the right, slows down if to the left
  int leftMotorSpeed = baseSpeed + PID_value;
  // Right motor slows down if line is to the right, speeds up if to the left
  int rightMotorSpeed = baseSpeed - PID_value;

  // Constrain speeds to prevent invalid PWM values (0 to maxSpeed)
  leftMotorSpeed = constrain(leftMotorSpeed, 0, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, 0, maxSpeed);

  // Drive Left Motor Forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, leftMotorSpeed);
  // Drive Right Motor Forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, rightMotorSpeed);
}
void stop() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}
