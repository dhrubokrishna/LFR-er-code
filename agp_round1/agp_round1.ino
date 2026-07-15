// --- Motor Driver Pins --- history addded
#define ENA 5   // Left Motor Speed (PWM)
#define IN1 6   // Left Motor Direction 1
#define IN2 7   // Left Motor Direction 2
#define IN3 8   // Right Motor Direction 1
#define IN4 9   // Right Motor Direction 2
#define ENB 10  // Right Motor Speed (PWM)

// --- Sensor Pins ---
const int sensorPins[6] = {A0, A1, A2, A3, A4, A5};
// --- PID Constants ---
float Kp = 5.5;  
float Ki = 0;   
float Kd = 3.4;  
// --- Global Variables ---
int P, I, D, previousError = 0;
int PID_value = 0;
//110 60
const int baseSpeed = 60; 
const int maxSpeed = 110;
const int turnSpeed = 90; // Speed specifically for hard 90-degree turns
const int THRESHOLD = 175;
int history[2] = {0, 0}; // Initializes both elements to 0

void pushValue(int newValue) {
  history[0] = history[1]; // Shift the previous value to the oldest position
  history[1] = newValue;     // Store the brand new value
}

const int weights[6] = {-250, -180, -90, 90, 180, 250};

void setup() {
  Serial.begin(9600);
  
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  for (int i = 0; i < 6; i++) {
    pinMode(sensorPins[i], INPUT);
  }
}

void loop() {
  int error = calculateError();
  calculatePID(error);
  motorControl();
}

// --- 1. Calculate the Error ---
int calculateError() {
  int errorSum = 0;
  int activeSensors = 0;
  int gg = 0;

  for (int i = 0; i < 6; i++) {
    int sensorValue = analogRead(sensorPins[i]);
    
    if (sensorValue > THRESHOLD) {
      errorSum += weights[i];
      gg += weights[i];
      activeSensors++;
    }
  }
  Serial.println(gg);
  pushValue(gg);
  // 45 degree turns
  if (gg == 340) {
    delay(600);
  } 
  if (gg == -340) {
    delay(600);
  }
  //avoiding t sections 
  if(history[0]==-430 && (history[1]==90 || history[1]==-90)) Boost();
  if(history[0]==520 && (history[1]==90 || history[1]==-90)) Boost();

  // If no sensors see the line, use last known state
  if (activeSensors == 0) {
    if (previousError > 0) return 240;  
    else return -240;                   
  }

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
  int leftMotorSpeed = baseSpeed + PID_value;
  int rightMotorSpeed = baseSpeed - PID_value;

  leftMotorSpeed = constrain(leftMotorSpeed, 0, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, 0, maxSpeed);

  driveForwardLeft(leftMotorSpeed);
  driveForwardRight(rightMotorSpeed);
}

// --- 4. Dedicated Sharp Turning Functions ---
// Helper functions to clean up motor commands
void driveForwardLeft(int speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
}

void driveForwardRight(int speed) {
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}//#v6



void Boost(){
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 100);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 100);
    delay(500);
}
