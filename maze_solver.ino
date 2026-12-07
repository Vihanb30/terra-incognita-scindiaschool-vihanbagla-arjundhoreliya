#define PWMA 4
#define AIN1 5
#define AIN2 6

#define PWMB 10
#define BIN1 9
#define BIN2 8

#define STBY 7    // Standby pin 

#define ENC1A 14   // Motor A encoder channel A
#define ENC1B 15  // Motor A encoder channel B

#define ENC2A 1  // Motor B encoder channel A
#define ENC2B 0  // Motor B encoder channel B

#define SENSOR1 28
#define SENSOR2 27
#define SENSOR3 26

#define BUTTON 19

#define LED1 2
#define LED2 3
#define BUTTON1 13
#define BUTTON2 12
#define BUTTON3 11

#define TICKS_PER_REVOLUTIONS 210
#define TICKS_PER_ROT 120
#define WHEEL_DIAMETER 3.8
#define WHEEL_CIRCUMFERENCE (WHEEL_DIAMETER * 3.1416)
#define CELL_DISTANCE 15
#define TARGET_TICKS ((CELL_DISTANCE / WHEEL_CIRCUMFERENCE) * TICKS_PER_REVOLUTIONS)

#define CELL_SIZE 250 
#define DISTANCE_FROM_EACH_WALL (CELL_SIZE/2 - 35)
#define SIDE_THRESHOLD (CELL_SIZE - 90)
#define FRONT_THRESHOLD (CELL_SIZE/2)

#define WINDOW_SIZE 5

int sensorBuffers[3][WINDOW_SIZE];   // history for each sensor

int bufferIndex = 0;                 // rolling index

long encoderCountA = 0;
long encoderCountB = 0;

float Kp = 1.2f;      // proportional gain
float Kd = 0.6f;      // derivative gain
int baseSpeed = 120;  // nominal motor speed
int MAX_CORR = 50; 

struct SensorData {
  float distances[3];
  bool binary[3];
};

struct PD {
  float Kp, Kd;
  float prevError;
};

void initPD(PD &pd, float kp, float kd) {
  pd.Kp = kp;
  pd.Kd = kd;
  pd.prevError = 0.0f;
}

SensorData result;  

void encoderA_ISR() {
  int b = digitalRead(ENC1B);
  if (b == HIGH) encoderCountA++;
  else encoderCountA--;
}

void encoderB_ISR() {
  int b = digitalRead(ENC2B);
  if (b == HIGH) encoderCountB++;
  else encoderCountB--;
}

void setupMotors() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH); 

  pinMode(ENC1A, INPUT_PULLUP);
  pinMode(ENC1B, INPUT_PULLUP);
  pinMode(ENC2A, INPUT_PULLUP);
  pinMode(ENC2B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1A), encoderA_ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2A), encoderB_ISR, RISING);
}

void setMotors(int pwma,int pwmb){
  if (pwma>=0){
    digitalWrite(AIN1,HIGH);
    digitalWrite(AIN2,LOW);
  }
  else{
    digitalWrite(AIN1,LOW);
    digitalWrite(AIN2,HIGH);
  }

  if (pwmb>=0){
    digitalWrite(BIN1,HIGH);
    digitalWrite(BIN2,LOW);
  }
  else{
    digitalWrite(BIN1,LOW);
    digitalWrite(BIN2,HIGH);
  }
  pwma = abs(pwma);
  pwmb = abs(pwmb);

  analogWrite(PWMA,pwma);
  analogWrite(PWMB,pwmb);
}

void resetEncoders(){
  encoderCountA = 0;
  encoderCountB = 0;  
}


float computePD(PD &pd, float error, float dt) {
  if (dt <= 0.0f) dt = 0.001f;
  float derivative = (error - pd.prevError) / dt;
  float output = pd.Kp * error + pd.Kd * derivative;
  pd.prevError = error;
  return output;
}

int getMedian(int arr[], int size) {
  int temp[size];
  memcpy(temp, arr, size * sizeof(int));
  for (int i = 0; i < size - 1; i++) {
    for (int j = i + 1; j < size; j++) {
      if (temp[j] < temp[i]) {
        int t = temp[i];
        temp[i] = temp[j];
        temp[j] = t;
      }
    }
  }
  if (size % 2 == 0) {
    return (temp[size/2 - 1] + temp[size/2]) / 2;
  } else {
    return temp[size/2];
  }
}

SensorData readSensors() {
  SensorData data;
  int pins[3] = {SENSOR1, SENSOR2, SENSOR3};

  for (int i = 0; i < 3; i++) {
    int raw = analogRead(pins[i]);

    sensorBuffers[i][bufferIndex] = raw;

    int medianRaw = getMedian(sensorBuffers[i], WINDOW_SIZE);

    float volts = medianRaw * (3.3f / 4095.0f);
    float distance = 125 * powf(volts, -1);
    if (distance < 45.0f) distance = 45.0f;
    if (distance > 300.0f) distance = 300.0f;
    data.distances[i] = distance;

    if (i == 1) {
      data.binary[i] = (distance < FRONT_THRESHOLD) ? 1 : 0;
    } else {
      data.binary[i] = (distance < SIDE_THRESHOLD) ? 1 : 0;
    }
  }

  bufferIndex = (bufferIndex + 1) % WINDOW_SIZE;
  return data;
}

void move() {
  resetEncoders();

  float prevError = 0.0f;
  bool lastLeftValid = false;
  bool lastRightValid = false;

  unsigned long lastUpdate = millis();
  const unsigned long updateInterval = 5; // 20 ms -> 50 Hz control loop

  while ((encoderCountA + encoderCountB) / 2 < TARGET_TICKS) {
    unsigned long now = millis();
    if (now - lastUpdate >= updateInterval) {
      float dt = (now - lastUpdate) / 1000.0f; // convert ms to seconds
      if (dt <= 0.0f) dt = 0.001f;
      lastUpdate = now;

      SensorData s = readSensors();
      bool leftValid = s.binary[0];
      bool rightValid = s.binary[2];
      bool centerValid = s.distances[1] < FRONT_THRESHOLD ? 1 : 0;
      // if (centerValid){
      //   break;
      // }

      float error = 0.0f;

      if (leftValid && rightValid) {
        // both walls available -> balance between them
        error = s.distances[0] - s.distances[2];
      } 
      else if (leftValid && !rightValid) {
        // only left wall
        if (lastRightValid) {
          error = 0.0f; // suppress edge effect
        } else {
          error = s.distances[0] - DISTANCE_FROM_EACH_WALL;
        }
      } 
      else if (!leftValid && rightValid) {
        // only right wall
        if (lastLeftValid) {
          error = 0.0f; // suppress edge effect
        } else {
          error = DISTANCE_FROM_EACH_WALL - s.distances[2];
        }
      } 
      else {
        // no walls
        error = 0.0f;
      }

      lastLeftValid = leftValid;
      lastRightValid = rightValid;

      // --- PD control ---
      float derivative = (error - prevError) / dt;
      float correction = Kp * error + Kd * derivative;
      prevError = error;

      // clamp correction
      if (correction > MAX_CORR) correction = MAX_CORR;
      if (correction < -MAX_CORR) correction = -MAX_CORR;

      int leftSpeed  = constrain(baseSpeed - (int)correction, -255,255);
      int rightSpeed = constrain(baseSpeed + (int)correction, -255, 255);

      setMotors(leftSpeed, rightSpeed);

      if ((encoderCountA + encoderCountB) / 2 > TARGET_TICKS-30){
        digitalWrite(LED1,HIGH);
      }

      Serial.print("Err: "); Serial.print(error);
      Serial.print(" Corr: "); Serial.print(correction);
      Serial.print("  L: "); Serial.print(leftSpeed);
      Serial.print("  R: "); Serial.println(rightSpeed);
    }
  }
  setMotors(0, 0);
  digitalWrite(LED1,LOW);
  delay(1000);
}

void rotateLeft() {
  resetEncoders();
  while (abs(encoderCountA) < TICKS_PER_ROT && abs(encoderCountB) < TICKS_PER_ROT) {
    int ticks = (abs(encoderCountA) + abs(encoderCountB)) / 2;
    int speed = map(ticks, 0, TICKS_PER_ROT, 100, 45);
    setMotors(-speed, speed);
  }
  setMotors(0, 0);
}

void rotateRight() {
  resetEncoders();
  while (abs(encoderCountA) < TICKS_PER_ROT && abs(encoderCountB) < TICKS_PER_ROT) {
    int ticks = (abs(encoderCountA) + abs(encoderCountB)) / 2;
    int speed = map(ticks, 0, TICKS_PER_ROT, 100, 45);
    setMotors(speed, -speed);
  }
  setMotors(0, 0);
}

void rotateBack() {
  resetEncoders();
  while (abs(encoderCountA) < 2 * TICKS_PER_ROT - 10 && abs(encoderCountB) < 2 * TICKS_PER_ROT - 10) {
    int ticks = (abs(encoderCountA) + abs(encoderCountB)) / 2;
    int speed = map(ticks, 0, 2 * TICKS_PER_ROT, 100, 45);
    setMotors(-speed, speed);
  }
  setMotors(0, 0);
}


void setup(){
  Serial.begin(9600);
  analogReadResolution(12);
  delay(1000);
  setupMotors();
  pinMode(LED_BUILTIN,OUTPUT);
  pinMode(LED1,OUTPUT);
  pinMode(LED2,OUTPUT);
  pinMode(BUTTON1,INPUT_PULLUP);
  digitalWrite(LED_BUILTIN,HIGH); 
  while(digitalRead(BUTTON1));
  digitalWrite(LED2,HIGH);
  delay(1000);
}


void rightFirst() {
  
  move();
  delay(100);
  SensorData a = readSensors();
  bool leftWall  = a.binary[0]; // 1 = wall present
  bool frontWall = a.binary[1];
  bool rightWall = a.binary[2];

  if (!rightWall) {

    rotateRight();
  } 
  else if (!frontWall){

  }
  else if (!leftWall) {

    rotateLeft();
  } 
  else {
    rotateBack();
  }
}

void leftFirst() {
  
  move();
  delay(100);
  SensorData a = readSensors();
  bool leftWall  = a.binary[0]; // 1 = wall present
  bool frontWall = a.binary[1];
  bool rightWall = a.binary[2];

  if (!leftWall) {

    rotateLeft();
  } 
  else if (!frontWall) {
  } 
  else if (!rightWall) {

    rotateRight();
  } 
  else {
    rotateBack();
  }
}


void loop(){
  rightFirst();
}


// -------------------------------------------------------
//SENSOR READING CODE BELOW:

// SensorData check(){
//   SensorData a = readSensors();   
//   return a;
// }

// void loop(){
//   SensorData a = check();
//   Serial.print(a.distances[0]);
//   Serial.print(" ");
//   Serial.print(a.distances[1]);
//   Serial.print(" ");
//   Serial.print(a.distances[2]);
//   Serial.println();
// }
 
// -------------------------------------------------------
// ENCODER TEST CODE BELOW: 

// void loop() {
//   Serial.print("   ");
//   Serial.print(encoderCountA);
//   Serial.print("   ");
//   Serial.print(encoderCountB);
//   Serial.println();
// }

// -------------------------------------------------------

