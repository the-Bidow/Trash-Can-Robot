
#include <Wire.h>
#include <LiquidCrystal.h>
#include <Adafruit_BNO08x.h>
#include <RPLidar.h>

#define TCA_ADDR 0x70
#define AS5600_ADDR 0x36

#define RPLIDAR_MOTORPIN 3   // MOTOCTL wire on pin 3 (PWM)

#define LEFT_PWM_FWD   3
#define LEFT_PWM_REV   4
#define RIGHT_PWM_FWD  5
#define RIGHT_PWM_REV  6
#define systemSpeed 30
Adafruit_BNO08x  bno = Adafruit_BNO08x();

RPLidar lidar;

unsigned long lastPoint = 0;

int rPrev=0;
float xCord;
float yCord;

float leftMotor=20;
float rightMotor=20;
float rotateDistance=0;
float u=0;

float Heading=0.5*PI;
float yaw=0;
float prevHeading=0;
float distance; 
sh2_SensorValue_t sensorValue;
float headingOffset = 0.0f;

LiquidCrystal lcd(8, 9, 10, 11, 12, 13);

void lidarMotorOn()  { analogWrite(RPLIDAR_MOTORPIN, 255); }
void lidarMotorOff() { analogWrite(RPLIDAR_MOTORPIN, 0); }
void tcaSelect(uint8_t channel) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}
int readAS5600(uint8_t channel) {
  tcaSelect(channel);
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C);    // register for raw angle
  Wire.endTransmission();
  Wire.requestFrom(AS5600_ADDR, 2);

  int high = Wire.read();
  int low = Wire.read();
  if (channel==0) return (((high & 0x0F) << 8) | low) ;
  else return (((high & 0x0F) << 8) | low)  ;
  
}

void getHeading(){
  if (bno.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      // Get quaternion values
      float qw = sensorValue.un.rotationVector.real;
      float qx = sensorValue.un.rotationVector.i;
      float qy = sensorValue.un.rotationVector.j;
      float qz = sensorValue.un.rotationVector.k;

      // Convert quaternion to Euler angles (yaw, pitch, roll)
      yaw  = atan2(2.0 * ((qx * qy) + (qw * qz)), 1.0 - (2.0 * (qy * qy + qz * qz)));
      
      if (yaw<0){yaw=yaw+(2.0*PI);}
      float deltaH=(yaw-prevHeading);
  if (deltaH>(PI)){
    deltaH=(2.0*PI-deltaH)*-1.0;
  }
  if (deltaH<(-1.0*PI)){
    deltaH=2.0*PI+deltaH;
  }
  
  Heading+=deltaH;
  if (Heading>=(2.0*PI)){
    Heading-=2.0*PI;
  }
  if (Heading<=(0.0)){
    Heading+=2.0*PI;
  }
  //Serial.println(String(prevHeading*180/PI)+"   " +String(deltaH*180/PI) +"   "+ String(yaw*180/PI)+"   "+ String(Heading*180.0/PI));

  prevHeading=yaw;
  delay(200);
  } 
  }
  }

void getOdometry(){
  getHeading();
  
  



  int rRaw=readAS5600(1);
  float deltaR=rRaw-rPrev;
 
  if (deltaR>2048){
    deltaR=4096-deltaR;
  }
  if (deltaR<-2048){
    deltaR=4096+deltaR;
  }
  
  distance= (deltaR*(45.0/512.0)/360.0)*PI*4.0;
 
  yCord-=distance*sin(Heading);
  xCord-=distance*cos(Heading);
  //Serial.println(String(deltaR)+" " +String(distance)+"   "+ String(rRaw)+"    "+String(rPrev) );
 rPrev=rRaw;
  Serial.println(String(deltaR)+"   " +String(yCord) +"   "+ String(xCord)+"   "+ String(Heading*180.0/PI));
  lcd.setCursor(0,0);
  lcd.print(String(xCord)+" "+ String(yCord));
  lcd.setCursor(0,1);
  lcd.print(String(Heading*180.0/PI));


}
class PID {
public:
    PID(float Kp, float Ki, float Kd, float outMin = -255, float outMax = 255) {
        this->Kp = Kp;
        this->Ki = Ki;
        this->Kd = Kd;
        this->outMin = outMin;
        this->outMax = outMax;
        integral = 0;
        prevError = 0;
        prevTime = millis();
        derivativeFilter = 0;
        alpha = 0.9;
    }

    // Compute PID output
    float update(float setpoint, float measurement) {
        unsigned long now = millis();
        float dt = (now - prevTime) / 1000.0; // convert ms -> seconds
        if (dt <= 0.0) dt = 0.001; // avoid division by zero

        // Error
        float error = setpoint - measurement;

        // Proportional
        float Pout = Kp * error;

        // Integral
        integral += error * dt;
        // clamp integral to prevent windup
        if (integral * Ki > outMax) integral = outMax / Ki;
        if (integral * Ki < outMin) integral = outMin / Ki;
        float Iout = Ki * integral;

        // Derivative (with simple low-pass filter)
        float derivative = (error - prevError) / dt;
        derivativeFilter = alpha * derivativeFilter + (1 - alpha) * derivative;
        float Dout = Kd * derivativeFilter;

        // Total output
        float output = Pout + Iout + Dout;
        output = constrain(output, outMin, outMax);

        // Save state for next loop
        prevError = error;
        prevTime = now;

        return output;
    }

    // Optional: reset PID (useful if you stop/start movement)
    void reset() {
        integral = 0;
        prevError = 0;
        derivativeFilter = 0;
        prevTime = millis();
    }

private:
    float Kp, Ki, Kd;
    float integral;
    float prevError;
    float prevTime;
    float outMin, outMax;

    // derivative filter
    float derivativeFilter;
    float alpha;
};
PID headingPID(2.0, 0.5, 1.0, 0.0, 20.0); 
void setMotor(int pwmPinFwd, int pwmPinRev, int speed) {
  if (speed > 0) {
    analogWrite(pwmPinFwd, speed);
    analogWrite(pwmPinRev, 0);
  } else if (speed < 0) {
    analogWrite(pwmPinFwd, 0);
    analogWrite(pwmPinRev, -speed);
  } else {
    analogWrite(pwmPinFwd, 0);
    analogWrite(pwmPinRev, 0);
  }
}
void stopMotors() {
  setMotor(LEFT_PWM_FWD, LEFT_PWM_REV, 0);
  setMotor(RIGHT_PWM_FWD, RIGHT_PWM_REV, 0);
}
void resetPosition(){
  xCord=0;
  yCord=0;
  Heading=PI*0,5;
  rotateDistance=0;
}
void drive(int distance){
 while( yCord<distance){
  getOdometry();
  u = headingPID.update(PI/2.0,Heading);
  leftMotor=20-u;
  rightMotor=20+u;
   leftMotor  = constrain(leftMotor, 0.0, 20.0);
    rightMotor = constrain(rightMotor, 0.0, 20.0);
  setMotor(RIGHT_PWM_FWD, RIGHT_PWM_REV, leftMotor);
  setMotor(LEFT_PWM_FWD, LEFT_PWM_REV, rightMotor);
 }  
}
void turn(int angle){
  if (angle>0){while (rotateDistance<angle*PI/180.0){
  rotateDistance+=distance;
  getOdometry();
  setMotor(RIGHT_PWM_FWD, RIGHT_PWM_REV, -20);
  setMotor(LEFT_PWM_FWD, LEFT_PWM_REV, 20);}}
  
  else{while (rotateDistance>angle*PI/180.0){
  rotateDistance+=distance;
  getOdometry();
  setMotor(RIGHT_PWM_FWD, RIGHT_PWM_REV, 20);
  setMotor(LEFT_PWM_FWD, LEFT_PWM_REV, -20);}}
  rotateDistance=0;
}
void avoidance(){if (IS_OK(lidar.waitPoint())) {
    float distance = lidar.getCurrentPoint().distance; // mm
    float angle    = lidar.getCurrentPoint().angle;    // degrees
    byte quality   = lidar.getCurrentPoint().quality;

    if (distance > 300 && angle > 45 && angle <135) {
      turn(-90);
      drive(24);
      turn(90);
      drive(48);
      turn(90);
      drive(24);
      turn(-90);
    }
}
}
void setup() {
  Serial.begin(115200);
  lcd.begin(16, 2);
  if (!bno.begin_I2C()) {
    lcd.print("IMU FAIL");
    while (1) { delay(10); }
  }
  Wire.begin();
  
  lidar.begin(Serial1);
  pinMode(RPLIDAR_MOTORPIN, OUTPUT);
  lidarMotorOn();
  
  lcd.print("Wheel Test");
  delay(10000);
  lcd.clear();
  
  pinMode(7, OUTPUT);
  digitalWrite(7,HIGH);
  
  
  bno.enableReport(SH2_GAME_ROTATION_VECTOR);
  // Init motors
  pinMode(LEFT_PWM_FWD, OUTPUT);
  pinMode(LEFT_PWM_REV, OUTPUT);
  pinMode(RIGHT_PWM_FWD, OUTPUT);
  pinMode(RIGHT_PWM_REV, OUTPUT);

  rPrev=readAS5600(1);

  for (int i=0; i<100; i++){getHeading();}
  prevHeading=yaw;
  resetPosition();

}
void loop() {
//main path in robotics room (L shaped routine that is followed repeatbly to provide constant access to trash can)
drive(250);
turn(-90);
resetPosition();
 //resets needed to adjust for one encoder being non fuctional which doesnt allow for proper coordiante adjsutment
//during turning and to wipe halluciantions from IMU during long turns for proper PID function in the next drive method
drive(300);
turn(180);
resetPosition();
drive(300);
turn(90);
resetPosition();
drive(250);
turn(180);
resetPosition();





}
