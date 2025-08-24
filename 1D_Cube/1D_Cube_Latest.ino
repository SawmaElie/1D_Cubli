// May 08, 2025 Sawma Elie - 8EM31

// An excellent resource for learning about IMU's and PIDS for the Arduino platform. It consist of 26 lessons created by Paul McWhorter.
// https://www.youtube.com/watch?v=2AO_Gmh5K3Q

#include <Ticker.h>
#include <Wire.h>               // I2C communication
#include <MPU6050.h>          
Ticker controlTimer;
void IRAM_ATTR Code_Hall();  // function prototype

//$$$$$$$$$$$$$$$$$$$ MPU 6050 $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
MPU6050 mpu6050;     // MPU6050 name mpu6050 
int16_t accX, accY, accZ, gyroX, gyroY, gyroZ; // 6DOF 3-axis acceleration and 3-axis gyroscope variables
//$$$$$$$$$$$$$$$$$$$ MPU 6050 $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$

//************** Nidec 24H677H010 BLDC Motor Vars ****************
#define nidecHalleffect 33  // Encoder input pin (FG signal)
const int nidecBrake = 26;      // Brake
const int nidecDirection = 4; // CW/CCW Nidec Motor
const int nidecPWM = 32;     // Nidec Motor PWM

unsigned long jumpStartTime = 0;
int jumpPhase = 0;
bool isJumping = false;
float loopOnce=0; // Used to reset Nidec jump-up routine
//************** End of Nidec 24H677H010 BLDC Motor Vars ****************

//@@@@@@@@@@@@@@@@@@@@@@@ Begin of Angle Vars @@@@@@@@@@@@@@@@@@@@@@@@@@
float angle0 = -3; //mechanical balance angle (ideally 0 degrees) 
float Gyro_x;
float Gyro_y;
float Gyro_z;  //Angular velocity by gyroscope calculation
//@@@@@@@@@@@@@@@@@@@@@@@@ End of Angle Vars @@@@@@@@@@@@@@@@@@@@@@@@@@@

// Good YouTube video resource for Kalman Filter https://www.youtube.com/watch?v=mwn8xhgNpFY
//######################## Begin of Kalman Filter Vars ##################################################################
float Q_angle = 0.001;    // Covariance of gyroscope noise    
float Q_gyro = 0.003;    // Covariance of gyroscope drift noise
float R_angle = 0.5;    // Covariance of accelerometer
char C_0 = 1;
float dt = 0.005; // The value of dt is the filter sampling time
float K1 = 0.05; // a function containing the Kalman gain is used to calculate the deviation of the optimal estimate
float K_0,K_1,t_0,t_1;
float angle_err;
float q_bias;    // Gyroscope Drift
float angle;
float angleY_one;
float angle_speed;
float Pdot[4] = { 0, 0, 0, 0};
float P[2][2] = {{ 1, 0 }, { 0, 1 }};
float  PCt_0, PCt_1, E;
//########################### End of Kalman Filter Vars ###################################################################

// Good YouTube video resource for PID's https://www.youtube.com/watch?v=0vqWyramGy8
////////////////////// Begin of PID parameters ///////////////////////////////
double kp = 20;
double ki = 0; // NOT USED
double kd = 0; 
////////////////////// End of PID parameters /////////////////////////////////

///////////////////////////////// Begin of PID speed loop Vars //////////////////////
double kp_speed =  0; 
double ki_speed = 0;
double kd_speed = 0; // NOT USED  
double targetAngle = 0; // Angle balance point
int PD_pwm;  //angle output
float pwmOut=0;
float pwmOut2=0; 
int motorControl = -100; // Test value from -100 to 100
///////////////////////////////// End of PID speed loop Vars //////////////////////

////////////////// Begin of ISR speed count var /////////////////////////////
#define nidecHalleffect 33  // External interrupt for Nidec output
volatile long countHall = 0;// Used to calculate the pulse value calculated by the Hall encoder 
////////////////// End of ISR speed count var ///////////////////////////////

////////////////////// Begin of pulse count /////////////////////////
int rw = 0;
int pulseCount = 0;
int rwPulse;
////////////////////// End of pulse count //////////////////////////

//////////////////////////////// Begin of PI_pwm Vars //////////////////////////
float speeds_filterold=0;
float positions=0;
double PI_pwm;
int cc;
float speeds_filter;
//////////////////////////////// End of PI_pwm Vars /////////////////////////////

int loopcount;


void setup() 
{


  // ------------------------ Serial for debugging -------------------------
  Serial.begin(115200);  // Faster for ESP32
    
  //set the Nidec motor control pins
  pinMode(nidecDirection,OUTPUT);
  pinMode(nidecBrake, OUTPUT);
  pinMode(nidecHalleffect, INPUT_PULLUP);  //speed encoder input
  // sample rate or (dt) = (1/100Hz) /2) = 5ms = 0.005s

  // Output initial state values
  digitalWrite(nidecDirection,LOW);
  digitalWrite(nidecBrake,HIGH); // Nidec motor brake is ON

   // ------------------------ Setup PWM (20 kHz on channel 0) -------------

  ledcAttach(nidecPWM, 20000, 8);      // 20kHz, 8-bit
  ledcWrite(nidecPWM, 255);            // motor off (inverted logic)

  //attachInterrupt(digitalPinToInterrupt(nidecHalleffect), Code_Hall, CHANGE);

 // join I2C bus
  Wire.begin();                            
  delay(500);
  mpu6050.initialize(); //initialize MPU6050
  delay(500);


  // ------------------------ Timer Interrupt (every 5ms) ------------------
  controlTimer.attach_ms(5, ISR_Routine);  // Call ISR_Routine every 5ms
  Serial.println("angle,PD_pwm,pwmOut,pwmOut2");
}


void loop() 
{
  // ------------------------ Attach Interrupt for Hall --------------------
//   attachInterrupt(digitalPinToInterrupt(nidecHalleffect), Code_Hall, CHANGE);
// Serial.print("Angle: ");
//   Serial.print(angle);

//   Serial.print(" | PD_pwm: ");
//   Serial.print(PD_pwm);

//   Serial.print(" | pwmOut: ");
//   Serial.print(pwmOut);
//   Serial.print(" | pwmOut2: ");
//   Serial.print(pwmOut2);

//   Serial.print(" | Direction pin: ");
//   if (digitalRead(nidecDirection) == HIGH)
//     Serial.print("CW");
//   else
//     Serial.print("CCW");

//   Serial.println();

  attachInterrupt(digitalPinToInterrupt(nidecHalleffect), Code_Hall, CHANGE);

  // Print data in Serial Plotter-friendly format
  Serial.print(angle);      // First value: angle
  Serial.print(",");       
  Serial.print(PD_pwm);     // Second value: PD output
  Serial.print(",");
  Serial.print(pwmOut);     // Third: raw PWM
  Serial.print(",");
  Serial.println(pwmOut2);  // Fourth: mapped PWM

}

///////////////////// Hall Effect count /////////////////////////
// encoder count
void IRAM_ATTR Code_Hall() {
  countHall++;
}


//////////////////// Hall Effect Pulse count ///////////////////////
void countpulse()
{
  rw = countHall;  // Assign the value counted by encoder to rw

  countHall = 0;   // Clear countHall

  pulseCount = rw;    

  if (pwmOut < 0)   //  Reaction wheel turning counter clockwise than pulse is a negative number.
  {

    pulseCount = -pulseCount;
  }
  else if (pwmOut > 0)    //Reaction wheel turning clockwise than pulse is a positive number.
  {
    pulseCount = pulseCount;
  }

  // enter interrupt per 5ms，pulse number plus
  rwPulse += pulseCount;
}

///////////////////////////////// Begin of ISR_Routine ////////////////////////////
void ISR_Routine()
{

  countpulse();        //pulse plus subfunction // CAN I USE THIS FOR ENCODER?
  mpu6050.getMotion6(&accX, &accY, &accZ, &gyroX, &gyroY, &gyroZ);     //IIC to get MPU6050 six-axis data  ax ay az gx gy gz
  angle_calculate(accX, accY, accZ, gyroX, gyroY, gyroZ, dt, Q_angle, Q_gyro, R_angle, C_0, K1);      //get angle and Kalmam filtering
  PD();         //angle loop PD control
  ReactionWheelPWM();
  cc++;
  if(cc>=8)     //5*8=40，enter PI algorithm of speed per 40ms
  {
    SpeedPIout();   
    cc=0;  //Clear
  }
 
}

////////////////////////// End of ISR_Routine ///////////////////////////////////////


///////////////////////////// Tilt calculations ///////////////////////
void angle_calculate(int16_t accX,int16_t accY,int16_t accZ,int16_t gyroX,int16_t gyroY,int16_t gyroZ,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0,float K1)
{
  float Angle = -atan2(accY , accZ) * (180/ PI);           //Radial rotation angle calculation formula ; negative sign is direction processing
  Gyro_x = -gyroX / 131;              //The X-axis angular velocity calculated by the gyroscope;  the negative sign is the direction processing
  Kalman_Filter(Angle, Gyro_x);            //Kalman Filter
  //rotating angle Z-axis parameter
  Gyro_z = -gyroZ / 131;                      //angle speed of Z-axis
  //accelz = accZ / 1604;

  float angleAx = -atan2(accX, accZ) * (180 / PI); //calculate the inclined angle with x-axis
  Gyro_y = -gyroY / 131.00; //angle speed of Y-axis
  Yiorderfilter(angleAx, Gyro_y); //first-order filtering
}
////////////////////////////////////////////////////////////////

/////////////////////////////// Kalman Filter Calculations /////////////////////
void Kalman_Filter(double angle_m, double gyro_m)
{
  angle += (gyro_m - q_bias) * dt;          //prior estimate
  angle_err = angle_m - angle;
  
  Pdot[0] = Q_angle - P[0][1] - P[1][0];    //The differential of the covariance of the prior estimate error
  Pdot[1] = - P[1][1];
  Pdot[2] = - P[1][1];
  Pdot[3] = Q_gyro;
  
  P[0][0] += Pdot[0] * dt;    //The integral of the covariance differential of the prior estimate error
  P[0][1] += Pdot[1] * dt;
  P[1][0] += Pdot[2] * dt;
  P[1][1] += Pdot[3] * dt;
  
  //Intermediate variables in matrix multiplication 
  PCt_0 = C_0 * P[0][0];
  PCt_1 = C_0 * P[1][0];
  //denominator
  E = R_angle + C_0 * PCt_0;
  //gain value
  K_0 = PCt_0 / E;
  K_1 = PCt_1 / E;
  
  t_0 = PCt_0;  // Intermediate variables in matrix multiplication
  t_1 = C_0 * P[0][1];
  
  P[0][0] -= K_0 * t_0;    // Posterior estimation error covariance
  P[0][1] -= K_0 * t_1;
  P[1][0] -= K_1 * t_0;
  P[1][1] -= K_1 * t_1;
  
  q_bias += K_1 * angle_err;    // Posterior estimate
  angle_speed = gyro_m - q_bias;   // The differential of the output value gives the optimal angular velocity
  angle += K_0 * angle_err; // Posterior estimation; get the optimal angle
}

///////////////////// First-order filter /////////////////
void Yiorderfilter(float angle_m, float gyro_m)
{
  angleY_one = K1 * angle_m + (1 - K1) * (angleY_one + gyro_m * dt);
}

////////////////// Angle PD_pwm ////////////////////
void PD()
{
  PD_pwm = kp * (-angle + angle0) + kd * angle_speed; //PD angle loop control
}

////////////////// Begin of Speed PI_pwm ////////////////////
void SpeedPIout()
{
  float speeds = (rwPulse) * 1.0;      //speed  pulse value
  rwPulse = 0;
  speeds_filterold *= 0.7;         //first-order complementary filtering
  speeds_filter = speeds_filterold + speeds * 0.3;
  speeds_filterold = speeds_filter;
  positions += speeds_filter;
  positions = constrain(positions, -3550,3550);  
  PI_pwm = ki_speed * (targetAngle - positions) + kp_speed * (targetAngle - speeds_filter);      //speed loop control PI
}
////////////////// End of Speed PI_pwm ////////////////////


//////////////////////////// Final PWM Values /////////////////////////////
// void ReactionWheelPWM()
// {
//   pwmOut= -PD_pwm;           //assign the end value of PWM to motor
//   pwmOut = constrain(pwmOut, -100, 100);
//   // Nidec motor PWM - 5% Duty Cycle = High Speed and 90% Duty Cycle = Low Speed
//   //  This is opposite of a standard DC motor therefore we have to map different values for pwmOut2

//   pwmOut2 = map(abs(pwmOut), 0, 100, 255, 0); 

//  //Serial.println(pwmOut);

  
//   if (angle >= 40 && loopOnce == 1) // Reaction Wheel Right Side Jump-up Position 
//    {
//     digitalWrite(nidecBrake,HIGH);    // Nidec motor brake OFF 
//     digitalWrite(nidecDirection,LOW); // Nidec Direction CW
//     ledcWrite(nidecPWM, 0);
//     delay(4000);
//     // digitalWrite(nidecBrake,LOW);    // Nidec motor brake ON 
//     digitalWrite(nidecDirection,HIGH); // Nidec Direction CCW
//     ledcWrite(nidecPWM, 0);
//     delay(1000);
//     //  ledcWrite(nidecPWM, 180);
//     pwmOut2 = 0;
//     delay(300);
    
//     loopOnce = 0;
//    } 

//    if(angle <= -20 && loopOnce == 0) { // Reaction Wheel Left Side before moving to jump-up position
//      loopOnce = 1;
//      }
  
 
//   if(angle >= 20 || angle <= -20)  // if angle is greater than +/- 20° than the Nidec motor will stop
//       {                                      
//       digitalWrite(nidecBrake,LOW);  // Nidec motor brake ON
//       ledcWrite(nidecPWM, 255);       // Stop signal
//       }
//       else
//       {
//           if(pwmOut>=0)         // Reaction wheel leaning to the left from center
//           {
//           digitalWrite(nidecBrake,HIGH);    // Nidec motor brake OFF 
//           digitalWrite(nidecDirection,HIGH); // Nidec Direction CW
//           ledcWrite(nidecPWM, pwmOut2);            // Nidec PWM speed
//           //ledcWrite(nidecPWM, 255);            // Nidec PWM speed
//           }
//           else // Reaction wheel leaning to the right from center
//           {
//           digitalWrite(nidecBrake,HIGH);     // Nidec motor brake OFF 
//           digitalWrite(nidecDirection,LOW); // Nidec Direction CCW
//           ledcWrite(nidecPWM, pwmOut2);       // Nidec PWM speed  
//           //ledcWrite(nidecPWM, 255);            // Nidec PWM speed
//           }
//        } 
// }
void ReactionWheelPWM() {
  static unsigned long jumpStartTime = 0;
  static int jumpPhase = 0;

  unsigned long now = millis();

  // Step 1: Manage the Jump Sequence (non-blocking state machine)
  switch (jumpPhase) {
    case 0:
      if (angle >= 8 && loopOnce == 1) {
        digitalWrite(nidecBrake, HIGH);          // Brake OFF
        digitalWrite(nidecDirection, LOW);       // CW
        ledcWrite(nidecPWM, 0);                  // Full speed (inverted logic)
        jumpStartTime = now;
        jumpPhase = 1;
      }
      break;

    case 1:
      if (now - jumpStartTime >= 4000) {
        digitalWrite(nidecDirection, HIGH);      // CCW
        ledcWrite(nidecPWM, 0);                  // Again full speed
        jumpStartTime = now;
        jumpPhase = 2;
      }
      break;

    case 2:
      if (now - jumpStartTime >= 100) {
        pwmOut2 = 0;
        jumpStartTime = now;
        jumpPhase = 3;
      }
      break;

    case 3:
      if (now - jumpStartTime >= 300) {
        loopOnce = 0;
        jumpPhase = 0;
      }
      break;
  }

  // Step 2: Reset loopOnce to allow another jump
  if (angle <= -20 && loopOnce == 0) {
    loopOnce = 1;
  }

  // Step 3: Normal Reaction Wheel Control (only if not jumping)
  if (jumpPhase == 0) {
    pwmOut = -PD_pwm;
    pwmOut = constrain(pwmOut, -100, 100);
    pwmOut2 = map(abs(pwmOut), 0, 100, 255, 0);  // Inverted for Nidec

    if (angle >= 7 || angle <= -20) {
      digitalWrite(nidecBrake, LOW);    // Brake ON
      ledcWrite(nidecPWM, 255);         // Stop motor
    } else {
      digitalWrite(nidecBrake, HIGH);   // Brake OFF

      if (pwmOut >= 0) {
        digitalWrite(nidecDirection, HIGH);  // CW
        ledcWrite(nidecPWM, pwmOut2);
      } else {
        digitalWrite(nidecDirection, LOW);   // CCW
        ledcWrite(nidecPWM, pwmOut2);
      }
    }
  }
}

