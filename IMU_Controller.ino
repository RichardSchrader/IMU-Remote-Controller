#include <Wire.h>
#include <EEPROM.h>
#include "MPU9255.h"
#include "Kalman.h"
//#include "MadgwickAHRS.h"

/* ------------------------------
---- PPM ENCODER DEFINITIONS ----
-------------------------------*/
#define CHANNEL_NUMBER 8  //set the number of chanels
#define CHANNEL_DEFAULT_VALUE 1500  //set the default servo value
#define FRAME_LENGTH 22500  //set the PPM frame length in microseconds (1ms = 1000µs)
#define PULSE_LENGTH 300  //set the pulse length
#define PPM_ON_STATE            0              //set polarity of the pulses: 1 is positive, 0 is negative
#define PPM_SIG_PIN             4              //set PPM signal output pin on Arduino
#define ARM_SIG_PIN             3             //set ARM signal switch input on Arduino
#define BUTTON_SIG_PIN          14
#define THROTTLE_SIG_PIN        15             //set THROTTLE signal POT input on Arduino
#define DEAD_ZONE_ANGLE         5              //set dead zone angle
#define MAX_PWM_VALUE           2000
#define MIN_PWM_VALUE           1000
#define ROLL_CHANNEL            0
#define PITCH_CHANNEL           1
#define THROTTLE_CHANNEL        2
#define YAW_CHANNEL             3
#define ARM_CHANNEL             4
#define AUX2_CHANNEL            5
#define AUX3_CHANNEL            6
#define AUX4_CHANNEL            7
#define THROTTLE_GAIN           100
#define PITCH_GAIN              80
#define ROLL_GAIN               80
#define YAW_GAIN                60
#define PITCH_INV               -1
#define ROLL_INV                1
#define YAW_INV                 -1

#define UP_GREEN_LED            9
#define UP_RED_LED              10
#define DOWN_RED_LED            11
#define DOWN_GREEN_LED          12

#define ON_STATE_DEBOUNCE_COUNTER       1000

#define Deg2Rad                 0.017453292F
#define Rad2Deg                 57.295779F

/* ------------------------------
----  PPM ENCODER VARIABLES  ----
-------------------------------*/
int16_t accelCount[3];           // Stores the 16-bit signed accelerometer sensor output
float accel_x, accel_y, accel_z;                // Stores the real accel value in g's
int16_t gyroCount[3];            // Stores the 16-bit signed gyro sensor output
float gyro_x, gyro_y, gyro_z;                // Stores the real gyro value in degrees per seconds
float gyroBias[3];
float accelBias[3] = {0, 0, 0}; // Bias corrections for gyro and accelerometer
float accelScale2[3], accelBias2[3]; // Bias corrections for gyro and accelerometer
int16_t tempCount;               // Stores the internal chip temperature sensor output 
float tempCelcius;               // Scaled temperature in degrees Celsius

int ppm[CHANNEL_NUMBER];
int throttlePWM = MIN_PWM_VALUE;
int pitchPWM = CHANNEL_DEFAULT_VALUE;
int rollPWM = CHANNEL_DEFAULT_VALUE;
int yawPWM = CHANNEL_DEFAULT_VALUE;
int TRIMpitchPWM = 0,
    TRIMrollPWM  = 0,
    TRIMyawPWM   = 0;
bool TRIMflag = LOW;
float gx_angle = 0, gy_angle = 0, gz_angle = 0;
float ax_angle = 0, ay_angle = 0, az_angle = 0;
float ax_angle0 = 0, ay_angle0 = 0, az_angle0 = 0;
float x_angle = 0, y_angle = 0, z_angle = 0;

int16_t magCount[3];
float mag_x, mag_y, mag_z;
float   magCalibration[3] = {0, 0, 0};
float   magBias[3] = {0, 0, 0}, magScale[3]  = {0, 0, 0};

float heading_angle, heading_angle0, delta_angle;


float Psi, Theta, Phi, Psi_0, Theta_0, Phi_0;
float Psi_comp_0, Psi_comp;
float Vx, Vy, Vz;

unsigned long deltaCount = 0;
float deltaT = 0;
float count1 = 0;

int throttleINPUT[20];
int throttle_index = 0;
int throttle_sum = 0;
int throttle_average = 0;

MPU9255lib mpu;

//Madgwick filter;

Kalman kalmanX; // Create the Kalman instances
Kalman kalmanY;
Kalman kalmanZ;


bool readButton( int pinNumber ){
  for(int i = 0; !digitalRead(pinNumber); i++){
    if(i > ON_STATE_DEBOUNCE_COUNTER)
      return true;    
  }    
  return false;
}

/* NED tilt-compensated e-Compass function */
float eCompass(float Bx, float By, float Bz, float Theta, float Phi)
{
  float Psi;
  float sinAngle, cosAngle; /* sine and cosine */
  float Bfx, Bfy, Bfz; /* calibrated mag data in uT after tilt correction */

  // Calculate roll angle Phi (-180deg, 180deg) and sin, cos
  sinAngle = sin(Phi*Deg2Rad);          /* sin(Phi) */
  cosAngle = cos(Phi*Deg2Rad);          /* cos(Phi) */
  // de-rotate by roll angle Phi
  Bfy = By * cosAngle - Bz * sinAngle;  /* Equation 5 y component */
  Bz = By * sinAngle + Bz * cosAngle;   /* Bz=(By-Vy).sin(Phi)+(Bz-Vz).cos(Phi) */
//  Gz = Gy * sinAngle + Gz * cosAngle;   /* Gz=Gy.sin(Phi)+Gz.cos(Phi) */

  // Calculate pitch angle Theta (-90deg, 90deg) and sin, cos
  sinAngle = sin(Theta*Deg2Rad);             /* sin(Theta) */
  cosAngle = cos(Theta*Deg2Rad);             /* cos(Theta) */
  // de-rotate by pitch angle Theta
  Bfx = Bx * cosAngle + Bz * sinAngle;  /* Equation 5 x component */
  Bfz = -Bx * sinAngle + Bz * cosAngle; /* Equation 5 z component */

  //Calculate yaw = ecompass angle psi (-180deg, 180deg)
  Psi = atan2(-Bfy, Bfx) * Rad2Deg;  /* Equation 7 */
  return Psi;
}

   
void setup()
{
  
  //initiallize default ppm values
  for(int i=0; i<CHANNEL_NUMBER; i++){
      ppm[i]= CHANNEL_DEFAULT_VALUE;
  }

  ppm[AUX2_CHANNEL] = 1100; // Set Angle Mode 

  ppm[AUX3_CHANNEL] = 1100; // Set Angle Mode

  ppm[AUX4_CHANNEL] = 1100; // Set Angle Mode
  
  pinMode(ARM_SIG_PIN, INPUT_PULLUP);
  pinMode(BUTTON_SIG_PIN, INPUT_PULLUP);
  pinMode(THROTTLE_SIG_PIN, INPUT);

  pinMode(PPM_SIG_PIN, OUTPUT);
  digitalWrite(PPM_SIG_PIN, !PPM_ON_STATE);                 //set the PPM signal pin to the default state (off)

  pinMode(DOWN_GREEN_LED, OUTPUT);
  pinMode(DOWN_RED_LED, OUTPUT);
  pinMode(UP_GREEN_LED, OUTPUT);
  pinMode(UP_RED_LED, OUTPUT);




  EEPROM.get(0x00,TRIMpitchPWM);
  EEPROM.get(0x02,TRIMrollPWM);
  EEPROM.get(0x04,TRIMyawPWM);
  EEPROM.get(0x06,magBias[0]);
  EEPROM.get(0x0A,magBias[1]);
  EEPROM.get(0x0E,magBias[2]);
  EEPROM.get(0x12,magScale[0]);
  EEPROM.get(0x16,magScale[1]); 
  EEPROM.get(0x1A,magScale[2]); 

 // EEPROM.get(0x1E,accelBias2[0]);
 // EEPROM.get(0x22,accelBias2[1]);
//  EEPROM.get(0x26,accelBias2[2]);
 // EEPROM.get(0x2A,accelScale2[0]);
//  EEPROM.get(0x2E,accelScale2[1]); 
//  EEPROM.get(0x32,accelScale2[2]); 
  
  Wire.begin();
    
//  Serial.begin(115200);

//  filter.begin(14);

//  mpu.I2Cscan();
 
  float SelfTest[6];                                     // Gyro and accelerometer self-test sensor output
  mpu.MPU9255SelfTest(SelfTest);                         // Start by performing self test and reporting values
//  Serial.print("x-axis self test: acceleration trim within : "); Serial.print(SelfTest[0],1); Serial.println("% of factory value");
//  Serial.print("y-axis self test: acceleration trim within : "); Serial.print(SelfTest[1],1); Serial.println("% of factory value");
//  Serial.print("z-axis self test: acceleration trim within : "); Serial.print(SelfTest[2],1); Serial.println("% of factory value");
//  Serial.print("x-axis self test: gyration trim within : "); Serial.print(SelfTest[3],1); Serial.println("% of factory value");
//  Serial.print("y-axis self test: gyration trim within : "); Serial.print(SelfTest[4],1); Serial.println("% of factory value");
 // Serial.print("z-axis self test: gyration trim within : "); Serial.print(SelfTest[5],1); Serial.println("% of factory value");

  if(SelfTest[0] < 1.0f && SelfTest[1] < 1.0f && SelfTest[2] < 1.0f && SelfTest[3] < 1.0f && SelfTest[4] < 1.0f && SelfTest[5] < 1.0f) {
//    Serial.println("MPU9255 Self Test: [Pass]");
//    mpu.calibrateMPU9255(gyroBias, accelBias);          // Calibrate gyro and accelerometers, load biases in bias registers

 
    mpu.initMPU9255();                                  // Serial.println("MPU9255 initialized for active data mode...."); // Initialize device for active mode read of acclerometer, gyroscope, and temperature
    mpu.AccelCalMPU9255(accelBias);
    
  }else{
 //   Serial.println("MPU9255 Self Test: [Fail]");
    digitalWrite(UP_RED_LED, HIGH);
    digitalWrite(UP_GREEN_LED, LOW);
    digitalWrite(DOWN_RED_LED, HIGH);
    digitalWrite(DOWN_GREEN_LED, LOW);
    while(true);     
  }
   
  if(mpu.AK8963SelfTest()){
//    Serial.println("AK8963 Self Test: [Pass]");
    mpu.initAK8963(magCalibration);                     // Set magnetometer 16 bits data resolution and continuous measurement mode 2 (100Hz), get magnetometer calibration from AK8963 ROM
 //   Serial.print("AK8963 ROM X sensitivity adjustment value: "); Serial.println(magCalibration[0], 2);
 //   Serial.print("AK8963 ROM Y sensitivity adjustment value: "); Serial.println(magCalibration[1], 2);
 //   Serial.print("AK8963 ROM Z sensitivity adjustment value: "); Serial.println(magCalibration[2], 2);
    if(readButton(BUTTON_SIG_PIN)){
      digitalWrite(UP_RED_LED, HIGH);
      mpu.MagCalMPU9255(magBias, magScale);
      digitalWrite(UP_RED_LED, LOW);
      digitalWrite(UP_GREEN_LED, HIGH);
      delay(2000);
      digitalWrite(UP_RED_LED, LOW);
      digitalWrite(UP_GREEN_LED, LOW);
      digitalWrite(DOWN_RED_LED, LOW);
      digitalWrite(DOWN_GREEN_LED, LOW);
      EEPROM.put(0x06,magBias[0]);
      EEPROM.put(0x0A,magBias[1]);
      EEPROM.put(0x0E,magBias[2]);
      EEPROM.put(0x12,magScale[0]);
      EEPROM.put(0x16,magScale[1]); 
      EEPROM.put(0x1A,magScale[2]); 
        
      EEPROM.put(0x1E,accelBias2[0]);
      EEPROM.put(0x22,accelBias2[1]);
      EEPROM.put(0x26,accelBias2[2]);
      EEPROM.put(0x2A,accelScale2[0]);
      EEPROM.put(0x2E,accelScale2[1]); 
      EEPROM.put(0x32,accelScale2[2]); 
      while(true);                      //Mag calibration done, re-start the controller
    }
  }else{
//    Serial.println("AK8963 Self Test: [Fail]");
    digitalWrite(UP_RED_LED, HIGH);
    digitalWrite(UP_GREEN_LED, LOW);
    digitalWrite(DOWN_RED_LED, HIGH);
    digitalWrite(DOWN_GREEN_LED, LOW);
    while(true);                      
  }



  mpu.readAccelData(accelCount);  // Read the x/y/z adc Accel values
    
  // Now we'll calculate the accleration value into actual g's (These axis are signal inverted)

  accel_x = (float)accelCount[0]*aRes - accelBias[0];
  accel_y = (float)accelCount[1]*aRes - accelBias[1];  
  accel_z = (float)accelCount[2]*aRes - accelBias[2];
   
  mpu.readGyroData(gyroCount);  // Read the x/y/z adc Gyro values
 
  // Calculate the gyro value into actual degrees per second
  gyro_x = (float)gyroCount[0]*gRes;
  gyro_y = (float)gyroCount[1]*gRes; 
  gyro_z = (float)gyroCount[2]*gRes;

  while(!mpu.checkNewMagData());
  if(mpu.readMagData(magCount)){        // Read the x/y/z adc Mag values
    mag_x = (float)magCount[0]*mRes*magCalibration[0] - magBias[0];   // Calculate the mag value into actual G's
    mag_y = (float)magCount[1]*mRes*magCalibration[1] - magBias[1];
    mag_z = (float)magCount[1]*mRes*magCalibration[2] - magBias[2];
    mag_x *= magScale[0];
    mag_y *= magScale[1];
    mag_z *= magScale[2];
  }

  Theta_0 = atan2(accel_y,sqrt(square(accel_x)+square(accel_z))) * Rad2Deg;
  Phi_0 = atan2(-accel_x, accel_z) * Rad2Deg;
  Psi_0 = atan2(mag_y,mag_x) * Rad2Deg;

  Psi_comp_0 = eCompass(mag_x, mag_y, mag_z, Theta_0, Phi_0);

  TCCR1A = 0; // set entire TCCR1 register to 0
  TCCR1B = 0;
  
  OCR1A = 0;  // compare match register, change this
  TCCR1B |= (1 << WGM12);  // turn on CTC mode
  TCCR1B |= (1 << CS11);  // 8 prescaler: 0,5 microseconds at 16mhz
  TIMSK1 |= (1 << OCIE1A); // enable timer compare interrupt
  interrupts();
}

void loop()
{

  deltaT = (float)deltaCount/2000000UL; // Calculate detaT in seconds (using PPM encoding TIMER1 Clock period = 0.5us)
  deltaCount = 0;
//  Serial.println(deltaT);
  
  if(readButton(BUTTON_SIG_PIN) & !TRIMflag){ 
    digitalWrite(DOWN_RED_LED,HIGH);
    EEPROM.put(0x00,pitchPWM - 1500);
    EEPROM.put(0x02,rollPWM - 1500);
    EEPROM.put(0x04,yawPWM - 1500);
    TRIMflag = HIGH;
    delay(3000);
    digitalWrite(DOWN_RED_LED,LOW);
  }

  
  throttleINPUT[throttle_index++] = analogRead(THROTTLE_SIG_PIN);
  for(int i = 0; i < 20; i++)
  {
    throttle_sum += throttleINPUT[i];
  }
  throttle_average = throttle_sum / 20;
  throttle_sum = 0;
  if(throttle_index == 20)
    throttle_index = 0;

  throttlePWM = 900 + (throttle_average - 67) * THROTTLE_GAIN / 100;
  
  if(throttlePWM < MIN_PWM_VALUE){   
    throttlePWM = MIN_PWM_VALUE;
  }
  if(throttlePWM > MAX_PWM_VALUE){
    throttlePWM = MAX_PWM_VALUE;
  }
  ppm[THROTTLE_CHANNEL] = throttlePWM;
   
  ppm[ARM_CHANNEL] = (digitalRead(ARM_SIG_PIN)?1000:2000);

  if(x_angle < -DEAD_ZONE_ANGLE)
  { 
    pitchPWM = (1500 + 25 * (x_angle + DEAD_ZONE_ANGLE) * PITCH_GAIN / 100) + TRIMpitchPWM;
    if(pitchPWM < MIN_PWM_VALUE){
      pitchPWM = MIN_PWM_VALUE;
    }
  }
  else if(x_angle > DEAD_ZONE_ANGLE)
  {
    pitchPWM = (1500 + 25 * (x_angle - DEAD_ZONE_ANGLE) * PITCH_GAIN / 100) + TRIMpitchPWM;
    if(pitchPWM > MAX_PWM_VALUE){
      pitchPWM = MAX_PWM_VALUE;
    }
  }
  else
    pitchPWM = 1500 + TRIMpitchPWM;
  ppm[PITCH_CHANNEL] = pitchPWM;
  

  if(y_angle < -DEAD_ZONE_ANGLE)
  {
   rollPWM = (1500 + 25 * (y_angle + DEAD_ZONE_ANGLE) * ROLL_GAIN / 100) + TRIMrollPWM;
   if(rollPWM < MIN_PWM_VALUE){
    rollPWM = MIN_PWM_VALUE;
   }
  }
  else if(y_angle > DEAD_ZONE_ANGLE)
  {
    rollPWM = (1500 + 25 * (y_angle - DEAD_ZONE_ANGLE) * ROLL_GAIN / 100) + TRIMrollPWM;
    if(rollPWM > MAX_PWM_VALUE){
      rollPWM = MAX_PWM_VALUE;
    }
  }
  else
    rollPWM = 1500 + TRIMrollPWM;
  ppm[ROLL_CHANNEL] = rollPWM;

  if(z_angle < -DEAD_ZONE_ANGLE)
  {
    yawPWM = (1500 + 25 * (z_angle + DEAD_ZONE_ANGLE) * YAW_GAIN / 100) + TRIMyawPWM;
    if(yawPWM < MIN_PWM_VALUE){
      yawPWM = MIN_PWM_VALUE;
    }
  }
  else if(z_angle > DEAD_ZONE_ANGLE)
  {
    yawPWM = (1500 + 25 * (z_angle - DEAD_ZONE_ANGLE) * YAW_GAIN / 100) + TRIMyawPWM;
    if(yawPWM > MAX_PWM_VALUE){
      yawPWM = MAX_PWM_VALUE;
    }
  }
  else
    yawPWM = 1500 + TRIMyawPWM;
  ppm[YAW_CHANNEL] = yawPWM;

  mpu.readAccelData(accelCount);  // Read the x/y/z adc Accel values
    
  // Now we'll calculate the accleration value into actual g's (These axis are signal inverted)
  if(mpu.checkNewAccelData()){
    accel_x = (float)accelCount[0]*aRes - accelBias[0];
    accel_y = (float)accelCount[1]*aRes - accelBias[1];  
    accel_z = (float)accelCount[2]*aRes - accelBias[2];
  }
  
   
  mpu.readGyroData(gyroCount);  // Read the x/y/z adc Gyro values
 
  // Calculate the gyro value into actual degrees per second
  gyro_x = (float)gyroCount[0]*gRes;
  gyro_y = (float)gyroCount[1]*gRes; 
  gyro_z = (float)gyroCount[2]*gRes;

  while(!mpu.checkNewMagData());
  if(mpu.readMagData(magCount)){        // Read the x/y/z adc Mag values
    mag_x = (float)magCount[0]*mRes*magCalibration[0] - magBias[0];   // Calculate the mag value into actual G's
    mag_y = (float)magCount[1]*mRes*magCalibration[1] - magBias[1];
    mag_z = (float)magCount[2]*mRes*magCalibration[2] - magBias[2];
    mag_x *= magScale[0];
    mag_y *= magScale[1];
    mag_z *= magScale[2];
  }
  
  tempCount = mpu.readTempData();  // Read the x/y/z adc values

  // Calculate the temp value into actual C
  tempCelcius = ((float) tempCount) / 333.87 + 21.0; // Temperature in degrees Centigrade

  // Calculate gyro angles
    


  gx_angle += gyro_x * deltaT;
  gy_angle += gyro_y * deltaT;
  gz_angle += gyro_z * deltaT;

  // Calculate accelerometer and magnetometer angles

  Theta = atan2(accel_y,sqrt(square(accel_x) + square(accel_z))) * Rad2Deg - Theta_0;
  Phi = atan2(-accel_x, accel_z) * Rad2Deg -  Phi_0;
  Psi = atan2(mag_y, mag_x) * Rad2Deg - Psi_0;

  

  Psi_comp= eCompass(mag_x, mag_y, mag_z, Theta, Phi) - Psi_comp_0;

  x_angle = Theta;
  y_angle = Phi;
  z_angle = -Psi_comp;
    
  x_angle = PITCH_INV * kalmanX.getAngle(x_angle, gyro_x, deltaT);
  y_angle = ROLL_INV * kalmanY.getAngle(y_angle, gyro_y, deltaT);
  z_angle = YAW_INV * kalmanZ.getAngle(z_angle, gyro_z, deltaT);



      // update the filter, which computes orientation
  //    filter.updateIMU(gyro_x, gyro_y, gyro_z, accel_x, accel_y, accel_z);


      // print the heading, pitch and roll
//      Phi = filter.getRoll();
//      Theta = filter.getPitch();
 //     Psi = filter.getYaw();   

/*
  // Print acceleration values in g!
  Serial.print("Raw X-accel: "); Serial.print(accelCount[0]); Serial.print(" \tX-acceleration: "); Serial.print(accel_x); Serial.print(" g  "); Serial.print("\tX-Offset: "); Serial.print(accelBias[0]); Serial.print("  \tX-acc angle: "); Serial.println(Theta,1);
  Serial.print("Raw Y-accel: "); Serial.print(accelCount[1]); Serial.print(" \tY-acceleration: "); Serial.print(accel_y); Serial.print(" g  "); Serial.print("\tY-Offset: "); Serial.print(accelBias[1]); Serial.print("  \tY-acc angle: "); Serial.println(Phi,1);
  Serial.print("Raw Z-accel: "); Serial.print(accelCount[2]); Serial.print(" \tZ-acceleration: "); Serial.print(accel_z); Serial.print(" g  "); Serial.print("\tZ-Offset: "); Serial.print(accelBias[2]); Serial.print("  \tZ-acc angle: "); Serial.print(Psi,1); Serial.print("  \tZ-acc angle comp: "); Serial.println(Psi_comp,1);
  Serial.print("Modulo: "); Serial.println(sqrt(accel_x*accel_x+accel_y*accel_y+accel_z*accel_z));
  Serial.println();
 
  // Print gyro values in degree/sec
  Serial.print("Raw X-gyro: "); Serial.print(gyroCount[0]); Serial.print("  \tX-gyro rate: "); Serial.print(gyro_x, 1); Serial.print(" °/sec "); Serial.print(" \tX-Bias: "); Serial.print(gyroBias[0]); Serial.print("    \tX-gryo angle: "); Serial.println(gx_angle,1);
  Serial.print("Raw Y-gyro: "); Serial.print(gyroCount[1]); Serial.print("  \tY-gyro rate: "); Serial.print(gyro_y, 1); Serial.print(" °/sec "); Serial.print(" \tY-Bias: "); Serial.print(gyroBias[1]); Serial.print("    \tY-gryo angle: "); Serial.println(gy_angle,1);
  Serial.print("Raw Z-gyro: "); Serial.print(gyroCount[2]); Serial.print("  \tZ-gyro rate: "); Serial.print(gyro_z, 1); Serial.print(" °/sec "); Serial.print(" \tZ-Bias: "); Serial.print(gyroBias[2]); Serial.print("    \tZ-gryo angle: "); Serial.println(gz_angle,1);
  Serial.println();

  // Print magnetometer values
  Serial.print("Raw X-mag: "); Serial.print(magCount[0]); Serial.print("   \tX-mag: "); Serial.print(mag_x); Serial.print(" mG "); Serial.print("  \t\tX-Bias: "); Serial.print(magBias[0]); Serial.print("   \tX-magCalibration: "); Serial.print(magCalibration[0]); Serial.print(" \t\tX-magScale: "); Serial.println(magScale[0]);
  Serial.print("Raw Y-mag: "); Serial.print(magCount[1]); Serial.print("   \tY-mag: "); Serial.print(mag_y); Serial.print(" mG "); Serial.print("  \t\tY-Bias: "); Serial.print(magBias[1]); Serial.print("   \tY-magCalibration: "); Serial.print(magCalibration[1]); Serial.print(" \t\tY-magScale: "); Serial.println(magScale[1]);
  Serial.print("Raw Z-mag: "); Serial.print(magCount[2]); Serial.print("   \tZ-mag: "); Serial.print(mag_z); Serial.print(" mG "); Serial.print("  \t\tZ-Bias: "); Serial.print(magBias[2]); Serial.print("   \tZ-magCalibration: "); Serial.print(magCalibration[2]); Serial.print(" \t\tZ-magScale: "); Serial.println(magScale[2]);
  Serial.println();

    
 // for(int i=0;i<10;i++) {
 //   Serial.println("\n\n\n\n\n\n\n\n\n\n\n\n\n");
//  }
//  Serial.write(27); //ESC command
//  Serial.print("[2J"); // clear screen command
  Serial.write(27);
  Serial.print("[H");// cursor to home command
*/

//  Serial.print(pitchPWM);Serial.print(", ");Serial.print(rollPWM);Serial.print(", ");Serial.println(yawPWM);

 // Serial.print(accelCount[0]);Serial.print(", ");Serial.print(accelCount[1]);Serial.print(", ");Serial.println(accelCount[2]);


   
  // Print output angles

//  Serial.print("X-angle: "); Serial.print(x_angle, 1); Serial.print("Pitch PWM Signal: "); Serial.println(ppm[PITCH_CHANNEL]);
//  Serial.print("Y-angle: "); Serial.print(y_angle, 1); Serial.print("Roll PWM Signal: "); Serial.println(ppm[ROLL_CHANNEL]);
//  Serial.print("Z-angle: "); Serial.print(z_angle, 1); Serial.print("Yaw PMW Siganl: "); Serial.println(ppm[YAW_CHANNEL]);
    
  // Print temperature in degrees Centigrade      
//  Serial.print("Temperature is ");  Serial.print(tempCelcius, 2);  Serial.println(" degrees C"); // Print T values to tenths of s degree C

  
}


ISR(TIMER1_COMPA_vect){  //leave this alone
  static boolean state = true;
  
  TCNT1 = 0x0000;
  
  if (state) {  //start pulse
    digitalWrite(PPM_SIG_PIN, PPM_ON_STATE);
    OCR1A = PULSE_LENGTH * 2;
    state = false;
  } else{  //end pulse and calculate when to start the next pulse
    static byte cur_chan_numb;
    static unsigned int calc_rest;
  
    digitalWrite(PPM_SIG_PIN, !PPM_ON_STATE);
    state = true;

    if(cur_chan_numb >= CHANNEL_NUMBER){
      cur_chan_numb = 0;
      calc_rest = calc_rest + PULSE_LENGTH;// 
      OCR1A = (FRAME_LENGTH - calc_rest) * 2;
      calc_rest = 0;
    }
    else{
      OCR1A = (ppm[cur_chan_numb] - PULSE_LENGTH) * 2;
      calc_rest = calc_rest + ppm[cur_chan_numb];
      cur_chan_numb++;
    }     
  }
  deltaCount += OCR1A;
}
