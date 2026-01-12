#include <Arduino.h>
#include <Wire.h>
#include "MPU9255.h"

extern float magCalibration[3];

int Gscale = GFS_250DPS;
int Ascale = AFS_2G;
int Mscale = MFS_16BITS;

bool MPU9255lib::checkNewMagData() {
  return (readByte(AK8963_ADDRESS, AK8963_ST1) & 0x01); // Check data ready status byte
}

bool MPU9255lib::checkNewAccelData()
{
  return (readByte(MPU9255_ADDRESS, INT_STATUS) & 0x01);
}


//========================================================================
/*
uint8_t MPU9255lib::getAK8963CID()
{
//  uint8_t c = readByte(AK8963_ADDRESS, WHO_AM_I_AK8963);  // Read WHO_AM_I register for MPU-9250
  writeByte(MPU9255_ADDRESS, USER_CTRL, 0x20);    // Enable I2C Master mode  
  writeByte(MPU9255_ADDRESS, I2C_MST_CTRL, 0x0D); // I2C configuration multi-master I2C 400KHz

  writeByte(MPU9255_ADDRESS, I2C_SLV0_ADDR, AK8963_ADDRESS | 0x80);    // Set the I2C slave address of AK8963 and set for read.
  writeByte(MPU9255_ADDRESS, I2C_SLV0_REG, WHO_AM_I_AK8963);           // I2C slave 0 register address from where to begin data transfer
  writeByte(MPU9255_ADDRESS, I2C_SLV0_CTRL, 0x81);                     // Enable I2C and transfer 1 byte
  delay(10);
  uint8_t c = readByte(MPU9255_ADDRESS, EXT_SENS_DATA_00);             // Read the WHO_AM_I byte
  return c;
}


*/

//========================================================================

void MPU9255lib::readAccelData(int16_t * destination)
{
  uint8_t rawData[6];  // x/y/z accel register data stored here
  readBytes(MPU9255_ADDRESS, ACCEL_XOUT_H, 6, &rawData[0]);  // Read the six raw data registers into data array
  destination[0] = (int16_t)((rawData[0] << 8) | rawData[1]) ;  // Turn the MSB and LSB into a signed 16-bit value
  destination[1] = (int16_t)((rawData[2] << 8) | rawData[3]) ;
  destination[2] = (int16_t)((rawData[4] << 8) | rawData[5]) ;
}

void MPU9255lib::readGyroData(int16_t * destination)
{
  uint8_t rawData[6];  // x/y/z gyro register data stored here
  readBytes(MPU9255_ADDRESS, GYRO_XOUT_H, 6, &rawData[0]);  // Read the six raw data registers sequentially into data array
  destination[0] = (int16_t)((rawData[0] << 8) | rawData[1]) ;  // Turn the MSB and LSB into a signed 16-bit value
  destination[1] = (int16_t)((rawData[2] << 8) | rawData[3]) ;
  destination[2] = (int16_t)((rawData[4] << 8) | rawData[5]) ;
}

bool MPU9255lib::readMagData(int16_t * destination)
{
  uint8_t rawData[7];  // x/y/z gyro register data, ST2 register stored here, must read ST2 at end of data acquisition
  readBytes(AK8963_ADDRESS, AK8963_XOUT_L, 7, &rawData[0]);        // Read the x-, y-, and z-axis calibration values
  uint8_t c = rawData[6]; // End data read by reading ST2 register
  if(!(c & 0x08)) { // Check if magnetic sensor overflow set, if not then report data
    destination[0] = ((int16_t)rawData[1] << 8) | rawData[0] ;  // Turn the MSB and LSB into a signed 16-bit value
    destination[1] = ((int16_t)rawData[3] << 8) | rawData[2] ;  // Data stored as little Endian
    destination[2] = ((int16_t)rawData[5] << 8) | rawData[4] ;
    return true;
  }else return false;
}

int16_t MPU9255lib::readTempData()
{
  uint8_t rawData[2];  // x/y/z gyro register data stored here
  readBytes(MPU9255_ADDRESS, TEMP_OUT_H, 2, &rawData[0]);  // Read the two raw data registers sequentially into data array
  return ((int16_t)rawData[0]) << 8 | rawData[1] ;  // Turn the MSB and LSB into a 16-bit value
}

void MPU9255lib::initMPU9255()
{
  // wake up device-don't need this here if using calibration function below
  //  writeByte(MPU6050_ADDRESS, PWR_MGMT_1, 0x00); // Clear sleep mode bit (6), enable all sensors
  //  delay(100); // Delay 100 ms for PLL to get established on x-axis gyro; should check for PLL ready interrupt

  // get stable time source
  writeByte(MPU9255_ADDRESS, PWR_MGMT_1, 0x01);  //Set clock source to be PLL with x-axis gyroscope reference, bits 2:0 = 001

  // Configure Gyro and Accelerometer
  // Disable FSYNC and set accelerometer and gyro bandwidth to 44 and 42 Hz, respectively;
  // DLPF_CFG = bits 2:0 = 010; this sets the sample rate at 1 kHz for both
  // Maximum delay time is 4.9 ms corresponding to just over 200 Hz sample rate
  writeByte(MPU9255_ADDRESS, CONFIG, 0x03);

  // Set sample rate = gyroscope output rate/(1 + SMPLRT_DIV)
  writeByte(MPU9255_ADDRESS, SMPLRT_DIV, 0x04);  // Use a 200 Hz rate; the same rate set in CONFIG above

  // Set gyroscope full scale range
  // Range selects FS_SEL and AFS_SEL are 0 - 3, so 2-bit values are left-shifted into positions 4:3
  uint8_t c =  readByte(MPU9255_ADDRESS, GYRO_CONFIG);
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG, c & ~0xE0); // Clear self-test bits [7:5]
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG, c & ~0x02); // Clear Fchoice_b bits[1:0]  
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG, c & ~0x18); // Clear AFS bits [4:3]
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG, c | Gscale << 3); // Set full scale range for the gyro

  // Set accelerometer configuration
  c =  readByte(MPU9255_ADDRESS, ACCEL_CONFIG);
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, c & ~0xE0); // Clear self-test bits [7:5]
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, c & ~0x18); // Clear AFS bits [4:3]
//  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, c | Ascale << 3); // Set full scale range for the accelerometer
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, c & 0x07); // Set full scale range for the accelerometer

  // Set accelerometer sample rate
  c =  readByte(MPU9255_ADDRESS, ACCEL_CONFIG_2);
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG_2, c & ~0x0F); // Clear accel_fchoice_b (bit 3) and A_DLPFG (bits [2:0]) 
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG_2, c | 0x03); // Set accelerometer rate to 1 kHz and bandwidth to 41 Hz
 
  // Configure Interrupts and Bypass Enable
  // Enable I2C_BYPASS_EN so additional chips can join the I2C bus and all can be controlled by the Arduino as master
  writeByte(MPU9255_ADDRESS, INT_PIN_CFG, 0x02); // set BYPASS_EN bit
  writeByte(MPU9255_ADDRESS, INT_ENABLE, 0x01); 

  writeByte(MPU9255_ADDRESS, USER_CTRL, 0x00);          // Enable I2C Master mode NOT  20 
  writeByte(MPU9255_ADDRESS, I2C_MST_CTRL, 0x00);       // I2C configuration STOP after each transaction, master I2C bus at 400 KHz 1D
}

void MPU9255lib::initAK8963(float * magCalibration)
{
  // First extract the factory calibration for each magnetometer axis
  uint8_t rawData[3];  // x/y/z gyro calibration data stored here

  writeByte(AK8963_ADDRESS, AK8963_CNTL2, 0x01);  // Reset AK8963
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x00);  // Power down magnetometer
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x0F);  // Enter fuze mode
   
  readBytes(AK8963_ADDRESS, AK8963_ASAX, 3, &rawData[0]);        // Read the x-, y-, and z-axis calibration values
  magCalibration[0] =  (float)(rawData[0] - 128)/256.0f + 1.0f;  // Return x-axis sensitivity adjustment values, etc.
  magCalibration[1] =  (float)(rawData[1] - 128)/256.0f + 1.0f;
  magCalibration[2] =  (float)(rawData[2] - 128)/256.0f + 1.0f;

  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x00);           // Power down magnetometer
  
  // Configure the magnetometer for continuous read and highest resolution
  // set Mscale bit 4 to 1 (0) to enable 16 (14) bit resolution in CNTL register,
  // and enable continuous mode data acquisition Mmode (bits [3:0]), 0010 for 8 Hz and 0110 for 100 Hz sample rates
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, Mscale << 4 | 0x06);           // Set magnetometer 16 bits data resolution and continuous measurement mode 2 (100Hz)
}

// Function which accumulates gyro and accelerometer data after device initialization. It calculates the average
// of the at-rest readings and then loads the resulting offsets into accelerometer and gyro bias registers.
void MPU9255lib::calibrateMPU9255(float * dest1, float * dest2)
{
  uint8_t data[12]; // data array to hold accelerometer and gyro x, y, z, data
  uint16_t ii, packet_count, fifo_count;
  int32_t gyro_bias[3] = {0, 0, 0}, accel_bias[3] = {0, 0, 0};

  // reset device, reset all registers, clear gyro and accelerometer bias registers
  writeByte(MPU9255_ADDRESS, PWR_MGMT_1, 0x80); // Write a one to bit 7 reset bit; toggle reset device
  delay(100);

  // get stable time source
  writeByte(MPU9255_ADDRESS, PWR_MGMT_1, 0x01);
  writeByte(MPU9255_ADDRESS, PWR_MGMT_2, 0x00);
  delay(200);

  // Configure device for bias calculation
  writeByte(MPU9255_ADDRESS, INT_ENABLE, 0x00);   // Disable all interrupts
  writeByte(MPU9255_ADDRESS, FIFO_EN, 0x00);      // Disable FIFO
  writeByte(MPU9255_ADDRESS, PWR_MGMT_1, 0x00);   // Turn on internal clock source
  writeByte(MPU9255_ADDRESS, I2C_MST_CTRL, 0x00); // Disable I2C master
  writeByte(MPU9255_ADDRESS, USER_CTRL, 0x00);    // Disable FIFO and I2C master modes
  writeByte(MPU9255_ADDRESS, USER_CTRL, 0x0C);    // Reset FIFO and DMP
  delay(15);

  // Configure MPU6050 gyro and accelerometer for bias calculation
  writeByte(MPU9255_ADDRESS, CONFIG, 0x01);       // Set low-pass filter to 184 Hz
  writeByte(MPU9255_ADDRESS, SMPLRT_DIV, 0x00);   // Set sample rate to 1 kHz
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG, 0x00);  // Set gyro full-scale to 250 degrees per second, maximum sensitivity
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, 0x00); // Set accelerometer full-scale to 2 g, maximum sensitivity

  float  gyrosensitivity  = 131;   // = 131 LSB/degrees/sec uint16_t (131.07)
  float  accelsensitivity = 16384;  // = 16384 LSB/g uint16_t (16383.75)

  // Configure FIFO to capture accelerometer and gyro data for bias calculation
  writeByte(MPU9255_ADDRESS, USER_CTRL, 0x40);   // Enable FIFO
  writeByte(MPU9255_ADDRESS, FIFO_EN, 0x78);     // Enable gyro and accelerometer sensors for FIFO  (max size 512 bytes in MPU-9255)
  delay(80); // Time to fill the FIFO (size: 512 bytes)

  // At end of sample accumulation, turn off FIFO sensor read
  writeByte(MPU9255_ADDRESS, FIFO_EN, 0x00);        // Disable gyro and accelerometer sensors for FIFO
  readBytes(MPU9255_ADDRESS, FIFO_COUNTH, 2, &data[0]); // read FIFO sample count
  fifo_count = ((uint16_t)data[0] << 8) | data[1];
  
  packet_count = fifo_count / 12; // How many sets of full gyro and accelerometer data for averaging

  for (ii = 0; ii < packet_count; ii++) {
    int16_t accel_temp[3] = {0, 0, 0}, gyro_temp[3] = {0, 0, 0};
    readBytes(MPU9255_ADDRESS, FIFO_R_W, 12, &data[0]); // read data for averaging
    accel_temp[0] = (int16_t) (((int16_t)data[0] << 8) | data[1]  ) ;  // Form signed 16-bit integer for each sample in FIFO
    accel_temp[1] = (int16_t) (((int16_t)data[2] << 8) | data[3]  ) ;
    accel_temp[2] = (int16_t) (((int16_t)data[4] << 8) | data[5]  ) ;
    gyro_temp[0]  = (int16_t) (((int16_t)data[6] << 8) | data[7]  ) ;
    gyro_temp[1]  = (int16_t) (((int16_t)data[8] << 8) | data[9]  ) ;
    gyro_temp[2]  = (int16_t) (((int16_t)data[10] << 8) | data[11]) ;

    accel_bias[0] += (int32_t) accel_temp[0]; // Sum individual signed 16-bit biases to get accumulated signed 32-bit biases
    accel_bias[1] += (int32_t) accel_temp[1];
    accel_bias[2] += (int32_t) accel_temp[2];
    gyro_bias[0]  += (int32_t) gyro_temp[0];
    gyro_bias[1]  += (int32_t) gyro_temp[1];
    gyro_bias[2]  += (int32_t) gyro_temp[2];
  }

  
  accel_bias[0] /= (int32_t) packet_count; // Normalize sums to get average count biases
  accel_bias[1] /= (int32_t) packet_count;
  accel_bias[2] /= (int32_t) packet_count;
  gyro_bias[0]  /= (int32_t) packet_count;
  gyro_bias[1]  /= (int32_t) packet_count;
  gyro_bias[2]  /= (int32_t) packet_count;

  if (accel_bias[2] > 0L) {
    accel_bias[2] -= (int32_t) accelsensitivity; // Remove gravity from the z-axis accelerometer bias calculation
  }
  else {
    accel_bias[2] += (int32_t) accelsensitivity;
  }

  // Construct the gyro biases for push to the hardware gyro bias registers, which are reset to zero upon device startup
  data[0] = (-gyro_bias[0] / 4 >> 8) & 0xFF; // Divide by 4 to get 32.9 LSB per deg/s to conform to expected bias input format
  data[1] = (-gyro_bias[0] / 4)       & 0xFF; // Biases are additive, so change sign on calculated average gyro biases
  data[2] = (-gyro_bias[1] / 4 >> 8) & 0xFF;
  data[3] = (-gyro_bias[1] / 4)      & 0xFF;
  data[4] = (-gyro_bias[2] / 4 >> 8) & 0xFF;
  data[5] = (-gyro_bias[2] / 4)      & 0xFF;

  // Push gyro biases to hardware registers
  writeByte(MPU9255_ADDRESS, XG_OFFS_USRH, data[0]);
  writeByte(MPU9255_ADDRESS, XG_OFFS_USRL, data[1]);
  writeByte(MPU9255_ADDRESS, YG_OFFS_USRH, data[2]);
  writeByte(MPU9255_ADDRESS, YG_OFFS_USRL, data[3]);
  writeByte(MPU9255_ADDRESS, ZG_OFFS_USRH, data[4]);
  writeByte(MPU9255_ADDRESS, ZG_OFFS_USRL, data[5]);

  dest1[0] = (float) gyro_bias[0] / gyrosensitivity; // construct gyro bias in deg/s for later manual subtraction
  dest1[1] = (float) gyro_bias[1] / gyrosensitivity;
  dest1[2] = (float) gyro_bias[2] / gyrosensitivity;

  // Construct the accelerometer biases for push to the hardware accelerometer bias registers. These registers contain
  // factory trim values which must be added to the calculated accelerometer biases; on boot up these registers will hold
  // non-zero values. In addition, bit 0 of the lower byte must be preserved since it is used for temperature
  // compensation calculations. Accelerometer bias registers expect bias input as 2048 LSB per g, so that
  // the accelerometer biases calculated above must be divided by 8.

  int32_t accel_bias_reg[3] = {0, 0, 0}; // A place to hold the factory accelerometer trim biases
  readBytes(MPU9255_ADDRESS, XA_OFFSET_H, 2, &data[0]); // Read factory accelerometer trim values
  accel_bias_reg[0] = (int16_t) ((int16_t)data[0] << 8) | data[1];
  readBytes(MPU9255_ADDRESS, YA_OFFSET_H, 2, &data[0]);
  accel_bias_reg[1] = (int16_t) ((int16_t)data[0] << 8) | data[1];
  readBytes(MPU9255_ADDRESS, ZA_OFFSET_H, 2, &data[0]);
  accel_bias_reg[2] = (int16_t) ((int16_t)data[0] << 8) | data[1];

  Serial.print(accel_bias_reg[0]);Serial.print(", ");Serial.print(accel_bias_reg[1]);Serial.print(", ");Serial.println(accel_bias_reg[2]);
  Serial.println();

  uint32_t mask = 1uL; // Define mask for temperature compensation bit 0 of lower byte of accelerometer bias registers
  uint8_t mask_bit[3] = {0, 0, 0}; // Define array to hold mask bit for each accelerometer bias axis

  for (ii = 0; ii < 3; ii++) {
    if (accel_bias_reg[ii] & mask) mask_bit[ii] = 0x01; // If temperature compensation bit is set, record that fact in mask_bit
  }

  // Construct total accelerometer bias, including calculated average accelerometer bias from above
  accel_bias_reg[0] -= (accel_bias[0] / 16); // Subtract calculated averaged accelerometer bias scaled to 2048 LSB/g (16 g full scale)
  accel_bias_reg[1] -= (accel_bias[1] / 16);
  accel_bias_reg[2] -= (accel_bias[2] / 16);

  data[0] = (accel_bias_reg[0] >> 8) & 0xFF;
  data[1] = (accel_bias_reg[0])      & 0xFF;
  data[1] = data[1] | mask_bit[0]; // preserve temperature compensation bit when writing back to accelerometer bias registers
  data[2] = (accel_bias_reg[1] >> 8) & 0xFF;
  data[3] = (accel_bias_reg[1])      & 0xFF;
  data[3] = data[3] | mask_bit[1]; // preserve temperature compensation bit when writing back to accelerometer bias registers
  data[4] = (accel_bias_reg[2] >> 8) & 0xFF;
  data[5] = (accel_bias_reg[2])      & 0xFF;
  data[5] = data[5] | mask_bit[2]; // preserve temperature compensation bit when writing back to accelerometer bias registers

  // Push accelerometer biases to hardware registers
  writeByte(MPU9255_ADDRESS, XA_OFFSET_H, data[0]); // might not be supported in MPU6050
  writeByte(MPU9255_ADDRESS, XA_OFFSET_L_TC, data[1]);
  writeByte(MPU9255_ADDRESS, YA_OFFSET_H, data[2]);
  writeByte(MPU9255_ADDRESS, YA_OFFSET_L_TC, data[3]);
  writeByte(MPU9255_ADDRESS, ZA_OFFSET_H, data[4]);
  writeByte(MPU9255_ADDRESS, ZA_OFFSET_L_TC, data[5]);

  // Output scaled accelerometer biases for manual subtraction in the main program
  dest2[0] = (float)accel_bias[0] / accelsensitivity;
  dest2[1] = (float)accel_bias[1] / accelsensitivity;
  dest2[2] = (float)accel_bias[2] / accelsensitivity;
}

void MPU9255lib::MagCalMPU9255(float * dest1, float * dest2) 
{
  uint16_t j = 0;
  float mag_bias[3] = {0, 0, 0}, mag_scale[3] = {0, 0, 0};
  int16_t mag_max[3] = {-32767, -32767, -32767}, mag_min[3] = {32767, 32767, 32767}, magData[3] = {0, 0, 0};

  // shoot for ~five seconds of mag data
  
  while(j < 3000){ // at 100 Hz ODR, new mag data is available every 10 ms (aprox. 30s)
    if(checkNewMagData()){
      if(readMagData(magData)){
        j++;
        for (int jj = 0; jj < 3; jj++){
          if(magData[jj] > mag_max[jj]) mag_max[jj] = magData[jj];
          if(magData[jj] < mag_min[jj]) mag_min[jj] = magData[jj];
        }
      } 
    }  
  }

  // Get hard iron correction
  mag_bias[0]  = (mag_max[0] + mag_min[0])/2;  // get average x mag bias in counts
  mag_bias[1]  = (mag_max[1] + mag_min[1])/2;  // get average y mag bias in counts
  mag_bias[2]  = (mag_max[2] + mag_min[2])/2;  // get average z mag bias in counts

  dest1[0] = (float) mag_bias[0]*mRes*magCalibration[0];  // get x mag bias in mG
  dest1[1] = (float) mag_bias[1]*mRes*magCalibration[1];  // get y mag bias in mG
  dest1[2] = (float) mag_bias[2]*mRes*magCalibration[2];  //get z mag bias in mG
  
     
       
  // Get soft iron correction estimate
  mag_scale[0]  = (mag_max[0] - mag_min[0])/2;  // get average x axis max chord length in counts
  mag_scale[1]  = (mag_max[1] - mag_min[1])/2;  // get average y axis max chord length in counts
  mag_scale[2]  = (mag_max[2] - mag_min[2])/2;  // get average z axis max chord length in counts

  float avg_rad = mag_scale[0] + mag_scale[1] + mag_scale[2];
  avg_rad /= 3.0;

  dest2[0] = (avg_rad/((float)mag_scale[0]));
  dest2[1] = (avg_rad/((float)mag_scale[1]));
  dest2[2] = (avg_rad/((float)mag_scale[2]));
}

void MPU9255lib::AccelCalMPU9255(float * accel_bias) 
{
  int16_t accelData[3];
  float accelDataSum[3] = {0, 0, 0};
  for(uint16_t i=0; i < ACCEL_CAL_SAMPLE_NUMBER; i++){
    while(!checkNewAccelData());
    readAccelData(accelData);
    for(uint8_t j=0; j < 3; j++){
      accelDataSum[j] += (float) accelData[j];
    }
  }
  for(uint8_t i=0; i < 3; i++){
    accel_bias[i] = accelDataSum[i] / ACCEL_CAL_SAMPLE_NUMBER;
  }
  
  if (accel_bias[2] > 0L) {
    accel_bias[2] -= 16384.0; // Remove gravity from the z-axis accelerometer bias calculation
  }
  else {
    accel_bias[2] += 16384.0;
  }
  for(uint8_t i=0; i < 3; i++){
    accel_bias[i] *= aRes;
  }
}


// Accelerometer and gyroscope self test; check calibration wrt factory settings
void MPU9255lib::MPU9255SelfTest(float * destination) // Should return percent deviation from factory trim values, +/- 14 or less deviation is a pass
{
  uint8_t selfTest[6];
  float factoryTrim[6];

  // Configure the accelerometer and gyroscope for self-test
  uint8_t c = readByte(MPU9255_ADDRESS, CONFIG);
  writeByte(MPU9255_ADDRESS, CONFIG, c | 0x02); // Set DLPF_CFG to LPF BW = 92Hz, Sampling Rate = 1kHz and Filter Delay = 3.9ms
  c = readByte(MPU9255_ADDRESS, ACCEL_CONFIG_2);
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG_2, c | 0x02); // ACCEL_FCHOICE_B = 0. Set DLPF_CFG to LPF BW = 92Hz, Sampling Rate = 1kHz and Filter Delay = 3.9ms
  writeByte(MPU9255_ADDRESS, GYRO_CONFIG,  0xE0); // FCHOICE_B = 2b'00 Enable self test on all three axes and set gyro range to +/- 250 degrees/s
  writeByte(MPU9255_ADDRESS, ACCEL_CONFIG, 0xE0); // Enable self test on all three axes and set accelerometer range to +/- 2 g
  
  delay(250);  // Delay a while to let the device execute the self-test
 
  // Extract the acceleration test results first
  selfTest[0] = readByte(MPU9255_ADDRESS, SELF_TEST_X_ACCEL); // X-axis self-test results
  selfTest[1] = readByte(MPU9255_ADDRESS, SELF_TEST_Y_ACCEL); // X-axis self-test results
  selfTest[2] = readByte(MPU9255_ADDRESS, SELF_TEST_Z_ACCEL); // X-axis self-test results
  
  // Extract the gyration test results first
  selfTest[3] = readByte(MPU9255_ADDRESS, SELF_TEST_X_GYRO); // X-axis self-test results
  selfTest[4] = readByte(MPU9255_ADDRESS, SELF_TEST_Y_GYRO); // X-axis self-test results
  selfTest[5] = readByte(MPU9255_ADDRESS, SELF_TEST_Z_GYRO); // X-axis self-test results
  
  // Process results to allow final comparison with factory set values
  factoryTrim[0] = (4096.0 * 0.34) * (pow( (0.92 / 0.34) , (((float)selfTest[0] - 1.0) / 30.0))); // FT[Xa] factory trim calculation
  factoryTrim[1] = (4096.0 * 0.34) * (pow( (0.92 / 0.34) , (((float)selfTest[1] - 1.0) / 30.0))); // FT[Ya] factory trim calculation
  factoryTrim[2] = (4096.0 * 0.34) * (pow( (0.92 / 0.34) , (((float)selfTest[2] - 1.0) / 30.0))); // FT[Za] factory trim calculation
  factoryTrim[3] = ( 25.0 * 131.0) * (pow( 1.046 , ((float)selfTest[3] - 1.0)));                  // FT[Xg] factory trim calculation
  factoryTrim[4] = (-25.0 * 131.0) * (pow( 1.046 , ((float)selfTest[4] - 1.0)));                  // FT[Yg] factory trim calculation
  factoryTrim[5] = ( 25.0 * 131.0) * (pow( 1.046 , ((float)selfTest[5] - 1.0)));                  // FT[Zg] factory trim calculation

  //  Output self-test results and factory trim calculation if desired
  //  Serial.println(selfTest[0]); Serial.println(selfTest[1]); Serial.println(selfTest[2]);
  //  Serial.println(selfTest[3]); Serial.println(selfTest[4]); Serial.println(selfTest[5]);
  //  Serial.println(factoryTrim[0]); Serial.println(factoryTrim[1]); Serial.println(factoryTrim[2]);
  //  Serial.println(factoryTrim[3]); Serial.println(factoryTrim[4]); Serial.println(factoryTrim[5]);

  // Report results as a ratio of (STR - FT)/FT; the change from Factory Trim of the Self-Test Response
  // To get to percent, must multiply by 100 and subtract result from 100
  for (int i = 0; i < 6; i++) {
    destination[i] = 100.0 + 100.0 * ((float)selfTest[i] - factoryTrim[i]) / factoryTrim[i]; // Report percent differences
  }

}

bool MPU9255lib::AK8963SelfTest()
{
  int16_t magCount[3];
  uint8_t c = 0;
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x10);      // Power Down AK8963, 16 bit
  writeByte(AK8963_ADDRESS, AK8963_ASTC, 0x40);       // Set Self Test bit
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x18);      // AK8963 Self Test Mode, 16 bit
  delay(10);                                          // It is really necessary! :)
  do{
    c = readByte(AK8963_ADDRESS, AK8963_ST1);         // Polling DRDY bit
  }while(!(c & 0x01)); 
  readMagData(magCount);
  writeByte(AK8963_ADDRESS, AK8963_ASTC, 0x00);       // Clear Self Test bit
  writeByte(AK8963_ADDRESS, AK8963_CNTL1, 0x10);      // Power Down AK8963

  if((magCount[0] >= -200) && (magCount[0] <= 200)){  // Limits defined on the AK8963 Datasheet
    if((magCount[1] >= -200) && (magCount[1] <= 200)){
      if((magCount[2] >= -3200) && (magCount[2] <= -800)){
        return true;
      }
    }
  }
  return false;
}

void MPU9255lib::writeByte(uint8_t address, uint8_t subAddress, uint8_t data)
{
  Wire.beginTransmission(address);  // Initialize the Tx buffer
  Wire.write(subAddress);           // Put slave register address in Tx buffer
  Wire.write(data);                 // Put data in Tx buffer
  Wire.endTransmission();           // Send the Tx buffer
}

uint8_t MPU9255lib::readByte(uint8_t address, uint8_t subAddress)
{
  uint8_t data; // `data` will store the register data
  Wire.beginTransmission(address);         // Initialize the Tx buffer
  Wire.write(subAddress);	                 // Put slave register address in Tx buffer
  Wire.endTransmission(false);             // Send the Tx buffer, but send a restart to keep connection alive
  Wire.requestFrom(address, (uint8_t) 1);  // Read one byte from slave register address
  data = Wire.read();                      // Fill Rx buffer with result
  return data;                             // Return data read from slave register
}

void MPU9255lib::readBytes(uint8_t address, uint8_t subAddress, uint8_t count, uint8_t * dest)
{
  Wire.beginTransmission(address);   // Initialize the Tx buffer
  Wire.write(subAddress);            // Put slave register address in Tx buffer
  Wire.endTransmission(false);       // Send the Tx buffer, but send a restart to keep connection alive
  uint8_t i = 0;
  Wire.requestFrom(address, count);  // Read bytes from slave register address
  while (Wire.available()) {
    dest[i++] = Wire.read();
  }         // Put read results in the Rx buffer
}
/*
void MPU9255lib::I2Cscan() 
{
  // scan for i2c devices
  byte error, address;
  int nDevices;

  Serial.println("Scanning...");

  nDevices = 0;
  for(address = 1; address < 127; address++ ) 
  {
    // The i2c_scanner uses the return value of
    // the Write.endTransmisstion to see if
    // a device did acknowledge to the address.
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
      

    if (error == 0)
    {
      Serial.print("I2C device found at address 0x");
      if (address<16) 
        Serial.print("0");
      Serial.print(address,HEX);
      Serial.println("  !");

      nDevices++;
    }
    else if (error==4) 
    {
      Serial.print("Unknown error at address 0x");
      if (address<16) 
        Serial.print("0");
      Serial.println(address,HEX);
    }    
  }
  if (nDevices == 0)
    Serial.println("No I2C devices found\n");
  else
    Serial.println("done\n");
}*/
