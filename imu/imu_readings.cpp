// Adafruit LSM6DS3TR-C Lever-Arm Compensation Demo

#include <Adafruit_LSM6DS3TRC.h>

// For SPI mode, we need a CS pin
#define LSM_CS 10
// For software-SPI mode we need SCK/MOSI/MISO pins
#define LSM_SCK 13
#define LSM_MISO 12
#define LSM_MOSI 11

Adafruit_LSM6DS3TRC lsm6ds3trc;

// Define the physical displacement (lever arm) from the center of rotation in meters (X, Y, Z)
// Update these values to match your physical hardware setup.
const float DISP_X = 0.05;  // 5 cm on X axis
const float DISP_Y = 0.0;   // 0 cm on Y axis
const float DISP_Z = -0.02; // -2 cm on Z axis

// Variables for calculating angular acceleration (alpha)
float prev_gyro_x = 0.0;
float prev_gyro_y = 0.0;
float prev_gyro_z = 0.0;
unsigned long prev_time_micros = 0;
bool first_loop = true;

void setup(void) {
  Serial.begin(115200);
  while (!Serial)
    delay(10); // Wait for serial monitor to open

  Serial.println("Adafruit LSM6DS3TR-C Lever-Arm Compensation test!");

  if (!lsm6ds3trc.begin_I2C()) {
    // if (!lsm6ds3trc.begin_SPI(LSM_CS)) {
    // if (!lsm6ds3trc.begin_SPI(LSM_CS, LSM_SCK, LSM_MISO, LSM_MOSI)) {
    Serial.println("Failed to find LSM6DS3TR-C chip");
    while (1) {
      delay(10);
    }
  }

  Serial.println("LSM6DS3TR-C Found!");

  // Optional: Set ranges and data rates here if needed
  lsm6ds3trc.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  lsm6ds3trc.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
  lsm6ds3trc.setAccelDataRate(LSM6DS_RATE_104_HZ);
  lsm6ds3trc.setGyroDataRate(LSM6DS_RATE_104_HZ);

  prev_time_micros = micros();
}

void loop() {
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;
  lsm6ds3trc.getEvent(&accel, &gyro, &temp);

  unsigned long current_time_micros = micros();
  float dt = (current_time_micros - prev_time_micros) / 1000000.0f; // Convert to seconds

  if (dt <= 0.0f) {
    dt = 0.001f; // Prevent division by zero
  }

  // Skip the first loop to initialize previous gyro tracking values properly
  if (first_loop) {
    prev_gyro_x = gyro.gyro.x;
    prev_gyro_y = gyro.gyro.y;
    prev_gyro_z = gyro.gyro.z;
    prev_time_micros = current_time_micros;
    first_loop = false;
    return;
  }

  // 1. Estimate angular acceleration (alpha = d_omega / dt)
  float alpha_x = (gyro.gyro.x - prev_gyro_x) / dt;
  float alpha_y = (gyro.gyro.y - prev_gyro_y) / dt;
  float alpha_z = (gyro.gyro.z - prev_gyro_z) / dt;

  // Update previous states for the next loop iteration
  prev_gyro_x = gyro.gyro.x;
  prev_gyro_y = gyro.gyro.y;
  prev_gyro_z = gyro.gyro.z;
  prev_time_micros = current_time_micros;

  // 2. Compute Tangential Acceleration: alpha x r
  float tangential_x = (alpha_y * DISP_Z) - (alpha_z * DISP_Y);
  float tangential_y = (alpha_z * DISP_X) - (alpha_x * DISP_Z);
  float tangential_z = (alpha_x * DISP_Y) - (alpha_y * DISP_X);

  // 3. Compute Centripetal Acceleration: omega x (omega x r)
  // First cross product: omega x r
  float omega_cross_r_x = (gyro.gyro.y * DISP_Z) - (gyro.gyro.z * DISP_Y);
  float omega_cross_r_y = (gyro.gyro.z * DISP_X) - (gyro.gyro.x * DISP_Z);
  float omega_cross_r_z = (gyro.gyro.x * DISP_Y) - (gyro.gyro.y * DISP_X);

  // Second cross product: omega x (omega x r)
  float centripetal_x = (gyro.gyro.y * omega_cross_r_z) - (gyro.gyro.z * omega_cross_r_y);
  float centripetal_y = (gyro.gyro.z * omega_cross_r_x) - (gyro.gyro.x * omega_cross_r_z);
  float centripetal_z = (gyro.gyro.x * omega_cross_r_y) - (gyro.gyro.y * omega_cross_r_x);

  // 4. Subtract rotational artifacts from the measured acceleration
  float true_accel_x = accel.acceleration.x - (tangential_x + centripetal_x);
  float true_accel_y = accel.acceleration.y - (tangential_y + centripetal_y);
  float true_accel_z = accel.acceleration.z - (tangential_z + centripetal_z);

  // Output True Linear Acceleration
  Serial.print("True Accel -> X: ");
  Serial.print(true_accel_x);
  Serial.print(" \tY: ");
  Serial.print(true_accel_y);
  Serial.print(" \tZ: ");
  Serial.print(true_accel_z);
  Serial.println(" m/s^2");

  // Output Raw Gyro
  Serial.print("Raw Gyro   -> X: ");
  Serial.print(gyro.gyro.x);
  Serial.print(" \tY: ");
  Serial.print(gyro.gyro.y);
  Serial.print(" \tZ: ");
  Serial.print(gyro.gyro.z);
  Serial.println(" rad/s");
  Serial.println();

  delay(50); // Maintain a consistent, high sampling rate for accurate derivative calculations
}