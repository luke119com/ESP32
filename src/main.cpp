#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

// ===== WiFi & Robot TCP 設定 =====
const char* WIFI_SSID     = "x50";
const char* WIFI_PASSWORD = "appleapple29";

const char* ROBOT_IP   = "192.168.68.51"; // dummy 控制器 IP
const uint16_t ROBOT_PORT = 4001;

WiFiClient client;
Adafruit_MPU6050 mpu;

// 基準姿態 & 末端基準位置(依你機械臂設定)
float baseRoll = 0, basePitch = 0, baseYaw = 0;
float x0 = 152.0f, y0_pos = 0.0f, z0 = 297.0f;

bool have_base = false;
// 上一次傳送的指令值（整數），用來避免重複傳送
int last_x = 0, last_y = 0, last_z = 0;
int last_Rx = 0, last_Ry = 0, last_Rz = 0;
int last_speed = 0;
bool has_last_cmd = false;

void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected, IP=" + WiFi.localIP().toString());
}

bool connectRobot() {
  Serial.printf("Connecting to robot %s:%u...\n", ROBOT_IP, ROBOT_PORT);
  if (!client.connect(ROBOT_IP, ROBOT_PORT)) {
    Serial.println("Robot connect failed");
    return false;
  }
  Serial.println("Robot connected");

  client.print("START\r\n");
  delay(50);
  client.print("#CMDMODE 2\r\n"); // TRAJECTORY 模式
  // delay(50);
  // client.print("&-37,-71,180,0,0,0,100\r\n"); // TRAJECTORY 模式
  // delay(50);
  return true;
}

// 從 MPU6050 讀取一次感測資料，換算成目前的 roll（橫滾角） / pitch（俯仰角） / yaw（偏航角）（單位：度）
// 並對 roll / pitch 做簡單的指數平滑，讓數值比較穩定
bool readEuler(float &roll, float &pitch, float &yaw) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  // 簡單用加速度算 roll/pitch，yaw 暫時 0（需要磁力計才能穩）
  float roll_raw  = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
  float pitch_raw = atan(-a.acceleration.x /
                         sqrt(a.acceleration.y * a.acceleration.y +
                              a.acceleration.z * a.acceleration.z)) * 180.0 / PI;

  // 指數平滑：filtered = alpha * filtered_prev + (1 - alpha) * raw
  // alpha 越接近 1 越平滑，但反應會比較慢；這裡用 0.9 做中間值
  static bool has_init = false;
  static float roll_f  = 0.0f;
  static float pitch_f = 0.0f;
  const float alpha = 0.5f;

  if (!has_init) {
    roll_f  = roll_raw;
    pitch_f = pitch_raw;
    has_init = true;
  } else {
    roll_f  = alpha * roll_f  + (1.0f - alpha) * roll_raw;
    pitch_f = alpha * pitch_f + (1.0f - alpha) * pitch_raw;
  }

  roll  = roll_f;
  pitch = pitch_f;
  yaw   = 0.0f;  // 目前沒有磁力計，先固定為 0
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(2000);
    // WiFi & Robot
  connectWiFi();
  while (!connectRobot()) {
    delay(1000);
  }
  sleep(5);
  Wire.begin(21, 22);  // SDA = 21, SCL = 22
  // 初始化 IMU
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050");
    while (1) {
      delay(1000);
    }
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 init done");



  // 讀一次當基準姿態
  float r, p, y;
  if (readEuler(r, p, y)) {
    baseRoll = r;
    basePitch = p;
    baseYaw = y;
    have_base = true;
    Serial.printf("Base RPY = %.2f %.2f %.2f\n", r, p, y);
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }
  if (!client.connected()) {
    connectRobot();
  }

  float roll, pitch, yaw;
  if (!readEuler(roll, pitch, yaw) || !have_base) {
    delay(10);
    return;
  }

  // 相對姿態
  float dRoll  = roll  - baseRoll;
  float dPitch = pitch - basePitch;
  float dYaw   = yaw   - baseYaw;

  // 對應到末端位置 / 姿態 (簡單線性映射，之後可調)
  float x = x0 + dPitch * 2.0f;   // 每度 2mm
  float y = y0_pos;
  float z = z0 + dRoll  * 2.0f;

  float Rx = 0.0f;
  float Ry = 90.0f + dYaw;        // 以 90 度為中立
  float Rz = 0.0f;

  // 限制範圍，避免亂衝
  x = constrain(x, 100.0f, 250.0f);
  z = constrain(z, 150.0f, 350.0f);
  Ry = constrain(Ry, 60.0f, 120.0f);

  float speed = 100.0f;

    // 轉成整數再傳送，避免使用浮點格式
  int xi   = (int)(x + 0.5f);
  int yi   = (int)(y + 0.5f);
  int zi   = (int)(z + 0.5f);
  int Rxi  = (int)(Rx + 0.5f);
  int Ryi  = (int)(Ry + 0.5f);
  int Rzi  = (int)(Rz + 0.5f);
  int spdi = (int)(speed + 0.5f);

  // 若與上一筆完全相同，就不再傳送
  if (has_last_cmd &&
      xi == last_x && yi == last_y && zi == last_z &&
      Rxi == last_Rx && Ryi == last_Ry && Rzi == last_Rz &&
      spdi == last_speed) {
    delay(25);
    return;
  }

  // 更新上一筆記錄
  last_x = xi; last_y = yi; last_z = zi;
  last_Rx = Rxi; last_Ry = Ryi; last_Rz = Rzi;
  last_speed = spdi;
  has_last_cmd = true;

  char cmd[128];
  snprintf(cmd, sizeof(cmd),
           "@%d,%d,%d,%d,%d,%d,%d \r\n",
           xi, yi, zi, Rxi, Ryi, Rzi, spdi);

  client.print(cmd);
  Serial.print("TX: ");
  Serial.print(cmd);

  delay(25); // ~40Hz 更新率
}
