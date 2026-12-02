/*
 * ============================================================================
 * FIRMWARE DO MICROCONTROLADOR DO AGV ELETRON (ESP32 DevKit V1)
 * ============================================================================
 * Alinhado estritamente ao:
 *  - Arquitetura de Hardware v2.0 (Sensor & Safety Hub)
 *  - Contrato de Interface Serial v2.0 ($TIPO,SEQ,...*CRC16\r\n @ 115200 bps)
 *  - ESP32 Arduino Core 3.x (zero warnings -Wvolatile, seções críticas com
 *    portMUX_TYPE e leitura I2C não-bloqueante com timeout curto)
 *
 * Características v2.0:
 *  1. Controle de tração (2x REV SPARK MAX + NEO v1.1) migrado para USB-C
 *     direto na Raspberry Pi (PWM LEDC, encoders KY-040 e PID removidos).
 *  2. Monitoramento determinístico do Botão de Emergência físico E-Stop no
 *     GPIO 33 (INPUT_PULLUP, ativo em LOW) com máquina de segurança v2.0:
 *       - STATE_OK (0), STATE_HARDWARE_ESTOP (1), STATE_ESTOP_PENDING_RESET (4)
 *       - Sem transição espúria por watchdog serial (reflete fielmente o botão
 *         físico e comandos explícitos $ESTOP / $RESET).
 *  3. Medição não-bloqueante por interrupção de 2x HC-SR04 frontais a 10 Hz
 *     (TRIG compartilhado em GPIO 27; ECHO esquerdo em GPIO 26; ECHO direito
 *     em GPIO 25) com blindagem portMUX_TYPE e filtro temporal em micros().
 *  4. Leitura I2C direta da IMU 6-DOF MPU6050 a 30 Hz via <Wire.h> nativo
 *     (SDA = GPIO 21, SCL = GPIO 22, 400 kHz, timeout 5 ms, endereço 0x68 com
 *     fallback automático para 0x69 e reconexão leve periódica a cada 2 s).
 *  5. Telemetria $SENS a 30 Hz e recepção de $HB, $ESTOP e $RESET espelhadas
 *     em Serial (USB) e Serial2 (GPIO 16/17 <-> RPi) com CRC16-CCITT.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ===================== PINAGEM OFICIAL (ARQUITETURA V2.0) ===================
// Botão de Emergência Físico (BTN_E_STOP ligado entre GND e GPIO 33)
const int PIN_ESTOP_HW = 33;          // D33 com INPUT_PULLUP
const int ESTOP_TRIGGER_LEVEL = LOW;  // Contato NA para GND: pressionado = LOW

// Sensores Ultrassônicos 2x HC-SR04 Frontais (ECHO com divisor resistivo -> 3.3V)
const int PIN_TRIG_SHARED = 27; // D27 -> TRIG_SHARED
const int PIN_ECHO_LEFT   = 26; // D26 -> ECHO1_3V3 (US1 Frontal Esquerdo)
const int PIN_ECHO_RIGHT  = 25; // D25 -> ECHO2_3V3 (US2 Frontal Direito)

// Barramento I2C Nativo do ESP32 para IMU 6-DOF MPU6050
const int      PIN_I2C_SDA    = 21;       // D21 -> I2C SDA
const int      PIN_I2C_SCL    = 22;       // D22 -> I2C SCL
const uint32_t I2C_CLOCK_HZ   = 400000UL; // Fast-Mode 400 kHz
const uint16_t I2C_TIMEOUT_MS = 5;        // Timeout máximo de 5 ms anti-travamento

// UART2 hardware espelhando Serial USB <-> Raspberry Pi (GPIO Pinos 8 e 10)
const int PIN_UART2_RX = 16; // RX2 (GPIO 16) <- RPi_TX_UART
const int PIN_UART2_TX = 17; // TX2 (GPIO 17) -> RPi_RX_UART

// ======================== CONSTANTES DA IMU MPU6050 =========================
const uint8_t MPU6050_ADDR_PRIMARY   = 0x68; // AD0 = LOW (padrão)
const uint8_t MPU6050_ADDR_SECONDARY = 0x69; // AD0 = HIGH (fallback automático)

const uint8_t MPU_REG_CONFIG       = 0x1A; // DLPF Config
const uint8_t MPU_REG_GYRO_CONFIG  = 0x1B; // Configuração de escala do giroscópio
const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C; // Configuração de escala do acelerômetro
const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B; // Burst de 14 bytes (Accel + Temp + Gyro)
const uint8_t MPU_REG_PWR_MGMT_1   = 0x6B; // Power Management 1 (0x00 = acordar)

const float MPU_ACCEL_LSB_PER_G    = 16384.0f; // Faixa ±2g: 16384.0 LSB/g
const float MPU_GYRO_LSB_PER_DEG_S = 131.0f;   // Faixa ±250 °/s: 131.0 LSB/(°/s)
const float GRAVITY_M_S2           = 9.80665f;
#ifndef PI
#define PI 3.14159265358979323846
#endif
const float DEG_TO_RAD_FACTOR      = (float)(PI / 180.0);

// =================== ESTADOS DE SEGURANÇA (CONTRATO V2.0) ===================
const uint8_t STATE_OK                  = 0;
const uint8_t STATE_HARDWARE_ESTOP      = 1;
const uint8_t STATE_ESTOP_PENDING_RESET = 4;

// ============================ VARIÁVEIS GLOBAIS =============================
#if defined(ESP32)
static portMUX_TYPE echo_mux = portMUX_INITIALIZER_UNLOCKED;
#endif

// Medição não-bloqueante dos 2 sensores ultrassônicos frontais (base temporal micros())
volatile unsigned long echo_left_start_us  = 0;
volatile unsigned long echo_left_dur_us    = 0;
volatile unsigned long echo_left_rx_us     = 0;
volatile bool          echo_left_armed     = false;
volatile bool          echo_left_valid     = false;

volatile unsigned long echo_right_start_us = 0;
volatile unsigned long echo_right_dur_us   = 0;
volatile unsigned long echo_right_rx_us    = 0;
volatile bool          echo_right_armed    = false;
volatile bool          echo_right_valid    = false;

// Estado da IMU MPU6050
uint8_t mpu_i2c_addr          = MPU6050_ADDR_PRIMARY;
bool    imu_ok                = false;
uint8_t imu_zero_frame_streak = 0;
float   imu_ax = 0.0f, imu_ay = 0.0f, imu_az = 0.0f; // m/s²
float   imu_gx = 0.0f, imu_gy = 0.0f, imu_gz = 0.0f; // rad/s

// Sequenciamento e estado de segurança/supervisão
uint16_t tx_seq                = 0;
uint16_t last_rx_seq           = 0;
bool     first_packet_received = false;
uint8_t  current_safety_state  = STATE_OK;

unsigned long last_valid_rx_ms      = 0;
unsigned long last_telemetry_ms     = 0;
unsigned long last_us_trig_ms       = 0;
unsigned long last_imu_reconnect_ms = 0;

String rx_line_usb   = "";
String rx_line_uart2 = "";

// ============================ CÁLCULO DE CRC16 ==============================
/**
 * Calcula CRC16-CCITT (Polinômio: 0x1021, Init: 0xFFFF, RefIn/RefOut: false, XorOut: 0x0000).
 * Abrange estritamente todos os bytes ASCII entre '$' e '*'.
 */
uint16_t calculate_crc16(const char *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= ((uint16_t)(uint8_t)data[i]) << 8;
    for (int j = 0; j < 8; j++) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc = crc << 1;
      }
    }
  }
  return crc;
}

// ==================== INTERRUPÇÕES NÃO-BLOQUEANTES HC-SR04 ==================
void IRAM_ATTR isr_echo_left() {
  unsigned long now_us = micros();
  int level = digitalRead(PIN_ECHO_LEFT);
#if defined(ESP32)
  portENTER_CRITICAL_ISR(&echo_mux);
#endif
  if (level == HIGH) {
    echo_left_start_us = now_us;
    echo_left_armed    = true;
  } else if (echo_left_armed) {
    echo_left_armed = false;
    unsigned long start_us = echo_left_start_us;
    unsigned long dur = now_us - start_us;
    if (dur >= 120UL && dur <= 25000UL) {
      echo_left_dur_us = dur;
      echo_left_rx_us  = now_us;
      echo_left_valid  = true;
    }
  }
#if defined(ESP32)
  portEXIT_CRITICAL_ISR(&echo_mux);
#endif
}

void IRAM_ATTR isr_echo_right() {
  unsigned long now_us = micros();
  int level = digitalRead(PIN_ECHO_RIGHT);
#if defined(ESP32)
  portENTER_CRITICAL_ISR(&echo_mux);
#endif
  if (level == HIGH) {
    echo_right_start_us = now_us;
    echo_right_armed    = true;
  } else if (echo_right_armed) {
    echo_right_armed = false;
    unsigned long start_us = echo_right_start_us;
    unsigned long dur = now_us - start_us;
    if (dur >= 120UL && dur <= 25000UL) {
      echo_right_dur_us = dur;
      echo_right_rx_us  = now_us;
      echo_right_valid  = true;
    }
  }
#if defined(ESP32)
  portEXIT_CRITICAL_ISR(&echo_mux);
#endif
}

// ============================ LEITURA DE SENSORES ===========================
void trigger_ultrasonic_nonblocking() {
  digitalWrite(PIN_TRIG_SHARED, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG_SHARED, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG_SHARED, LOW);
}

void get_ultrasonics_cm(int &cm_left, int &cm_right) {
#if defined(ESP32)
  portENTER_CRITICAL(&echo_mux);
#else
  noInterrupts();
#endif
  unsigned long dur_l  = echo_left_dur_us;
  unsigned long rx_l   = echo_left_rx_us;
  bool          val_l  = echo_left_valid;
  unsigned long dur_r  = echo_right_dur_us;
  unsigned long rx_r   = echo_right_rx_us;
  bool          val_r  = echo_right_valid;
  unsigned long now_us = micros();
#if defined(ESP32)
  portEXIT_CRITICAL(&echo_mux);
#else
  interrupts();
#endif

  cm_left  = 999;
  cm_right = 999;

  if (val_l && (now_us - rx_l) < 300000UL) {
    cm_left = (int)((dur_l * 0.0343f) * 0.5f);
  }
  if (val_r && (now_us - rx_r) < 300000UL) {
    cm_right = (int)((dur_r * 0.0343f) * 0.5f);
  }
}

// ==================== DRIVER I2C NATIVO DA IMU MPU6050 ======================
float sanitize_zero(float val, float eps) {
  if (!isfinite(val) || fabsf(val) < eps) {
    return 0.0f;
  }
  return val;
}

void clear_imu_readings() {
  imu_ax = 0.0f;
  imu_ay = 0.0f;
  imu_az = 0.0f;
  imu_gx = 0.0f;
  imu_gy = 0.0f;
  imu_gz = 0.0f;
}

bool mpu_write_register(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return (Wire.endTransmission(true) == 0);
}

bool configure_mpu_at_address(uint8_t addr) {
  // Acorda o registrador PWR_MGMT_1 (0x6B) = 0x00
  if (!mpu_write_register(addr, MPU_REG_PWR_MGMT_1, 0x00)) {
    return false;
  }
  // DLPF ~44 Hz Accel / ~42 Hz Gyro, giroscópio ±250 °/s (0x00) e acelerômetro ±2g (0x00)
  if (!mpu_write_register(addr, MPU_REG_CONFIG, 0x03)) {
    return false;
  }
  if (!mpu_write_register(addr, MPU_REG_GYRO_CONFIG, 0x00)) {
    return false;
  }
  if (!mpu_write_register(addr, MPU_REG_ACCEL_CONFIG, 0x00)) {
    return false;
  }
  return true;
}

bool init_or_reconnect_mpu6050() {
  // Tenta endereço primário 0x68 com fallback automático para 0x69
  if (configure_mpu_at_address(MPU6050_ADDR_PRIMARY)) {
    mpu_i2c_addr = MPU6050_ADDR_PRIMARY;
    imu_zero_frame_streak = 0;
    imu_ok = true;
    return true;
  }
  if (configure_mpu_at_address(MPU6050_ADDR_SECONDARY)) {
    mpu_i2c_addr = MPU6050_ADDR_SECONDARY;
    imu_zero_frame_streak = 0;
    imu_ok = true;
    return true;
  }
  clear_imu_readings();
  imu_ok = false;
  return false;
}

bool read_mpu6050() {
  Wire.beginTransmission(mpu_i2c_addr);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    clear_imu_readings();
    imu_ok = false;
    last_imu_reconnect_ms = millis();
    return false;
  }

  uint8_t received = Wire.requestFrom((uint8_t)mpu_i2c_addr, (uint8_t)14, (uint8_t)true);
  if (received != 14) {
    while (Wire.available() > 0) {
      (void)Wire.read();
    }
    clear_imu_readings();
    imu_ok = false;
    last_imu_reconnect_ms = millis();
    return false;
  }

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) {
    int b = Wire.read();
    if (b < 0) {
      clear_imu_readings();
      imu_ok = false;
      last_imu_reconnect_ms = millis();
      return false;
    }
    buf[i] = (uint8_t)b;
  }

  int16_t raw_ax   = (int16_t)(((uint16_t)buf[0]  << 8) | (uint16_t)buf[1]);
  int16_t raw_ay   = (int16_t)(((uint16_t)buf[2]  << 8) | (uint16_t)buf[3]);
  int16_t raw_az   = (int16_t)(((uint16_t)buf[4]  << 8) | (uint16_t)buf[5]);
  int16_t raw_temp = (int16_t)(((uint16_t)buf[6]  << 8) | (uint16_t)buf[7]);
  int16_t raw_gx   = (int16_t)(((uint16_t)buf[8]  << 8) | (uint16_t)buf[9]);
  int16_t raw_gy   = (int16_t)(((uint16_t)buf[10] << 8) | (uint16_t)buf[11]);
  int16_t raw_gz   = (int16_t)(((uint16_t)buf[12] << 8) | (uint16_t)buf[13]);

  // Se o chip voltou ao modo SLEEP por queda rápida de energia, todos os registradores leem 0
  if (raw_ax == 0 && raw_ay == 0 && raw_az == 0 &&
      raw_temp == 0 && raw_gx == 0 && raw_gy == 0 && raw_gz == 0) {
    imu_zero_frame_streak++;
    if (imu_zero_frame_streak >= 3) {
      imu_zero_frame_streak = 0;
      clear_imu_readings();
      imu_ok = false;
      last_imu_reconnect_ms = millis();
      return false;
    }
  } else {
    imu_zero_frame_streak = 0;
  }

  const float accel_scale = GRAVITY_M_S2 / MPU_ACCEL_LSB_PER_G;
  const float gyro_scale  = DEG_TO_RAD_FACTOR / MPU_GYRO_LSB_PER_DEG_S;

  imu_ax = sanitize_zero((float)raw_ax * accel_scale, 1e-4f);
  imu_ay = sanitize_zero((float)raw_ay * accel_scale, 1e-4f);
  imu_az = sanitize_zero((float)raw_az * accel_scale, 1e-4f);

  imu_gx = sanitize_zero((float)raw_gx * gyro_scale, 1e-5f);
  imu_gy = sanitize_zero((float)raw_gy * gyro_scale, 1e-5f);
  imu_gz = sanitize_zero((float)raw_gz * gyro_scale, 1e-5f);

  imu_ok = true;
  return true;
}

// ======================== TRANSMISSÃO DE MENSAGENS ==========================
void send_packet(const char *payload) {
  if (payload == NULL) return;
  size_t length = strlen(payload);
  uint16_t crc = calculate_crc16(payload, length);
  char frame[192];
  int n = snprintf(frame, sizeof(frame), "$%s*%04X\r\n", payload, (unsigned int)crc);
  if (n <= 0 || n >= (int)sizeof(frame)) {
    return;
  }

  // Espelha telemetria e ACKs tanto na USB Serial quanto na UART2 (GPIO 16/17 -> RPi)
  Serial.print(frame);
  Serial2.print(frame);
}

void send_ack_stop(uint16_t seq) {
  char buf[40];
  snprintf(buf, sizeof(buf), "ACK_STOP,%u,1", (unsigned int)seq);
  send_packet(buf);
}

void send_ack_reset(uint16_t seq, bool success) {
  char buf[40];
  snprintf(buf, sizeof(buf), "ACK_RESET,%u,%u", (unsigned int)seq, success ? 1U : 0U);
  send_packet(buf);
}

// ======================== PROCESSAMENTO DE COMANDOS =========================
bool is_hw_estop_triggered() {
  return (digitalRead(PIN_ESTOP_HW) == ESTOP_TRIGGER_LEVEL);
}

void handle_packet(const String &payload) {
  int first_comma = payload.indexOf(',');
  if (first_comma <= 0) return;

  String type = payload.substring(0, first_comma);
  int second_comma = payload.indexOf(',', first_comma + 1);
  if (second_comma < 0) {
    second_comma = payload.length();
  }

  String seq_str = payload.substring(first_comma + 1, second_comma);
  if (seq_str.length() == 0 || !isdigit((unsigned char)seq_str[0])) {
    return;
  }
  char *endptr = NULL;
  unsigned long parsed_seq = strtoul(seq_str.c_str(), &endptr, 10);
  if (endptr == NULL || *endptr != '\0') {
    return;
  }

  uint16_t seq = (uint16_t)(parsed_seq & 0xFFFFUL);
  last_rx_seq = seq;
  first_packet_received = true;

  if (type == "HB") {
    // Formato: $HB,<seq>*<CRC16>
    last_valid_rx_ms = millis();
  } else if (type == "ESTOP") {
    // Formato: $ESTOP,<seq>,<reason>*<CRC16>
    last_valid_rx_ms = millis();
    current_safety_state = is_hw_estop_triggered()
        ? STATE_HARDWARE_ESTOP
        : STATE_ESTOP_PENDING_RESET;
    send_ack_stop(seq);
  } else if (type == "RESET") {
    // Formato: $RESET,<seq>*<CRC16>
    last_valid_rx_ms = millis();
    if (!is_hw_estop_triggered()) {
      current_safety_state = STATE_OK;
      send_ack_reset(seq, true);
    } else {
      current_safety_state = STATE_HARDWARE_ESTOP;
      send_ack_reset(seq, false);
    }
  } else if (type == "CMD") {
    // Pacote legado v1.0 ignorado silenciosamente (Spark MAX agora via USB-C na RPi)
    last_valid_rx_ms = millis();
  }
}

void process_serial_byte(char c, String &rx_buf) {
  if (c == '$') {
    rx_buf = "";
    return;
  }
  if (c == '\r') return;
  if (c == '\n') {
    if (rx_buf.length() < 7) {
      rx_buf = "";
      return;
    }
    int star_pos = rx_buf.lastIndexOf('*');
    if (star_pos < 0) {
      rx_buf = "";
      return;
    }

    String payload = rx_buf.substring(0, star_pos);
    String crc_str = rx_buf.substring(star_pos + 1);
    crc_str.trim();

    if (crc_str.length() == 4) {
      bool all_hex = true;
      for (int i = 0; i < 4; i++) {
        if (!isxdigit((unsigned char)crc_str[i])) {
          all_hex = false;
          break;
        }
      }
      if (all_hex) {
        char *endptr = NULL;
        uint16_t expected_crc = (uint16_t)strtoul(crc_str.c_str(), &endptr, 16);
        if (endptr != NULL && *endptr == '\0') {
          uint16_t calculated_crc = calculate_crc16(payload.c_str(), payload.length());
          if (expected_crc == calculated_crc) {
            handle_packet(payload);
          }
        }
      }
    }
    rx_buf = "";
    return;
  }
  rx_buf += c;
  if (rx_buf.length() > 140) {
    rx_buf = ""; // Previne estouro de buffer
  }
}

// ================================== SETUP ===================================
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);

  rx_line_usb.reserve(160);
  rx_line_uart2.reserve(160);

  // Botão físico de emergência
  pinMode(PIN_ESTOP_HW, INPUT_PULLUP);
  current_safety_state = is_hw_estop_triggered() ? STATE_HARDWARE_ESTOP : STATE_OK;

  // Sensores ultrassônicos não-bloqueantes (2x HC-SR04 frontais)
  pinMode(PIN_TRIG_SHARED, OUTPUT);
  digitalWrite(PIN_TRIG_SHARED, LOW);
  pinMode(PIN_ECHO_LEFT,  INPUT);
  pinMode(PIN_ECHO_RIGHT, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_LEFT),  isr_echo_left,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_RIGHT), isr_echo_right, CHANGE);

  // Aguarda estabilização inicial de alimentação da IMU MPU6050 no cold boot
  delay(50);

  // Barramento I2C nativo a 400 kHz com timeout curto de 5 ms anti-travamento
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
#if defined(ESP32)
  Wire.setTimeOut(I2C_TIMEOUT_MS);
#endif

  if (init_or_reconnect_mpu6050()) {
    read_mpu6050();
  }

  unsigned long boot_ms = millis();
  last_valid_rx_ms      = boot_ms;
  last_telemetry_ms     = boot_ms;
  last_us_trig_ms       = boot_ms;
  last_imu_reconnect_ms = boot_ms;
}

// ================================== LOOP ====================================
void loop() {
  // 1. Leitura contínua de ambas as portas seriais (USB + UART2 RPi)
  while (Serial.available() > 0) {
    process_serial_byte((char)Serial.read(), rx_line_usb);
  }
  while (Serial2.available() > 0) {
    process_serial_byte((char)Serial2.read(), rx_line_uart2);
  }

  unsigned long now = millis();

  // 2. Verificação determinística da Camada de Segurança Física (GPIO 33)
  if (is_hw_estop_triggered()) {
    current_safety_state = STATE_HARDWARE_ESTOP;
  } else if (current_safety_state == STATE_HARDWARE_ESTOP) {
    // Botão físico liberado: exige comando explícito $RESET para rearmar
    current_safety_state = STATE_ESTOP_PENDING_RESET;
  }

  // 3. Tentativa leve de reconexão I2C da MPU6050 a cada 2 s caso desconectada
  if (!imu_ok && (now - last_imu_reconnect_ms >= 2000UL)) {
    last_imu_reconnect_ms = now;
    if (init_or_reconnect_mpu6050()) {
      read_mpu6050();
    }
  }

  // 4. Disparo periódico não-bloqueante dos 2x HC-SR04 a 10 Hz (100 ms)
  if (now - last_us_trig_ms >= 100UL) {
    last_us_trig_ms = now;
    trigger_ultrasonic_nonblocking();
  }

  // 5. Leitura da IMU MPU6050 (14 bytes @ 0x3B) e envio de $SENS a 30 Hz (33 ms)
  if (now - last_telemetry_ms >= 33UL) {
    last_telemetry_ms = now;
    tx_seq++;

    if (imu_ok) {
      read_mpu6050();
    }

    int us_left_cm  = 999;
    int us_right_cm = 999;
    get_ultrasonics_cm(us_left_cm, us_right_cm);

    uint8_t imu_flag = imu_ok ? 1U : 0U;
    float ax = imu_ok ? imu_ax : 0.0f;
    float ay = imu_ok ? imu_ay : 0.0f;
    float az = imu_ok ? imu_az : 0.0f;
    float gx = imu_ok ? imu_gx : 0.0f;
    float gy = imu_ok ? imu_gy : 0.0f;
    float gz = imu_ok ? imu_gz : 0.0f;

    // Formato v2.0:
    // $SENS,<seq>,<safety_state>,<us_left_cm>,<us_right_cm>,<imu_ok>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*<CRC16>\r\n
    char payload_buf[160];
    int len = snprintf(
        payload_buf,
        sizeof(payload_buf),
        "SENS,%u,%u,%d,%d,%u,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f",
        (unsigned int)tx_seq,
        (unsigned int)current_safety_state,
        us_left_cm,
        us_right_cm,
        (unsigned int)imu_flag,
        ax, ay, az,
        gx, gy, gz);

    if (len > 0 && len < (int)sizeof(payload_buf)) {
      send_packet(payload_buf);
    }
  }
}
