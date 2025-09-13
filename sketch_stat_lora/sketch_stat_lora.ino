// Raspberry Pi Pico 2W
// I2C: SHT35 + AS3935 na GP4(SDA)/GP5(SCL)
// UART0: Grove Wio-E5 na GP0(TX)->E5 RX, GP1(RX)->E5 TX
// Pomiar + wysyłka co 10 min przez AT+TEST (surowe LoRa)

#include <Wire.h>

// ---------------- Piny ----------------
#define I2C_SDA_PIN 4
#define I2C_SCL_PIN 5

// UART0: GP0 = TX0, GP1 = RX0 (Arduino-pico: Serial1)
#define WIOE5_BAUD 9600

// ---------------- SHT35 ----------------
#define SHT3X_ADDR 0x45
#define CMD_SOFT_RESET_MSB 0x30
#define CMD_SOFT_RESET_LSB 0xA2
#define CMD_SINGLE_HIGH_NOSTRETCH_MSB 0x24
#define CMD_SINGLE_HIGH_NOSTRETCH_LSB 0x00

// ---------------- AS3935 (DFRobot I2C 0x03) ----------------
#define AS3935_ADDR 0x03
#define AS3935_REG_ENERGY_L 0x04
#define AS3935_REG_ENERGY_M 0x05
#define AS3935_REG_ENERGY_H 0x06 // [4:0] znaczące
#define AS3935_REG_DISTANCE 0x07 // [5:0], 0x3F=poza zakresem

// ---------------- Timer ----------------
struct repeating_timer my_timer;

// ========= SHT35 =========
uint8_t sht_crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) crc = (crc << 1) ^ 0x31;
      else            crc <<= 1;
    }
  }
  return crc;
}

bool sht_softReset() {
  Wire.beginTransmission(SHT3X_ADDR);
  Wire.write(CMD_SOFT_RESET_MSB);
  Wire.write(CMD_SOFT_RESET_LSB);
  if (Wire.endTransmission() != 0) return false;
  delay(5);
  return true;
}

bool sht_singleShot(float &temperatureC, float &humidityRH) {
  Wire.beginTransmission(SHT3X_ADDR);
  Wire.write(CMD_SINGLE_HIGH_NOSTRETCH_MSB);
  Wire.write(CMD_SINGLE_HIGH_NOSTRETCH_LSB);
  if (Wire.endTransmission() != 0) return false;

  delay(20); // ~15 ms konwersja

  uint8_t buf[6];
  if (Wire.requestFrom(SHT3X_ADDR, 6) != 6) return false;
  for (int i = 0; i < 6; i++) buf[i] = Wire.read();

  if (sht_crc8(buf, 2) != buf[2]) return false;
  if (sht_crc8(buf + 3, 2) != buf[5]) return false;

  uint16_t rawT  = ((uint16_t)buf[0] << 8) | buf[1];
  uint16_t rawRH = ((uint16_t)buf[3] << 8) | buf[4];

  temperatureC = -45.0f + 175.0f * (float)rawT / 65535.0f;
  humidityRH   = 100.0f * (float)rawRH / 65535.0f;
  if (humidityRH < 0) humidityRH = 0;
  if (humidityRH > 100) humidityRH = 100;
  return true;
}

// ========= AS3935 =========
bool as3935_readReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(AS3935_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false; // repeated start
  if (Wire.requestFrom(AS3935_ADDR, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool as3935_readDistance(uint8_t &distance_km) {
  uint8_t v;
  if (!as3935_readReg(AS3935_REG_DISTANCE, v)) return false;
  distance_km = v & 0x3F;
  return true;
}

bool as3935_readEnergy(uint32_t &energy) {
  uint8_t el, em, eh;
  if (!as3935_readReg(AS3935_REG_ENERGY_L, el)) return false;
  if (!as3935_readReg(AS3935_REG_ENERGY_M, em)) return false;
  if (!as3935_readReg(AS3935_REG_ENERGY_H, eh)) return false;
  energy = ((uint32_t)(eh & 0x1F) << 16) | ((uint32_t)em << 8) | el;
  return true;
}

// ========= Wio-E5 (UART AT) =========
HardwareSerial &WIO = Serial1;

// Proste wysłanie komendy AT i czekanie na odpowiedź zawierającą klucz (np. "OK", "+TEST:")
bool wioe5_sendAT(const String &cmd, const char *expect, uint32_t timeout_ms = 1500) {
  // Wyślij komendę z CRLF
  WIO.print(cmd);
  WIO.print("\r\n");

  uint32_t start = millis();
  String resp;
  while (millis() - start < timeout_ms) {
    while (WIO.available()) {
      char c = (char)WIO.read();
      resp += c;
      // Ewentualnie echo i log
      // Serial.write(c);
      if (expect && strstr(resp.c_str(), expect)) {
        Serial.print("WIOE5<< "); Serial.println(resp);
        return true;
      }
    }
    delay(2);
  }
  Serial.print("WIOE5 timeout na: "); Serial.println(cmd);
  Serial.print("Odebrane: "); Serial.println(resp);
  return false;
}

// ASCII -> HEX (wielkie litery), np. "A\n" -> "410A"
String ascii_to_hex(const String &s) {
  const char *hex = "0123456789ABCDEF";
  String out;
  out.reserve(s.length() * 2);
  for (size_t i = 0; i < s.length(); i++) {
    uint8_t b = (uint8_t)s[i];
    out += hex[(b >> 4) & 0x0F];
    out += hex[b & 0x0F];
  }
  return out;
}

// Inicjalizacja Wio-E5 w trybie AT+TEST (surowe LoRa, EU868)
bool wioe5_init_test_mode() {
  // Przebudzenie/echo
  wioe5_sendAT("AT", "OK", 500);
  delay(100);

  // Przejście do TEST
  if (!wioe5_sendAT("AT+MODE=TEST", "OK")) return false;

  // Konfiguracja radia (EU868):
  // RFCFG,<freq>,<sf>,<bw_khz>,<cr>,<pwr_dBm>,<preamble_len>,<crc>,<iqInv>
  // SF7, BW125, CR4/5, 14 dBm, preamble 8, CRC on(1), normal IQ(0)
  // Częstotliwość np. 868100000 (868.1 MHz) – dopasuj wg przepisów i planu kanałowego
  if (!wioe5_sendAT("AT+TEST=RFCFG,868100000,SF7,125,5,14,8,1,0", "+TEST: RFCFG")) return false;

  // Opcjonalnie ustal payload size limit/ciągły RX itp. – nie wymagane do TX
  return true;
}

// Nadanie tekstu ASCII (konwertowanego do HEX) surową ramką LoRa
bool wioe5_send_lora_ascii(const String &ascii_payload) {
  String hex = ascii_to_hex(ascii_payload);
  String cmd = "AT+TEST=TXLRPKT,\"" + hex + "\"";
  return wioe5_sendAT(cmd, "+TEST: TXLRPKT");
}

// ========= Timer callback =========
bool readSensorCallback(struct repeating_timer *t) {
  // --- Odczyty czujników ---
  float T = NAN, RH = NAN;
  uint8_t dist = 0x3F;
  uint32_t energy = 0;

  bool okT = sht_singleShot(T, RH);
  bool okD = as3935_readDistance(dist);
  bool okE = as3935_readEnergy(energy);

  // Log lokalny
  if (okT) {
    Serial.print("[SHT35] T="); Serial.print(T, 2);
    Serial.print(" °C  RH="); Serial.print(RH, 2); Serial.println(" %");
  } else {
    Serial.println("[SHT35] BLAD odczytu");
  }

  if (okD && okE) {
    if (dist == 0x3F) {
      Serial.print("[AS3935] brak ostatniego zdarzenia / poza zakresem; ");
    } else {
      Serial.print("[AS3935] Dystans~"); Serial.print(dist); Serial.print(" km; ");
    }
    Serial.print("Energia20b="); Serial.println(energy);
  } else {
    Serial.println("[AS3935] BLAD odczytu (I2C)");
  }

  // --- Budowa payloadu i wysyłka LoRa ---
  // Format: T=23.45,RH=41.23,D=12,E=12345\n
  String payload = "T=";
  if (okT) { payload += String(T, 2); } else { payload += "NaN"; }
  payload += ",RH=";
  if (okT) { payload += String(RH, 2); } else { payload += "NaN"; }
  payload += ",D=";
  if (okD) { payload += String(dist); } else { payload += "NaN"; }
  payload += ",E=";
  if (okE) { payload += String(energy); } else { payload += "NaN"; }
  payload += "\n";

  Serial.print("[Wio-E5] TX: "); Serial.print(payload);

  if (!wioe5_send_lora_ascii(payload)) {
    Serial.println("[Wio-E5] TX nie powiodl sie.");
  }

  return true; // powtarzaj co kolejne 10 min
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Start: SHT35 + AS3935 + Wio-E5 (LoRa TEST) / co 10 min");

  // I2C
  Wire.setSDA(I2C_SDA_PIN);
  Wire.setSCL(I2C_SCL_PIN);
  Wire.begin();
  Wire.setClock(100000);

  if (sht_softReset()) Serial.println("SHT3x: soft reset OK");
  else                 Serial.println("SHT3x: soft reset BLAD");

  // UART0 → Wio-E5
  // Serial1 na Arduino-Pico używa domyślnie UART0 (GP0/GP1)
  WIO.begin(WIOE5_BAUD);
  delay(200);

  if (wioe5_init_test_mode()) {
    Serial.println("Wio-E5: TEST mode OK (EU868 868.1MHz SF7/BW125/CR4/5/14dBm)");
  } else {
    Serial.println("Wio-E5: inicjalizacja TEST mode nieudana (sprawdz zasilanie/uart).");
  }

  // Uruchom timer co 10 min
  //600000
  add_repeating_timer_ms(600000, readSensorCallback, NULL, &my_timer);
  Serial.println("Timer 10 min aktywny.");
}

void loop() {
  // nic – pracuje timer
}
