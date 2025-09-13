// ============================
// Raspberry Pi Pico 2W — ODBIORNIK LoRa (Wio-E5, AT+TEST)
// UART0: GP0 = TX0 -> WioE5 RX, GP1 = RX0 <- WioE5 TX
// Konsola USB: Serial 115200
// Wio-E5: Serial1 (UART0) 9600 8N1 (możesz zmienić na 115200, jeśli taki masz w module)
// ============================

HardwareSerial &WIO = Serial1;

#define WIOE5_BAUD 9600  // zmień na 115200, jeśli Twój Wio-E5 tak pracuje

// ======= Konfiguracja radia — MUSI być zgodna z nadajnikiem =======
#define LORA_FREQ      "868100000"  // Hz
#define LORA_SF        "SF7"        // np. SF7 .. SF12
#define LORA_BW_KHZ    "125"        // 125 / 250 / 500
#define LORA_CR        "5"          // 5->4/5, 6->4/6, ...
#define LORA_PWR_DBM   "14"         // dBm (zależnie od kraju)
#define LORA_PREAMBLE  "8"          // długość preambuły
#define LORA_CRC_ON    "1"          // 1 włączone
#define LORA_IQ_INV    "0"          // 0 normal, 1 inverted

// ======= Prosty helper AT z wieloma akceptowalnymi odpowiedziami =======
bool wioe5_sendAT_multi(const String &cmd,
                        const char* expects[], size_t expects_cnt,
                        uint32_t timeout_ms = 1500,
                        bool echo_to_usb = false) {
  WIO.print(cmd); WIO.print("\r\n");
  uint32_t start = millis();
  String resp;
  while (millis() - start < timeout_ms) {
    while (WIO.available()) {
      char c = (char)WIO.read();
      resp += c;
      if (echo_to_usb) Serial.write(c);
      for (size_t i = 0; i < expects_cnt; ++i) {
        if (expects[i] && resp.indexOf(expects[i]) >= 0) {
          return true;
        }
      }
    }
    delay(2);
  }
  if (!echo_to_usb) {
    Serial.print("WIOE5 timeout na: "); Serial.println(cmd);
    Serial.print("Odebrane: "); Serial.println(resp);
  }
  return false;
}

// Wygodny wrapper dla pojedynczego oczekiwanego tekstu
bool wioe5_sendAT(const String &cmd, const char *expect, uint32_t timeout_ms = 1500) {
  const char* arr[1] = { expect };
  if (expect == nullptr) {
    // Brak konkretnego oczekiwania — po prostu poczekaj, co przyjdzie (lub nic)
    WIO.print(cmd); WIO.print("\r\n");
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
      while (WIO.available()) { (void)WIO.read(); }
      delay(2);
    }
    return true;
  }
  return wioe5_sendAT_multi(cmd, arr, 1, timeout_ms, false);
}

// ======= Dekodery i parser payloadu =======
bool hex_to_ascii(const String &hex, String &out) {
  out = "";
  int n = hex.length();
  if (n % 2 != 0) return false;
  out.reserve(n / 2);
  auto val = [](char c)->int{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
  };
  for (int i = 0; i < n; i += 2) {
    int v1 = val(hex[i]), v2 = val(hex[i + 1]);
    if (v1 < 0 || v2 < 0) return false;
    char b = (char)((v1 << 4) | v2);
    out += b;
  }
  return true;
}

// Oczekiwany format z nadajnika: "T=23.45,RH=41.23,D=12,E=12345\n"
void parse_payload_fields(const String &ascii) {
  String s = ascii; s.replace("\r", ""); s.replace("\n", "");
  float T = NAN, RH = NAN;
  long D = -1;
  unsigned long E = 0;

  int pT = s.indexOf("T=");
  int pRH = s.indexOf("RH=");
  int pD = s.indexOf("D=");
  int pE = s.indexOf("E=");

  if (pT >= 0) {
    int comma = s.indexOf(',', pT);
    String v = (comma > pT) ? s.substring(pT + 2, comma) : s.substring(pT + 2);
    T = v.toFloat();
  }
  if (pRH >= 0) {
    int comma = s.indexOf(',', pRH);
    String v = (comma > pRH) ? s.substring(pRH + 3, comma) : s.substring(pRH + 3);
    RH = v.toFloat();
  }
  if (pD >= 0) {
    int comma = s.indexOf(',', pD);
    String v = (comma > pD) ? s.substring(pD + 2, comma) : s.substring(pD + 2);
    D = v.toInt();
  }
  if (pE >= 0) {
    int comma = s.indexOf(',', pE);
    String v = (comma > pE) ? s.substring(pE + 2, comma) : s.substring(pE + 2);
    E = (unsigned long) v.toInt();
  }

  Serial.print("[PAYLOAD] surowy: ");
  Serial.println(s);
  Serial.print("  -> T=");
  if (isnan(T)) Serial.print("NaN"); else Serial.print(T, 2);
  Serial.print(" °C, RH=");
  if (isnan(RH)) Serial.print("NaN"); else Serial.print(RH, 2);
  Serial.print(" %, D=");
  if (D < 0) Serial.print("NaN"); else Serial.print(D);
  Serial.print(" km, E=");
  Serial.println(E);
}

// ======= Stan odbioru =======
struct RxBlock {
  bool active = false;
  int len = -1;
  int rssi = 0;
  int snr = 0;
  String hex;
  void reset() { active = false; len = -1; rssi = 0; snr = 0; hex = ""; }
} rx;

String lineBuf;
unsigned long last_rx_arm = 0;
bool rx_always_active = false;

// ======= Inicjalizacja Wio-E5 w trybie TEST + RX =======
bool wioe5_init_rx() {
  // UART0 -> Wio-E5
  // (W arduino-pico Serial1 domyślnie to UART0 na GP0/GP1; jeśli chcesz jawnie:)
  // WIO.setTX(0); WIO.setRX(1);
  WIO.begin(WIOE5_BAUD);
  delay(200);

  // Pobudka (nie wymagamy konkretnej odpowiedzi)
  wioe5_sendAT("AT", "OK", 500); // jeśli nie ma OK, też w porządku

  // Wejście w TEST: akceptuj "OK" albo "+MODE: TEST"
  const char* ok_or_mode[] = { "OK", "+MODE: TEST" };
  if (!wioe5_sendAT_multi("AT+MODE=TEST", ok_or_mode, 2, 1200)) {
    Serial.println("Nie udalo sie wejsc w MODE=TEST (ani OK, ani +MODE: TEST).");
    return false;
  }

  // Konfiguracja RFCFG — zaakceptuj "+TEST: RFCFG" lub "OK"
  String rfcfg = String("AT+TEST=RFCFG,") + LORA_FREQ + "," + LORA_SF + "," +
                 LORA_BW_KHZ + "," + LORA_CR + "," + LORA_PWR_DBM + "," +
                 LORA_PREAMBLE + "," + LORA_CRC_ON + "," + LORA_IQ_INV;

  if (!wioe5_sendAT_multi(rfcfg, (const char*[]) { "+TEST: RFCFG", "OK" }, 2, 1500)) {
    Serial.println("RFCFG nie potwierdzone.");
    return false;
  }

  // Włącz ciągły odbiór — nie wymagaj echa
  wioe5_sendAT("AT+TEST=RXLRPKT", nullptr, 400);

  // Parser zawsze aktywny (nie czekaj na +TEST: RXLRPKT)
  rx.reset();
  rx.active = true;
  rx_always_active = true;
  last_rx_arm = millis();

  return true;
}

// ======= Parser linii z Wio-E5 =======
void process_line(const String &line_in) {
  String line = line_in; line.trim();
  if (line.length() == 0) return;

  // Niektóre FW poprzedzają pakiet linią RXLRPKT
  if (line.startsWith("+TEST: RXLRPKT")) {
    rx.reset();
    rx.active = true;
    return;
  }

  // KLUCZOWE: zacznij blok także od LEN (gdy FW nie wysyła RXLRPKT)
  if (line.startsWith("+TEST: LEN:")) {
    if (!rx.active) { rx.reset(); rx.active = true; }
    rx.len = line.substring(strlen("+TEST: LEN:")).toInt();
    return;
  }

  if (!rx.active && !rx_always_active) return;

  if (line.startsWith("+TEST: RSSI:")) {
    rx.rssi = line.substring(strlen("+TEST: RSSI:")).toInt();
    return;
  }
  if (line.startsWith("+TEST: SNR:")) {
    rx.snr = line.substring(strlen("+TEST: SNR:")).toInt();
    return;
  }

  if (line.startsWith("+TEST: RX ")) {
    // Format: +TEST: RX "AB12CD..."
    int q1 = line.indexOf('\"');
    int q2 = line.lastIndexOf('\"');
    if (q1 >= 0 && q2 > q1) {
      rx.hex = line.substring(q1 + 1, q2);

      String ascii;
      bool ok = hex_to_ascii(rx.hex, ascii);

      Serial.println("==== ODEBRANO PAKIET ====");
      Serial.print("LEN=");  Serial.print(rx.len);
      Serial.print(", RSSI="); Serial.print(rx.rssi);
      Serial.print(" dBm, SNR="); Serial.print(rx.snr);
      Serial.println(" dB");
      Serial.print("HEX: "); Serial.println(rx.hex);

      if (ok) {
        Serial.print("ASCII: "); Serial.println(ascii);
        parse_payload_fields(ascii);
      } else {
        Serial.println("Błąd dekodowania HEX -> ASCII");
      }
      Serial.println("==========================");

      // przygotuj na kolejny pakiet
      rx.reset();
      if (rx_always_active) rx.active = true;
    }
    return;
  }

  // Inne linie z modułu ignorujemy lub logujemy wg potrzeb
  // Serial.print("WIOE5>> "); Serial.println(line);
}

// ============================ Arduino ============================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Pico 2W ODBIORNIK: Wio-E5 (AT+TEST RXLRPKT)");

  if (wioe5_init_rx()) {
    Serial.println("Wio-E5: tryb TEST + nasluch RXLRPKT uruchomione.");
  } else {
    Serial.println("Wio-E5: inicjalizacja nieudana. Sprawdz piny/baud/antene i parametry RFCFG.");
  }
}

void loop() {
  // Zbieraj linie z Wio-E5
  while (WIO.available()) {
    char c = (char)WIO.read();
    if (c == '\n') { process_line(lineBuf); lineBuf = ""; }
    else if (c != '\r') { lineBuf += c; }
  }

  // Co 10 s ponów RXLRPKT (niektóre FW "wypadają" z nasłuchu)
  if (millis() - last_rx_arm > 10000) {
    wioe5_sendAT("AT+TEST=RXLRPKT", nullptr, 300);
    last_rx_arm = millis();
  }

  delay(1);
}
