// STUSB4500 – nastavení PDO2 = 15 V, PDO3 = 12 V přes I2C (zápis do RAM registrů)
// Po odpojení napájení STUSB4500 se vrátí hodnoty z NVM -> sketch je potřeba spustit
// po každém startu (nebo nastavení zapsat do NVM, viz poznámka v odpovědi).

#include <Wire.h>

#define STUSB_ADDR        0x28   // ADDR0 = ADDR1 = GND (0x29..0x2B podle pinů ADDR)

#define REG_PD_COMMAND    0x1A
#define REG_TX_HEADER_LOW 0x51
#define REG_DPM_PDO_NUMB  0x70
#define REG_DPM_SNK_PDO1  0x85   // každé PDO = 4 bajty, little-endian
#define REG_RDO_STATUS    0x91

#define I2C_SDA 8
#define I2C_SCL 9

// Proud pro PDO (A). Nad 3 A je nutný 5A e-marked kabel a zdroj, který 5 A nabízí.
const float PDO2_V = 15.0, PDO2_I = 4.5;
const float PDO3_V = 12.0, PDO3_I = 4.5;

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(STUSB_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom((uint8_t)STUSB_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool writeRegs(uint8_t reg, const uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(STUSB_ADDR);
  Wire.write(reg);
  Wire.write(buf, len);
  return Wire.endTransmission() == 0;
}

uint32_t readPDO(uint8_t n) {               // n = 1..3
  uint8_t b[4];
  readRegs(REG_DPM_SNK_PDO1 + (n - 1) * 4, b, 4);
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

void writePDO(uint8_t n, uint32_t pdo) {
  uint8_t b[4] = { (uint8_t)pdo, (uint8_t)(pdo >> 8), (uint8_t)(pdo >> 16), (uint8_t)(pdo >> 24) };
  writeRegs(REG_DPM_SNK_PDO1 + (n - 1) * 4, b, 4);
}

// Fixed sink PDO: bity 19:10 = napětí v 50 mV, bity 9:0 = proud v 10 mA
void setPDO(uint8_t n, float volts, float amps) {
  uint32_t pdo = readPDO(n);
  uint32_t v = (uint32_t)(volts / 0.05f + 0.5f) & 0x3FF;
  uint32_t i = (uint32_t)(amps  / 0.01f + 0.5f) & 0x3FF;
  pdo &= ~((0x3FFUL << 10) | 0x3FFUL);      // horní bity (typ PDO, flagy) zachovat
  pdo |= (v << 10) | i;
  writePDO(n, pdo);
}

void printPDO(uint8_t n) {
  uint32_t p = readPDO(n);
  Serial.print("PDO"); Serial.print(n); Serial.print(": ");
  Serial.print(((p >> 10) & 0x3FF) * 0.05f, 2); Serial.print(" V, ");
  Serial.print((p & 0x3FF) * 0.01f, 2);         Serial.print(" A  (0x");
  Serial.print(p, HEX); Serial.println(")");
}

void softReset() {                           // vynutí novou PD negociaci
  uint8_t v = 0x0D;  writeRegs(REG_TX_HEADER_LOW, &v, 1);   // Soft_Reset message
  v = 0x26;          writeRegs(REG_PD_COMMAND, &v, 1);      // odeslat
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Wire.beginTransmission(STUSB_ADDR);
  if (Wire.endTransmission() != 0) { Serial.println("STUSB4500 nenalezen!"); while (1); }

  Serial.println("Pred:");
  for (uint8_t n = 1; n <= 3; n++) printPDO(n);

  uint8_t num = 3;
  writeRegs(REG_DPM_PDO_NUMB, &num, 1);
  setPDO(2, PDO2_V, PDO2_I);
  setPDO(3, PDO3_V, PDO3_I);

  Serial.println("Po:");
  for (uint8_t n = 1; n <= 3; n++) printPDO(n);

  softReset();
  delay(500);

  uint8_t rdo[4];
  readRegs(REG_RDO_STATUS, rdo, 4);
  uint8_t pos = (rdo[3] >> 4) & 0x07;        // RDO bity 30:28 = Object Position
  Serial.print("Vyjednano: PDO zdroje c. "); Serial.println(pos);
}

void loop() {}