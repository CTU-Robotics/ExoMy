#include <Wire.h>

#define I2C_SDA 8
#define I2C_SCL 9

void setup() {
  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.begin(115200);
  Serial.println("Start I2C skeneru...");
}

void loop() {
  byte chyba, adresa;
  int pocetZarizeni = 0;
  Serial.println("Zacatek hledani...");

  for (adresa = 1; adresa < 127; adresa++ ) {
    Wire.beginTransmission(adresa);
    chyba = Wire.endTransmission();

    if (chyba == 0) {
      Serial.print("I2C zarizeni nalezeno na adrese 0x");
      Serial.print(adresa, HEX);
      Serial.println("  !");
      pocetZarizeni++;
    }
    else if (chyba == 4) {
      Serial.print("Neznama chyba na adrese 0x");
      Serial.println(adresa, HEX);
    }
  }
  if (pocetZarizeni == 0) {
    Serial.println("Zadne I2C zarizeni nebylo nalezeno.");
  }
  else {
    Serial.print("Konec hledani, nalezeno ");
    Serial.print(pocetZarizeni);
    Serial.println(" zarizeni.");
  }
  delay(5000);
}