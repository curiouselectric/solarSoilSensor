/*
   Solar Soil Sensor code (0.94F Supercapacitor Edition)
   Original by: Matt Little (www.curiouselectric.co.uk)
   Target: ATtiny85 @ 1 MHz internal clock
   Fuses:  EXT: FF, HIGH: D6, LOW: 62 (BOD disabled for supercapacitor operation)

   Pinout:
   LED         2    Shared active-low LED output & active-low button input (INT0)
   SOIL_POWER  1    Powers resistive soil probe only during readings
   SOIL_READ   A3   Analog input for soil moisture (0-1023)
   SOLAR       A2   Analog input for solar PV voltage divider
   BUZZER      0    Piezo buzzer output
*/

#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/io.h>
#include <util/delay.h>
#include <EEPROM.h>

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

// Pin definitions
const byte LED_PIN           = 2;
const byte SOIL_POWER_PIN    = 1;
const byte SOIL_READ_PIN     = A3;
const byte SOLAR_PIN         = A2;
const byte BUZZER_PIN        = 0;

// Sensor & timing configuration (Tuned for 0.94F Supercapacitor)
const int  SOIL_SAMPLES      = 10;    // 10 samples cuts probe on-time in half
const int  SOIL_DIFFERENCE   = 75;
const byte SLEEP_TIME        = 9;     // 9 = ~8 seconds WDT timeout
const byte MAX_MODE          = 3;
const int  SOIL_CHECK_CYCLES = 8;     // Check soil once every ~64 seconds (8 * 8s)
const int  CHIRP_CYCLES      = 10;    // Chirp every 10 soil checks (~10.5 minutes)

// Supercapacitor thresholds (in millivolts)
const int  MIN_VCC_MV        = 3400;  // Below 3.4V: Disable power-hungry buzzer
const int  CRITICAL_VCC_MV   = 2300;  // Below 2.3V: Deep sleep only (preserve memory)

// EEPROM addresses
const int ADDR_SETPOINT_HI   = 0;
const int ADDR_SETPOINT_LO   = 1;
const int ADDR_MODE          = 10;

// State variables
int soilSetpoint = 512;
byte mode = 1;
int soilCheckCounter = SOIL_CHECK_CYCLES; // Check immediately on first boot
int chirpCounter = 0;

volatile boolean f_wdt  = true;
volatile boolean f_int0 = false;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // Active-low LED off

  pinMode(SOIL_POWER_PIN, OUTPUT);
  digitalWrite(SOIL_POWER_PIN, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Idle SOIL_READ_PIN high to minimize galvanic corrosion when unpowered
  pinMode(SOIL_READ_PIN, OUTPUT);
  digitalWrite(SOIL_READ_PIN, HIGH);

  // Load saved moisture setpoint from EEPROM
  byte hiByte = EEPROM.read(ADDR_SETPOINT_HI);
  byte loByte = EEPROM.read(ADDR_SETPOINT_LO);
  int savedSetpoint = (hiByte << 8) | loByte;
  if (savedSetpoint >= 0 && savedSetpoint <= 1023) {
    soilSetpoint = savedSetpoint;
  }

  // Load saved operating mode from EEPROM (default to 1 if blank/invalid)
  mode = EEPROM.read(ADDR_MODE);
  if (mode < 1 || mode > MAX_MODE) {
    mode = 1;
  }

  MCUCR &= ~(_BV(ISC01) | _BV(ISC00)); // Trigger INT0 on low level (button press)
  setupWatchdog(SLEEP_TIME);
}

void loop() {
  if (f_int0) {
    handleButtonPress();
    f_wdt = false;
    f_int0 = false;
  } 
  else if (f_wdt) {
    f_wdt = false;
    checkSoilAndAlert();
  }

  systemSleep();
}

// Measures ATtiny85 Vcc in millivolts using the internal 1.1V bandgap reference
int readVccMillivolts() {
  // Set Vcc as reference and select internal 1.1V bandgap (MUX[3:0] = 1100)
  ADMUX = _BV(MUX3) | _BV(MUX2);
  delay(2); // Wait for internal Vref to settle

  ADCSRA |= _BV(ADSC); // Start conversion
  while (bit_is_set(ADCSRA, ADSC)); // Wait until complete

  uint8_t low  = ADCL; // Must read ADCL first
  uint8_t high = ADCH;
  long result = (high << 8) | low;

  if (result == 0) return 0;
  return (int)(1125300L / result); // 1.1V * 1023 * 1000
}

void handleButtonPress() {
  pinMode(LED_PIN, INPUT_PULLUP);
  delay(5);

  int pressTime = 0;
  int oldPressTime = 0;

  while (digitalRead(LED_PIN) == LOW) {
    pressTime++;
    delay(10);

    if (pressTime >= oldPressTime + 100) {
      oldPressTime = pressTime;
      mode++;
      if (mode > MAX_MODE) {
        mode = 1;
      }
      buzz(mode);
    }
  }

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  if (pressTime < 100) {
    soilSetpoint = readSoilMoisture(3);
    EEPROM.update(ADDR_SETPOINT_HI, soilSetpoint >> 8);
    EEPROM.update(ADDR_SETPOINT_LO, soilSetpoint & 0xFF);
    flash(5);
  } else {
    EEPROM.update(ADDR_MODE, mode);
  }

  // Force an immediate soil check on the next cycle after manual interaction
  soilCheckCounter = SOIL_CHECK_CYCLES;
  chirpCounter = 0;
}

void checkSoilAndAlert() {
  // Only measure soil once every SOIL_CHECK_CYCLES (~64 seconds)
  soilCheckCounter++;
  if (soilCheckCounter < SOIL_CHECK_CYCLES) {
    return;
  }
  soilCheckCounter = 0;

  int vccMv = readVccMillivolts();

  // Critical low power: Skip sensor measurements and go straight back to sleep
  if (vccMv < CRITICAL_VCC_MV) {
    return;
  }

  // Estimate solar panel voltage using actual measured Vcc
  float vccVolts = vccMv / 1000.0;
  float vSolar = analogRead(SOLAR_PIN) * (vccVolts / 1024.0) * 10.0;

  int soilReading = readSoilMoisture(3);

  bool isTooDry = (soilReading >= soilSetpoint + SOIL_DIFFERENCE);
  bool isTooWet = (soilReading <= soilSetpoint - SOIL_DIFFERENCE);
  bool canBuzzerRun = (vSolar >= 2.0) && (vccMv >= MIN_VCC_MV);

  if (isTooDry) {
    if (mode == 1 || mode == 3) {
      if (canBuzzerRun) {
        if (chirpCounter <= 1) {
          chirpHigh();
          chirpCounter = CHIRP_CYCLES;
        }
        chirpCounter--;
      }
      flash(2);
    } else if (mode == 2) {
      flash(2);
    }
  } 
  else if (isTooWet && mode == 3) {
    if (canBuzzerRun) {
      if (chirpCounter <= 1) {
        chirpLow();
        chirpCounter = CHIRP_CYCLES;
      }
      chirpCounter--;
    }
    flash(2);
  }
}

int readSoilMoisture(int settleMs) {
  long total = 0;

  pinMode(SOIL_READ_PIN, INPUT);
  digitalWrite(SOIL_POWER_PIN, HIGH);
  delay(settleMs);

  for (int n = 0; n < SOIL_SAMPLES; n++) {
    total += analogRead(SOIL_READ_PIN);
    delay(settleMs);
  }

  digitalWrite(SOIL_POWER_PIN, LOW);
  pinMode(SOIL_READ_PIN, OUTPUT);
  digitalWrite(SOIL_READ_PIN, HIGH);

  return (int)(total / SOIL_SAMPLES);
}

void systemSleep() {
  GIMSK |= _BV(INT0);                   // Enable INT0 wake-up
  cbi(ADCSRA, ADEN);                    // Turn off ADC to save power
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sleep_mode();                         // Sleep until WDT or INT0
  sleep_disable();
  sbi(ADCSRA, ADEN);                    // Re-enable ADC
  GIMSK &= ~(_BV(INT0));                // Disable INT0 while awake
}

void setupWatchdog(byte timeoutCode) {
  if (timeoutCode > 9) timeoutCode = 9;
  byte bb = timeoutCode & 7;
  if (timeoutCode > 7) bb |= (1 << 5);
  bb |= (1 << WDCE);

  MCUSR &= ~(1 << WDRF);
  WDTCR |= (1 << WDCE) | (1 << WDE);
  WDTCR = bb;
  WDTCR |= _BV(WDIE);
}

ISR(WDT_vect) {
  f_wdt = true;
}

ISR(INT0_vect) {
  f_int0 = true;
}

void flash(int count) {
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < count; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(10);
    digitalWrite(LED_PIN, HIGH);
    delay(100);
  }
}

void chirpHigh() {
  for (int freq = 1000; freq < 3000; freq += 200) {
    tone(BUZZER_PIN, freq);
    _delay_ms(5);
  }
  noTone(BUZZER_PIN);
}

void chirpLow() {
  for (int freq = 3000; freq > 1000; freq -= 200) {
    tone(BUZZER_PIN, freq);
    _delay_ms(5);
  }
  noTone(BUZZER_PIN);
}

void buzz(byte count) {
  for (int i = 0; i < count; i++) {
    tone(BUZZER_PIN, 1000);
    delay(50);
    noTone(BUZZER_PIN);
    delay(50);
  }
}
