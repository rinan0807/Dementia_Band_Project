/*
  ==============================================================================
  DEMENTIACARE SAFETY BAND - FINAL FIRMWARE            version 3.3 (final build)
  Board : LilyGO T-SIM7000G  (ESP32-WROVER + SIMCom SIM7000G GPS/cellular modem)
  Tool  : Arduino IDE, board "ESP32 Wrover Module", library "TinyGSM" (vshymanskyy)
  ==============================================================================

  WHAT IT DOES
    * First boot: acquires a GPS fix and stores it permanently as "home".
    * Every CHECK_INTERVAL_MS: measures distance from home (haversine formula).
    * Leaves the geofence  -> SMS to every caregiver with a Google Maps link.
      Repeats every REALERT_INTERVAL_MS while outside; SMS again on return.
    * GPS temporarily lost -> uses the last known fix and says so in the SMS.
    * SOS push-button      -> immediate SMS with location, independent of zone.
    * Low battery          -> one SMS (re-armed after recharging).
    * Anything that fails to send is RETRIED on later cycles, never dropped.
    * If the modem stops answering, the controller restarts itself.

  FIRST-TIME SETUP (3 steps)
    1. Put your real number(s) in CAREGIVER_NUMBERS - format +91XXXXXXXXXX
       (plus sign, country code, digits only: no spaces, dashes or zeros).
    2. Choose DEMO_MODE:  true  = small zone + fast repeats (terrace test)
                          false = real-world zone and timings
    3. Upload, open Serial Monitor at 115200 baud, stand at the REAL home spot
       with open sky when the board boots for the first time.

  HARDWARE LESSONS BUILT IN (each one cost real debugging time)
    1. PWRKEY polarity: this board needs HIGH-then-LOW (a level shifter inverts
       it), the opposite of generic SIM800/900 tutorials.      -> modemPowerOn()
    2. The modem's UART baud rate varies between boots (115200 or 57600 seen),
       so it is auto-detected every boot.                       -> autoBaud()
    3. The active GPS antenna is powered by an AT command (AT+CGPIO=0,48,1,1).
       Without it there is never a GPS fix.                      -> setup()
    4. The modem hunts 2G/LTE-M/NB-IoT, which penetrate buildings worse than a
       phone's 4G. Test OUTDOORS or on a roof; weak RSSI at a desk is normal.
    5. TinyGSM's isNetworkConnected() reports LTE/GPRS *data* registration, not
       the plain registration SMS needs, so SMS is always attempted directly and
       that check is used only as a hint before a retry.     -> sendToAllCaregivers()
    6. Home is never overwritten once saved, and never saved from a poor fix
       (needs MIN_SATS_HOME satellites).                  -> tryAcquireHomeIfNeeded()
    7. The PWRKEY pulse is done once per boot and never inside a retry loop.
    8. The ESP32 can run on the 18650 cell alone (unplug USB). The definitive
       proof that it works on battery is the "tracker is online" SMS arriving.

  SOS BUTTON WIRING:  one leg -> GPIO 33 (SOS_BUTTON_PIN), other leg -> any GND.
    No resistor needed (internal pull-up).  Hold it 3 s while powering on/
    resetting to ERASE the saved home location and set a new one.

  STATUS LED (GPIO 12):  slow blink = inside zone   fast blink = outside zone
                         very fast  = no valid caregiver number configured

  SERIAL COMMANDS (only when a laptop is connected, Serial Monitor 115200, line ending "Newline"):
    t = send a test SMS now and print signal / network details
    s = print a status line + radio report
    r = erase the saved home; the next good GPS fix becomes the new home
  WITHOUT A LAPTOP the only feedback is SMS (and the board's own NETLIGHT LED).

  3.3 FIXES: the SOS button is sampled by a background task every 10 ms, so a press can no longer
  be missed while the modem is busy, and SOS is serviced before the geofence alert. SMS sending no longer freezes the band for 2 minutes when the network does not
  answer. A send now (1) checks the SMS (CREG) registration first and fails fast, (2) cancels any
  half-finished SMS, (3) waits at most 45 s, and (4) prints the modem's real reply
  ("Modem reply: ...") so a failure explains itself.

  3.2 FIXES: the modem's PWRKEY pulse TOGGLES it, so it is now sent only when the modem does
  not already answer (any ESP32-only reset - opening Serial Monitor, uploading, unplugging USB -
  used to switch an awake modem OFF, so no SMS could leave); SOS works during start-up (the
  indoor GPS wait is shorter in DEMO_MODE); boot text shows reset reason + battery; new
  serial command  l = link test (one SMS without a link, one with).

  3.1 FIXES: demo mode re-learns home at every power-up (a stale saved home made
  "back in zone" impossible); satellite filter relaxed; SMS volume reduced; failing
  SMS can no longer freeze the loop; modem self-reset after repeated SMS failures;
  live status line every 10 s; SOS debounce.
  ==============================================================================
  NOTE: DIY assistive device, not a certified medical product. Test it in real
  conditions and keep existing safety measures in place for the wearer.
  ==============================================================================
*/

#include <math.h>
#include <string.h>
#include <Preferences.h>
#include <esp_system.h>

// =============================================================================
//  1. USER CONFIGURATION  (edit this block only)
// =============================================================================
const char* CAREGIVER_NUMBERS[] = {
  "+91XXXXXXXXXX",          // primary caregiver  <-- REQUIRED: put your number here
  // "+91YYYYYYYYYY",       // optional second caregiver: remove the // and edit
};
const int NUM_CAREGIVERS = sizeof(CAREGIVER_NUMBERS) / sizeof(CAREGIVER_NUMBERS[0]);

#define PATIENT_LABEL   "Dad"     // name used in every SMS ("Dad has left the safe zone")

#define DEMO_MODE       true      // true = terrace test | false = real deployment

#if DEMO_MODE
  // Terrace test (about 15 m x 5 m). With home set near the middle, 7 m is
  // reached near either end of the 15 m length but not by ordinary GPS jitter.
  // If it fires while you stand still -> raise it. If you must walk the whole
  // terrace before it fires -> lower it (e.g. 5).
  #define GEOFENCE_RADIUS_M        7        // metres from home
  #define REALERT_INTERVAL_MS      60000UL  // repeat every 60 s (20 s repeats can trip carrier SMS limits)
  #define OUTSIDE_CONFIRM_CHECKS   1        // consecutive "outside" checks before alerting
  #define INSIDE_MARGIN_M          0        // 0 = "back in zone" as soon as you are inside the radius
#else
  // Real deployment around a house: consumer GPS drifts by several metres, so
  // a larger zone, debouncing and hysteresis prevent false alarms.
  #define GEOFENCE_RADIUS_M        75       // metres (use 50-150)
  #define REALERT_INTERVAL_MS      300000UL // repeat alert every 5 min while outside
  #define OUTSIDE_CONFIRM_CHECKS   2        // two consecutive checks (~20 s) before alerting
  #define INSIDE_MARGIN_M          5
#endif

#define CHECK_INTERVAL_MS   10000UL   // how often position is evaluated
#define LOW_BATTERY_MV      3500      // low-battery SMS below this (millivolts)
#define MIN_SATS_HOME       4         // satellites required to accept the HOME fix (0 = no filter)
#define MIN_SATS_TRACK      3         // satellites required to accept a tracking fix (0 = no filter)
#define SOS_BUTTON_PIN      33        // push-button to GND (internal pull-up)
#define SMS_ATTEMPTS        1         // tries per number per send (a failed send is retried next cycle)
#define RECOVER_AFTER_FAILS 3         // consecutive failed sends before the modem is reset
#define FORGET_HOME_ON_BOOT DEMO_MODE // demo: re-learn home at every power-up; real use: keep it saved
#define HOME_WAIT_MS        (DEMO_MODE ? 60000UL : 180000UL)  // start-up wait for the first home fix

static_assert(GEOFENCE_RADIUS_M > INSIDE_MARGIN_M, "INSIDE_MARGIN_M must be smaller than GEOFENCE_RADIUS_M");

// =============================================================================
//  2. BOARD / MODEM DEFINITIONS (verified against LilyGO's official examples)
// =============================================================================
#define TINY_GSM_MODEM_SIM7000
#define TINY_GSM_RX_BUFFER   1024
#define SerialAT             Serial1

#define PIN_DTR   25
#define PIN_TX    27
#define PIN_RX    26
#define PWR_PIN   4
#define LED_PIN   12

#include <TinyGsmClient.h>
TinyGsm modem(SerialAT);
Preferences prefs;

// =============================================================================
//  3. STATE
// =============================================================================
float  homeLat = 0, homeLon = 0;
bool   homeIsSet = false;
float  lastGoodLat = 0, lastGoodLon = 0;
unsigned long lastGoodFixMillis = 0;      // 0 = no fix yet since boot
unsigned long lastCheckMillis = 0;
unsigned long lastAlertMillis = 0;
unsigned long lastHealthMillis = 0;
bool   isOutsideZone = false;
uint8_t outsideStreak = 0;
bool   alertPending = false;              // departure alert still to be delivered
bool   returnPending = false;             // "back in zone" SMS still to be delivered
bool   sosPending = false;                // SOS SMS still to be delivered
bool   bootMsgPending = true;             // "tracker is online" SMS still to be delivered
bool   lowBatteryAlerted = false;
bool   numbersOk = false;                 // at least one valid caregiver number
uint8_t modemFailCount = 0;
uint8_t smsFailStreak = 0;                // consecutive failed send operations
unsigned long lastRecoveryMillis = 0;     // last modem self-reset
unsigned long lastGpsKickMillis = 0;      // last GNSS restart

// =============================================================================
//  4. MODEM BRING-UP
// =============================================================================
// PWRKEY pulse, HIGH then LOW (inverted by a level shifter on this board).
// Called exactly once per boot - never inside a retry loop.
void modemPowerOn() {
  pinMode(PWR_PIN, OUTPUT);
  digitalWrite(PWR_PIN, HIGH);
  delay(1000);
  digitalWrite(PWR_PIN, LOW);
  delay(3000);
}

// Try common baud rates until the modem answers "OK" to "AT".
// Returns the working rate, or 0 if none worked.
uint32_t autoBaud() {
  static const uint32_t rates[] = {115200, 57600, 38400, 19200, 9600,
                                   74400, 74880, 230400, 460800, 2400, 4800, 14400, 28800};
  for (uint8_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
    SerialAT.updateBaudRate(rates[i]);
    delay(10);
    for (int j = 0; j < 3; j++) {
      SerialAT.print("AT\r\n");
      delay(300);
      String resp = SerialAT.readString();
      if (resp.indexOf("OK") >= 0) return rates[i];
    }
  }
  return 0;
}

String lastSmsReply = "";                 // raw modem answer to the last SMS attempt (for diagnosis)

// SMS needs the circuit-switched (CREG) registration, NOT the data registration (lesson 5).
// Returns the CREG status: 1 = home, 5 = roaming, 0/2/3 = not registered, -1 = unknown.
int csRegStatus() {
  String r;
  modem.sendAT(GF("+CREG?"));
  if (modem.waitResponse(2000L, r) != 1) return -1;
  int p = r.indexOf("+CREG:");
  if (p < 0) return -1;
  int c = r.indexOf(',', p);
  if (c < 0) return -1;
  return r.substring(c + 1).toInt();
}
bool csOk(int status) { return status == 1 || status == 5; }
bool waitCsRegistered(unsigned long maxMs) {
  unsigned long t0 = millis();
  while (millis() - t0 < maxMs) {
    if (csOk(csRegStatus())) return true;
    delay(1000);
  }
  return false;
}

// One SMS attempt with bounded waits (TinyGSM's own sendSMS waits a full 60 s for an answer).
// Same AT sequence, plus: cancel any half-finished message first, and keep the modem's reply.
bool smsSendOnce(const char* num, const String& text) {
  SerialAT.write((char)0x1B);                      // ESC: cancel any SMS left hanging by an earlier timeout
  delay(300);
  modem.waitResponse(500L);
  modem.sendAT(GF("+CMGF=1"));
  if (modem.waitResponse(3000L) != 1) { lastSmsReply = "no answer to AT+CMGF"; return false; }
  modem.sendAT(GF("+CSCS=\"GSM\""));
  modem.waitResponse(3000L);
  modem.sendAT(GF("+CMGS=\""), num, GF("\""));
  if (modem.waitResponse(8000L, GF(">")) != 1) { lastSmsReply = "no > prompt from modem"; return false; }
  SerialAT.print(text);                            // the message text
  SerialAT.write((char)0x1A);                      // Ctrl-Z = send
  SerialAT.flush();
  String reply;
  int8_t r = modem.waitResponse(45000L, reply);    // 1 = OK, 0 = no answer in 45 s, other = error
  if (r == 1) { lastSmsReply = "OK"; return true; }
  if (r != 0) reply += SerialAT.readString();      // an error came back: pick up its number
  reply.trim();
  if (r == 0) lastSmsReply = String("TIMEOUT - the network gave no answer in 45 s") + (reply.length() ? " (" + reply + ")" : "");
  else        lastSmsReply = reply;
  return false;
}

// Powers the active GPS antenna and starts the GNSS engine (lesson 3).
void enableGps() {
  modem.sendAT("+CGPIO=0,48,1,1");
  modem.waitResponse(10000L);
  modem.enableGPS();
}

// One-line radio report, printed whenever an SMS fails (explains WHY it failed).
void printNetworkSnapshot() {
  int cs = csRegStatus();
  Serial.printf("  Radio: signal %d/31 (99 = none), data reg: %s, SMS reg (CREG): %s [%d], operator: %s\n",
                (int)modem.getSignalQuality(),
                modem.isNetworkConnected() ? "yes" : "NO",
                csOk(cs) ? "yes" : "NO", cs,
                modem.getOperator().c_str());
}

// Last-resort self-repair after repeated SMS failures: reset the modem,
// re-register on the network and switch GPS back on.
void recoverModem() {
  Serial.println(F("SMS failed repeatedly - resetting the modem and re-registering..."));
  lastRecoveryMillis = millis();
  smsFailStreak = 0;
  if (!modem.restart()) modem.init();
  modem.waitForNetwork(60000L);
  enableGps();
}

// =============================================================================
//  5. HELPERS
// =============================================================================
String buildMapsLink(float lat, float lon) {
  return "https://maps.google.com/?q=" + String(lat, 6) + "," + String(lon, 6);
}

// Great-circle distance in metres (haversine), computed in double precision.
float haversineMeters(float lat1, float lon1, float lat2, float lon2) {
  const double R = 6371000.0;
  double phi1 = (double)lat1 * DEG_TO_RAD;
  double phi2 = (double)lat2 * DEG_TO_RAD;
  double dPhi = ((double)lat2 - (double)lat1) * DEG_TO_RAD;
  double dLambda = ((double)lon2 - (double)lon1) * DEG_TO_RAD;
  double a = sin(dPhi / 2) * sin(dPhi / 2) +
             cos(phi1) * cos(phi2) * sin(dLambda / 2) * sin(dLambda / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return (float)(R * c);
}

// "+" followed by 8-15 digits, nothing else. Rejects the "+91XXXXXXXXXX" placeholder.
bool validPhone(const char* n) {
  if (n == nullptr || n[0] != '+') return false;
  size_t len = strlen(n);
  if (len < 9 || len > 16) return false;
  for (size_t i = 1; i < len; i++) {
    if (n[i] < '0' || n[i] > '9') return false;
  }
  return true;
}

// Reads one GPS position. Returns true only for a valid fix with enough satellites.
bool readGps(float &lat, float &lon, int minSats) {
  float la = 0, lo = 0;
  int usat = 0;
  if (!modem.getGPS(&la, &lo, nullptr, nullptr, nullptr, &usat)) return false;
  if (usat > 0 && usat < minSats) return false;      // usat == 0 means "not reported"
  if (la == 0.0f && lo == 0.0f) return false;
  lat = la;
  lon = lo;
  return true;
}

// Sends one SMS to every valid caregiver number (SMS_ATTEMPTS tries each).
// Always tries sendSMS() directly (lesson 5). Returns true only if ALL valid numbers
// succeeded. Every failure prints a radio report; repeated failures reset the modem.
bool sendToAllCaregivers(const String& message) {
  if (!numbersOk) {
    Serial.println(F("Cannot send: no valid caregiver number (edit CAREGIVER_NUMBERS)."));
    return false;
  }
  int cs = csRegStatus();                           // fail fast when the network cannot take an SMS
  if (cs >= 0 && !csOk(cs) && !waitCsRegistered(20000UL)) {
    Serial.println(F("Not registered for SMS (CREG) - will retry next cycle."));
    if (smsFailStreak < 255) smsFailStreak++;
    printNetworkSnapshot();
    return false;
  }
  Serial.println("Sending SMS: " + message);
  bool allOK = true;
  for (int i = 0; i < NUM_CAREGIVERS; i++) {
    const char* num = CAREGIVER_NUMBERS[i];
    if (!validPhone(num)) {
      Serial.print(F("Skipping invalid number (use +91XXXXXXXXXX): "));
      Serial.println(num);
      continue;
    }
    bool ok = false;
    for (int attempt = 0; attempt < SMS_ATTEMPTS && !ok; attempt++) {
      if (attempt > 0) {
        waitCsRegistered(15000UL);
        delay(2000);
      }
      ok = smsSendOnce(num, message);
    }
    Serial.print(F("SMS to "));
    Serial.print(num);
    Serial.println(ok ? F(" sent.") : F(" FAILED (will retry later)."));
    if (!ok) Serial.println("  Modem reply: " + lastSmsReply);
    if (!ok) allOK = false;
  }
  if (allOK) {
    smsFailStreak = 0;
  } else {
    if (smsFailStreak < 255) smsFailStreak++;
    printNetworkSnapshot();
  }
  return allOK;
}

// =============================================================================
//  6. FEATURES
// =============================================================================
// Position text used by SOS messages.
String lastKnownLocationText() {
  if (lastGoodFixMillis == 0) return "Location: not available yet.";
  unsigned long minsAgo = (millis() - lastGoodFixMillis) / 60000UL;
  String s = "Location: " + buildMapsLink(lastGoodLat, lastGoodLon);
  if (minsAgo > 0) s += " (" + String(minsAgo) + " min ago)";
  return s;
}

// Short start-up report: why the ESP32 restarted, battery voltage and signal.
String bootDiag() {
  const char* why = "reset";
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  why = "power-on"; break;
    case ESP_RST_SW:       why = "restart";  break;
    case ESP_RST_BROWNOUT: why = "BROWNOUT"; break;
    case ESP_RST_PANIC:    why = "CRASH";    break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      why = "watchdog"; break;
    default: break;
  }
  return String("[") + why + " " + String(modem.getBattVoltage() / 1000.0, 2) + "V sig " +
         String((int)modem.getSignalQuality()) + "]";
}

void serviceBootMessage() {
  if (!bootMsgPending) return;
  static unsigned long lastTry = 0;
  static uint8_t tries = 0;
  if (tries > 0 && (millis() - lastTry) < 60000UL) return;   // retry at most once a minute
  lastTry = millis();
  if (++tries > 6) { bootMsgPending = false; return; }       // then give up quietly
  String msg;
  if (homeIsSet) {
    msg = String(PATIENT_LABEL) + "'s tracker is online.\nHome zone: " +
          buildMapsLink(homeLat, homeLon) + "\nRadius: " + String(GEOFENCE_RADIUS_M) + "m";
  } else {
    msg = String(PATIENT_LABEL) + "'s tracker is online, but has no GPS fix yet to set home. "
          "Will keep trying automatically.";
  }
  msg += "\n" + bootDiag();
  if (sendToAllCaregivers(msg)) bootMsgPending = false;
}

// Sends the SOS message; on failure it stays pending and is retried every cycle.
void servicePendingSos(bool force) {
  if (!sosPending) return;
  static unsigned long lastTry = 0;
  if (!force && (millis() - lastTry) < 15000UL) return;      // background retries every 15 s
  lastTry = millis();
  float la, lo;
  if (readGps(la, lo, MIN_SATS_TRACK)) {            // use the freshest position if available
    lastGoodLat = la;
    lastGoodLon = lo;
    lastGoodFixMillis = millis();
  }
  String msg = "SOS: " + String(PATIENT_LABEL) + " pressed the help button.\n" + lastKnownLocationText();
  if (sendToAllCaregivers(msg)) sosPending = false;
}

// Rising-edge detection with a 3 s lockout, so holding the button sends only one SOS.
// The SOS button is sampled by a tiny background task every 10 ms (a press = LOW for 40 ms),
// so a press can never be lost while the main loop is busy waiting for the modem or network.
volatile bool sosQueued = false;
void sosSample() {
  static uint8_t lowCount = 0;
  static bool armed = false;                        // armed only after the button was seen released
  if (digitalRead(SOS_BUTTON_PIN) == LOW) {
    if (lowCount < 255) lowCount++;
    if (lowCount >= 4 && armed) { sosQueued = true; armed = false; }
  } else {
    lowCount = 0;
    armed = true;
  }
}
void sosTask(void*) {
  for (;;) {
    sosSample();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void checkSosButton() {
  static unsigned long lastPress = 0;
  if (!sosQueued) return;
  sosQueued = false;
  if ((millis() - lastPress) > 3000UL) {            // 3 s lockout: one press = one SOS
    lastPress = millis();
    Serial.println(F("SOS button pressed!"));
    sosPending = true;
    servicePendingSos(true);                        // send immediately, retry later if needed
  }
}

// Runs while no home is stored yet (GPS had no good fix during setup).
void tryAcquireHomeIfNeeded() {
  float lat, lon;
  if (readGps(lat, lon, MIN_SATS_HOME)) {
    homeLat = lat;
    homeLon = lon;
    prefs.putFloat("homeLat", homeLat);
    prefs.putFloat("homeLon", homeLon);
    prefs.putBool("homeSet", true);
    homeIsSet = true;
    lastGoodLat = homeLat;
    lastGoodLon = homeLon;
    lastGoodFixMillis = millis();
    Serial.println("Home location acquired: " + buildMapsLink(homeLat, homeLon));
    sendToAllCaregivers(String(PATIENT_LABEL) + "'s home zone is now set:\n" +
                        buildMapsLink(homeLat, homeLon) + "\nRadius: " +
                        String(GEOFENCE_RADIUS_M) + "m");
  } else {
    Serial.println(F("Still waiting for a good GPS fix to set home..."));
  }
}

// Core geofence logic: evaluated every CHECK_INTERVAL_MS once home is set.
void performGeofenceCheck() {
  float la, lo;
  bool freshFix = readGps(la, lo, MIN_SATS_TRACK);
  if (freshFix) {
    lastGoodLat = la;
    lastGoodLon = lo;
    lastGoodFixMillis = millis();
  } else if (millis() - lastGoodFixMillis > 180000UL && millis() - lastGpsKickMillis > 300000UL) {
    Serial.println(F("No fresh GPS fix for 3 min - restarting the GNSS engine."));
    lastGpsKickMillis = millis();
    enableGps();
  }
  if (lastGoodFixMillis == 0) {
    Serial.println(F("No GPS fix yet since boot - skipping geofence check."));
    return;
  }

  float dist = haversineMeters(homeLat, homeLon, lastGoodLat, lastGoodLon);
  bool beyond = dist > GEOFENCE_RADIUS_M;
  bool within = dist <= (GEOFENCE_RADIUS_M - INSIDE_MARGIN_M);
  Serial.printf("Distance from home: %.0f m (fix: %s, radius: %dm) -> %s\n",
                dist, freshFix ? "fresh" : "last known", GEOFENCE_RADIUS_M,
                isOutsideZone ? "OUTSIDE" : (beyond ? "outside (confirming)" : "inside"));

  // --- state transitions (debounce on the way out, hysteresis on the way in) ---
  if (beyond) {
    if (outsideStreak < 255) outsideStreak++;
    if (!isOutsideZone && outsideStreak >= OUTSIDE_CONFIRM_CHECKS) {
      isOutsideZone = true;
      alertPending = true;
      returnPending = false;
      Serial.println(F("-> New departure detected."));
    }
  } else {
    outsideStreak = 0;
  }
  if (isOutsideZone && within) {
    isOutsideZone = false;
    alertPending = false;
    returnPending = true;
    Serial.println(F("-> Back inside the zone."));
  }

  // --- departure alert: first alert, repeats, and retries of undelivered ones ---
  if (isOutsideZone) {
    bool timeForRealert = (millis() - lastAlertMillis) >= REALERT_INTERVAL_MS;
    if (alertPending || timeForRealert) {
      String msg;
      if (freshFix) {
        msg = "ALERT: " + String(PATIENT_LABEL) + " has left the safe zone.\n" +
              "Location: " + buildMapsLink(lastGoodLat, lastGoodLon) + "\n" +
              "Distance: " + String((int)dist) + "m";
      } else {
        unsigned long minsAgo = (millis() - lastGoodFixMillis) / 60000UL;
        msg = "ALERT: " + String(PATIENT_LABEL) + " may have left the safe zone.\n" +
              "GPS unavailable - last known location (" + String(minsAgo) + " min ago):\n" +
              buildMapsLink(lastGoodLat, lastGoodLon);
      }
      if (sendToAllCaregivers(msg)) {
        lastAlertMillis = millis();
        alertPending = false;
      } else {
        alertPending = true;                        // keep trying on the next cycle
      }
    } else {
      unsigned long secsLeft = (REALERT_INTERVAL_MS - (millis() - lastAlertMillis)) / 1000UL;
      Serial.printf("-> Already alerted. Next repeat in ~%lus.\n", secsLeft);
    }
  }

  // --- return confirmation (retried until delivered) ---
  if (returnPending) {
    if (sendToAllCaregivers(String(PATIENT_LABEL) + " is back in the safe zone.")) {
      returnPending = false;
    }
  }
}

void checkBattery() {
  int16_t battMv = modem.getBattVoltage();
  if (battMv <= 0) return;                          // no reading available
  if (battMv <= LOW_BATTERY_MV && !lowBatteryAlerted) {
    if (sendToAllCaregivers(String(PATIENT_LABEL) + "'s tracker battery is low (" +
                            String(battMv / 1000.0, 2) + "V). Please charge soon.")) {
      lowBatteryAlerted = true;
    }
  } else if (battMv > LOW_BATTERY_MV + 200) {
    lowBatteryAlerted = false;                      // re-arm with hysteresis after charging
  }
}

// If the modem stops answering AT commands 3 checks in a row, restart the ESP32.
// Home is stored in flash, so a restart loses nothing.
void checkModemHealth() {
  if (modem.testAT(2000)) {
    modemFailCount = 0;
    return;
  }
  modemFailCount++;
  Serial.printf("Modem health check failed (%d/3)\n", modemFailCount);
  if (modemFailCount >= 3) {
    Serial.println(F("Modem unresponsive - restarting controller..."));
    delay(500);
    ESP.restart();
  }
}

void updateStatusLed() {
  if (!numbersOk) {
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  } else if (isOutsideZone) {
    digitalWrite(LED_PIN, (millis() / 200) % 2);
  } else {
    digitalWrite(LED_PIN, (millis() / 2000) % 2);
  }
}

// One status line every cycle, so the Serial Monitor never goes silent.
void printHeartbeat() {
  Serial.printf("[%lus] %s | home: %s | pending alert:%d return:%d sos:%d boot:%d | sms fails: %d\n",
                millis() / 1000UL, isOutsideZone ? "OUTSIDE" : "inside", homeIsSet ? "set" : "NOT SET",
                (int)alertPending, (int)returnPending, (int)sosPending, (int)bootMsgPending, (int)smsFailStreak);
}

// Optional laptop commands: t = test SMS, s = status, r = erase home.
void handleSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 't' || c == 'T') {
      Serial.println(F("Test SMS requested..."));
      sendToAllCaregivers(String(PATIENT_LABEL) + "'s tracker: test message OK.");
    } else if (c == 'l' || c == 'L') {
      Serial.println(F("Link test: one SMS without a link, then one with a link..."));
      sendToAllCaregivers("Link test 1 of 2: plain text, no link.");
      sendToAllCaregivers("Link test 2 of 2: with link https://maps.google.com/?q=23.0,72.0");
    } else if (c == 's' || c == 'S') {
      printHeartbeat();
      printNetworkSnapshot();
    } else if (c == 'r' || c == 'R') {
      prefs.putBool("homeSet", false);
      homeIsSet = false;
      isOutsideZone = false;
      outsideStreak = 0;
      alertPending = false;
      returnPending = false;
      lastGoodFixMillis = 0;
      Serial.println(F("Home erased. The next good GPS fix becomes the new home."));
    }
  }
}

// =============================================================================
//  7. SETUP / LOOP
// =============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);                      // LED off
  pinMode(SOS_BUTTON_PIN, INPUT_PULLUP);
  Serial.println(F("\n=== DementiaCare Safety Band - final firmware v3.3 ==="));
  Serial.println(DEMO_MODE ? F("Mode: DEMO (small zone, fast repeats)") : F("Mode: REAL DEPLOYMENT"));

  for (int i = 0; i < NUM_CAREGIVERS; i++) {
    if (validPhone(CAREGIVER_NUMBERS[i])) numbersOk = true;
  }
  if (!numbersOk) {
    Serial.println(F("!!! No valid caregiver number. Edit CAREGIVER_NUMBERS (format +91XXXXXXXXXX) and re-upload."));
  }

  // Hold the SOS button 3 s at power-up to erase the saved home location.
  bool resetHome = false;
  if (digitalRead(SOS_BUTTON_PIN) == LOW) {
    Serial.println(F("SOS held at boot - keep holding to reset home..."));
    unsigned long holdStart = millis();
    while (digitalRead(SOS_BUTTON_PIN) == LOW) {
      if (millis() - holdStart > 3000UL) { resetHome = true; break; }
    }
  }

  xTaskCreate(sosTask, "sos", 2048, nullptr, 1, nullptr);   // from here on SOS presses are never missed

  // Modem power-on. The PWRKEY pulse TOGGLES the modem, and an ESP32-only reset (Serial Monitor,
  // upload, unplugging USB) leaves the modem running - so pulse ONLY if it does not answer already.
  SerialAT.begin(9600, SERIAL_8N1, PIN_RX, PIN_TX);
  uint32_t baud = autoBaud();
  if (baud != 0) {
    Serial.println(F("Modem already awake - NOT pulsing PWRKEY (that would switch it off)."));
  } else {
    for (int pulse = 0; pulse < 2 && baud == 0; pulse++) {   // 2nd pulse only rescues a hung modem
      Serial.println(F("Pulsing modem PWRKEY..."));
      modemPowerOn();
      delay(3000);
      for (int attempt = 0; attempt < 3 && baud == 0; attempt++) {
        if (attempt > 0) {
          Serial.println(F("No response yet - retrying baud detection..."));
          delay(2000);
        }
        baud = autoBaud();
      }
    }
  }
  if (baud == 0) {
    Serial.println(F("Modem baud: NOT DETECTED - check battery/power switch. Will self-restart."));
  } else {
    Serial.print(F("Modem baud: "));
    Serial.println(baud);
  }

  Serial.println(F("Initializing modem..."));
  if (!modem.restart()) {
    Serial.println(F("restart() failed, trying init()..."));
    modem.init();
  }
  Serial.print(F("Modem: "));
  Serial.println(modem.getModemInfo());

  Serial.println(F("Waiting for network..."));
  if (modem.waitForNetwork(60000L)) {
    Serial.print(F("Network OK. Operator: "));
    Serial.println(modem.getOperator());
  } else {
    Serial.println(F("Not registered yet - SMS will be retried automatically."));
  }

  Serial.println("Start-up report: " + bootDiag());
  Serial.println(F("Enabling GPS (antenna power + GNSS)..."));
  enableGps();                                      // lesson 3: power the active GPS antenna

  prefs.begin("dband", false);
  if (resetHome || FORGET_HOME_ON_BOOT) {
    Serial.println(resetHome ? F("Home reset requested - erasing saved home.")
                             : F("DEMO_MODE: forgetting the old home - a new one is learned now."));
    prefs.putBool("homeSet", false);
  }

  if (prefs.getBool("homeSet", false)) {
    homeLat = prefs.getFloat("homeLat", 0);
    homeLon = prefs.getFloat("homeLon", 0);
    homeIsSet = true;
    lastGoodLat = homeLat;
    lastGoodLon = homeLon;
    lastGoodFixMillis = millis();
    Serial.println("Loaded saved home: " + buildMapsLink(homeLat, homeLon));
  } else {
    Serial.println(F("No home saved. Waiting for a good GPS fix (stand at home, open sky). SOS works meanwhile..."));
    unsigned long start = millis();
    while (millis() - start < HOME_WAIT_MS) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      if (readGps(homeLat, homeLon, MIN_SATS_HOME)) { homeIsSet = true; break; }
      for (int i = 0; i < 20; i++) {                // 2 s, but the SOS button stays live
        checkSosButton();
        servicePendingSos(false);
        delay(100);
      }
      Serial.print(".");
    }
    Serial.println();
    if (homeIsSet) {
      prefs.putFloat("homeLat", homeLat);
      prefs.putFloat("homeLon", homeLon);
      prefs.putBool("homeSet", true);
      lastGoodLat = homeLat;
      lastGoodLon = homeLon;
      lastGoodFixMillis = millis();
      Serial.println("Home set: " + buildMapsLink(homeLat, homeLon));
    } else {
      Serial.println(F("No good fix yet - will keep trying in the background (no false alerts meanwhile)."));
    }
  }
  digitalWrite(LED_PIN, HIGH);

  serviceBootMessage();
  lastCheckMillis = millis();
  lastHealthMillis = millis();
  Serial.println(F("=== Setup complete. Monitoring. (Serial commands: t = test SMS, l = link test, s = status, r = reset home) ===\n"));
}

void loop() {
  checkSosButton();
  handleSerialCommands();

  unsigned long now = millis();
  if (now - lastCheckMillis >= CHECK_INTERVAL_MS) {
    lastCheckMillis = now;
    printHeartbeat();
    servicePendingSos(false);                       // SOS outranks everything else
    if (homeIsSet) {
      performGeofenceCheck();                       // alerts next: nothing may starve them
    } else {
      tryAcquireHomeIfNeeded();
    }
    serviceBootMessage();
    checkBattery();
    if (smsFailStreak >= RECOVER_AFTER_FAILS && (millis() - lastRecoveryMillis) > 300000UL) {
      recoverModem();
    }
  }
  if (now - lastHealthMillis >= 60000UL) {
    lastHealthMillis = now;
    checkModemHealth();
  }
  updateStatusLed();
}
