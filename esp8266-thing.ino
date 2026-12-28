/*
 * ESP8266 Thing
 *
 * Firmware for the LOLIN (WEMOS) D1 mini / ESP8266 platform.
 *
 * Provides sensor acquisition, observation processing, and two
 * independent communication mechanisms:
 *
 *   1. HTTPS message submission
 *      Constructs structured Thing messages and submits them to a
 *      remote snapshotting service for processing and preservation.
 *
 *   2. Periodic UDP broadcasting
 *      Broadcasts structured NMEA 0183 sentences at a configured
 *      repeat interval, making current observations available to
 *      other systems on the local network.
 *
 * The HTTPS and UDP paths operate independently. Local telemetry
 * broadcasting does not depend on the remote snapshotting service.
 *
 * Optional functionality includes Wi-Fi provisioning and recovery,
 * sensor-specific support, RS232 communication, location data,
 * session authentication, and Curve25519 key exchange.
 *
 * Server-side processing:
 *   https://github.com/nrwtaylor/stack-agent-thing
 *
 * Whitefox API documentation:
 *   https://stackr.ca/api/whitefox/docs
 *
 * Hardware:
 *   Tested with the LOLIN (WEMOS) D1 mini.
 *   Other ESP8266 boards are currently unverified.
 *
 * Configuration:
 *   See settings.h for compile-time feature selection and
 *   communication settings.
 *
 * Philosophy:
 *   Observe, communicate, preserve.
 *   Prefer open, non-proprietary, extensible interfaces and
 *   interoperable data formats.
 *
 */

#include <EEPROM.h>

#include <Crypto.h>
#include <Curve25519.h>
#include <SHA256.h>

#include "settings.h"

#define EEPROM_SIZE 512
#define JWT_SECRET_ADDR 0
#define JWT_SECRET_MAX_LEN 64
#define REG_TOKEN_ADDR 65
#define REG_TOKEN_MAX_LEN 65


// Forward declarations
String generateJWT();
void saveJWTSecret();
void loadJWTSecret();




#define SENSOR_HTTPS_PUSH 0
#define SENSOR_UDP_BROADCAST 1

#define USE_WIFISCAN 0

// 1 SHT
// 2 DALLAS

#define SENSOR_TYPE 2

#define USE_SESSION_TOKEN 0  // Enable server-issued session tokens (0 = use self-signed JWT only)
#define USE_DH_KEY_EXCHANGE 0



#if SENSOR_TYPE == 0
// no sensors
#elif SENSOR_TYPE == 1
#define USE_SHT3X_SENSOR 1
#define USE_DALLAS_SENSOR 0
#define USE_WIRE 1
#elif SENSOR_TYPE == 2
#define USE_SHT3X_SENSOR 0
#define USE_DALLAS_SENSOR 1
#define USE_WIRE 0
#elif SENSOR_TYPE == 3
#define USE_SHT3X_SENSOR 0
#define USE_DALLAS_SENSOR 0
#define USE_BME680_SENSOR 1
#define USE_WIRE 0



#else

#define USE_SHT3X_SENSOR 0
#define USE_DALLAS_SENSOR 0
#define USE_BME680_SENSOR 0
#define USE_WIRE 0

#endif

#define TEMPERATURE_PRECISION 12 // High resolution


#define DOUBLERESETDETECTOR_DEBUG       true  //false

#include <ESP_DoubleResetDetector.h>      //https://github.com/khoih-prog/ESP_DoubleResetDetector

// Number of seconds after reset during which a
// subseqent reset will be considered a double reset.
#define DRD_TIMEOUT 10

// RTC Memory Address for the DoubleResetDetector to use
#define DRD_ADDRESS 0

//DoubleResetDetector drd(DRD_TIMEOUT, DRD_ADDRESS);
DoubleResetDetector* drd;//////



#include <ArduinoJson.h>
#include <ESP8266WiFi.h>
#include <WiFiManager.h>
#include "ThingManager.h"  // Memory-safe data manager

enum DebugLevel {
  DEBUG_NONE = 0,      // Production
  DEBUG_ERROR = 1,     // Critical issues only
  DEBUG_INFO = 2,      // Normal operations
  DEBUG_VERBOSE = 3    // Everything including memory
};

DebugLevel debugLevel = DEBUG_VERBOSE;  // Change to DEBUG_NONE for production

#define USE_RS232 0
#define USE_TRANSDUCERS 0

#if USE_RS232
#define RX_PIN 14  // GPIO14 (D5)
#define TX_PIN 12  // GPIO12 (D6)
#include <SoftwareSerial.h>
SoftwareSerial RS232(RX_PIN, TX_PIN);
#endif

// Turn off to stop GPS parsing
#define USE_LOCATION 0

bool clocktimeFlag = false;
bool buttonFlag = false;

#include <OneButtonTiny.h>
#include <ESP8266TrueRandom.h>
#include <Blinkenlight.h>

bool oneWireInitialized = false;
#define MAX_TEMP_SENSORS 4

#if (USE_DALLAS_SENSOR)
#include <OneWire.h>
#include <DallasTemperature.h>
#define ONE_WIRE_BUS 0
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
#endif



#if USE_SESSION_TOKEN
// Session token management
char sessionToken[512] = "";  // Server-issued JWT token
unsigned long sessionTokenExpiry = 0;  // Expiry time in millis()
bool isAuthenticated = false;
const unsigned long TOKEN_REFRESH_BUFFER = 1800000;  // 30 minutes in ms
int authRetryCount = 0;
const int MAX_AUTH_RETRIES = 3;
unsigned long lastAuthAttempt = 0;
const unsigned long AUTH_RETRY_DELAY = 10000;  // 10 seconds between retries
#endif

char tempSensorIds[MAX_TEMP_SENSORS][5];
uint8_t numTempSensors = 0;

bool switchFlag = false;
bool wifiFlag = false;
bool bmeFlag = false;
bool outputState = false;

#if USE_BME680_SENSOR
//#if (bmeFlag)
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#define SEALEVELPRESSURE_HPA (1013.25)
Adafruit_BME680 bme;
#endif

#include <WiFiClientSecure.h>

// ============================================================================
// REFACTORED: Replace all global JsonDocuments with ThingManager
// ============================================================================

ThingManager thingMgr;  // NEW: Single data manager

// Keep these - they're for receiving data from server
StaticJsonDocument<200> stack;
StaticJsonDocument<400> thingReport;

ADC_MODE(ADC_VCC);

unsigned int localPort = 10110;
char packetBuffer[UDP_TX_PACKET_MAX_SIZE + 1];
char jsonStringBuffer[4096];  // For serialization

byte uuidNumber[16];
//String uuidStr;
String nuuidStr;
String capitalizedNuuid;

float requestedSignalValue;

#define PIN_INPUT D8
#define PIN_SIGNAL 15

//char *nameThingWiFiAP = "ThingXXXX";
char nameThingWiFiAP[16] = "ThingXXXX";

//bool portalFlag = false;

#if (USE_WIRE)
#include <Wire.h>
#endif

#include <WiFiUdp.h>
WiFiUDP udp;

OneButtonTiny button(PIN_INPUT, false, false);

#if USE_SHT3X_SENSOR
#include <Adafruit_Sensor.h>
#include "SHTSensor.h"
SHTSensor sht;
#endif



// Around line 130 (after USE_SESSION_TOKEN variables, before other globals)
#if USE_DH_KEY_EXCHANGE

// Update your global variables (replace the BearSSL ones)
uint8_t dhPrivateKey[32];  // Curve25519 uses 32-byte keys
uint8_t dhPublicKey[32];   // Not 65 like P-256

bool dhSecretEstablished = false;
unsigned long dhExchangeTime = 0;
#endif


// In your globals section (top of file)
enum DHState {
  DH_IDLE,           // Not needed or already done
  DH_PENDING,        // Waiting for prerequisites (WiFi, time, etc.)
  DH_START,          // Ready to start
  DH_INPROGRESS,     // Currently exchanging
  DH_COMPLETE,       // Successfully completed
  DH_FAILED          // Failed, may retry
};

DHState dhState = DH_IDLE;
unsigned long dhRetryTimer = 0;
const unsigned long DH_RETRY_INTERVAL = 60000; // Retry after 60 seconds if failed

// Near top with other timing variables
unsigned long wifiDisconnectedSince = 0;
const unsigned long WIFI_REBOOT_TIMEOUT = 3600000; // 1 hour in ms

int amp0DischargingCount = 0;
int amp0ChargingCount = 0;

String signalMode;
float signalRule;
float responseRule;
float priorResponse;

bool isAlarm = false;
bool udpErrorConsoleFlag = true;
bool udpLogConsoleFlag = true;
bool logConsoleFlag = true;
bool alrLogConsoleFlag = true;

bool solarFlag = false;
bool thingFlag = true; // determines if the thing is reported?
bool alrFlag = false;
bool priorAlrFlag = true;
bool timeFlag = false;
bool whitefoxFlag = true;
bool oneWireFlag = false;
bool adsFlag = false;
boolean udpFlag = true;

boolean xdrFlag = true;
boolean transducersFlag = true; /// true // I think this listens to transducers on 10110 and builds a thingReport on the Thing

bool signalFlag = false;
bool gpsFlag = false;
bool priorAckFlag = false;

char sensorAlpha = 'J';
char tmpId[5];
char hmdId[5];

char rssiId[5];
char signalId[5];
char responseId[5];

// Some flags here to define what gets reported.

bool temperatureFlag = true;
bool humidityFlag = true;
bool wifiScanFlag = false;
bool broadcastNMEAFlag = true;
bool broadcastXDRFlag = true;

int startTimeNMEA = 0;
int startTimeXDR[4];
int elapsedTimeLoop = 0;
int startLoopTime = 0;

bool debugThing = false;
bool ackFlag = false;
bool editFlag = false;
bool selectFlag = false;
bool scrollFlag = false;
boolean firstLoopFlag = true;

unsigned long lastWifiCheckTime = 0;
const unsigned long wifiCheckInterval = 5000; // Check every 5 seconds
const unsigned long wifiCheckIntervalFast = 1000;  // When disconnected

char jwtSecret[JWT_SECRET_MAX_LEN] = "";

char registrationToken[65] = "";
char registrationTokenInput[65] = "";

WiFiManagerParameter custom_registration_token("reg_token", "Registration Token", registrationTokenInput, 65);

WiFiManager wifiManager;

IPAddress dns(8, 8, 8, 8);
IPAddress ipBroadCast(192, 168, 10, 255);
unsigned int udpRemotePort = 10110;

int startTimeBMESensorRead = micros();

const char *sensorLetter = "W";

float sensorBMEReadFrequency = 1.0 / 5;
float sensorSHTReadFrequency = 5.0;
float sensorOneWireReadFrequency = 1.0 / 5.0;
float thingFrequency = 0.2;
float wifiReadFrequency = 1.0 / 60;

float coulombMomemtum = 0.0;
float coulombTracker = 0.0;
float coulombExponentialMovingAverage = 0.0;
float priorCoulomb = 0.0;
float deltaCoulomb = 0.0;
int coulombN = 10;
bool coulombStartFlag = true;

float vlt0ExponentialMovingAverage = 0.0;
float priorVlt0 = 0.0;
float deltaVlt0 = 0.0;
int vlt0N = 10;
bool vlt0StartFlag = true;

float amp0ExponentialMovingAverage = 0.0;
float priorAmp0 = 0.0;
float deltaAmp0 = 0.0;
int amp0N = 10;
bool amp0StartFlag = true;

float RSSIReadFrequency = 1.0;
float xdrReadFrequency = 10.0;
float signalFrequency = 10.0;
float alrReadFrequency = 5.0;
float gpsReadFrequency = 1.0;

double requested_poll_interval = 120000;
double minimum_poll_interval = 10000;
float whitefoxFrequency = 1.0 / (requested_poll_interval / 1000.0);

boolean sensorReadFlag = false;

int elapsedTimeSensorRead = 0;
int elapsedTimeWiFiRead = 0;
int elapsedTimeXDRRead = 0;

unsigned long endTime = 0;
unsigned long endSHTTime = 0;
unsigned long endOneWireTime = 0;
unsigned long endWhitefoxTime = 0;
unsigned long endWiFiTime = 0;
unsigned long endXDRTime = 0;
unsigned long endSignalTime = 0;
unsigned long endThingTime = 0;
unsigned long endALRTime = 0;
unsigned long endWifiTime = 0;
unsigned long endRSSITime = 0;
unsigned long endGPSTime = 0;

unsigned long startALRTime = 0;
unsigned long autoAcknowledgeDuration = 2000;
unsigned long startSignalOnTime = 0;
unsigned long startSignalOffTime = 0;
unsigned long gpsAt = 0;

// Add a helper function to trigger re-provisioning if needed
void triggerDHExchange() {
#if USE_DH_KEY_EXCHANGE
  if (dhState == DH_COMPLETE || dhState == DH_IDLE) {
    Serial.println(F("Re-provisioning requested"));
    dhState = DH_PENDING;
  }
#endif
}

// Add a function to check if provisioned
bool isProvisioned() {
#if USE_DH_KEY_EXCHANGE
  return (dhState == DH_COMPLETE);
#else
  return true; // If DH not compiled in, consider always provisioned
#endif
}

#if USE_DH_KEY_EXCHANGE

// Add these helper functions before postURL6()

#include <bearssl/bearssl_hash.h>
#include <bearssl/bearssl_hmac.h>
// Base64 URL encoding (JWT uses URL-safe base64)
String base64UrlEncode(const uint8_t* input, size_t length) {
  const char* base64_chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  String encoded = "";

  int i = 0;
  uint8_t char_array_3[3];
  uint8_t char_array_4[4];

  while (length--) {
    char_array_3[i++] = *(input++);
    if (i == 3) {
      char_array_4[0] = (char_array_3[0] & 0xfc) >> 2;
      char_array_4[1] = ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
      char_array_4[2] = ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);
      char_array_4[3] = char_array_3[2] & 0x3f;

      for (i = 0; i < 4; i++)
        encoded += base64_chars[char_array_4[i]];
      i = 0;
    }
  }

  if (i) {
    for (int j = i; j < 3; j++)
      char_array_3[j] = '\0';

    char_array_4[0] = (char_array_3[0] & 0xfc) >> 2;
    char_array_4[1] = ((char_array_3[0] & 0x03) << 4) + ((char_array_3[1] & 0xf0) >> 4);
    char_array_4[2] = ((char_array_3[1] & 0x0f) << 2) + ((char_array_3[2] & 0xc0) >> 6);

    for (int j = 0; j < i + 1; j++)
      encoded += base64_chars[char_array_4[j]];
  }

  // Convert to URL-safe base64 (replace + with -, / with _, remove =)
  encoded.replace('+', '-');
  encoded.replace('/', '_');
  while (encoded.endsWith("=")) {
    encoded.remove(encoded.length() - 1);
  }

  return encoded;
}


size_t base64Decode(const char* input, uint8_t* output, size_t outputSize) {
  const char* base64_chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  size_t inputLen = strlen(input);
  size_t outputLen = 0;
  uint32_t buffer = 0;
  int bitsCollected = 0;

  for (size_t i = 0; i < inputLen; i++) {
    char c = input[i];

    // Handle URL-safe base64 (used by base64UrlEncode)
    if (c == '-') c = '+';
    if (c == '_') c = '/';

    if (c == '=' || c == '\0') break;

    const char* pos = strchr(base64_chars, c);
    if (!pos) continue;

    buffer = (buffer << 6) | (pos - base64_chars);
    bitsCollected += 6;

    if (bitsCollected >= 8) {
      bitsCollected -= 8;
      if (outputLen < outputSize) {
        output[outputLen++] = (uint8_t)((buffer >> bitsCollected) & 0xFF);
      }
    }
  }

  return outputLen;
}


bool performDHExchange(const char* host) {
  Serial.println(F("========================================"));
  Serial.println(F("Performing Curve25519 key exchange"));
  Serial.println(F("========================================"));

  // Check if we have a registration token
  if (strlen(registrationToken) == 0) {
    Serial.println(F("ERROR: No registration token available"));
    Serial.println(F("Please configure via WiFi portal"));
    dhState = DH_FAILED;
    dhRetryTimer = millis();
    return false;
  }

  // Check if we already have a working secret
  bool hasExistingSecret = (strlen(jwtSecret) > 0);
  char backupSecret[JWT_SECRET_MAX_LEN] = "";

  if (hasExistingSecret) {
    strcpy(backupSecret, jwtSecret);
    Serial.println(F("Existing secret found - will validate new secret before replacing"));
  }

  yield();

  // Generate random private key using ESP8266's hardware RNG
  for (int i = 0; i < 32; i++) {
    dhPrivateKey[i] = (uint8_t)RANDOM_REG32;
  }

  yield();

  // Generate public key from private key
  Curve25519::eval(dhPublicKey, dhPrivateKey, 0);

  yield();

  Serial.println(F("Device Curve25519 keypair generated (32 bytes)"));

  // Allocate client on heap
  BearSSL::WiFiClientSecure *bear = new BearSSL::WiFiClientSecure();
  if (!bear) {
    Serial.println(F("Failed to allocate client"));
    return false;
  }

  yield();

  bear->setBufferSizes(1024, 1024);
  bear->setInsecure();

  yield();

  Serial.print(F("Connecting to "));
  Serial.println(host);

  if (!bear->connect(host, 443)) {
    Serial.println(F("Connection failed"));
    delete bear;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - connection failed"));
    }
    return false;
  }

  yield();

  // Build request
  DynamicJsonDocument *dhDoc = new DynamicJsonDocument(512);
  if (!dhDoc) {
    Serial.println(F("JSON doc allocation failed"));
    bear->stop();
    delete bear;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
    }
    return false;
  }

  (*dhDoc)["deviceId"] = uuidStr;
  (*dhDoc)["publicKey"] = base64UrlEncode(dhPublicKey, 32);
  (*dhDoc)["keyType"] = "curve25519";

  // include registration token
  (*dhDoc)["registrationToken"] = registrationToken;

  Serial.print(F("Using registration token: "));
  Serial.println(registrationToken);

  String dhBody;
  serializeJson(*dhDoc, dhBody);
  delete dhDoc;

  yield();

  // Send POST request
  bear->print(F("POST ") SERVER_PROVISION_PATH " HTTP/1.1\r\n");
  bear->print(F("Host: "));
  bear->println(host);
  bear->print(F("Content-Type: application/json\r\n"));
  bear->print(F("Content-Length: "));
  bear->println(dhBody.length());
  bear->println();
  bear->print(dhBody);

  yield();

  // Wait for response
  uint32_t timeout = millis();
  while (!bear->available() && (millis() - timeout) < 10000) {
    yield();
    delay(10);
  }

  if (!bear->available()) {
    Serial.println(F("Timeout waiting for response"));
    bear->stop();
    delete bear;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - timeout"));
    }
    return false;
  }

  yield();

  // Parse response headers
  int statusCode = -1;
  while (bear->available()) {
    String line = bear->readStringUntil('\n');
    line.trim();

    if (line.startsWith(F("HTTP/1."))) {
      statusCode = line.substring(9, 12).toInt();
    }
    if (line.length() == 0) break;

    yield();
  }

  if (statusCode != 200) {
    Serial.print(F("Server returned status: "));
    Serial.println(statusCode);
    bear->stop();
    delete bear;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - server rejected registration token"));
    }

    // clear invalid token
    if (statusCode == 401 || statusCode == 403) {
      Serial.println(F("Invalid or expired registration token"));
      memset(registrationToken, 0, sizeof(registrationToken));
    }

    return false;
  }

  yield();

  // Parse JSON response
  DynamicJsonDocument *responseDoc = new DynamicJsonDocument(512);
  if (!responseDoc) {
    Serial.println(F("Response doc allocation failed"));
    bear->stop();
    delete bear;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
    }
    return false;
  }

  DeserializationError error = deserializeJson(*responseDoc, *bear);

  bear->stop();
  delete bear;
  bear = nullptr;

  yield();

  if (error) {
    Serial.print(F("JSON parse error: "));
    Serial.println(error.c_str());
    delete responseDoc;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - parse error"));
    }
    return false;
  }

  const char* serverPubKeyB64 = (*responseDoc)["publicKey"];
  if (!serverPubKeyB64) {
    Serial.println(F("No server public key in response"));
    delete responseDoc;

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - no server key"));
    }
    return false;
  }

  Serial.print(F("Server public key (base64): "));
  Serial.println(serverPubKeyB64);

  // Decode server's public key (32 bytes for Curve25519)
  uint8_t serverPublicKey[32];
  size_t serverPubKeyLen = base64Decode(serverPubKeyB64, serverPublicKey, sizeof(serverPublicKey));

  delete responseDoc;
  responseDoc = nullptr;

  yield();

  if (serverPubKeyLen != 32) {
    Serial.print(F("Invalid server public key length: "));
    Serial.println(serverPubKeyLen);

    if (hasExistingSecret) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("Keeping existing secret - invalid key length"));
    }
    return false;
  }

  Serial.println(F("Server public key decoded (32 bytes)"));

  yield();
  ESP.wdtFeed();

  // Compute shared secret using Curve25519
  uint8_t sharedSecret[32];

  Serial.println(F("Computing shared secret..."));
  Curve25519::eval(sharedSecret, dhPrivateKey, serverPublicKey);

  yield();
  ESP.wdtFeed();

  Serial.println(F("Shared secret computed (32 bytes)"));

  // Derive JWT secret using SHA-256
  SHA256 sha256;
  uint8_t derivedSecret[32];

  sha256.reset();
  sha256.update(sharedSecret, 32);
  sha256.finalize(derivedSecret, 32);

  yield();

  // Convert to hex string for NEW JWT secret (64 hex characters)
  char newSecret[JWT_SECRET_MAX_LEN];
  for (int i = 0; i < 32; i++) {
    sprintf(newSecret + (i * 2), "%02x", derivedSecret[i]);
  }
  newSecret[64] = '\0';

  Serial.print(F("JWT secret derived (first 16 chars): "));
  Serial.write((const uint8_t*)newSecret, 16);
  Serial.println(F("..."));

  yield();

  // Clear sensitive data from memory
  memset(sharedSecret, 0, sizeof(sharedSecret));
  memset(derivedSecret, 0, sizeof(derivedSecret));

  // CRITICAL: Validate new secret before saving
  if (hasExistingSecret) {
    Serial.println(F("Validating new secret before replacing existing..."));

    strcpy(jwtSecret, newSecret);
    String testJWT = generateJWT();

    yield();

    if (testJWT.length() == 0) {
      strcpy(jwtSecret, backupSecret);
      Serial.println(F("========================================"));
      Serial.println(F("NEW SECRET JWT GENERATION FAILED"));
      Serial.println(F("Keeping original working secret"));
      Serial.println(F("Device NOT bricked"));
      Serial.println(F("========================================"));
      return false;
    }

    Serial.println(F("New secret can generate valid JWT"));
    Serial.println(F("Will validate on next POST to server"));
  } else {
    strcpy(jwtSecret, newSecret);
  }

  // Save to EEPROM
  saveJWTSecret();

  // ✅Clear the registration token (one-time use)
  //  memset(registrationToken, 0, sizeof(registrationToken));
  //  Serial.println(F("Registration token cleared (one-time use)"));
  Serial.println(F("Registration token kept for retry if needed"));

  dhSecretEstablished = true;
  dhExchangeTime = millis();

  Serial.println(F("========================================"));
  Serial.println(F("Curve25519 key exchange complete!"));
  Serial.println(F("JWT secret derived and saved"));
  Serial.println(F("========================================"));

  return true;
}




#endif















String capitalizeString(const String& inputString) {
  String capitalizedText = inputString;
  for (char& c : capitalizedText) {
    c = toupper(c);
  }
  return capitalizedText;
}

void tempThingId() {
  bool generateUuid = false;
  if (generateUuid) {
    ESP8266TrueRandom.uuid(uuidNumber);
    uuidStr = ESP8266TrueRandom.uuidToString(uuidNumber);
  }
  Serial.println("uuidStr");
  Serial.println(uuidStr);

  nuuidStr = uuidStr.substring(0, 4);
  capitalizedNuuid = capitalizeString(nuuidStr);

  strcpy(nameThingWiFiAP, "Thing");
  strcat(nameThingWiFiAP, capitalizedNuuid.c_str());

  // NEW: Initialize ThingManager with UUID
  thingMgr.setUuid(uuidStr);
  thingMgr.setNuuid(nuuidStr);
}















void getSignal() {
  if (signalMode == "mirror") {
    Serial.println("getSignal signalMode mirror");
    Serial.println("getSignal requestedSignalValue");
    Serial.println(requestedSignalValue);
    signalRule = requestedSignalValue;
  } else {
    // Check ROLL
    float roll;
    if (thingMgr.getTransducer("ROLL", roll)) {
      if ((roll < -20.0) || (roll > 20.0)) {
        setAlarm(600, "NOT OK");
      } else {
        forgetAlarm(600);
      }
    }

    // Check magnetometer
    float mx, my, mz;
    if (thingMgr.hasTransducer("MAGX") &&
        thingMgr.hasTransducer("MAGY") &&
        thingMgr.hasTransducer("MAGZ")) {
      thingMgr.getTransducer("MAGX", mx);
      thingMgr.getTransducer("MAGY", my);
      thingMgr.getTransducer("MAGZ", mz);

      float m = sqrt(mx * mx + my * my + mz * mz);

      Serial.print("MAG");
      Serial.print(m);
      Serial.println("");

      if (m > 1000.0) {
        setAlarm(705, "NOT OK");
      } else if (m < 900) {
        forgetAlarm(705);
      }
    }

    // Check gas sensors
    float ga = 0, gb = 0, ge = 0;
    bool hasGas = false;
    if (thingMgr.getTransducer("GASA", ga)) hasGas = true;
    if (thingMgr.getTransducer("GASB", gb)) hasGas = true;
    if (thingMgr.getTransducer("GASE", ge)) hasGas = true;

    if (hasGas) {
      Serial.print("gas a "); Serial.print(ga);
      Serial.print(" gas b "); Serial.print(gb);
      Serial.print(" gas e "); Serial.println(ge);

      if ((ga > 1000.0) || (gb > 1000.0) || (ge > 1000.0)) {
        setAlarm(805, "NOT OK");
      } else if ((ga < 900.0) && (gb < 900.0) && (ge < 900.0)) {
        forgetAlarm(805);
      }
    }

    // Check coulomb counter
    float c;
    if (thingMgr.getTransducer("CLB0", c)) {
      Serial.print("CLB0 "); Serial.print(c);

      if (coulombStartFlag) {
        deltaCoulomb = 0;
        coulombStartFlag = false;
      } else {
        deltaCoulomb = c - priorCoulomb;
      }

      Serial.print(" delta coulomb "); Serial.print(deltaCoulomb);
      priorCoulomb = c;

      if (deltaCoulomb != 0) {
        coulombExponentialMovingAverage -= coulombExponentialMovingAverage / coulombN;
        coulombExponentialMovingAverage += deltaCoulomb / coulombN;
      }

      Serial.print(" coulomb EMA ");
      Serial.println(coulombExponentialMovingAverage);
    }

    // Check voltage VLT0
    float vlt0;
    if (thingMgr.getTransducer("VLT0", vlt0)) {
      Serial.print("VLT0 "); Serial.print(vlt0);

      vlt0ExponentialMovingAverage -= vlt0ExponentialMovingAverage / vlt0N;

      if (vlt0StartFlag) {
        vlt0ExponentialMovingAverage = vlt0;
        vlt0StartFlag = false;
      }

      priorVlt0 = vlt0;
      vlt0ExponentialMovingAverage += vlt0 / vlt0N;

      Serial.print(" vlt0 EMA ");
      Serial.println(vlt0ExponentialMovingAverage);
    }

    // Check current AMP0
    float amp0;
    if (thingMgr.getTransducer("AMP0", amp0)) {
      Serial.print("AMP0 "); Serial.print(amp0);

      amp0ExponentialMovingAverage -= amp0ExponentialMovingAverage / amp0N;

      if (amp0StartFlag) {
        amp0ExponentialMovingAverage = amp0;
        amp0StartFlag = false;
      }

      priorAmp0 = amp0;
      amp0ExponentialMovingAverage += amp0 / amp0N;

      Serial.print(" amp0 EMA ");
      Serial.println(amp0ExponentialMovingAverage);
    }

    // Battery monitoring logic
    if (thingMgr.hasTransducer("AMP0") && thingMgr.hasTransducer("VLT0")) {
      float amp, vlt;
      thingMgr.getTransducer("AMP0", amp);
      thingMgr.getTransducer("VLT0", vlt);

      Serial.print("AMP0 "); Serial.print(amp);
      Serial.print(" VLT0 "); Serial.print(vlt);
      Serial.print(" charging count "); Serial.print(amp0ChargingCount);
      Serial.print(" discharging count "); Serial.println(amp0DischargingCount);

      if (amp < -1.0) {
        amp0ChargingCount += 1;
        if (amp0ChargingCount > 10) {
          amp0DischargingCount = 0;
          setAlarm(250, "NOT OK");
        }
      } else if (amp > 0.0 && vlt < 12.6) {
        amp0ChargingCount = 0;
        amp0DischargingCount += 1;
        if (amp0DischargingCount > 10) {
          amp0DischargingCount = 0;
          forgetAlarm(250);
        }
      }

      if (amp0ExponentialMovingAverage > 2.0 && vlt0ExponentialMovingAverage < 12.6) {
        setAlarm(260, "NOT OK");
      } else if (amp0ExponentialMovingAverage < 1.75) {
        forgetAlarm(260);
      }
    }

    // 205 - Shore power OR alternator engine power
    if (thingMgr.hasTransducer("VLT0") && thingMgr.hasTransducer("AMP0")) {
      if (vlt0ExponentialMovingAverage < 13.6 && amp0ExponentialMovingAverage > -2.0) {
        setAlarm(205, "NOT OK");
      } else if ((vlt0ExponentialMovingAverage >= 13.8) && (amp0ExponentialMovingAverage < 0.0)) {
        forgetAlarm(205);
      }
    }

    // 210 - High voltage level
    float vlt0_raw;
    if (thingMgr.getTransducer("VLT0", vlt0_raw)) {
      if (vlt0_raw >= 13.9) {
        setAlarm(210, "NOT OK");
      } else if (vlt0_raw < 13.7) {
        forgetAlarm(210);
      }
    }

    // 215 - Very Low voltage level
    if (thingMgr.getTransducer("VLT0", vlt0_raw)) {
      if (vlt0_raw < 11.5) {
        setAlarm(215, "NOT OK");
      } else if (vlt0_raw >= 11.7) {
        forgetAlarm(215);
      }
    }

    // 270 - Start Low voltage level
    float vlt1;
    if (thingMgr.getTransducer("VLT1", vlt1)) {
      if (vlt1 < 12.5) {
        setAlarm(270, "NOT OK");
      } else if (vlt1 >= 12.6) {
        forgetAlarm(270);
      }
    }

    // 225 Critically high voltage
    if (thingMgr.getTransducer("VLT0", vlt0_raw)) {
      if (vlt0_raw > 15.1) {
        setAlarm(225, "NOT OK");
      } else if (vlt0_raw < 14.8) {
        forgetAlarm(225);
      }
    }
  }

  // Store signal data in ThingManager
  thingMgr.setSignal(requestedSignalValue, signalMode, responseRule);
}

void checkString(char * p) {
  if (p == NULL) {
    Serial.println("NULL");
    return;
  }
  if (*p == '\0')
    Serial.println("Empty string!");
  else {
    Serial.print("String: \"");
    Serial.print(p);
    Serial.println("\"");
  }
}

void forgetAlarm(int errorCode) {
  setAlarm(errorCode, "OK");
}

void consoleAlarm(const char* errorCodeText, const char* currentState, const char* errorState) {
  Serial.print("consoleAlarm alarm number ");
  Serial.println(errorCodeText);
  Serial.print(currentState);
  Serial.print(" > ");
  Serial.println(errorState);
}

void setAlarm(int errorCode, const char* errorState) {
  char errorCodeText[4];
  sprintf(errorCodeText, "%03d", errorCode);

  char currentState[12];
  bool hasExisting = thingMgr.getAlarm(errorCode, currentState, sizeof(currentState));

  if (hasExisting) {
    if (strcmp(currentState, errorState) == 0) {
      return;
    }

    if ((strcmp(currentState, "NOT OK") == 0) && (strcmp(errorState, "NOT OK ACK") == 0)) {
      thingMgr.setAlarm(errorCode, "NOT OK ACK");
      consoleAlarm(errorCodeText, currentState, errorState);
      return;
    }

    if ((strcmp(currentState, "NOT OK") == 0) && (strcmp(errorState, "OK") == 0)) {
      thingMgr.setAlarm(errorCode, "OK");
      consoleAlarm(errorCodeText, currentState, errorState);
      return;
    }

    if ((strcmp(currentState, "NOT OK ACK") == 0) && (strcmp(errorState, "OK") == 0)) {
      thingMgr.setAlarm(errorCode, "OK");
      consoleAlarm(errorCodeText, currentState, errorState);
      return;
    }

    if ((strcmp(currentState, "OK") == 0) && (strcmp(errorState, "NOT OK") == 0)) {
      thingMgr.setAlarm(errorCode, "NOT OK");
      consoleAlarm(errorCodeText, currentState, errorState);
      startALRTime = millis();
      return;
    }

    return;
  }

  Serial.print("getSignal errorCodeText NO EXISTING KEY ");
  Serial.println(errorCodeText);
  Serial.print(" > ");
  Serial.println(errorState);

  if (strcmp(errorState, "NOT OK") == 0) {
    thingMgr.setAlarm(errorCode, "NOT OK");
    startALRTime = millis();
    return;
  }

  if (strcmp(errorState, "OK") == 0) {
    thingMgr.setAlarm(errorCode, "OK");
    return;
  }

  if (strcmp(errorState, "NOT OK ACK") == 0) {
    thingMgr.setAlarm(errorCode, "NOT OK ACK");
    return;
  }

  if (strcmp(errorState, "") == 0) {
    thingMgr.setAlarm(errorCode, "NOT OK");
    startALRTime = millis();
    return;
  }
}

void getSignalResponse() {
  Serial.println(F("getSignalResponse start"));

  if (switchFlag) {
    char alarm260[12];
    if (thingMgr.getAlarm(260, alarm260, sizeof(alarm260))) {
      Serial.print("getSignalResponse ");
      Serial.println(alarm260);

      if ((strcmp(alarm260, "NOT OK") == 0) || (strcmp(alarm260, "NOT OK ACK") == 0)) {
        responseRule = 0;
        return;
      }
    }

    char alarm210[12];
    if (thingMgr.getAlarm(210, alarm210, sizeof(alarm210))) {
      if ((strcmp(alarm210, "NOT OK") == 0) || (strcmp(alarm210, "NOT OK ACK") == 0)) {
        responseRule = -1;
        return;
      }
    }

    char alarm215[12];
    if (thingMgr.getAlarm(215, alarm215, sizeof(alarm215))) {
      if ((strcmp(alarm215, "NOT OK") == 0) || (strcmp(alarm215, "NOT OK ACK") == 0)) {
        responseRule = 0;
        return;
      }
    }

    char alarm205[12];
    if (thingMgr.getAlarm(205, alarm205, sizeof(alarm205))) {
      if ((strcmp(alarm205, "NOT OK") == 0) || (strcmp(alarm205, "NOT OK ACK") == 0)) {
        responseRule = 0;
        return;
      }
    }

    responseRule = -1;
    return;
  }

  if (signalRule != 0) {
    Serial.println(F("signalRule not zero"));
    responseRule = -1;
    return;
  }

  responseRule = 0;
  return;
}

void setClock() {
  configTime(3 * 3600, 0, "pool.ntp.org", "time.nist.gov");

  Serial.print(F("Waiting for NTP time sync: "));
  time_t now = time(nullptr);
  while (now < 8 * 3600 * 2) {
    delay(500);
    Serial.print(".");
    now = time(nullptr);
  }
  Serial.println("");
  struct tm timeinfo;
  gmtime_r(&now, &timeinfo);
  Serial.print(F("Current time: "));
  Serial.print(asctime(&timeinfo));
}

void getClocktime() {
#if (clocktimeFlag)
  time_t rawtime;
  time(&rawtime);

  if (timeFlag) {
    Serial.println(F("getClocktime"));
    Serial.println(rawtime);
    thingMgr.setPosixTime(rawtime);
  }
#endif
}

void parseString(char* inputString, char* tokens[], int maxTokens) {
  int tokenCount = 0;
  char* token = strtok(inputString, "*,");

  while (token != NULL && tokenCount < maxTokens) {
    tokens[tokenCount] = token;
    tokenCount++;
    token = strtok(NULL, "*,");
  }

  for (int i = tokenCount; i < maxTokens; i++) {
    tokens[i] = NULL;
  }
}



// REPLACE connectWifi() with this non-blocking aware version

void connectWifi() {
  // ALWAYS non-blocking after initial setup
  wifiManager.setConfigPortalBlocking(false);

  Serial.println(F("connectWiFi - non-blocking reconnect attempt"));

  bool res = wifiManager.autoConnect(nameThingWiFiAP);

  if (!res) {
    Serial.println(F("WiFi connection failed - will retry in loop"));
  } else {
    Serial.print(F("Connected to: "));
    Serial.println(WiFi.SSID());

    if (timeFlag) {
      setClock();
    }
  }
}




void printNetworkInfo() {
  Serial.println(F("---- NETWORK INFO ----"));
  Serial.print(F("SSID:    ")); Serial.println(WiFi.SSID());
  Serial.print(F("IP:      ")); Serial.println(WiFi.localIP());
  Serial.print(F("Mask:    ")); Serial.println(WiFi.subnetMask());
  Serial.print(F("Gateway: ")); Serial.println(WiFi.gatewayIP());
  Serial.print(F("Bcast:   ")); Serial.println(IPAddress((uint32_t)WiFi.localIP() | ~(uint32_t)WiFi.subnetMask()));
  Serial.print(F("Sending to: ")); Serial.println(ipBroadCast);
  Serial.println(F("----------------------"));
}






// Add these globals
bool wifiConnected = false;
unsigned long lastSuccessfulPost = 0;

// Simplified checkWifi() - mainly handles reconnection
bool checkWifi() {
  // Check periodically
  unsigned long interval = wifiConnected ? wifiCheckInterval : wifiCheckIntervalFast;

  if (millis() - lastWifiCheckTime < interval) {
    return !wifiConnected;
  }

  lastWifiCheckTime = millis();

  // Basic status check
  bool statusConnected = (WiFi.status() == WL_CONNECTED);

  if (!statusConnected) {
    // WiFi is clearly down
    if (wifiConnected) {
      Serial.println(F("WiFi disconnected"));
      wifiConnected = false;
      wifiDisconnectedSince = millis();
      setAlarm(400, "NOT OK");
    }

    unsigned long disconnectDuration = millis() - wifiDisconnectedSince;

    // NUCLEAR OPTION: Reboot after 1 hour
    if (disconnectDuration > WIFI_REBOOT_TIMEOUT) {
      Serial.println(F("WiFi down for 1 hour - REBOOTING"));
      delay(100);
      ESP.restart();
    }

    // Attempt reconnection
    Serial.println(F("Calling autoConnect to reconnect..."));
    wifiManager.autoConnect(nameThingWiFiAP);

    // Check if reconnected
    if (WiFi.status() == WL_CONNECTED) {
      wifiConnected = true;
      unsigned long downtime = millis() - wifiDisconnectedSince;
      Serial.print(F("WiFi reconnected after "));
      Serial.print(downtime / 1000);
      Serial.println(F("s"));

      printNetworkInfo();

      wifiDisconnectedSince = 0;
      setAlarm(400, "OK");

#if USE_WIFISCAN
      wifiScanFlag = true;
#endif
    }

    return true; // Still disconnected
  }

  // Status says connected
  if (!wifiConnected) {
    Serial.println(F("WiFi connected"));
    wifiConnected = true;

    Serial.println(WiFi.SSID());

#if USE_WIFISCAN
    wifiScanFlag = true;
#endif
  }

  wifiDisconnectedSince = 0;
  setAlarm(400, "OK");

  return false; // Connected
}

// Track successful POST
void markSuccessfulPost() {
  lastSuccessfulPost = millis();
  wifiConnected = true;  // POST worked, WiFi is definitely good
  setAlarm(400, "OK");
  setAlarm(450, "OK");
}

// Track failed POST - this is the key detector!
void markFailedPost() {
  // If we haven't had a successful POST in a while, WiFi might be stale
  if (lastSuccessfulPost > 0) {
    unsigned long timeSinceSuccess = millis() - lastSuccessfulPost;

    if (timeSinceSuccess > 120000) {  // 2 minutes of failures
      Serial.println(F("POST failures for 2min - WiFi likely stale, forcing disconnect"));
      wifiConnected = false;
      WiFi.disconnect();  // Force ESP8266 to recognize the problem
      delay(100);
      setAlarm(400, "NOT OK");

      // Trigger immediate reconnection attempt
      checkWifi();
    }
  }
}


// UPDATED: ensureWiFiConnected - use wifiConnected instead of WiFi.status()
bool ensureWiFiConnected(const char* operation) {
  if (wifiConnected) {
    return true;
  }

  if (debugLevel >= DEBUG_ERROR) {
    Serial.print(F("ERROR: No WiFi for operation: "));
    Serial.println(operation);
  }

  // Trigger immediate check/reconnect
  checkWifi();

  return wifiConnected;  // Return result after immediate check
}




void processThingReport(const char *host) {
  Serial.println("thingReport");
  serializeJsonPretty(thingReport, Serial);

  int value = thingReport["thingReport"]["requested_poll_interval"].as<int>();

  Serial.println(F("processThingReport requested_poll_interval"));
  Serial.println(value);

  if (thingReport["thingReport"].containsKey("requested_signal")) {
    requestedSignalValue = thingReport["thingReport"]["requested_signal"]["value"].as<float>();
    signalMode = thingReport["thingReport"]["requested_signal"]["mode"].as<String>();
  }

  Serial.println(F("processThingReport requested_signal"));
  Serial.println(requestedSignalValue);
  Serial.println(F("processThingReport mode"));
  Serial.println(signalMode);

  JsonObject stackObject = stack.as<JsonObject>();

  for (JsonPair kv : stackObject) {
    if (kv.value().is<JsonObject>()) {
      JsonObject innerObject = kv.value().as<JsonObject>();
      if (innerObject.containsKey("host") && innerObject["host"].is<const char*>()) {
        const char* innerHost = innerObject["host"];
        if (strcmp(innerHost, host) == 0) {
          innerObject["poll_interval"] = value;
          break;
        }
      }
    }
  }
}

void sendUDP(char *inData) {
  if (!udpFlag) {
    return;
  }

  if (broadcastNMEAFlag == false) {
    if (udpErrorConsoleFlag) {
      Serial.println(F("broadcastNMEAFLag is false"));
    }
    return;
  }

  if (udpLogConsoleFlag) {
    Serial.print(inData);
  }
  if (wifiConnected) {
    //  if (WiFi.status() == WL_CONNECTED) {
    setAlarm(400, "OK");
    //udp.beginPacket(ipBroadCast, udpRemotePort);

    if (!udp.beginPacket(ipBroadCast, udpRemotePort)) {
      Serial.println("beginPacket failed");
      return;
    }


    //udp.write(inData);

    udp.write((const uint8_t *)inData, strlen(inData));
    udp.write("\r\n");
    int response = udp.endPacket();

    if (response == 0) {
      setAlarm(450, "NOT OK");
      if (udpErrorConsoleFlag) {
        Serial.print(" NOT OK\n");
      }
    } else {
      setAlarm(450, "OK");
      if (udpLogConsoleFlag) {
        Serial.print(" OK\n");
      }
    }
  } else {
    setAlarm(400, "NOT OK");
    if (udpErrorConsoleFlag) {
      Serial.print(" NO WIFI\n");
    }
  }
}
/*
  char* substr(char* arr, int begin, int len) {
  char* res = new char[len + 1];
  for (int i = 0; i < len; i++)
    res[i] = *(arr + begin + i);
  res[len] = 0;
  return res;
  }
*/

int nmea0183_checksum(char *nmea_data) {
  int crc = 0;
  int i;
  for (i = 1; i < strlen(nmea_data); i++) {
    crc ^= nmea_data[i];
  }
  return crc;
}

void sendALR(const char * prefixNMEA,
             const char * alarmTime, const char * alarmCondition,
             const char * alarmAcknowledgeState, const char * alarmDescription) {
  char nmeaData[80];
  const char *dollar = "$";
  const char *sentenceNMEA = "XDR";
  strcpy(nmeaData, dollar);
  strcat(nmeaData, prefixNMEA);
  strcat(nmeaData, sentenceNMEA);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmTime);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmCondition);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmAcknowledgeState);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmDescription);

  int crc = nmea0183_checksum(nmeaData);
  char hex[3];
  sprintf(hex, "%02X", crc);
  strcat(nmeaData, "*");
  strcat(nmeaData, hex);

  sendUDP(nmeaData);
}

void sendALR(const char * prefixNMEA,
             const char * alarmTime,
             const char * alarmNumber,
             const char * alarmCondition,
             const char * alarmAcknowledgeState, const char * alarmDescription) {
  char nmeaData[80];
  const char *dollar = "$";
  const char *sentenceNMEA = "ALR";
  strcpy(nmeaData, dollar);
  strcat(nmeaData, prefixNMEA);
  strcat(nmeaData, sentenceNMEA);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmTime);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmNumber);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmCondition);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmAcknowledgeState);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmDescription);

  int crc = nmea0183_checksum(nmeaData);
  char hex[3];
  sprintf(hex, "%02X", crc);
  strcat(nmeaData, "*");
  strcat(nmeaData, hex);

  sendUDP(nmeaData);
}

void sendACK(const char * prefixNMEA, const char * alarmNumber) {
  char nmeaData[80];
  const char *dollar = "$";
  const char *sentenceNMEA = "ACK";
  strcpy(nmeaData, dollar);
  strcat(nmeaData, prefixNMEA);
  strcat(nmeaData, sentenceNMEA);
  strcat(nmeaData, ",");
  strcat(nmeaData, alarmNumber);

  int crc = nmea0183_checksum(nmeaData);
  char hex[3];
  sprintf(hex, "%02X", crc);
  strcat(nmeaData, "*");
  strcat(nmeaData, hex);

  sendUDP(nmeaData);
}

void multiSensorSendXDR(const char * prefixNMEA, uint8_t numSensors,
                        const char * sensorNames[], const float sensorValues[]) {
  Serial.println("multiSensorSendXDR");
  char nmeaData[120];
  const char *dollar = "$";
  const char *sentenceNMEA = "XDR";

  strcpy(nmeaData, dollar);
  strcat(nmeaData, prefixNMEA);
  strcat(nmeaData, sentenceNMEA);

  char append[10];

  for (uint8_t i = 0; i < numSensors; i++) {
    strcat(nmeaData, ",");
    strcat(nmeaData, "T");
    strcat(nmeaData, ",");
    sprintf(append, "%.2f", sensorValues[i]);
    strcat(nmeaData, append);
    strcat(nmeaData, ",");
    strcat(nmeaData, "C");
    strcat(nmeaData, ",");
    strcat(nmeaData, sensorNames[i]);
  }

  int crc = nmea0183_checksum(nmeaData);
  char hex[3];
  sprintf(hex, "%02X", crc);
  strcat(nmeaData, "*");
  strcat(nmeaData, hex);

  //strcat(nmeaData, "\r\n");

  sendUDP(nmeaData);
}

void sendXDR(const char * prefixNMEA,
             const char * sensorTypeA, const char * sensorNameA, const float sensorValueA, const char * sensorUnitsA,
             const char * sensorTypeB, const char * sensorNameB, const float sensorValueB, const char * sensorUnitsB,
             const char * sensorTypeC, const char * sensorNameC, const float sensorValueC, const char * sensorUnitsC,
             const char * sensorTypeD, const char * sensorNameD, const float sensorValueD, const char * sensorUnitsD) {

  Serial.println("sendXDR");

  char nmeaData[80];
  const char *dollar = "$";
  const char *sentenceNMEA = "XDR";
  strcpy(nmeaData, dollar);
  strcat(nmeaData, prefixNMEA);
  strcat(nmeaData, sentenceNMEA);

  strcat(nmeaData, ",");
  strcat(nmeaData, sensorTypeA);
  strcat(nmeaData, ",");
  char append[5];
  sprintf(append, "%.2f", sensorValueA);
  strcat(nmeaData, append);

  strcat(nmeaData, ",");
  strcat(nmeaData, sensorUnitsA);
  strcat(nmeaData, ",");
  strcat(nmeaData, sensorNameA);
  strcat(nmeaData, ",");

  strcat(nmeaData, sensorTypeB);
  strcat(nmeaData, ",");

  sprintf(append, "%.2f", sensorValueB);
  strcat(nmeaData, append);

  strcat(nmeaData, ",");
  strcat(nmeaData, sensorUnitsB);
  strcat(nmeaData, ",");
  strcat(nmeaData, sensorNameB);
  strcat(nmeaData, ",");

  strcat(nmeaData, sensorTypeC);
  strcat(nmeaData, ",");
  sprintf(append, "%.2f", sensorValueC);
  strcat(nmeaData, append);

  strcat(nmeaData, ",");
  strcat(nmeaData, sensorUnitsC);
  strcat(nmeaData, ",");
  strcat(nmeaData, sensorNameC);
  strcat(nmeaData, ",");

  strcat(nmeaData, sensorTypeD);
  strcat(nmeaData, ",");
  sprintf(append, "%.2f", sensorValueD);
  strcat(nmeaData, append);

  strcat(nmeaData, ",");
  strcat(nmeaData, sensorUnitsD);
  strcat(nmeaData, ",");
  strcat(nmeaData, sensorNameD);

  int crc = nmea0183_checksum(nmeaData);
  char hex[3];
  sprintf(hex, "%02X", crc);

  strcat(nmeaData, "*");

  strcat(nmeaData, hex);

  sendUDP(nmeaData);
}

Blinkenlight led(LED_BUILTIN);

ICACHE_RAM_ATTR void checkTicks() {
  button.tick();
  doSignal();
}

#if USE_DALLAS_SENSOR
void printAddress(DeviceAddress deviceAddress) {
  for (uint8_t i = 0; i < 8; i++) {
    if (deviceAddress[i] < 16) Serial.print("0");
    Serial.print(deviceAddress[i], HEX);
  }
}
#endif

bool shtInitialized = false;
bool rs232Initialized = false;
bool bme680Initialized = false;
bool httpsPushInitialized = false;


void bindServerCallback() {
  wifiManager.server->on("/custom", handleRoute);
}

void handleRoute() {
  Serial.println("[HTTP] handle route");
  wifiManager.server->send(200, "text/plain", "hello from user code");
}


//char testParam[40] = "test";
//WiFiManagerParameter custom_test("test_id", "Test Field", testParam, 40);

bool res;

void setup() {

  Serial.begin(115200);
  while (!Serial) {};


  // Initialize double reset detector
  drd = new DoubleResetDetector(DRD_TIMEOUT, DRD_ADDRESS);

  bool doubleResetDetected = drd->detectDoubleReset();

  if (doubleResetDetected) {
    Serial.println(F(""));
    Serial.println(F("========================================"));
    Serial.println(F("   DOUBLE RESET DETECTED!"));
    Serial.println(F("   Portal will open for configuration"));
    Serial.println(F("========================================"));
    Serial.println(F(""));
  } else {
    Serial.println(F("Normal boot - will use saved credentials"));
  }


  Serial.println(F("========== LIBRARY INFO =========="));
#ifdef WIFIMANAGER_VERSION
  Serial.print(F("WiFiManager version: "));
  Serial.println(WIFIMANAGER_VERSION);
#else
  Serial.println(F("WIFIMANAGER_VERSION not defined!"));
#endif
  Serial.println(F("=================================="));


  //  wifiManager.addParameter(&custom_test);
  //  wifiManager.resetSettings();  // erases saved WiFi

  Serial.println("esp8266-thing 14 January 2026");

  loadJWTSecret();
  loadRegistrationToken();



#if USE_RS232
  pinMode(RX_PIN, INPUT);
  pinMode(TX_PIN, OUTPUT);
  RS232.begin(4800);
  Serial.println("RS232 started");
  rs232Initialized = true;
#endif

#if (USE_WIRE)
  Wire.begin();
  delay(1000);
#endif

#if SENSOR_HTTPS_PUSH
  whitefoxFlag = true;
  httpsPushInitialized = true;
#endif

  Serial.println("Connecting button");
  attachInterrupt(digitalPinToInterrupt(PIN_INPUT), checkTicks, CHANGE);
  button.attachClick(Click);
  button.attachDoubleClick(doubleClick);
  button.attachLongPressStart(longPress);

#if USE_DALLAS_SENSOR
  sensors.begin();
  int numberOfDevices = sensors.getDeviceCount();

  Serial.print("Locating devices...");
  Serial.print("Found ");
  Serial.print(numberOfDevices, DEC);
  Serial.println(" devices.");

  DeviceAddress tempDeviceAddress;

  for (int i = 0; i < numberOfDevices; i++) {
    if (sensors.getAddress(tempDeviceAddress, i)) {
      Serial.print("Found device ");
      Serial.print(i, DEC);
      Serial.print(" with address: ");
      printAddress(tempDeviceAddress);
      Serial.println();

      Serial.print("Setting resolution to ");
      Serial.println(TEMPERATURE_PRECISION, DEC);

      sensors.setResolution(tempDeviceAddress, TEMPERATURE_PRECISION);

      Serial.print("Resolution actually set to: ");
      Serial.print(sensors.getResolution(tempDeviceAddress), DEC);
      Serial.println();
    } else {
      Serial.print("Found ghost device at ");
      Serial.print(i, DEC);
      Serial.print(" but could not detect address. Check power and cabling");
    }
  }

  if (numberOfDevices > 0) {
    Serial.println("Found Dallas devices on bus. Using one.");
    oneWireInitialized = true;
  }
#endif

#if (USE_DALLAS_SENSOR)
  if (oneWireInitialized) {
    numTempSensors = sensors.getDeviceCount();
    if (numTempSensors > MAX_TEMP_SENSORS) {
      numTempSensors = MAX_TEMP_SENSORS;
    }

    for (uint8_t i = 0; i < numTempSensors; i++) {
      char currentAlpha = sensorAlpha + i;
      if (currentAlpha > 'Z') currentAlpha = 'Z';

      strcpy(tempSensorIds[i], "TMP");
      strncat(tempSensorIds[i], &currentAlpha, 1);
    }

    Serial.print("Found ");
    Serial.print(numTempSensors);
    Serial.print(" temperature sensors: ");
    for (uint8_t i = 0; i < numTempSensors; i++) {
      Serial.print(tempSensorIds[i]);
      if (i < numTempSensors - 1) Serial.print(", ");
    }
    Serial.println();

    // Async conversions: don't block the loop for ~750 ms
    sensors.setWaitForConversion(false);
    sensors.requestTemperatures();   // kick off the first conversion
  }
#endif

#if USE_SHT3X_SENSOR
  Serial.println("Attempting to initialize SHT3X sensor");
  if (sht.init()) {
    shtInitialized = true;
    Serial.print("SHT3X  success\n");
    sht.setAccuracy(SHTSensor::SHT_ACCURACY_HIGH);
  } else {
    Serial.print("SHT3X could not initialise.\n");
  }

  if (!shtInitialized) {
    Serial.println("SHT3X sensor could not be initialized");
  }
#endif

  strcpy(tmpId, "TMP");
  strncat(tmpId, &sensorAlpha, 1);

  strcpy(hmdId, "HMD");
  strncat(hmdId, &sensorAlpha, 1);

  strcpy(rssiId, "RSS");
  strncat(rssiId, &sensorAlpha, 1);

  strcpy(signalId, "SIG");
  strncat(signalId, &sensorAlpha, 1);

  strcpy(responseId, "RES");
  strncat(responseId, &sensorAlpha, 1);


  Serial.print("Sensor names created: ");
  Serial.print(tmpId);
  Serial.print(", ");
  Serial.println(hmdId);

  //#if (bmeFlag)
#if USE_BME680_SENSOR
  Serial.println("Starting BME");
  if (!bme.begin()) {
    Serial.println("Could not find 680");
    bmeFlag = false;
  }

  if (bmeFlag) {
    Serial.print("BME success\n");
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
  }
  bme680Initialized = true;
#endif

  Serial.println();
  Serial.println();

  ESP8266TrueRandom.uuid(uuidNumber);
  String uuidStr1 = ESP8266TrueRandom.uuidToString(uuidNumber);

  JsonObject variableTest = stack.createNestedObject(uuidStr1);
  variableTest["host"] = SERVER_HOST;
  variableTest["path"] = SERVER_PATH;
  variableTest["poll_interval"] = SERVER_POLL_INTERVAL;

  tempThingId();

  nuuidStr = uuidStr.substring(0, 4);

  Serial.print(F("Got thing's existing access point name "));
  Serial.print(nameThingWiFiAP);
  Serial.println();

  strcpy(nameThingWiFiAP, "Thing");

  String capitalizedNuuid = capitalizeString(nuuidStr);

  strcat(nameThingWiFiAP, capitalizedNuuid.c_str());

  Serial.print("Updated thing's access point name ");
  Serial.print(nameThingWiFiAP);
  Serial.println();
  //udp.begin(localPort);


  uint16_t boundPort = udp.begin(localPort);
  if (boundPort == 0) {
    Serial.println("UDP begin failed");
  } else {
    Serial.print("UDP listening on port ");
    Serial.println(boundPort);
  }


  pinMode(PIN_SIGNAL, OUTPUT);

  if (!switchFlag) {
    digitalWrite(PIN_SIGNAL, true);
    outputState = true;
    delay(500);
    digitalWrite(PIN_SIGNAL, false);
    outputState = false;
  }

  // REMOVED: makeDatagram() - no longer needed, ThingManager stores data

  //  bool res;




  //  wifiManager.addParameter(&custom_jwt_secret);
  //wifiManager.addParameter(&custom_registration_token);



  Serial.println(F("========== ADDING PARAMETER =========="));
  Serial.print(F("Parameter ID: "));
  Serial.println(custom_registration_token.getID());
  Serial.print(F("Parameter Label: "));
  Serial.println(custom_registration_token.getLabel());

  wifiManager.addParameter(&custom_registration_token);

  Serial.println(F("Parameter added!"));
  Serial.println(F("======================================"));

  // wifiManager.setCountry("CA");
  //  wifiManager.setClass("invert");


  // Force debug output
  Serial.println(F("========== PARAMETER DEBUG =========="));
  Serial.print(F("Parameter count: "));

  wifiManager.setSaveParamsCallback(saveParamsCallback);  // Note: might be SaveParamsCallback not SaveConfigCallback


  wifiManager.setDebugOutput(true);




  //  wifiManager.setConfigPortalTimeout(120); // Auto-close portal after 30s
  //  wifiManager.setConfigPortalBlocking(false);       // always non-blocking




  Serial.println(F("========================================"));
  Serial.println(F("WIFI SETUP - PORTAL SHOULD START"));
  Serial.print(F("AP Name: "));
  Serial.println(nameThingWiFiAP);
  Serial.print(F("Saved SSID: "));
  Serial.println(wifiManager.getWiFiSSID());
  Serial.println(F("========================================"));
  //
  // std::vector<const char *> menu = {"wifi","wifinoscan","info","param","custom","close","sep","erase","update","restart","exit"};
  // wifiManager.setMenu(menu); // custom menu, pass vector

  // set custom html menu content, inside menu item custom
  //  const char* menuhtml = "<form action='/custom' method='get'><button>Custom</button></form><br/>\n";
  //  wifiManager.setCustomMenuHTML(menuhtml);

  std::vector<const char *> menu = {"wifi", "param"};
  wifiManager.setMenu(menu);

  wifiManager.setCustomHeadElement("<style></style>");
  wifiManager.setShowInfoErase(false);
  wifiManager.setTitle("NMEA THING");

  wifiManager.setBreakAfterConfig(true);

  /*
    // Use DRD to decide portal behavior
    if (doubleResetDetected) {  // ✅ Use stored value
      Serial.println(F("Opening config portal (double reset)"));
      wifiManager.setConfigPortalBlocking(true);  // Block and wait for config
      wifiManager.setConfigPortalTimeout(180);     // 3 minute timeout
    } else {
      Serial.println(F("Normal boot - non-blocking mode"));
      wifiManager.setConfigPortalBlocking(false);
      wifiManager.setConfigPortalTimeout(0);       // No timeout, just try to connect
    }

    // NOW call autoConnect
    Serial.println(F("========================================"));
    Serial.println(F("WIFI SETUP - CALLING AUTOCONNECT"));
    Serial.print(F("AP Name: "));
    Serial.println(nameThingWiFiAP);
    Serial.print(F("Saved SSID: "));
    Serial.println(wifiManager.getWiFiSSID());
    Serial.println(F("========================================"));

    res = wifiManager.autoConnect(nameThingWiFiAP);
  */

  // Use DRD to decide portal behavior
  if (doubleResetDetected) {
    Serial.println(F("Opening config portal (double reset)"));
    wifiManager.setConfigPortalBlocking(true);
    wifiManager.setConfigPortalTimeout(180);

    // FORCE portal to open by starting it directly
    res = wifiManager.startConfigPortal(nameThingWiFiAP);

  } else {
    Serial.println(F("Normal boot - non-blocking mode"));
    wifiManager.setConfigPortalBlocking(false);
    wifiManager.setConfigPortalTimeout(0);

    // Normal reconnect using saved credentials
    Serial.println(F("========================================"));
    Serial.println(F("WIFI SETUP - CALLING AUTOCONNECT"));
    Serial.print(F("AP Name: "));
    Serial.println(nameThingWiFiAP);
    Serial.print(F("Saved SSID: "));
    Serial.println(wifiManager.getWiFiSSID());
    Serial.println(F("========================================"));

    res = wifiManager.autoConnect(nameThingWiFiAP);
  }

  Serial.println(F("========== AFTER AUTOCONNECT =========="));
  Serial.print(F("WiFi connected: "));
  Serial.println(res);
  Serial.println(F("======================================="));


  if (res) {
    Serial.print(F("Connected to WiFi: "));
    Serial.println(WiFi.SSID());

    printNetworkInfo();

#if USE_DH_KEY_EXCHANGE
    dhState = DH_PENDING; // Schedule DH exchange for loop()
#endif

    /*
      #if USE_DH_KEY_EXCHANGE
          if (performDHExchange("stackr.ca")) {
            Serial.println(F("Device is now provisioned!"));
          } else {
            Serial.println(F("DH exchange failed - will retry"));
          }

      #endif
    */

#if USE_WIFISCAN
    wifiScanFlag = true;
#endif

    if (timeFlag) {
      setClock();
    }
  } else {
    Serial.println(F("WiFi not connected yet - portal may be running"));
  }

  Serial.println(F("Setup complete, entering main loop"));


}

bool ExistsAndNotEmpty(char* token) {
  return (token != NULL && strlen(token) > 0);
}

bool tokenExistsAndNotEmpty(char* tokens[], int index) {
  return (tokens[index] != NULL && strlen(tokens[index]) > 0);
}

float humiditySHT;
float temperatureSHT;

void makeWiFi() {
  if (!wifiScanFlag) {
    return;
  }

  int numNetworks = WiFi.scanNetworks();

  thingMgr.clearWifiNetworks();

  int networksToScan = min(numNetworks, 20);

  for (int network = 0; network < networksToScan; network++) {
    String ssid = WiFi.SSID(network);

    if (ssid.length() == 0) {
      continue;
    }

    int rssi = WiFi.RSSI(network);
    thingMgr.addWifiNetwork(ssid, rssi);
  }
}

void Click() {
  Serial.println("Click");

  if (alrFlag) {
    priorAckFlag = ackFlag;
    ackFlag = true;
  }

  if (selectFlag == false && editFlag == false) {
    editFlag = true;
    return;
  }
  if (selectFlag == false && editFlag == true) {
    selectFlag = true;
    return;
  }
  if (selectFlag == true && editFlag == true) {
    selectFlag = false;
    return;
  }
  if (selectFlag == false && editFlag == true) {
    editFlag = false;
    return;
  }
}

void doubleClick() {
  Serial.println("doubleClick");
}

void longPress() {
  priorAckFlag = ackFlag;
  ackFlag = false;

  Serial.println("longPress");
  Serial.println("OK all alarms");

  // Clear all alarms using ThingManager iterator
  int numAlarms = thingMgr.getActiveAlarmCount();
  for (int i = 0; i < numAlarms; i++) {
    int code;
    char state[12];
    if (thingMgr.getAlarmByIndex(i, code, state, sizeof(state))) {
      forgetAlarm(code);
    }
  }

  selectFlag = false;
  editFlag = false;

  saveSettings();
}

void saveSettings() {
}

#if USE_SESSION_TOKEN
// Validate session token with server
bool validateSessionToken(const char* host) {
  Serial.println(F("Validating session token with server..."));

  if (sessionToken[0] == '\0') {
    Serial.println(F("No session token to validate"));
    return false;
  }

  BearSSL::WiFiClientSecure *bear = new BearSSL::WiFiClientSecure();
  if (!bear) {
    Serial.println(F("Failed to allocate client for validation"));
    return false;
  }

  bear->setBufferSizes(1024, 1024);
  bear->setInsecure();

  if (!bear->connect(host, 443)) {
    Serial.println(F("Validation connection failed"));
    delete bear;
    return false;
  }

  // Send GET request to validation endpoint

  bear->write("GET " SERVER_VALIDATE_PATH " HTTP/1.1\r\n");
  bear->write("Host: ");
  bear->write(host);
  bear->write("\r\n");
  bear->write("Authorization: Bearer ");
  bear->write(sessionToken);
  bear->write("\r\n");
  bear->write("User-Agent: ");
  bear->write(nameThingWiFiAP);
  bear->write("\r\n\r\n");

  // Wait for response
  uint32_t timeout = millis();
  while (!bear->available() && (millis() - timeout) < 5000) {
    delay(1);
  }

  if (!bear->available()) {
    Serial.println(F("Validation timeout"));
    delete bear;
    return false;
  }

  // Parse response headers
  int statusCode = -1;
  while (bear->available()) {
    String line = bear->readStringUntil('\n');
    line.trim();

    if (line.startsWith("HTTP/1.")) {
      statusCode = line.substring(9, 12).toInt();
    }

    if (line.length() == 0) break;
  }

  if (statusCode != 200) {
    Serial.print(F("Validation failed with status: "));
    Serial.println(statusCode);
    delete bear;
    return false;
  }

  // Parse JSON response
  StaticJsonDocument<256> responseDoc;
  DeserializationError error = deserializeJson(responseDoc, *bear);

  bear->stop();
  delete bear;

  if (error) {
    Serial.print(F("Validation response parse error: "));
    Serial.println(error.c_str());
    return false;
  }

  // Check if token is valid
  bool valid = responseDoc["valid"] | false;

  if (!valid) {
    Serial.println(F("Token is not valid"));
    return false;
  }

  // Extract expiry time
  unsigned long exp = responseDoc["payload"]["exp"] | 0;

  if (exp > 0) {
    // Convert Unix timestamp to millis offset
    time_t now = time(nullptr);
    if (now > 0 && now < 8 * 3600 * 2) {
      // Time not synced, use existing expiry
      Serial.println(F("Time not synced, keeping existing expiry"));
    } else {
      // Calculate expiry in millis
      long timeUntilExpiry = (exp - now);
      if (timeUntilExpiry > 0) {
        sessionTokenExpiry = millis() + (timeUntilExpiry * 1000);

        Serial.print(F("Token valid, expires in "));
        Serial.print(timeUntilExpiry);
        Serial.println(F(" seconds"));
      } else {
        Serial.println(F("Token already expired according to server"));
        return false;
      }
    }
  }

  isAuthenticated = true;
  authRetryCount = 0;  // Reset retry counter on success

  return true;
}

// Authenticate with server using self-signed JWT
bool authenticateWithServer(const char* host) {
  Serial.println(F("Authenticating with server..."));

  // Check retry limits
  if (authRetryCount >= MAX_AUTH_RETRIES) {
    unsigned long timeSinceLastAttempt = millis() - lastAuthAttempt;
    if (timeSinceLastAttempt < AUTH_RETRY_DELAY) {
      Serial.print(F("Auth retry backoff, wait "));
      Serial.print((AUTH_RETRY_DELAY - timeSinceLastAttempt) / 1000);
      Serial.println(F("s"));
      return false;
    }
    // Reset after delay
    authRetryCount = 0;
  }

  lastAuthAttempt = millis();
  authRetryCount++;

  // Generate auth JWT signed with our secret
  String authJWT = generateJWT();  // Use existing function

  if (authJWT.length() == 0) {
    Serial.println(F("Cannot authenticate - no JWT secret"));
    return false;
  }

  // Validate using our auth JWT
  BearSSL::WiFiClientSecure *bear = new BearSSL::WiFiClientSecure();
  if (!bear) {
    Serial.println(F("Failed to allocate client"));
    return false;
  }

  bear->setBufferSizes(1024, 1024);
  bear->setInsecure();

  if (!bear->connect(host, 443)) {
    Serial.println(F("Auth connection failed"));
    delete bear;
    return false;
  }

  // Send GET request with self-signed JWT
  bear->write("GET /api/browndog/auth/validate HTTP/1.1\r\n");
  bear->write("Host: ");
  bear->write(host);
  bear->write("\r\n");
  bear->write("Authorization: Bearer ");
  bear->write(authJWT.c_str());
  bear->write("\r\n");
  bear->write("User-Agent: ");
  bear->write(nameThingWiFiAP);
  bear->write("\r\n\r\n");

  // Wait for response
  uint32_t timeout = millis();
  while (!bear->available() && (millis() - timeout) < 5000) {
    delay(1);
  }

  if (!bear->available()) {
    Serial.println(F("Auth timeout"));
    delete bear;
    return false;
  }

  // Parse response
  int statusCode = -1;
  while (bear->available()) {
    String line = bear->readStringUntil('\n');
    line.trim();

    if (line.startsWith("HTTP/1.")) {
      statusCode = line.substring(9, 12).toInt();
    }

    if (line.length() == 0) break;
  }

  if (statusCode != 200) {
    Serial.print(F("Auth failed with status: "));
    Serial.println(statusCode);
    delete bear;
    return false;
  }

  // Parse JSON response
  StaticJsonDocument<256> responseDoc;
  DeserializationError error = deserializeJson(responseDoc, *bear);

  bear->stop();
  delete bear;

  if (error) {
    Serial.print(F("Auth response parse error: "));
    Serial.println(error.c_str());
    return false;
  }

  bool valid = responseDoc["valid"] | false;

  if (!valid) {
    Serial.println(F("Authentication failed - invalid credentials"));
    return false;
  }

  // Server validated our self-signed JWT
  // Use the validated JWT as our session token
  strncpy(sessionToken, authJWT.c_str(), sizeof(sessionToken) - 1);
  sessionToken[sizeof(sessionToken) - 1] = '\0';

  // Extract expiry
  unsigned long exp = responseDoc["payload"]["exp"] | 0;

  if (exp > 0) {
    time_t now = time(nullptr);
    if (now > 0 && now >= 8 * 3600 * 2) {
      long timeUntilExpiry = (exp - now);
      if (timeUntilExpiry > 0) {
        sessionTokenExpiry = millis() + (timeUntilExpiry * 1000);

        Serial.print(F("Authentication successful! Token expires in "));
        Serial.print(timeUntilExpiry);
        Serial.println(F(" seconds"));
      }
    } else {
      // Time not synced, assume 24 hour expiry
      sessionTokenExpiry = millis() + 86400000;
      Serial.println(F("Authentication successful! (time not synced, assuming 24h expiry)"));
    }
  } else {
    // No expiry in response, assume 24 hours
    sessionTokenExpiry = millis() + 86400000;
    Serial.println(F("Authentication successful! (no expiry, assuming 24h)"));
  }

  isAuthenticated = true;
  authRetryCount = 0;

  return true;
}

// Check if we need to re-authenticate
bool needsAuthentication() {
  if (!isAuthenticated) {
    Serial.println(F("Not authenticated"));
    return true;
  }

  if (sessionToken[0] == '\0') {
    Serial.println(F("No session token"));
    return true;
  }

  // Check if token expires soon (30 minutes buffer)
  if (sessionTokenExpiry > 0) {
    unsigned long timeUntilExpiry = sessionTokenExpiry - millis();

    if (millis() > sessionTokenExpiry) {
      Serial.println(F("Session token expired"));
      return true;
    }

    if (timeUntilExpiry < TOKEN_REFRESH_BUFFER) {
      Serial.print(F("Session token expires in "));
      Serial.print(timeUntilExpiry / 1000);
      Serial.println(F("s - refreshing early"));
      return true;
    }
  }

  return false;
}
#endif



bool parseFilteredResponse(BearSSL::WiFiClientSecure* bear, int& statusCode) {
  // Parse response headers
  statusCode = -1;
  bool headersComplete = false;

  while (bear->available()) {
    String line = bear->readStringUntil('\n');
    line.trim();

    if (line.startsWith("HTTP/1.")) {
      statusCode = line.substring(9, 12).toInt();
    }

    if (line.length() == 0) {
      headersComplete = true;
      break;
    }
  }

  if (!headersComplete) {
    Serial.println(F("Failed to parse headers"));
    thingReport["post_status"] = "NO HEADERS";
    return false;
  }

  // Define EXACTLY what fields we want to extract
  StaticJsonDocument<200> filter;
  filter["uuid"] = true;
  filter["thing"]["createdAt"] = true;
  filter["thingReport"]["requested_poll_interval"] = true;
  filter["thingReport"]["requested_signal"]["value"] = true;
  filter["thingReport"]["requested_signal"]["mode"] = true;

  // Clear previous response
  thingReport.clear();

  // Stream directly from network to JSON parser with filter
  DeserializationError error = deserializeJson(
                                 thingReport,
                                 *bear,
                                 DeserializationOption::Filter(filter)
                               );

  if (error) {
    Serial.print(F("deserializeJson() failed: "));
    Serial.println(error.c_str());
    thingReport["post_status"] = "JSON PARSE ERROR";
    return false;
  }

  if (debugLevel >= DEBUG_INFO) {
    Serial.println(F("POST Response received (filtered)"));
    Serial.print(F("Status: "));
    Serial.println(statusCode);
    serializeJsonPretty(thingReport, Serial);
  }

  return true;
}







#if USE_DH_KEY_EXCHANGE



// HMAC-SHA256 signature
String hmacSha256(const String& data, const char* key) {
  br_hmac_key_context keyCtx;
  br_hmac_context ctx;
  uint8_t hash[32]; // SHA256 output is 32 bytes

  br_hmac_key_init(&keyCtx, &br_sha256_vtable, key, strlen(key));
  br_hmac_init(&ctx, &keyCtx, 0);
  br_hmac_update(&ctx, data.c_str(), data.length());
  br_hmac_out(&ctx, hash);

  return base64UrlEncode(hash, 32);
}

// Generate JWT token
String generateJWT() {
  if (strlen(jwtSecret) == 0) {
    Serial.println(F("WARNING: No JWT secret configured!"));
    return "";
  }

  time_t now = time(nullptr);
  if (now < 8 * 3600 * 2) {  // Check if time is valid
    Serial.println(F("WARNING: NTP time not synced yet, JWT may be invalid"));
    // Could return "" here, or use millis() as a fallback
  }

  // Header
  StaticJsonDocument<64> headerDoc;
  headerDoc["alg"] = "HS256";
  headerDoc["typ"] = "JWT";

  String headerJson;
  serializeJson(headerDoc, headerJson);
  String header = base64UrlEncode((uint8_t*)headerJson.c_str(), headerJson.length());

  // Payload
  StaticJsonDocument<200> payloadDoc;
  //payloadDoc["username"] = uuidStr;
  payloadDoc["id"] = uuidStr;
  payloadDoc["roles"] = (char*)NULL;
  payloadDoc["accessToken"] = (char*)NULL;
  payloadDoc["iat"] = time(nullptr);  // Current timestamp
  payloadDoc["exp"] = time(nullptr) + 86400;  // Expires in 24 hours

  String payloadJson;
  serializeJson(payloadDoc, payloadJson);
  String payload = base64UrlEncode((uint8_t*)payloadJson.c_str(), payloadJson.length());

  // Signature
  String signatureInput = header + "." + payload;
  String signature = hmacSha256(signatureInput, jwtSecret);

  // Final JWT
  String jwt = header + "." + payload + "." + signature;

  if (debugLevel >= DEBUG_VERBOSE) {
    Serial.println(F("Generated JWT:"));
  }

  return jwt;
}
#endif

// Save registration token to EEPROM
void saveRegistrationToken() {
  EEPROM.begin(EEPROM_SIZE);

  uint8_t len = strlen(registrationToken);
  EEPROM.write(REG_TOKEN_ADDR, len);

  for (int i = 0; i < len; i++) {
    EEPROM.write(REG_TOKEN_ADDR + 1 + i, registrationToken[i]);
  }

  EEPROM.commit();
  EEPROM.end();

  Serial.println(F("Registration token saved to EEPROM"));
}

// Load registration token from EEPROM
void loadRegistrationToken() {
  EEPROM.begin(EEPROM_SIZE);

  uint8_t len = EEPROM.read(REG_TOKEN_ADDR);

  if (len > 0 && len < REG_TOKEN_MAX_LEN) {
    for (int i = 0; i < len; i++) {
      registrationToken[i] = EEPROM.read(REG_TOKEN_ADDR + 1 + i);
    }
    registrationToken[len] = '\0';

    //Serial.print(F("Registration token loaded from EEPROM (first 8 chars): "));
    //Serial.write((const uint8_t*)registrationToken, min(8, (int)len));
    //Serial.println(F("..."));
  } else {
    Serial.println(F("No registration token found in EEPROM"));
  }

  EEPROM.end();
}


// Save JWT secret to EEPROM
void saveJWTSecret() {
  EEPROM.begin(EEPROM_SIZE);

  // Write length first
  uint8_t len = strlen(jwtSecret);
  EEPROM.write(JWT_SECRET_ADDR, len);

  // Write secret
  for (int i = 0; i < len; i++) {
    EEPROM.write(JWT_SECRET_ADDR + 1 + i, jwtSecret[i]);
  }

  EEPROM.commit();
  EEPROM.end();

  Serial.println(F("JWT secret saved to EEPROM"));
}

// Load JWT secret from EEPROM
void loadJWTSecret() {
  EEPROM.begin(EEPROM_SIZE);

  uint8_t len = EEPROM.read(JWT_SECRET_ADDR);

  if (len > 0 && len < JWT_SECRET_MAX_LEN) {
    for (int i = 0; i < len; i++) {
      jwtSecret[i] = EEPROM.read(JWT_SECRET_ADDR + 1 + i);
    }
    jwtSecret[len] = '\0';

    Serial.println(F("JWT secret loaded from EEPROM: "));

  } else {
    Serial.println(F("No JWT secret found in EEPROM"));
  }

  EEPROM.end();
}

void saveConfigCallback() {
  Serial.println(F("Config saved, checking for registration token"));

  // Handle registration token (for DH exchange)
  const char* newRegToken = custom_registration_token.getValue();
  if (newRegToken != NULL && strlen(newRegToken) > 0) {
    strcpy(registrationToken, newRegToken);
    Serial.print(F("Registration token captured: "));

#if USE_DH_KEY_EXCHANGE
    // Trigger DH exchange with this token
    dhState = DH_PENDING;
#endif
  }

  // Clear input buffer for next portal opening
  registrationTokenInput[0] = '\0';
}



void saveParamsCallback() {
  Serial.println(F("Config saved, checking for registration token"));

  // Handle registration token (for DH exchange)
  const char* newRegToken = custom_registration_token.getValue();
  if (newRegToken != NULL && strlen(newRegToken) > 0) {
    strcpy(registrationToken, newRegToken);
    Serial.print(F("Registration token captured: "));
    Serial.println(registrationToken);

    saveRegistrationToken();  // save to EEPROM immediately


#if USE_DH_KEY_EXCHANGE
    // Trigger DH exchange with this token
    dhState = DH_PENDING;
#endif
  }

  // Clear input buffer for next portal opening
  registrationTokenInput[0] = '\0';
}









void postURL6(const char *host, const uint16_t port, const char *path, const char *body) {
  // WiFi check

  if (!wifiConnected) {
    Serial.println(F("POST aborted - WiFi disconnected"));
    thingReport["post_status"] = "NO WIFI";
    setAlarm(400, "NOT OK");
    markFailedPost();  // Count as failure
    return;
  }

#if USE_SESSION_TOKEN
  // Check if we need to authenticate
  if (needsAuthentication()) {
    Serial.println(F("Session token needs refresh"));
    if (!authenticateWithServer(host)) {
      Serial.println(F("Authentication failed - will retry next cycle"));
      thingReport["post_status"] = "AUTH FAILED";
      return;
    }
  }
#endif

  if (!path) {
    path = "/";
  }

  BearSSL::WiFiClientSecure *bear = new BearSSL::WiFiClientSecure();
  if (!bear) {
    Serial.println(F("Failed to allocate WiFiClientSecure"));
    thingReport["post_status"] = "ALLOC FAIL";
    return;
  }

  bear->setBufferSizes(2048, 2048);

  int bodyLength = strlen(body);
  char bodyLengthStr[16];
  snprintf(bodyLengthStr, sizeof(bodyLengthStr), "%d", bodyLength);

  bear->setInsecure();

  if (debugLevel >= DEBUG_INFO) {
    Serial.printf("POST Trying: %s:443...", host);
  }

  if (!bear->connect(host, port)) {
    Serial.printf("*** POST Can't connect. ***\n");

    if (WiFi.status() != WL_CONNECTED) {
      Serial.println(F("WiFi lost during POST attempt"));
      setAlarm(400, "NOT OK");
      thingReport["post_status"] = "WIFI LOST";
    } else {
      thingReport["post_status"] = "NOT OK";
      Serial.printf("Connection failed. Error: %d\n", bear->getLastSSLError());
    }

    delete bear;
    return;
  }

  if (debugLevel >= DEBUG_INFO) {
    Serial.printf("Connected!\n");
  }

  // Send HTTP request
  bear->write("POST ");
  bear->write(path);
  bear->write(" HTTP/1.1\r\nHost: ");
  bear->write(host);
  bear->write("\r\nAccept: */*\r\n");
  bear->write("Accept-Encoding: gzip, deflate, br\r\n");
  bear->write("Content-Type: application/json\r\n");
  bear->write("Content-Length: ");
  bear->write(bodyLengthStr);
  bear->write("\r\n");

#if USE_SESSION_TOKEN
  // Use session token from server
  if (sessionToken[0] != '\0') {
    bear->write("Authorization: Bearer ");
    bear->write(sessionToken);
    bear->write("\r\n");

    if (debugLevel >= DEBUG_VERBOSE) {
      Serial.println(F("Using session token"));
    }
  }
#else
  // No auth
  /*
    // Generate fresh JWT for each request (old behavior)
    String jwt = generateJWT();
    if (jwt.length() > 0) {
      bear->write("Authorization: Bearer ");
      bear->write(jwt.c_str());
      bear->write("\r\n");

      if (debugLevel >= DEBUG_VERBOSE) {
        Serial.println(F("Using self-signed JWT"));
      }
    }
  */
#endif

  bear->write("User-Agent: ");
  bear->write(nameThingWiFiAP);
  bear->write("\r\n\r\n");
  bear->write(body);
  bear->write("\r\n");

  // Wait for response with timeout
  uint32_t timeoutStart = millis();
  while (!bear->available() && (millis() - timeoutStart) < 5000) {
    delay(1);

    if (WiFi.status() != WL_CONNECTED) {
      Serial.println(F("WiFi lost while waiting for response"));

      wifiConnected = false;

      setAlarm(400, "NOT OK");
      thingReport["post_status"] = "WIFI LOST";
      bear->stop();
      delete bear;
      markFailedPost();
      return;
    }
  }

  if (!bear->available()) {
    Serial.println(F("Timeout waiting for response"));
    thingReport["post_status"] = "TIMEOUT";
    bear->stop();
    delete bear;
    markFailedPost();  // Timeout might indicate stale WiFi
    return;
  }

  // Parse response using helper
  int statusCode;
  if (parseFilteredResponse(bear, statusCode)) {

#if USE_SESSION_TOKEN





    // Check for authentication errors
    if (statusCode == 401 || statusCode == 403) {
      Serial.println(F("Authentication failed - invalidating token"));
      isAuthenticated = false;
      sessionToken[0] = '\0';
      sessionTokenExpiry = 0;
      thingReport["post_status"] = "AUTH_REQUIRED";

      bear->stop();
      delete bear;
      markFailedPost();
      return;
    }
#endif

    thingReport["post_status"] = statusCode;

    // Success! Mark that WiFi is definitely working
    if (statusCode >= 200 && statusCode < 400) {
      markSuccessfulPost();
    } else {
      markFailedPost();
    }



    processThingReport(host);
  } else {
    markFailedPost();

  }

  bear->stop();
  delete bear;
}







// REPLACE sendWhitefox() with WiFi-aware version
void sendWhitefox(const char * host) {
  // Check WiFi BEFORE generating JSON
  if (!ensureWiFiConnected("sendWhitefox")) {
    Serial.println(F("Skipping Whitefox POST - no WiFi"));
    return;
  }
  /*
    bool includeWifi = wifiScanFlag;

    if (!thingMgr.buildThingJson(jsonStringBuffer, sizeof(jsonStringBuffer), includeWifi)) {
      Serial.println(F("ERROR: JSON buffer too small!"));
      return;
    }
  */

  // In sendWhitefox() - much simpler
  if (!thingMgr.buildThingJson(jsonStringBuffer, sizeof(jsonStringBuffer))) {
    Serial.println(F("ERROR: JSON buffer too small!"));
    return;
  }


  if (debugLevel >= DEBUG_VERBOSE) {
    Serial.println(F("========================================"));
    Serial.print(F("Posting to: "));
    Serial.println(host);
    Serial.print(F("JSON size: "));
    Serial.print(strlen(jsonStringBuffer));
    Serial.println(F(" bytes"));
    Serial.println(F("Sending JSON:"));
    //    serializeJsonPretty(jsonStringBuffer, Serial);
    // serializeJsonPretty(jsonStringBuffer, Serial);

    Serial.println(jsonStringBuffer);
    Serial.println(F("========================================"));
  }

  // Use in your code where needed
  if (isProvisioned()) {
    // Safe to make authenticated API calls
    //  sendDataToServer();
    postURL6(host, SERVER_PORT, SERVER_PATH, jsonStringBuffer);

  }


}

int getRssi() {
  return WiFi.RSSI();
}



// UPDATE handleWhitefox() to be more resilient
void handleWhitefox() {
  // Skip if WiFi is down
  if (WiFi.status() != WL_CONNECTED) {
    if (debugLevel >= DEBUG_ERROR) {
      Serial.println(F("handleWhitefox skipped - no WiFi"));
    }
    return;
  }

  JsonObject stackObject = stack.as<JsonObject>();
  for (JsonPair kv : stackObject) {
    JsonObject restObject = kv.value().as<JsonObject>();

    const char* host = restObject["host"].as<const char*>();
    const char* path = restObject["path"].as<const char*>();

    int poll_interval = restObject["poll_interval"].as<int>();
    int run_at = restObject["run_at"].as<int>();

    int age = millis() - run_at;

    if (debugLevel >= DEBUG_VERBOSE) {
      Serial.println("");
      Serial.print(host);
      Serial.print(F(" last run "));
      Serial.print(age);
      Serial.print(F("ms ago. poll_interval "));
      Serial.print(poll_interval);
      Serial.println(F("ms"));
    }

    if (run_at == 0 || (millis() - run_at > poll_interval)) {
      /*
        if (debugLevel >= DEBUG_VERBOSE) {
        getMemory("whiteFox before clearing");
        }

        thingReport.clear();

        if (debugLevel >= DEBUG_VERBOSE) {
        getMemory("After clearing");
        getMemory("sendWhitefox");
        }
      */
      sendWhitefox(host);

      if (debugLevel >= DEBUG_VERBOSE) {
        getMemory("sendWhitefox complete");
        Serial.println(F("thingReport:"));
        serializeJsonPretty(thingReport, Serial);
      }

      // Update endpoint status
      if (thingReport.containsKey("thing") && thingReport["thing"].containsKey("createdAt")) {
        restObject["created_at"] = thingReport["thing"]["createdAt"];
      }

      if (thingReport.containsKey("uuid")) {
        const char* uuid = thingReport["uuid"].as<const char*>();
        if (uuid) {
          restObject["uuid"].set(uuid);
        }
      }

      restObject["run_at"] = millis();
      restObject["status"] = thingReport["post_status"];

      if (thingReport["millis"] > 0) {
        restObject["success_at"] = thingReport["millis"];
      }
    }
  }

  if (debugLevel >= DEBUG_VERBOSE) {
    Serial.println(F("handleWhitefox stack:"));
    serializeJsonPretty(stack, Serial);
  }
}





double nmea2decimal(const char* nmeaCoord, const char* direction) {
  char* decimalPoint = strchr(nmeaCoord, '.');
  if (!decimalPoint) return 0.0;

  int degreeLength = decimalPoint - nmeaCoord - 2;
  char degreesStr[4] = {0};
  char minutesStr[10] = {0};

  strncpy(degreesStr, nmeaCoord, degreeLength);
  strcpy(minutesStr, nmeaCoord + degreeLength);

  double degrees = atof(degreesStr);
  double minutes = atof(minutesStr);

  double decimalDegrees = degrees + (minutes / 60.0);

  if (direction) {
    if (strcmp(direction, "S") == 0 || strcmp(direction, "W") == 0) {
      decimalDegrees = -decimalDegrees;
    }
  }

  return decimalDegrees;
}

void parseGGA(char* tokens[]) {
#if USE_LOCATION
  if (tokens[0][0] == '$' && strstr(tokens[0], "GGA") != NULL && tokens[0][strlen(tokens[0]) - 1] == 'A') {
    if (tokenExistsAndNotEmpty(tokens, 1)) {
      char gpsTimestamp[20];
      strcpy(gpsTimestamp, "XX-XX-XXT");
      strcat(gpsTimestamp, tokens[1]);
      strcat(gpsTimestamp, "Z");
      thingMgr.setTimestamp(gpsTimestamp);
    }

    if (tokenExistsAndNotEmpty(tokens, 2) && tokenExistsAndNotEmpty(tokens, 3)) {
      double latitude = nmea2decimal(tokens[2], tokens[3]);
      double longitude = nmea2decimal(tokens[4], tokens[5]);
      int quality = tokenExistsAndNotEmpty(tokens, 6) ? atoi(tokens[6]) : 0;
      int satellites = tokenExistsAndNotEmpty(tokens, 7) ? atoi(tokens[7]) : 0;
      float altitude = tokenExistsAndNotEmpty(tokens, 9) ? atof(tokens[9]) : 0.0f;

      thingMgr.setLocation(latitude, longitude, quality, satellites, altitude);
    }

    gpsAt = millis();
  }
#endif
}

void parseNMEA(char* buffer) {
  char* tokens[20];
  static char localBuffer[256];

  strncpy(localBuffer, buffer, sizeof(localBuffer) - 1);
  localBuffer[sizeof(localBuffer) - 1] = '\0';

  parseString(localBuffer, tokens, 20);

  if (tokens[0] == NULL || tokens[0][0] != '$') return;
  // if (tokens[0][0] != '$') {
  //   return;
  // }

  char lastChar = tokens[0][strlen(tokens[0]) - 1];

  switch (lastChar) {
    case 'A':
      if (strstr(tokens[0], "GGA") != NULL) {
        parseGGA(tokens);
      } else if (strstr(tokens[0], "GSA") != NULL) {
        gpsAt = millis();
      }
      break;

    case 'C':
      if (strstr(tokens[0], "RMC") != NULL) {
      }
      break;

    case 'L':
      if (strstr(tokens[0], "GLL") != NULL) {
        gpsAt = millis();
      }
      break;

    case 'V':
      if (strstr(tokens[0], "GSV") != NULL) {
        gpsAt = millis();
      }
      break;

    case 'R':
      if (strstr(tokens[0], "XDR") != NULL && transducersFlag) {
        if (tokenExistsAndNotEmpty(tokens, 4)) {
          thingMgr.setTransducer(tokens[4], atof(tokens[2]));
        }
        if (tokenExistsAndNotEmpty(tokens, 8)) {
          thingMgr.setTransducer(tokens[8], atof(tokens[6]));
        }
        if (tokenExistsAndNotEmpty(tokens, 12)) {
          thingMgr.setTransducer(tokens[12], atof(tokens[10]));
        }
        if (tokenExistsAndNotEmpty(tokens, 16)) {
          thingMgr.setTransducer(tokens[16], atof(tokens[14]));
        }
      }
      break;
  }
}

void handleUDP() {
  if (!udpFlag) return;

  int packetSize = udp.parsePacket();
  if (!packetSize) return;

  static char packetBuffer[256];
  int n = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
  packetBuffer[n] = '\0';

  if (transducersFlag) {
    parseNMEA(packetBuffer);
  }
}

unsigned int priorFreeMem;
unsigned int freeMem;

void getMemory(const char *text, ...) {
  if (debugLevel == DEBUG_NONE) {
    freeMem = ESP.getFreeHeap();
    if (debugThing) {
      thingMgr.setMemory(freeMem);
    }
    return;
  }

  if (text != NULL && debugLevel >= DEBUG_VERBOSE) {
    va_list args;
    va_start(args, text);
    vprintf(text, args);
    va_end(args);
    Serial.println("");
  }

  priorFreeMem = freeMem;
  freeMem = ESP.getFreeHeap();

  if (freeMem != priorFreeMem && debugLevel >= DEBUG_VERBOSE) {
    Serial.print(F("MEMORY free "));
    Serial.print(freeMem);
    Serial.print(F(" stack "));
    Serial.print(stack.memoryUsage());
    Serial.print(F(" thingReport "));
    Serial.println(thingReport.memoryUsage());
  }

  if (debugThing) {
    thingMgr.setMemory(freeMem);
  }


}

void doSignal() {
  getSignal();

  if (isAlarm) {
    signalRule = 100;
  } else {
    signalRule = 0;
  }

  getSignalResponse();

  Serial.print("priorResponse ");
  Serial.print(priorResponse);
  Serial.print(" responseRule ");
  Serial.print(responseRule);
  Serial.println("");

  if (priorResponse != responseRule) {
    if (responseRule == 0) {
      startSignalOffTime = millis();
      Serial.println(F("Saw 0. Turn Signal OFF"));
      digitalWrite(PIN_SIGNAL, false);
      outputState = false;
    }

    if (responseRule == -1) {
      startSignalOnTime = millis();
      Serial.println("StartSignalOnTime");
      Serial.println(startSignalOnTime);
      Serial.println(F("Saw -1. Turn Signal ON"));
      digitalWrite(PIN_SIGNAL, true);
      outputState = true;
    }

    if (responseRule == 20) {
      Serial.println(F("Saw 20"));
    }
  }

  if (priorResponse == responseRule) {
    Serial.println((millis() - startSignalOnTime));

    Serial.print("isAlarm");
    Serial.print(isAlarm);
    Serial.println("");

    if (isAlarm && !switchFlag) {
      if ((startSignalOnTime > startSignalOffTime) && (millis() - startSignalOnTime) > 10000) {
        Serial.println(F("Saw -1. Turn Signal OFF after it has been on 2s"));
        digitalWrite(PIN_SIGNAL, false);
        outputState = false;
        startSignalOffTime = millis();
      }
    }
  }

  priorResponse = responseRule;
  endSignalTime = millis();
}

void getSolar() {
  return;
}

const int bufferSize = 256;
char buffer[bufferSize];
int bufferIndex = 0;

int prevRssi;

double round2(double value) {
  return (int)(value * 100 + 0.5) / 100.0;
}

void loop() {
  button.tick();
  led.update();
  getClocktime();

  // Must be called every loop
  drd->loop();

  // CRITICAL: Process WiFiManager
  wifiManager.process();



#if USE_DH_KEY_EXCHANGE
  // Handle DH key exchange state machine
  switch (dhState) {
    case DH_PENDING:
      // Check prerequisites before starting
      if (wifiConnected) {
        //      if (WiFi.status() == WL_CONNECTED) {
        // You might also want to check if time is set, etc.
        Serial.println(F("Prerequisites met, scheduling DH exchange"));
        dhState = DH_START;
      }
      break;

    case DH_START:
      Serial.println(F("========================================"));
      Serial.println(F("Initiating Diffie-Hellman key exchange"));
      Serial.println(F("========================================"));
      dhState = DH_INPROGRESS;
      break;

    case DH_INPROGRESS:
      yield(); // Important: let system breathe before heavy operation

      if (performDHExchange("stackr.ca")) {
        Serial.println(F("✓ Device is now provisioned!"));
        dhState = DH_COMPLETE;
      } else {
        Serial.println(F("✗ DH exchange failed - will retry"));
        dhState = DH_FAILED;
        dhRetryTimer = millis();
      }
      break;

    case DH_FAILED:
      // Retry after interval
      if (millis() - dhRetryTimer > DH_RETRY_INTERVAL) {
        Serial.println(F("Retrying DH exchange..."));
        dhState = DH_PENDING; // Go back to checking prerequisites
      }
      break;

    case DH_COMPLETE:
      // Successfully provisioned, nothing to do
      // Could check if token needs refresh here in future
      break;

    case DH_IDLE:
    default:
      // Nothing to do
      break;
  }
#endif






  boolean c = checkWifi();

  startLoopTime = millis();

  if (Serial.available()) {
    char inChar = (char)Serial.read();
    Serial.println(F("Just received"));
    Serial.println(inChar);
  }

#if USE_RS232
  if (rs232Initialized) {
    if (RS232.available()) {
      char incomingChar = RS232.read();

      if (incomingChar == '$') {
        if (bufferIndex > 0) {
          buffer[bufferIndex - 1] = '\0';
        }

        bufferIndex = 0;

        Serial.print(F("Received: "));
        Serial.println("---");
        Serial.println(buffer);
        Serial.println("---");

        char bufferCopy[bufferSize];
        strcpy(bufferCopy, buffer);

        if (thingFlag) {
          parseNMEA(bufferCopy);
        }

        sendUDP(buffer);
      }

      if (bufferIndex < bufferSize - 1) {
        buffer[bufferIndex] = incomingChar;
        bufferIndex++;
      }
    }
  }
#endif

  handleUDP();

  if (gpsFlag) {
    if (millis() > (endGPSTime + 1 / gpsReadFrequency * 1e3)) {
      if (millis() - gpsAt > 5000) {
        Serial.print("delayed gpsAt ");
        Serial.print(gpsAt);
        Serial.print(" age ");
        Serial.print(millis() - gpsAt);
        Serial.println("");
      }

      if ((millis() - gpsAt) > 30000) {
        setAlarm(500, "NOT OK");
      } else {
        forgetAlarm(500);
      }

      endGPSTime = millis();
    }
  }

#if (USE_DALLAS_SENSOR)
  if (oneWireInitialized) {


    if (millis() > (endOneWireTime + 1 / sensorOneWireReadFrequency * 1e3)) {
      if (sensors.isConversionComplete()) {

        float temps[MAX_TEMP_SENSORS];
        const char* names[MAX_TEMP_SENSORS];
        uint8_t validCount = 0;

        for (uint8_t i = 0; i < numTempSensors; i++) {
          float t = sensors.getTempCByIndex(i);
          if (t != DEVICE_DISCONNECTED_C && t != 85.0) {
            names[validCount] = tempSensorIds[i];
            temps[validCount] = t;

            char lowerName[5];
            strcpy(lowerName, tempSensorIds[i]);
            for (int j = 0; lowerName[j]; j++) lowerName[j] = tolower(lowerName[j]);

            thingMgr.setTransducer(lowerName, t);
            validCount++;
          } else {
            Serial.print("Error reading sensor ");
            Serial.println(i);
          }
        }

        if (validCount > 0) {
          multiSensorSendXDR("TH", validCount, names, temps);
        }

        sensors.requestTemperatures();   // start the next conversion (non-blocking)
        endOneWireTime = millis();
      }
    }

    /*
       if (millis() > (endOneWireTime + 1 / sensorOneWireReadFrequency * 1e3)) {
         sensors.requestTemperatures();

         float temps[MAX_TEMP_SENSORS];
         const char* names[MAX_TEMP_SENSORS];
         uint8_t validCount = 0;

         for (uint8_t i = 0; i < numTempSensors; i++) {
           temps[i] = sensors.getTempCByIndex(i);
           if (temps[i] != DEVICE_DISCONNECTED_C) {
             names[validCount] = tempSensorIds[i];
             temps[validCount] = temps[i];

             char lowerName[5];
             strcpy(lowerName, tempSensorIds[i]);

             for (int j = 0; lowerName[j]; j++) {
               lowerName[j] = tolower(lowerName[j]);
             }

             thingMgr.setTransducer(lowerName, temps[i]);

             validCount++;
           } else {
             Serial.print("Error reading sensor ");
             Serial.println(i);
           }
         }

         if (validCount > 0) {
           multiSensorSendXDR("TH", validCount, names, temps);
         }

         endOneWireTime = millis();
       }
    */
  }
#endif

  // REMOVED: thingFlag check - data is always stored in ThingManager

  if (signalFlag) {
    if (millis() > (endSignalTime + 1 / signalFrequency * 1e3)) {
      doSignal();
    }
  }

  if (xdrFlag) {
    if (millis() > (endXDRTime + 1 / xdrReadFrequency * 1e3)) {
      int rssi = getRssi();
      thingMgr.setRSSI(rssi);

      getClocktime();
      int rssiValue = rssi;

      float floatValue;
      floatValue = (float)rssiValue;

      float q = system_get_vdd33();

#if USE_SHT3X_SENSOR
      if (shtInitialized) {
        if (temperatureFlag and humidityFlag) {
          sendXDR("TH", "X", "RSSI", floatValue, "X", "T", tmpId, sht.getTemperature(), "C", "H", hmdId, sht.getHumidity(), "P", "X", capitalizedNuuid.c_str(), q, "X");
        }
      }
#endif

      if (signalFlag) {
        sendXDR("TH", "X", rssiId, floatValue, "X", "X", signalId, signalRule, "X", "X", responseId, responseRule, "X", "X", capitalizedNuuid.c_str(), q, "X");
      }

      endXDRTime = millis();
    }
  }

  if (millis() > (endALRTime + 1 / alrReadFrequency * 1e3)) {
    isAlarm = false;
    bool acknowledged = false;

    // Iterate through all active alarms using ThingManager
    int numAlarms = thingMgr.getActiveAlarmCount();
    for (int i = 0; i < numAlarms; i++) {
      int code;
      char errorState[12];

      if (thingMgr.getAlarmByIndex(i, code, errorState, sizeof(errorState))) {
        if (strcmp(errorState, "OK") == 0) {
          continue;
        }

        char codeStr[4];
        sprintf(codeStr, "%03d", code);

        if (strcmp(errorState, "NOT OK ACK") == 0) {
          sendALR("TH", "45453.23", codeStr, "A", "A", "An alarm");
          sendACK("TH", codeStr);
        } else {
          sendALR("TH", "45453.23", codeStr, "A", "V", "An alarm");
        }

        if (strcmp(errorState, "NOT OK") == 0) {
          Serial.println(F("ALARM "));
          Serial.print(codeStr);
          Serial.println(F(" NOT OK XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX"));
          isAlarm = true;

          if (ackFlag) {
            Serial.print(F("setAlarm"));
            Serial.print(code);
            Serial.println(F("NOT OK ACK"));

            setAlarm(code, "NOT OK ACK");
            acknowledged = true;
          }
        }
      }
    }

    ackFlag = false;

    if (isAlarm) {
      led.pattern(5);
    } else {
      led.on();
    }

    if (!alrFlag) {
      startALRTime = 0;
    }

    if (alrFlag) {
      unsigned long ageALR = millis() - startALRTime;

      if (alrLogConsoleFlag) {
        Serial.print(F("age "));
        Serial.print(ageALR);
        Serial.print(F(" ackFlag "));
        Serial.print(ackFlag);
        Serial.print(F(" startALRTime "));
        Serial.println(startALRTime);
      }

      if (startALRTime != 0 && (ageALR > autoAcknowledgeDuration)) {
        Serial.println(F(" xxxxxxxxxxxx AUTO ACKNOWLEDGE xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"));
        ackFlag = true;
      }
    }

    if (alrFlag && ackFlag) {
      startALRTime = 0;
    }

    endALRTime = millis();
  }

#if USE_SHT3X_SENSOR
  if (shtInitialized) {
    if (millis() > (endSHTTime + 1 / sensorSHTReadFrequency * 1e3)) {
      if (sht.readSample()) {
        temperatureSHT = sht.getTemperature();
        humiditySHT = sht.getHumidity();

        thingMgr.setTemperature(temperatureSHT);
        thingMgr.setHumidity(humiditySHT);
      } else {
        Serial.print("SHTX error in readSample()\n");
      }

      endSHTTime = millis();
    }
  }
#endif

  //#if (bmeFlag)
#if USE_BME680_SENSOR
  if (bme680Initialized) {
    Serial.print(F("Reading started at "));
    Serial.print(millis());
    Serial.print(F(" and will finish at "));
    Serial.println(endTime);

    if (bme.endReading()) {
    }

    //  if (bmeFlag && (micros() > (startTimeBMESensorRead + 1 / sensorBMEReadFrequency * 1e6))) {
    if (bme680Initialized && (micros() > (startTimeBMESensorRead + 1 / sensorBMEReadFrequency * 1e6))) {
      char prs[5];
      char hmd[5];
      char tmp[5];
      char gas[5];

      strcpy(prs, "PRS");
      strncat(prs, &sensorAlpha, 1);

      strcpy(tmp, "TMP");
      strncat(tmp, &sensorAlpha, 1);

      strcpy(hmd, "HMD");
      strncat(hmd, &sensorAlpha, 1);

      strcpy(gas, "GAS");
      strncat(gas, &sensorAlpha, 1);


      if (bme680Initialized) {
        sendXDR("TH", "P", prs, bme.pressure / 100.0, "B", "T", tmp, bme.temperature, "C", "H", hmd, bme.humidity, "P", "X", gas, bme.gas_resistance / 1000.0, "X");
      }

      endTime = bme.beginReading();
      if (endTime == 0) {
      }
    }
  }
#endif

#if USE_WIFISCAN
  if (wifiScanFlag) {
    //Serial.print("Wifiscan enabled");
    if ((millis() > (endWiFiTime + 1 / wifiReadFrequency * 1e3)) || endWiFiTime == 0) {
      Serial.print("Scanning Wifi");
      int rssi = getRssi();
      thingMgr.setRSSI(rssi);
      makeWiFi();
      endWiFiTime = millis();
    }
  }
#endif

  if (httpsPushInitialized) {
    if (millis() > (endWhitefoxTime + 1 / whitefoxFrequency * 1e3)) {
      Serial.println("handleWhitefox");

      if (debugThing) {
        thingMgr.setMillis(millis());
      }

      getClocktime();

      // Update WiFi info if connected
      if (wifiConnected) {
        //      if (WiFi.status() == WL_CONNECTED) {
        int rssi = getRssi();
        thingMgr.setWifi(WiFi.SSID(), rssi);
      }

      handleWhitefox();

      endWhitefoxTime = millis();
    }
  }

  //  wifiManager.process();
  elapsedTimeLoop = millis() - startLoopTime;
  yield();
}
