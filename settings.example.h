#ifndef SETTINGS_H
#define SETTINGS_H

/*
 * Example configuration for the ESP8266 firmware.
 *
 * Copy this file to settings.h and enter your actual values.
 * Do not commit settings.h if it contains private credentials.
 */

// -----------------------------------------------------------------------------
// Wi-Fi credentials
// -----------------------------------------------------------------------------

#define WIFI_SSID       "YOUR_WIFI_SSID"
#define WIFI_PASSWORD   "YOUR_WIFI_PASSWORD"

// -----------------------------------------------------------------------------
// Device registration
// -----------------------------------------------------------------------------

#define REGISTRATION_TOKEN  "YOUR_REGISTRATION_TOKEN"

// -----------------------------------------------------------------------------
// Remote server
// -----------------------------------------------------------------------------

#define SERVER_HOST     "stackr.ca"
#define SERVER_PORT     443
#define SERVER_PATH     "/api/message"

// -----------------------------------------------------------------------------
// Optional provisioning endpoint
// -----------------------------------------------------------------------------

#define PROVISIONING_PATH   "/api/exchange"

// -----------------------------------------------------------------------------
// Firmware configuration
// -----------------------------------------------------------------------------

// Sensor selection:
// 0 = None
// 1 = SHT3x
// 2 = Dallas / OneWire
// 3 = BME680

#define SENSOR_TYPE 2

// Feature switches
#define SENSOR_HTTPS_PUSH       0
#define SENSOR_UDP_BROADCAST    1
#define USE_RS232               0
#define USE_LOCATION            0
#define USE_WIFISCAN            0
#define USE_SESSION_TOKEN       0
#define USE_DH_KEY_EXCHANGE     0
#define USE_TRANSDUCERS         0

#endif // SETTINGS_H
