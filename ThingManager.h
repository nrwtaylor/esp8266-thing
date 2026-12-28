#ifndef THING_MANAGER_H
#define THING_MANAGER_H

#include <ArduinoJson.h>

// Forward declarations
class ThingManager {
private:
    // Core data storage - these persist across cycles
    struct PersistentData {
        String uuid;
        String nuuid;
        String capitalizedNuuid;
        
        // WiFi info
        String wifiSsid;
        int rssi;
        
        // Sensor readings (only latest values)
        float temperature;
        float humidity;
        bool hasTemperature;
        bool hasHumidity;
        
        // Location data
        double latitude;
        double longitude;
        int gpsQuality;
        int gpsSatellites;
        float altitude;
        unsigned long gpsUpdatedAt;
        
        // Signal data
        float requestedSignalValue;
        String signalMode;
        float responseValue;
        
        // Timing
        String timestamp;
        unsigned long posixTime;
        unsigned long millisAt;
        
        // System
        unsigned int freeMemory;
        
        PersistentData() : 
            rssi(0), 
            temperature(0), 
            humidity(0),
            hasTemperature(false),
            hasHumidity(false),
            latitude(0), 
            longitude(0), 
            gpsQuality(0),
            gpsSatellites(0),
            altitude(0),
            gpsUpdatedAt(0),
            requestedSignalValue(0),
            responseValue(0),
            posixTime(0),
            millisAt(0),
            freeMemory(0) {}
    };
    
    PersistentData data;
    
    // Transducers - using a simple fixed-size map
    static const int MAX_TRANSDUCERS = 50;
    struct Transducer {
        char name[8];  // e.g., "VLT0", "AMP0", "TMPQ"
        float value;
        bool active;
    };
    Transducer transducers[MAX_TRANSDUCERS];
    
    // Alarms - using a fixed-size array
    static const int MAX_ALARMS = 20;
    struct Alarm {
        int code;           // e.g., 205, 215, 260
        char state[12];     // "OK", "NOT OK", "NOT OK ACK"
        bool active;
    };
    Alarm alarms[MAX_ALARMS];
    
    // WiFi scan results
    static const int MAX_WIFI_NETWORKS = 20;
    struct WifiNetwork {
        String ssid;
        int rssi;
        bool active;
    };
    WifiNetwork wifiNetworks[MAX_WIFI_NETWORKS];
    int wifiNetworkCount;
    
public:
    ThingManager() : wifiNetworkCount(0) {
        // Initialize transducers
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            transducers[i].active = false;
            transducers[i].name[0] = '\0';
            transducers[i].value = 0.0f;
        }
        
        // Initialize alarms
        for (int i = 0; i < MAX_ALARMS; i++) {
            alarms[i].active = false;
            alarms[i].code = 0;
            strcpy(alarms[i].state, "OK");
        }
        
        // Initialize WiFi networks
        for (int i = 0; i < MAX_WIFI_NETWORKS; i++) {
            wifiNetworks[i].active = false;
        }
    }
    
    // === Setters for persistent data ===
    void setUuid(const String& uuid) { data.uuid = uuid; }
    void setNuuid(const String& nuuid) { 
        data.nuuid = nuuid; 
        data.capitalizedNuuid = nuuid;
        data.capitalizedNuuid.toUpperCase();
    }
    void setWifi(const String& ssid, int rssiValue) {
        data.wifiSsid = ssid;
        data.rssi = rssiValue;
    }
    void setRSSI(int rssiValue) {
        data.rssi = rssiValue;
    }
    void setTemperature(float temp) {
        data.temperature = temp;
        data.hasTemperature = true;
    }
    void setHumidity(float hum) {
        data.humidity = hum;
        data.hasHumidity = true;
    }
    void setLocation(double lat, double lon, int quality, int sats, float alt) {
        data.latitude = lat;
        data.longitude = lon;
        data.gpsQuality = quality;
        data.gpsSatellites = sats;
        data.altitude = alt;
        data.gpsUpdatedAt = millis();
    }
    void setSignal(float requested, const String& mode, float response) {
        data.requestedSignalValue = requested;
        data.signalMode = mode;
        data.responseValue = response;
    }
    void setTimestamp(const String& ts) { data.timestamp = ts; }
    void setPosixTime(unsigned long posix) { data.posixTime = posix; }
    void setMillis(unsigned long ms) { data.millisAt = ms; }
    void setMemory(unsigned int mem) { data.freeMemory = mem; }
    
    // === Transducer management ===
    bool setTransducer(const char* name, float value) {
        // Check if it already exists
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (transducers[i].active && strcmp(transducers[i].name, name) == 0) {
                transducers[i].value = value;
                return true;
            }
        }
        
        // Find empty slot
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (!transducers[i].active) {
                strncpy(transducers[i].name, name, 7);
                transducers[i].name[7] = '\0';
                transducers[i].value = value;
                transducers[i].active = true;
                return true;
            }
        }
        
        return false; // No space
    }
    
    bool getTransducer(const char* name, float& value) {
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (transducers[i].active && strcmp(transducers[i].name, name) == 0) {
                value = transducers[i].value;
                return true;
            }
        }
        return false;
    }
    
    bool hasTransducer(const char* name) {
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (transducers[i].active && strcmp(transducers[i].name, name) == 0) {
                return true;
            }
        }
        return false;
    }
    
    // === Alarm management ===
    bool setAlarm(int code, const char* state) {
        // Check if it already exists
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active && alarms[i].code == code) {
                strncpy(alarms[i].state, state, 11);
                alarms[i].state[11] = '\0';
                return true;
            }
        }
        
        // Find empty slot
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (!alarms[i].active) {
                alarms[i].code = code;
                strncpy(alarms[i].state, state, 11);
                alarms[i].state[11] = '\0';
                alarms[i].active = true;
                return true;
            }
        }
        
        return false; // No space
    }
    
    bool getAlarm(int code, char* state, size_t stateSize) {
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active && alarms[i].code == code) {
                strncpy(state, alarms[i].state, stateSize - 1);
                state[stateSize - 1] = '\0';
                return true;
            }
        }
        return false;
    }
    
    void clearAlarm(int code) {
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active && alarms[i].code == code) {
                alarms[i].active = false;
                break;
            }
        }
    }
    
    // === Alarm iteration ===
    int getActiveAlarmCount() {
        int count = 0;
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active) count++;
        }
        return count;
    }
    
    bool getAlarmByIndex(int index, int& code, char* state, size_t stateSize) {
        int activeIndex = 0;
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active) {
                if (activeIndex == index) {
                    code = alarms[i].code;
                    strncpy(state, alarms[i].state, stateSize - 1);
                    state[stateSize - 1] = '\0';
                    return true;
                }
                activeIndex++;
            }
        }
        return false;
    }
    
    // === WiFi scan results ===
    void clearWifiNetworks() {
        wifiNetworkCount = 0;
        for (int i = 0; i < MAX_WIFI_NETWORKS; i++) {
            wifiNetworks[i].active = false;
        }
    }
    
    bool addWifiNetwork(const String& ssid, int rssi) {
        if (wifiNetworkCount >= MAX_WIFI_NETWORKS) return false;
        
        wifiNetworks[wifiNetworkCount].ssid = ssid;
        wifiNetworks[wifiNetworkCount].rssi = rssi;
        wifiNetworks[wifiNetworkCount].active = true;
        wifiNetworkCount++;
        return true;
    }
    
    // === JSON Generation ===
    // This is the ONLY place we create ArduinoJson documents
    // They are created fresh each time and immediately serialized

    bool buildThingJson(char* buffer, size_t bufferSize) {
    //bool buildThingJson(char* buffer, size_t bufferSize, bool includeWifi = true) {
        // Use a temporary document that gets destroyed after serialization
        DynamicJsonDocument doc(4096);  // Adjust size based on your needs
        
        // Build the structure
        doc["from"] = data.uuid;
        doc["to"] = "snapshot";
        doc["subject"] = "quiet";
        
        JsonObject vars = doc.createNestedObject("variables");
        
        // Add basic data
        if (data.wifiSsid.length() > 0) {
            vars["wifi"] = data.wifiSsid;
        }
        if (data.rssi != 0) {
            vars["rssi"] = data.rssi;
        }
        
        // Add sensor data
        if (data.hasTemperature) {
            vars["temperature"] = data.temperature;
        }
        if (data.hasHumidity) {
            vars["humidity"] = data.humidity;
        }
        
        // Add location if valid
        if (data.gpsUpdatedAt > 0) {
            JsonObject loc = vars.createNestedObject("location");
            loc["latitude"] = data.latitude;
            loc["longitude"] = data.longitude;
            loc["quality"] = data.gpsQuality;
            loc["satellites"] = data.gpsSatellites;
            loc["altitude"] = data.altitude;
            loc["updated_at"] = data.gpsUpdatedAt;
        }
        
        // Add transducers
        JsonObject trans = vars.createNestedObject("transducers");
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (transducers[i].active) {
                trans[transducers[i].name] = transducers[i].value;
            }
        }
        
        // Add alarms
        JsonObject alrms = vars.createNestedObject("alarms");
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active) {
                char codeStr[4];
                sprintf(codeStr, "%03d", alarms[i].code);
                alrms[codeStr] = alarms[i].state;
            }
        }
        
        // Add signal data
        if (data.signalMode.length() > 0) {
            JsonObject sig = vars.createNestedObject("signal");
            sig["requested_value"] = data.requestedSignalValue;
            sig["mode"] = data.signalMode;
            vars["response"] = data.responseValue;
        }
        
        // Add WiFi networks if requested
        if (wifiNetworkCount > 0) {
//        if (includeWifi && wifiNetworkCount > 0) {
            JsonArray wifis = vars.createNestedArray("wifis");
            for (int i = 0; i < wifiNetworkCount && i < MAX_WIFI_NETWORKS; i++) {
                if (wifiNetworks[i].active) {
                    wifis.add(wifiNetworks[i].ssid);
                }
            }
        }
        
        // Add timing
        if (data.timestamp.length() > 0) {
            vars["timestamp"] = data.timestamp;
        }
        if (data.posixTime > 0) {
            vars["posix_time"] = data.posixTime;
        }
        if (data.millisAt > 0) {
            vars["millis"] = data.millisAt;
        }
        
        // Add memory
        if (data.freeMemory > 0) {
            vars["memory"] = data.freeMemory;
        }
        
        // Serialize to buffer
        size_t len = serializeJson(doc, buffer, bufferSize);
        
        // Document is automatically destroyed here, freeing all memory
        return len > 0 && len < bufferSize;
    }
    
    // For debugging - print current state
    void printState() {
        Serial.println(F("=== ThingManager State ==="));
        Serial.print(F("UUID: ")); Serial.println(data.uuid);
        Serial.print(F("WiFi: ")); Serial.print(data.wifiSsid);
        Serial.print(F(" RSSI: ")); Serial.println(data.rssi);
        
        Serial.println(F("Transducers:"));
        for (int i = 0; i < MAX_TRANSDUCERS; i++) {
            if (transducers[i].active) {
                Serial.print(F("  "));
                Serial.print(transducers[i].name);
                Serial.print(F(": "));
                Serial.println(transducers[i].value);
            }
        }
        
        Serial.println(F("Alarms:"));
        for (int i = 0; i < MAX_ALARMS; i++) {
            if (alarms[i].active) {
                Serial.print(F("  "));
                Serial.print(alarms[i].code);
                Serial.print(F(": "));
                Serial.println(alarms[i].state);
            }
        }
        
        Serial.print(F("Memory: ")); Serial.println(data.freeMemory);
        Serial.println(F("========================"));
    }
};

#endif // THING_MANAGER_H
