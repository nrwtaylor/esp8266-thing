# ESP8266 Thing

ESP8266 firmware for collecting, processing, broadcasting, and publishing sensor and device telemetry.

The project provides two complementary communication mechanisms:

- **Periodic UDP broadcasting:** Local-network telemetry distribution using NMEA 0183 messages, allowing other devices and applications to receive sensor measurements and alarm information.
- **Remote snapshot publishing:** HTTPS submission of structured Thing data to a remote snapshotting service for processing and persistence.

Together, these capabilities allow a small, inexpensive embedded device to participate in a larger distributed information system: broadcasting its current observations locally while contributing a persistent record of its state to a remote service.

## Philosophy

### Observe, communicate, preserve

The central idea behind this project is straightforward: devices should be able to observe their environment, communicate what they observe, and make those observations useful beyond the device itself.

A sensor reading is more than a number. It is an observation of a system at a particular point in time. When observations are structured, identified, transmitted, and preserved, they become part of a larger record of how that system behaves.

This project follows a few guiding principles.

**Local communication should remain simple.**

Telemetry should be available to other devices on the local network without requiring a cloud connection or proprietary application. UDP broadcasting and established formats such as NMEA 0183 provide a straightforward way to make measurements available to multiple listeners.

**Observations should be reusable.**

Sensor measurements should not be trapped inside the firmware that produced them. Structured Thing data provides a way to represent device observations so that other systems can receive and process them.

**Current state and historical state are both valuable.**

Periodic broadcasting makes current measurements available to listeners. Snapshot publishing provides a complementary mechanism for preserving observations over time. Together, they support both immediate awareness and historical analysis.

**Devices and services should have distinct responsibilities.**

The embedded device concentrates on acquiring measurements, processing telemetry, and transmitting data. The remote service provides the infrastructure for receiving, processing, and preserving submitted Things.

**Prefer open interfaces and composable systems.**

Using familiar protocols and structured data makes it easier for different devices and applications to participate. The intention is not to create another closed monitoring ecosystem, but to contribute a useful component to a broader network of Things.

## Architecture

The firmware has two independent but complementary data paths.

```text
                    ESP8266 Thing
                          |
                Sensors and telemetry
                          |
                  Local processing
                          |
                    Thing data
                          |
                 +--------+--------+
                 |                 |
           Periodic UDP        HTTPS POST
           broadcasting        snapshot publishing
                 |                 |
                 v                 v
          Local network       Remote snapshotting
          NMEA listeners      service
                                    |
                                    v
                             Thing processing
                             and persistence
```
### Communication Model

The firmware supports two independent communication mechanisms.

- **HTTPS submission:** The device constructs a structured Thing message and submits it to the remote snapshotting service over HTTPS. This provides a path for remote processing and preservation of device observations.
- **UDP broadcasting:** The device periodically broadcasts structured NMEA 0183 sentences over the local network. These repeating broadcasts make current observations available to other networked systems without requiring the remote service.

The HTTPS submission and UDP broadcast operate independently. They serve different purposes: HTTPS carries structured messages to a remote service, while UDP provides periodic local telemetry.

### Local telemetry

The ESP8266 periodically broadcasts telemetry over UDP.

NMEA 0183 messages allow compatible instruments, applications, and other network listeners to consume the measurements without needing to communicate directly with the device.

### Remote snapshot publishing

The firmware can submit structured Thing data to a remote service over HTTPS.

The server-side implementation is associated with the [stack-agent-thing project](https://github.com/nrwtaylor/stack-agent-thing).

The device collects and constructs the information; the service receives and processes the submission and provides the snapshotting infrastructure.

These functions are independently configurable. Local UDP telemetry does not inherently require remote snapshot publishing.

## Features

- ESP8266-based sensor and device monitoring.
- Dallas/Maxim 1-Wire temperature sensor support.
- SHT3x temperature and humidity sensor support.
- BME680 environmental sensor support.
- Periodic UDP telemetry broadcasting.
- NMEA 0183 XDR sensor messages.
- Alarm-related NMEA messages, including ALR and ACK.
- NMEA checksum generation.
- Structured Thing data construction.
- Optional HTTPS publishing to a remote snapshotting service.
- Wi-Fi provisioning and recovery.
- Optional session-token authentication.
- Optional Curve25519 key exchange.
- Optional RS232 output.
- Optional location and transducer functionality.

## Hardware Platform

### Reference hardware: LOLIN D1 mini

This firmware has been developed and tested using the **LOLIN (WEMOS) D1 mini**, based on the ESP8266EX microcontroller.

The D1 mini is a compact Wi-Fi development board providing sufficient processing capability and GPIO connectivity for the sensor acquisition, telemetry broadcasting, and remote snapshot publishing functions implemented by this project.

**The LOLIN D1 mini is the reference and currently tested hardware platform.**

Although the firmware may be adaptable to other ESP8266-based boards, compatibility with other boards has not been established or verified. Different development boards can have different pin mappings, flash configurations, USB-to-serial interfaces, power arrangements, and boot behaviour.

### Hardware specifications

| Specification | Reference platform |
|---|---|
| Board | LOLIN (WEMOS) D1 mini |
| Microcontroller | ESP8266EX |
| Processor architecture | 32-bit Tensilica L106 |
| CPU frequency | 80 MHz (up to 160 MHz) |
| Wireless connectivity | 2.4 GHz Wi-Fi, 802.11 b/g/n |
| Operating voltage | 3.3 V logic |
| Digital I/O | 11 GPIO pins, subject to board-function and boot restrictions |
| Analog input | 1 ADC input |
| USB interface | USB-to-serial converter |
| Programming environment | Arduino IDE / ESP8266 Arduino Core |

Specifications refer to the D1 mini reference platform. Individual board revisions and clones may differ.

### Hardware compatibility

The project is currently tested on the LOLIN D1 mini.

Other ESP8266-based development boards may be compatible, but should be considered unverified until their GPIO assignments, boot behaviour, flash configuration, peripheral connections, and firmware operation have been tested.

Contributions testing additional hardware platforms are welcome.

## Pin assignments

The current firmware configuration uses the following ESP8266 GPIO assignments:

| Function | ESP8266 GPIO | D1 mini label |
|---|---:|---|
| 1-Wire sensor bus | GPIO0 | D3 |
| RS232 receive | GPIO14 | D5 |
| RS232 transmit | GPIO12 | D6 |
| Signal output | GPIO15 | D8 |
| Optional button | GPIO15 | D8 |

### Shared signal/button functionality

The current configuration assigns GPIO15 (D8) to both the signal output and optional button input.

This is a deliberate hardware trade-off. Not every installation requires a physical button, and the available GPIO resources on the D1 mini are limited.

Installations using both functions must account for the shared pin and any resulting electrical or functional conflicts. Where a physical button is not required, the pin can be dedicated to the signal output.

Button functionality is therefore optional and deployment-dependent rather than a mandatory hardware requirement.

**Important:** GPIO15 is an ESP8266 boot-strapping pin and must be held LOW during startup. External circuitry connected to this pin must preserve the required boot state.

The primary serial diagnostic interface operates at 115200 baud.

## UDP broadcasting and NMEA 0183

UDP broadcasting provides a local-network mechanism for distributing telemetry.

The firmware periodically transmits NMEA 0183 sentences containing supported sensor measurements and alarm information.

Supported message types include:

| Sentence | Purpose |
|---|---|
| XDR | Transducer and sensor measurements |
| ALR | Alarm condition reporting |
| ACK | Alarm acknowledgement |

NMEA checksums are generated for transmitted sentences.

The default UDP port is:

`10110`

Any compatible application or device listening on the configured network and port can receive the broadcasts.

UDP broadcasting is intended for local telemetry distribution. It does not require the remote snapshotting service to be available.

Where enabled, the firmware can also provide NMEA output over the configured RS232 interface.

## Remote snapshot publishing

The firmware can publish structured Thing data to a remote snapshotting service using HTTPS.

The associated server-side project is:

[stack-agent-thing](https://github.com/nrwtaylor/stack-agent-thing)

The ESP8266 is responsible for:

- Collecting sensor measurements and device information.
- Processing and organizing telemetry.
- Constructing the Thing representation.
- Identifying the reporting device.
- Submitting the structured data to the configured service.
- Handling the service response and reporting interval.

The remote service is responsible for receiving and processing submitted Things and providing the server-side snapshotting functionality.

This separation keeps the embedded firmware relatively lightweight while allowing the server-side system to evolve independently.

### API documentation

The service interface is documented at:

[Whitefox API Documentation](https://stackr.ca/api/whitefox/docs)

The firmware uses the configured message endpoint to submit its Thing data. Other API capabilities should not be assumed to be implemented by this firmware unless explicitly supported in the source.

### Server configuration

Server settings should be centralized in `settings.h`.

Example configuration:

```cpp
#define SERVER_HOST             "stackr.ca"
#define SERVER_PORT             443
#define SERVER_PATH             "/api/whitefox/message"
#define SERVER_VALIDATE_PATH    "/api/blackowl/auth/validate"
#define SERVER_PROVISION_PATH   "/api/blackowl/exchange"
#define SERVER_POLL_INTERVAL    30000
```

The settings shown above represent the intended configuration structure. Optional authentication and provisioning endpoints are only relevant when their corresponding firmware features are enabled.

The polling interval is expressed in milliseconds.

### Authentication and persistence

Authentication-related functionality is controlled by compile-time configuration.

A distinction should be made between successfully transmitting a message and having the remote service accept and persist a snapshot. The firmware should interpret application-level responses as well as HTTP status codes.

The precise authentication and persistence behaviour is determined by the server-side implementation and its configuration.

## Sensors and device information

The firmware supports several sensor families.

| Sensor type | Description |
|---|---|
| Dallas/Maxim 1-Wire | Temperature measurement |
| SHT3x | Temperature and humidity |
| BME680 | Environmental measurements |

The selected sensor implementation is controlled by `SENSOR_TYPE`.

| Value | Selection |
|---:|---|
| `0` | No sensor |
| `1` | SHT3x |
| `2` | Dallas/Maxim 1-Wire |
| `3` | BME680 |

The current default is `2`.

The firmware can also include ESP8266 device information, such as Wi-Fi signal strength and voltage where supported.

## Build-time configuration

The firmware uses compile-time options to select the enabled functionality.

The documented default configuration is:

| Setting | Default | Purpose |
|---|---:|---|
| `SENSOR_TYPE` | `2` | Sensor selection |
| `SENSOR_HTTPS_PUSH` | `0` | HTTPS snapshot publishing |
| `SENSOR_UDP_BROADCAST` | `1` | Periodic UDP broadcasting |
| `USE_RS232` | `0` | RS232 output |
| `USE_LOCATION` | `0` | Location functionality |
| `USE_WIFISCAN` | `0` | Wi-Fi scanning |
| `USE_SESSION_TOKEN` | `0` | Session-token authentication |
| `USE_DH_KEY_EXCHANGE` | `0` | Cryptographic key exchange |
| `USE_TRANSDUCERS` | `0` | Transducer functionality |

These settings can be changed to suit the deployment and hardware.

In particular, UDP broadcasting and HTTPS snapshot publishing are separate options.

## Wi-Fi provisioning

The firmware uses WiFiManager for Wi-Fi configuration and recovery.

Double-reset detection can be used to trigger the configuration portal, allowing network credentials and other configuration information to be entered without recompiling the firmware.

Device-specific configuration should be kept separate from publicly shared source code.

A local `settings.h` should contain actual credentials and deployment settings. A sanitized `settings.example.h` can be included in the repository to show the expected configuration.

## Dependencies

The source uses the ESP8266 Arduino framework and several supporting libraries.

Depending on the selected build configuration, dependencies include:

- ESP8266 Arduino core
- ArduinoJson
- WiFiManager
- ESP_DoubleResetDetector
- ESP8266TrueRandom
- OneButtonTiny
- Blinkenlight
- OneWire
- DallasTemperature
- SHTSensor
- Adafruit Unified Sensor
- Adafruit BME680 Library
- Crypto / Curve25519 / SHA256 components for optional cryptographic functionality

Some dependencies are only needed when their associated features are enabled.

## Building and uploading

1. Install the ESP8266 Arduino core.
2. Install the required libraries.
3. Create `settings.h` with the appropriate device and server configuration.
4. Select the sensor type and desired feature flags.
5. Select the LOLIN D1 mini board in your build environment.
6. Compile and upload the firmware.
7. Open the serial monitor at 115200 baud.
8. Verify sensor acquisition and local UDP/NMEA broadcasting.
9. If HTTPS snapshot publishing is enabled, verify that the configured service receives the submitted Thing data.

## Security considerations

- Do not commit Wi-Fi passwords, registration tokens, JWTs, private keys, or other secrets.
- Do not print credentials or authentication material to the serial console.
- Enable TLS certificate validation in production deployments.
- Reduce debug verbosity in production builds.
- Review optional authentication and key-exchange features before enabling them.
- Treat device identifiers and network configuration as potentially sensitive diagnostic information.

## Troubleshooting

### No UDP broadcasts

- Confirm `SENSOR_UDP_BROADCAST` is enabled.
- Confirm the device is connected to the expected Wi-Fi network.
- Confirm the receiving device is listening on the configured UDP port.
- Check that the selected sensor is connected and producing measurements.

### No NMEA data

- Check the sensor type selection.
- Verify sensor wiring and power.
- Check the serial diagnostic output for sensor initialization errors.

### No remote snapshots

- Confirm `SENSOR_HTTPS_PUSH` is enabled.
- Check `SERVER_HOST`, `SERVER_PORT`, and `SERVER_PATH`.
- Verify DNS resolution and network connectivity.
- Confirm the server accepts the submitted Thing payload.
- Inspect the application-level response, not just the HTTP status.

### Authentication problems

- Verify that the relevant authentication options are enabled.
- Confirm that registration and session credentials are configured correctly.
- Check the server-side authentication requirements.
- Never expose credentials in diagnostic logs.

## Related projects

- [stack-agent-thing](https://github.com/nrwtaylor/stack-agent-thing) — Server-side Thing processing and snapshotting framework.
- [Whitefox API documentation](https://stackr.ca/api/whitefox/docs) — Service interface documentation.

## License

See [LICENSE.md](LICENSE.md) for licensing terms.

---

The intention of this project is to make useful observations available both locally and remotely: locally through simple periodic broadcasts, and remotely through structured submissions that can become part of a persistent history.

A small embedded device can therefore do more than report a reading. It can participate in an open, distributed system of Things, observations, and shared state.
