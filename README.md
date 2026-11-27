# ESP8266 Mini Weather OLED

A small ESP8266 weather station that reads a BME280, shows the readings on an
SSD1306 OLED, and publishes them over MQTT. It also includes a web status page
and OTA firmware update support.

This was one of my first ESP8266 projects and the start of my Arduino journey.
The original build was made with hot glue, stripboard, and some decidedly
optimistic soldering. The fact that it has kept working for years is either a
testament to the ESP8266 or proof that hot glue is an underrated engineering
material. It's been running for 8 years, time to push to github ;)

## Hardware

- ESP8266 NodeMCU v2
- BME280 I2C sensor at address `0x76`
- SSD1306 128x64 OLED at address `0x3C`
- Both I2C devices use the same bus: D2 (SDA) and D3 (SCL)

## Build and configure

This project uses PlatformIO. Before building:

1. Copy `include/connectionDetails.example.h` to `include/connectionDetails.h`.
2. Set the Wi-Fi, MQTT broker, and OTA credentials in `connectionDetails.h`.
   That local file is ignored by Git; do not commit real credentials.
3. Ensure the shared `merlinIncludes` headers used by this project are
   available at the sibling path `../libraries/merlinIncludes`, as configured
   in `platformio.ini`.
4. Build the `miniWeatherOled` PlatformIO environment:

   ```sh
   pio run -e miniWeatherOled
   ```

The project also depends on the libraries declared in `platformio.ini`.

## Behavior

- Reads and publishes sensor values every 30 minutes.
- Cycles the OLED through temperature, humidity, pressure, and time every
  3 seconds.
- Checks Wi-Fi and MQTT connectivity once per minute.
- Turns the OLED off at 9:30 PM and back on at 8:00 AM UK local time, even if
  no MQTT brightness command arrives.
- Keeps the clock in UK local time: GMT (UTC+0) in winter and BST (UTC+1) in
  summer. The BST transitions follow the UK rule: the last Sunday in March at
  01:00 UTC starts BST, and the last Sunday in October at 01:00 UTC ends it.
  The offset is checked once per minute so the device follows those transitions
  while running.
- Retains up to 36 valid readings for the on-screen trend arrows.
- Retries BME280 initialization on later scheduled readings if the sensor is
  unavailable at startup.
- Provides `/` for status, `/sendstat` to publish MQTT status, `/reset` to
  restart, and `/firmware` for the HTTP OTA updater.

MQTT brightness commands are accepted on `cmnd/mcmddevices/brightness` with
values from `0` to `100`. The device explicitly subscribes to this topic each
time it connects or reconnects. MQTT reconnect is retried once per minute when
disconnected; commands sent while offline are not replayed unless the publisher
retains them. The 9:30 PM–8:00 AM UK local-time display schedule works
independently of MQTT, using the device's NTP clock.
