
#include <merlinNetwork.h>
#include <merlinUpdateWebServer.h>

#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include "Wire.h"
#include <TimeLib.h>
#include <math.h>

#include "OLEDDisplayFonts.h"

#include "SSD1306.h"


#define DEBUG 1
#ifdef DEBUG
#define DEBUG_PRINT(x) Serial.print(x)
#define DEBUG_PRINTLN(x) Serial.println(x)
#define DEBUG_PRINTLNDEC(x, DEC) Serial.println(x, DEC)
#else
#define DEBUG_PRINT(x)
#define DEBUG_PRINTLN(x)
#define DEBUG_PRINTLNDEC(x, DEC)
#endif

#define UPDATE_READINGSDATA_INTERVAL_MILLISECS 1800000UL // Update every 30 minutes
#define UPDATE_WIFICHECK_INTERVAL_MILLISECS 60000UL // Update every minute
#define UPDATE_DISPLAY_INTERVAL_MILLISECS 3000UL // Switch display every 3 seconds
#define UPDATE_CLOCK_INTERVAL_MILLISECS 60000UL // Check the UK clock offset every minute
unsigned long _runWifiReconnect;
unsigned long _runDisplaySwitch;
unsigned long _runBMEReadings;
unsigned long _runClockCheck;

static const uint8_t BME280_I2C_ADDRESS = 0x76;
Adafruit_BME280 _bme; // I2C

#define NUMREADINGSTOTAL 36
float _temperatures[NUMREADINGSTOTAL];
float _humidities[NUMREADINGSTOTAL];
float _pressures[NUMREADINGSTOTAL];
uint8_t _numreadings = 0;
uint8_t _readingWriteIndex = 0;
bool _sensorReady = false;
bool _isBritishSummerTime = false;

int _brightness = 100;
bool _isDisplayOn = true;

SSD1306 _display(0x3c, D2, D3);

float CurrentObservation_relative_humidity;
float CurrentObservation_temp_c;
float CurrentObservation_pressure_mb;
float CurrentObservation_dew_point;
String getPressure_mb() { return String(CurrentObservation_pressure_mb, 0); }
String getRelHum() { return String(CurrentObservation_relative_humidity, 0); }
String getDewPoint() { return String(CurrentObservation_dew_point, 1); }
String getCurrC() { return String(CurrentObservation_temp_c, 1); }

byte _displayscreen = 0;


void mqttTransmitCustomStat() {}
void mqttTransmitSensorStat() {
	mqttPublishStat("Temperature", getCurrC(), true);
	mqttPublishStat("Pressure", getPressure_mb(), true);
	mqttPublishStat("Humidity", getRelHum(), true);
	mqttPublishStat("DewPoint", getDewPoint(), true);

	//Date + Dew Point, Temperature,Humidity
	String __outStr = "{\"value1\":\"" + getDewPoint() + "\", \"value2\":\"" + getCurrC() + "\",\"value3\":\"" + getRelHum() + "\"}";
	mqttPublishStat("studioTPH", __outStr, false);
}

void mqttTransmitCustomSubscribe() {}

void mqttSendSensorStat()
{
	if (!_mqttClient.connected()) { mqttReconnect(); }
	if (_mqttClient.connected()) { mqttTransmitSensorStat(); }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
	DEBUG_PRINT("Message arrived [");
	DEBUG_PRINT(topic);
	DEBUG_PRINT("] ");

	char message_buff[MQTT_MAX_PACKET_SIZE];
	if (length >= sizeof(message_buff)) {
		DEBUG_PRINTLN(F("MQTT payload too long; ignoring"));
		return;
	}
	unsigned int i = 0;
	for (i = 0; i < length; i++) { message_buff[i] = payload[i]; }
	message_buff[i] = '\0';
	String __payloadString = String(message_buff);

	__payloadString.trim();

	DEBUG_PRINTLN(__payloadString);

	String __incoming = String(topic);
	__incoming.trim();

	_lastMQTTMessage = __incoming + " " + __payloadString;

	if (__incoming == "cmnd/" + String(_deviceClientName) + "/reset")
	{
		ESP.restart();
	}


	if (__incoming == "cmnd/" + String(_deviceClientName) + "/sendstat")
	{
		mqttSendInitStat();
		mqttSendSensorStat();

	}

	if (__incoming == "cmnd/mcmddevices/brightness")
	{
		const char* __brightnessText = __payloadString.c_str();
		char* __brightnessEnd = nullptr;
		long __parsedBrightness = strtol(__brightnessText, &__brightnessEnd, 10);
		if (__brightnessEnd == __brightnessText || *__brightnessEnd != '\0') {
			DEBUG_PRINTLN(F("Ignoring invalid brightness value"));
			return;
		}
		int __newBrightness = (int)constrain(__parsedBrightness, 0L, 100L);
		if (__newBrightness == _brightness) { return; }

		_brightness = __newBrightness;

		const int __contrastVal = map(_brightness, 0, 100, 0, 255);
		DEBUG_PRINT("Display SetContrast: "); DEBUG_PRINTLNDEC(__contrastVal, 0);

		_isDisplayOn = (_brightness > 0);
		if (_brightness == 0)
		{
			_display.displayOff();
		}
		else
		{
			_display.displayOn();
			_display.setContrast(__contrastVal);
		}

		return;
	}
}

double computeDewPoint2(double celsius, double humidity)
{
	double RATIO = 373.15 / (273.15 + celsius);  // RATIO was originally named A0, possibly confusing in Arduino context
	double SUM = -7.90298 * (RATIO - 1);
	SUM += 5.02808 * log10(RATIO);
	SUM += -1.3816e-7 * (pow(10, (11.344 * (1 - 1 / RATIO))) - 1);
	SUM += 8.1328e-3 * (pow(10, (-3.49149 * (RATIO - 1))) - 1);
	SUM += log10(1013.246);
	double VP = pow(10, SUM - 3) * humidity;
	double T = log(VP / 0.61078);   // temp var
	return (241.88 * T) / (17.558 - T);
}

// Show a short status message on the OLED.
void DisplayOut(const String& outStr)
{
	if (!_isDisplayOn) { return; }
	_display.clear();
	_display.setTextAlignment(TEXT_ALIGN_CENTER);
	_display.setFont(ArialMT_Plain_10);
	DEBUG_PRINTLN(outStr);
	_display.drawString(64, 10, outStr);
	_display.display();
}

// Fill a triangle
void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2) {

	int16_t a, b, y, last;
	// Sort coordinates by Y order (y2 >= y1 >= y0)
	if (y0 > y1) { _swap_int16_t(y0, y1); _swap_int16_t(x0, x1); }
	if (y1 > y2) { _swap_int16_t(y2, y1); _swap_int16_t(x2, x1); }
	if (y0 > y1) { _swap_int16_t(y0, y1); _swap_int16_t(x0, x1); }

	if (y0 == y2) { // Handle awkward all-on-same-line case as its own thing
		a = b = x0;
		if (x1 < a)      a = x1;
		else if (x1 > b) b = x1;
		if (x2 < a)      a = x2;
		else if (x2 > b) b = x2;
		_display.drawHorizontalLine(a, y0, b - a + 1);
		//writeFastHLine(a, y0, b - a + 1);
		return;
	}

	int16_t
		dx01 = x1 - x0,
		dy01 = y1 - y0,
		dx02 = x2 - x0,
		dy02 = y2 - y0,
		dx12 = x2 - x1,
		dy12 = y2 - y1;
	int32_t
		sa = 0,
		sb = 0;

	// For upper part of triangle, find scanline crossings for segments
	// 0-1 and 0-2.  If y1=y2 (flat-bottomed triangle), the scanline y1
	// is included here (and second loop will be skipped, avoiding a /0
	// error there), otherwise scanline y1 is skipped here and handled
	// in the second loop...which also avoids a /0 error here if y0=y1
	// (flat-topped triangle).
	if (y1 == y2) last = y1;   // Include y1 scanline
	else         last = y1 - 1; // Skip it
	for (y = y0; y <= last; y++) {
		a = x0 + sa / dy01;
		b = x0 + sb / dy02;
		sa += dx01;
		sb += dx02;
		/* longhand:
		a = x0 + (x1 - x0) * (y - y0) / (y1 - y0);
		b = x0 + (x2 - x0) * (y - y0) / (y2 - y0);
		*/
		if (a > b) _swap_int16_t(a, b);
		//writeFastHLine(a, y, b - a + 1);
		_display.drawHorizontalLine(a, y, b - a + 1);
	}

	// For lower part of triangle, find scanline crossings for segments
	// 0-2 and 1-2.  This loop is skipped if y1=y2.
	sa = dx12 * (y - y1);
	sb = dx02 * (y - y0);
	for (; y <= y2; y++) {
		a = x1 + sa / dy12;
		b = x0 + sb / dy02;
		sa += dx12;
		sb += dx02;
		/* longhand:
		a = x1 + (x2 - x1) * (y - y1) / (y2 - y1);
		b = x0 + (x2 - x0) * (y - y0) / (y2 - y0);
		*/
		if (a > b) _swap_int16_t(a, b);
		//writeFastHLine(a, y, b - a + 1);
		_display.drawHorizontalLine(a, y, b - a + 1);
	}
}

void drawChange(int numReadings, float firstValue, float lastValue) {
	if (numReadings <= 1) return;

	if (lastValue > firstValue)//up
	{
		fillTriangle(57,12, 69,12, 63,0);
	}
	if (firstValue > lastValue)//down
	{
		fillTriangle(57,51, 69,51, 63,63);
	}
}

void drawDHT() {
	if (!_isDisplayOn) { return; }
	_display.clear();
	_display.setColor(WHITE);
	_display.setTextAlignment(TEXT_ALIGN_LEFT);
	_display.setFont(ArialMT_Plain_24);

	String __outStr = "";
	switch (_displayscreen)
	{
	case 0:
		__outStr = getCurrC() + F("°C");
		if (_numreadings > 1) {
			const uint8_t __oldestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - _numreadings) % NUMREADINGSTOTAL;
			const uint8_t __latestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - 1) % NUMREADINGSTOTAL;
			drawChange(_numreadings, _temperatures[__oldestIndex], _temperatures[__latestIndex]);
		}
		break;
	case 1:
		__outStr = getRelHum() + F("%");
		if (_numreadings > 1) {
			const uint8_t __oldestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - _numreadings) % NUMREADINGSTOTAL;
			const uint8_t __latestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - 1) % NUMREADINGSTOTAL;
			drawChange(_numreadings, _humidities[__oldestIndex], _humidities[__latestIndex]);
		}
		break;
	case 2:
		__outStr = getPressure_mb() + F("mb");
		if (_numreadings > 1) {
			const uint8_t __oldestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - _numreadings) % NUMREADINGSTOTAL;
			const uint8_t __latestIndex = (_readingWriteIndex + NUMREADINGSTOTAL - 1) % NUMREADINGSTOTAL;
			drawChange(_numreadings, _pressures[__oldestIndex], _pressures[__latestIndex]);
		}
		break;
	case 3:
		__outStr = _timeClient.getFormattedTime();
		break;
	default:
		break;
	}

	_display.drawString((128 - _display.getStringWidth(__outStr)) / 2, 20, __outStr);

	if (WiFi.status() == WL_CONNECTED)
		_display.fillCircle(128 - 6, 64 - 6, 3);

	_display.display();
}

uint8_t lastSundayInMonth(int yearValue, int monthValue) {
	const uint8_t __lastDay = monthValue == 2
		? (isLeapYear(yearValue) ? 29 : 28)
		: ((monthValue == 4 || monthValue == 6 || monthValue == 9 || monthValue == 11) ? 30 : 31);

	tmElements_t __date = {};
	__date.Year = CalendarYrToTm(yearValue);
	__date.Month = monthValue;
	__date.Day = __lastDay;
	return __lastDay - weekday(makeTime(__date)) + 1;
}

bool isBritishSummerTime(time_t utcTime) {
	const int __year = year(utcTime);
	const int __month = month(utcTime);
	const int __day = day(utcTime);
	const int __hour = hour(utcTime);

	if (__month > 3 && __month < 10) { return true; }
	if (__month < 3 || __month > 10) { return false; }

	if (__month == 3) {
		const uint8_t __transitionDay = lastSundayInMonth(__year, 3);
		return __day > __transitionDay || (__day == __transitionDay && __hour >= 1);
	}

	const uint8_t __transitionDay = lastSundayInMonth(__year, 10);
	return __day < __transitionDay || (__day == __transitionDay && __hour < 1);
}

void refreshBritishTime() {
	_timeClient.setTimeOffset(0);
	_timeClient.update();
	const unsigned long __utcEpoch = _timeClient.getEpochTime();

	if (__utcEpoch < 1577836800UL) {
		_timeClient.setTimeOffset(_isBritishSummerTime ? 3600 : 0);
		DEBUG_PRINTLN(F("NTP time unavailable; retaining the current UK offset"));
		return;
	}

	_isBritishSummerTime = isBritishSummerTime((time_t)__utcEpoch);
	const long __offsetSeconds = _isBritishSummerTime ? 3600 : 0;
	_timeClient.setTimeOffset(__offsetSeconds);
	_unixTime = __utcEpoch;
	DEBUG_PRINTLN(_isBritishSummerTime ? F("British Summer Time (UTC+1)") : F("Greenwich Mean Time (UTC+0)"));
}

bool initializeBmeSensor() {
	_sensorReady = _bme.begin(BME280_I2C_ADDRESS, &Wire);
	if (!_sensorReady) {
		DEBUG_PRINTLN(F("Could not find a valid BME280 sensor; will retry on the next reading"));
		return false;
	}
	DEBUG_PRINTLN(F("BME280 sensor ready"));
	return true;
}

void updateWeatherData() {
	DEBUG_PRINT(F("Free Heap: "));
	DEBUG_PRINTLN(ESP.getFreeHeap());

	DisplayOut("Updating Weather");
	if (!_sensorReady && !initializeBmeSensor()) {
		return;
	}

	const float __temperature = _bme.readTemperature();
	const float __humidity = _bme.readHumidity();
	const float __pressure = _bme.readPressure() / 100.0F;
	if (!isfinite(__temperature) || !isfinite(__humidity) || __humidity <= 0.0F ||
		__humidity > 100.0F || !isfinite(__pressure) || __pressure <= 0.0F) {
		_sensorReady = false;
		DEBUG_PRINTLN(F("Invalid BME280 reading; keeping the last valid values"));
		return;
	}

	CurrentObservation_temp_c = __temperature;
	CurrentObservation_relative_humidity = __humidity;
	CurrentObservation_pressure_mb = __pressure;
	CurrentObservation_dew_point = computeDewPoint2(__temperature, __humidity);

	_temperatures[_readingWriteIndex] = __temperature;
	_pressures[_readingWriteIndex] = __pressure;
	_humidities[_readingWriteIndex] = __humidity;
	_readingWriteIndex = (_readingWriteIndex + 1) % NUMREADINGSTOTAL;
	if (_numreadings < NUMREADINGSTOTAL) {
		_numreadings++;
	}

	DEBUG_PRINTLN("Number of readings: " + String(_numreadings) + " & new TPH [" +
		String(__temperature, 1) + "," + String(__pressure, 1) + "," + String(__humidity, 1) + "]");

	mqttSendSensorStat();
}


void setupHTTPUpdateServer() {
	_httpUpdater.setup(&_httpServer, ARDUINO_OTA_URI_SUFFIX, ARDUINO_OTA_UPDATE_USERNAME, ARDUINO_OTA_UPDATE_PASSWORD);
	DEBUG_PRINTLN("HTTPUpdateServer ready at http://" + String(_deviceClientName) + String(ARDUINO_OTA_URI_SUFFIX));
}

void setupWebServer() {
	DEBUG_PRINTLN("Handling Web Request...");

	_httpServer.on("/", []() {
		String _webClientReturnString = "<HTML>";
		_webClientReturnString.reserve(700);
		_webClientReturnString += "<HEAD>";
		_webClientReturnString += "<TITLE>MCMD Arduino</TITLE>";
		_webClientReturnString += "</HEAD>";
		_webClientReturnString += "<style>body {font: normal 12px Calibri, Arial;}</style>";
		_webClientReturnString += "<BODY>";

		_webClientReturnString += "<H1>" + String(_deviceClientName) + " IoT</H1>";
		_webClientReturnString += "<H2>Temperature:";
		_webClientReturnString += String(CurrentObservation_temp_c, 1);
		_webClientReturnString += "&deg;C</H2>";
		_webClientReturnString += "<H2>Humidity: ";
		_webClientReturnString += getRelHum();
		_webClientReturnString += "%</H2>";
		_webClientReturnString += "<H2>Pressure: ";
		_webClientReturnString += getPressure_mb();
		_webClientReturnString += "mb</H2>";
		_webClientReturnString += "<H2>Dew Point: ";
		_webClientReturnString += String(CurrentObservation_dew_point, 1);
		_webClientReturnString += "&deg;C</H2>";

		_webClientReturnString += "<hr><a href=\"/sendstat\">MQTT, re-read& send status</a><br>";

		_webClientReturnString += "<hr><br>IP Address: " + IpAddress2String(WiFi.localIP());
		_webClientReturnString += "<br>MAC Address: " + WiFi.macAddress();
		_webClientReturnString += "<br>Last MQTT message received: " + _lastMQTTMessage;

		_webClientReturnString += "<hr><a href=\"/firmware\">Upgrade Firmware</a><br>";

		_webClientReturnString += "</BODY>";
		_webClientReturnString += "</HTML>";

		_httpServer.send(200, "text/html", _webClientReturnString);

		});

	_httpServer.on("/sendstat", []() {
		mqttSendInitStat();
		mqttSendSensorStat();

		_httpServer.send(200, "text/plain", String("{\"state\": \"true\"}"));
		});



	_httpServer.on("/reset", []() {
		_httpServer.send(200, "text/plain", "Resetting");
		ESP.reset();
		});

	DEBUG_PRINTLN("Web Request Completed...");
}

void setup()
{
	_deviceClientName = MQTT_CLIENTNAME;

#ifdef DEBUG
	Serial.begin(115200);
#endif

	DEBUG_PRINTLN("Display Init");
	_display.init();
	_display.clear();
	_display.flipScreenVertically();
	_display.setContrast(255);
	_display.setFont(ArialMT_Plain_10);

	DisplayOut("Starting...");

	isWiFiConnected();

	MDNS.begin(_deviceClientName);


	setupTimeClient();
	getTimeUpdate();
	refreshBritishTime();


	DisplayOut("Init sensor");
	Wire.begin(D2, D3);
	Wire.setClock(100000);

	delay(50);
	initializeBmeSensor();

	DEBUG_PRINT(F("********** Free Heap: ")); 	DEBUG_PRINTLN(ESP.getFreeHeap());
	DEBUG_PRINTLN("Web Server config");
	setupWebServer();
	DEBUG_PRINTLN("Update Server config");
	setupHTTPUpdateServer();

	// Start the server
	DEBUG_PRINT(F("********** Free Heap: ")); 	DEBUG_PRINTLN(ESP.getFreeHeap());
	DEBUG_PRINTLN("Server starting");
	_httpServer.begin();


	DEBUG_PRINT(F("********** Free Heap: ")); 	DEBUG_PRINTLN(ESP.getFreeHeap());
	DEBUG_PRINTLN("ESP WiFi -> OTA Setup");
	setupOTA();

	MDNS.addService("http", "tcp", 80);

	// Print the IP address
	DEBUG_PRINTLN(WiFi.localIP());
	DEBUG_PRINTLN(WiFi.macAddress());
	DisplayOut("Server started");

	DisplayOut("Attempting MQTT");
	_mqttClient.setServer(MQTT_SERVER_IP, MQTT_SERVER_PORT);
	_mqttClient.setCallback(mqttCallback);
	mqttReconnect();
	mqttSendInitStat();

	DisplayOut("Do Initial BME Readings");
	updateWeatherData();

	DisplayOut("Init Complete");
	_runClockCheck = millis();
}

void loop()
{
	ArduinoOTA.handle();
	_httpServer.handleClient();
	_mqttClient.loop();

	const unsigned long __runCurrent = millis();

	if (__runCurrent - _runBMEReadings >= UPDATE_READINGSDATA_INTERVAL_MILLISECS)
	{
		_runBMEReadings = __runCurrent;
		updateWeatherData();
	}
	if (__runCurrent - _runWifiReconnect >= UPDATE_WIFICHECK_INTERVAL_MILLISECS)
	{
		_runWifiReconnect = __runCurrent;
		isWiFiConnected();

		if (!_mqttClient.connected()) { mqttReconnect(); }

	}

	if (__runCurrent - _runClockCheck >= UPDATE_CLOCK_INTERVAL_MILLISECS)
	{
		_runClockCheck = __runCurrent;
		refreshBritishTime();
	}

	if (__runCurrent - _runDisplaySwitch >= UPDATE_DISPLAY_INTERVAL_MILLISECS)
	{
		_runDisplaySwitch = __runCurrent;
		_displayscreen = (_displayscreen + 1) % 4;
		if (_isDisplayOn) { drawDHT(); }
	}
}
