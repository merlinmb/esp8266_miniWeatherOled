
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
bool _timeSynced = false;
bool _mqttStatusSent = false;
bool _httpServerStarted = false;

#define MQTT_COMMAND_HISTORY_SIZE 5
String _mqttCommandHistory[MQTT_COMMAND_HISTORY_SIZE];
uint8_t _mqttCommandHistoryNext = 0;
uint8_t _mqttCommandHistoryCount = 0;

int _brightness = 100;
bool _isDisplayOn = true;
bool _nightScheduleActive = false;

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

void mqttTransmitCustomSubscribe() {
	mqttSubscribe("cmnd/mcmddevices/brightness");
}

void mqttSendSensorStat()
{
	if (!_mqttClient.connected()) { mqttReconnect(); }
	if (_mqttClient.connected()) { mqttTransmitSensorStat(); }
}

void applyBrightness(int brightness) {
	_brightness = brightness;
	if (_nightScheduleActive || _brightness == 0) {
		_display.displayOff();
		_isDisplayOn = false;
		return;
	}

	const int __contrastVal = map(_brightness, 0, 100, 0, 255);
	_display.displayOn();
	_display.setContrast(__contrastVal);
	_isDisplayOn = true;
}

void recordHandledMQTTCommand(const String& topic, const String& payload) {
	_lastMQTTMessage = topic + " " + payload;
	_mqttCommandHistory[_mqttCommandHistoryNext] = _lastMQTTMessage;
	_mqttCommandHistoryNext = (_mqttCommandHistoryNext + 1) % MQTT_COMMAND_HISTORY_SIZE;
	if (_mqttCommandHistoryCount < MQTT_COMMAND_HISTORY_SIZE) {
		_mqttCommandHistoryCount++;
	}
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

	if (__incoming == "cmnd/" + String(_deviceClientName) + "/reset")
	{
		recordHandledMQTTCommand(__incoming, __payloadString);
		ESP.restart();
	}


	if (__incoming == "cmnd/" + String(_deviceClientName) + "/sendstat")
	{
		recordHandledMQTTCommand(__incoming, __payloadString);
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
		recordHandledMQTTCommand(__incoming, __payloadString);
		applyBrightness(__newBrightness);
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
		__outStr = _timeSynced ? _timeClient.getFormattedTime() : F("Syncing clock");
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
	if (!_timeSynced) {
		_timeClient.forceUpdate();
	}
	else {
		_timeClient.update();
	}
	const unsigned long __utcEpoch = _timeClient.getEpochTime();

	if (__utcEpoch < 1577836800UL) {
		_timeClient.setTimeOffset(_isBritishSummerTime ? 3600 : 0);
		DEBUG_PRINTLN(F("NTP time unavailable; clock will retry"));
		return;
	}

	_timeSynced = true;
	_isBritishSummerTime = isBritishSummerTime((time_t)__utcEpoch);
	const long __offsetSeconds = _isBritishSummerTime ? 3600 : 0;
	_timeClient.setTimeOffset(__offsetSeconds);
	_unixTime = __utcEpoch;
	DEBUG_PRINTLN(_isBritishSummerTime ? F("British Summer Time (UTC+1)") : F("Greenwich Mean Time (UTC+0)"));
}

void updateNightDisplaySchedule() {
	const time_t __localTime = (time_t)_timeClient.getEpochTime();
	if (__localTime < 1577836800UL) { return; }

	const int __hour = hour(__localTime);
	const int __minute = minute(__localTime);
	const bool __shouldBeOff = __hour < 8 || __hour > 21 || (__hour == 21 && __minute >= 30);
	if (__shouldBeOff == _nightScheduleActive) { return; }

	_nightScheduleActive = __shouldBeOff;
	if (_nightScheduleActive) {
		applyBrightness(_brightness);
		DEBUG_PRINTLN(F("Night schedule: display off"));
	}
	else {
		if (_brightness == 0) { _brightness = 100; }
		applyBrightness(_brightness);
		DEBUG_PRINTLN(F("Night schedule: display on"));
	}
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

void updateWeatherData(bool publish = true) {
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

	if (publish) { mqttSendSensorStat(); }
}


void setupHTTPUpdateServer() {
	_httpUpdater.setup(&_httpServer, ARDUINO_OTA_URI_SUFFIX, ARDUINO_OTA_UPDATE_USERNAME, ARDUINO_OTA_UPDATE_PASSWORD);
	DEBUG_PRINTLN("HTTPUpdateServer ready at http://" + String(_deviceClientName) + String(ARDUINO_OTA_URI_SUFFIX));
}

void startHTTPServer() {
	if (_httpServerStarted || WiFi.status() != WL_CONNECTED) { return; }

	_httpServer.begin();
	MDNS.begin(_deviceClientName);
	MDNS.addService("http", "tcp", 80);
	_httpServerStarted = true;
	DEBUG_PRINT(F("Web server listening at http://"));
	DEBUG_PRINTLN(WiFi.localIP());
	DEBUG_PRINT(F("MAC address: "));
	DEBUG_PRINTLN(WiFi.macAddress());
	DisplayOut("Server started");
}

String escapeHtml(const String& value) {
	String escaped;
	escaped.reserve(value.length());
	for (unsigned int i = 0; i < value.length(); i++) {
		switch (value[i]) {
		case '&': escaped += F("&amp;"); break;
		case '<': escaped += F("&lt;"); break;
		case '>': escaped += F("&gt;"); break;
		case '"': escaped += F("&quot;"); break;
		case '\'': escaped += F("&#39;"); break;
		default: escaped += value[i]; break;
		}
	}
	return escaped;
}

void setupWebServer() {
	DEBUG_PRINTLN("Handling Web Request...");

	_httpServer.on("/", []() {
		const bool __mqttConnected = _mqttClient.connected();
		const bool __wifiConnected = WiFi.status() == WL_CONNECTED;
		String _webClientReturnString;
		_webClientReturnString.reserve(2200);
		_webClientReturnString += F("<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\">"
			"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
			"<title>Weather station</title><style>"
			"*{box-sizing:border-box}body{margin:0;background:#101820;color:#edf2f7;"
			"font:16px/1.5 Arial,sans-serif}.wrap{max-width:760px;margin:auto;padding:24px 16px}"
			"header,.card{background:#1b2733;border:1px solid #2d3b49;border-radius:14px;padding:20px}"
			"header{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}"
			"h1{font-size:1.35rem;margin:0}.sub,.label{color:#aab8c5}.status{display:flex;gap:8px;flex-wrap:wrap}"
			".pill{border-radius:20px;padding:5px 10px;font-size:.82rem;font-weight:bold}"
			".up{background:#153d2a;color:#8ef0b0}.down{background:#48252a;color:#ffabb2}"
			".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:12px;margin:16px 0}"
			".value{font-size:1.7rem;font-weight:bold;margin-top:8px}.card{padding:16px}"
			".section{margin-top:20px}.actions{display:flex;gap:10px;flex-wrap:wrap}"
			"a{color:#8bd5ff;text-decoration:none}.button{display:inline-block;background:#174b68;"
			"padding:10px 14px;border-radius:8px}.details{overflow-wrap:anywhere;color:#c5d0da}"
			".details p{margin:8px 0}footer{margin-top:20px;color:#8292a1;font-size:.85rem}"
			"</style></head><body><main class=\"wrap\"><header><div><h1>");
		_webClientReturnString += escapeHtml(String(_deviceClientName));
		_webClientReturnString += F("</h1><div class=\"sub\">Weather station</div></div><div class=\"status\">"
			"<span class=\"pill ");
		_webClientReturnString += __wifiConnected ? F("up\">Wi-Fi connected") : F("down\">Wi-Fi disconnected");
		_webClientReturnString += F("</span><span class=\"pill ");
		_webClientReturnString += __mqttConnected ? F("up\">MQTT connected") : F("down\">MQTT disconnected");
		_webClientReturnString += F("</span></div></header><section class=\"grid\">"
			"<article class=\"card\"><div class=\"label\">Temperature</div><div class=\"value\">");
		_webClientReturnString += String(CurrentObservation_temp_c, 1);
		_webClientReturnString += F("&deg;C</div></article><article class=\"card\"><div class=\"label\">Humidity</div><div class=\"value\">");
		_webClientReturnString += getRelHum();
		_webClientReturnString += F("%</div></article><article class=\"card\"><div class=\"label\">Pressure</div><div class=\"value\">");
		_webClientReturnString += getPressure_mb();
		_webClientReturnString += F(" mb</div></article><article class=\"card\"><div class=\"label\">Dew point</div><div class=\"value\">");
		_webClientReturnString += String(CurrentObservation_dew_point, 1);
		_webClientReturnString += F("&deg;C</div></article></section><section class=\"card section\"><div class=\"actions\">"
			"<a class=\"button\" href=\"/sendstat\">Refresh and publish MQTT status</a>"
			"<a class=\"button\" href=\"/firmware\">Update firmware</a></div></section>"
			"<section class=\"card section details\"><strong>Device details</strong><p>IP address: ");
		_webClientReturnString += IpAddress2String(WiFi.localIP());
		_webClientReturnString += F("</p><p>MAC address: ");
		_webClientReturnString += WiFi.macAddress();
		_webClientReturnString += F("</p></section><section class=\"card section details\">"
			"<strong>Last MQTT message published</strong><p>");
		_webClientReturnString += _lastPublishedMQTTMessage.length()
			? escapeHtml(_lastPublishedMQTTMessage)
			: String(F("None yet"));
		_webClientReturnString += F("</p><strong>Recent handled MQTT commands</strong>");
		if (_mqttCommandHistoryCount == 0) {
			_webClientReturnString += F("<p>None yet</p>");
		}
		else {
			_webClientReturnString += F("<ol>");
			const uint8_t __firstCommand = (_mqttCommandHistoryNext + MQTT_COMMAND_HISTORY_SIZE - _mqttCommandHistoryCount)
				% MQTT_COMMAND_HISTORY_SIZE;
			for (uint8_t __offset = 0; __offset < _mqttCommandHistoryCount; __offset++) {
				const uint8_t __commandIndex = (__firstCommand + __offset) % MQTT_COMMAND_HISTORY_SIZE;
				_webClientReturnString += F("<li>");
				_webClientReturnString += escapeHtml(_mqttCommandHistory[__commandIndex]);
				_webClientReturnString += F("</li>");
			}
			_webClientReturnString += F("</ol>");
		}
		_webClientReturnString += F("</section><footer>ESP8266 weather station</footer></main></body></html>");

		_httpServer.send(200, "text/html; charset=utf-8", _webClientReturnString);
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

	const bool __wifiConnected = isWiFiConnected();
	if (!__wifiConnected) {
		DEBUG_PRINTLN(F("Wi-Fi unavailable; web server will start when connection succeeds"));
	}

	_timeClient.setTimeOffset(0);
	_timeClient.begin();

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
	setupOTA();

	if (__wifiConnected) { startHTTPServer(); }

	_mqttClient.setServer(MQTT_SERVER_IP, MQTT_SERVER_PORT);
	_mqttClient.setCallback(mqttCallback);

	DisplayOut("Do Initial BME Readings");
	updateWeatherData(false);

	DisplayOut("Init Complete");
	_runClockCheck = millis() - UPDATE_CLOCK_INTERVAL_MILLISECS;
	_runWifiReconnect = millis() - UPDATE_WIFICHECK_INTERVAL_MILLISECS;
}

void loop()
{
	ArduinoOTA.handle();
	if (WiFi.status() == WL_CONNECTED) {
		_httpServer.handleClient();
	}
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
		const bool __wifiConnected = isWiFiConnected();
		if (__wifiConnected) { startHTTPServer(); }

		if (!__wifiConnected) {
			_mqttStatusSent = false;
		}
		else if (!_mqttClient.connected()) {
			_mqttStatusSent = false;
			mqttReconnect();
		}

		if (_mqttClient.connected() && !_mqttStatusSent) {
			mqttSendInitStat();
			mqttSendSensorStat();
			_mqttStatusSent = true;
		}

	}

	if (__runCurrent - _runClockCheck >= UPDATE_CLOCK_INTERVAL_MILLISECS)
	{
		_runClockCheck = __runCurrent;
		if (WiFi.status() == WL_CONNECTED) { refreshBritishTime(); }
	}

	updateNightDisplaySchedule();

	if (__runCurrent - _runDisplaySwitch >= UPDATE_DISPLAY_INTERVAL_MILLISECS)
	{
		_runDisplaySwitch = __runCurrent;
		_displayscreen = (_displayscreen + 1) % 4;
		if (_isDisplayOn) { drawDHT(); }
	}
}
