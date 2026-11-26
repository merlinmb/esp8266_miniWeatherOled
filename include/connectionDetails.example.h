#pragma once

// Copy this file to connectionDetails.h and set your own local credentials.
// connectionDetails.h is excluded from Git to keep secrets out of the repository.

static const char* const WIFI_ACCESSPOINT = "your-wifi-ssid";
static const char* const WIFI_ACCESSPOINT_PASSWORD = "your-wifi-password";
static const char* const WIFI_ACCESSPOINT1 = WIFI_ACCESSPOINT;
static const char* const WIFI_ACCESSPOINT_PASSWORD1 = WIFI_ACCESSPOINT_PASSWORD;

static const char* const MQTT_CLIENTNAME = "miniweatherStation";
static const char* const MQTT_FRIENDLYNAME = MQTT_CLIENTNAME;
static const char* const MQTT_SERVER_IP = "192.168.1.10";
static const int MQTT_SERVER_PORT = 1883;

static const char* const ARDUINO_OTA_URI_SUFFIX = "/firmware";
static const char* const ARDUINO_OTA_UPDATE_USERNAME = "admin";
static const char* const ARDUINO_OTA_UPDATE_PASSWORD = "change-this-ota-password";
