#pragma once
#include "MeasuredValue.h"
#include "OneWireSensor.h"
#include "OpenKNX.h"
#include "PressureTrend.h"
#include "ParticleStats.h"
#include "RainStatistics.h"
#include "Season.h"
#include "Sds011Sensor.h"
#include "ValueTable.h"
#include "Warnings.h"
#include "WebStatus.h"
#include "Astro.h"
#include "DegreeDays.h"
#include "DwdWarnings.h"
#include "HaDiscovery.h"
#include "Irrigation.h"
#include "InfluxWriter.h"
#include "WindStats.h"
#include "Wunderground.h"
#include "Wn90Sensor.h"

// Firmware-Version = ETS-Applikationsversion (Major.Minor) + Revision. Die Revision geht auch an
// openknx.init() (Versionsanzeige von OpenKNX in Konsole/Web-UI, dort mit Git-Hash) und muss bei
// einer neuen Applikationsversion wieder bei 0 beginnen (max. 31).
#define WX_FIRMWARE_REVISION 1
#define WX_STR2(x) #x
#define WX_STR(x) WX_STR2(x)
#define WX_FIRMWARE_VERSION "1.7." WX_STR(WX_FIRMWARE_REVISION)

class WeatherModule : public OpenKNX::Module
{
  public:
    const std::string name() override;
    const std::string version() override;
    void setup(bool configured) override;
    void loop(bool configured) override;
    void processAfterStartupDelay() override;
    void processBeforeRestart() override;
    void processInputKo(GroupObject &ko) override;

    uint16_t flashSize() override;
    void readFlash(const uint8_t *data, const uint16_t size) override;
    void writeFlash() override;

    void showHelp() override;
    bool processCommand(const std::string cmd, bool diagnoseKo) override;

  private:
    struct WindAlarm
    {
        uint8_t source = 0; // 0 Boee, 1 Wind, 2 Wind 10-min-Mittel
        float threshold = 10;
        uint32_t onDelayMs = 3000;
        uint32_t offDelayMs = 600000;
        bool state = false;
        bool timing = false;
        uint32_t since = 0;
    };

    struct MinMax
    {
        uint32_t dayKey = 0;
        float tempMin = NAN, tempMax = NAN, gustMax = NAN;
        float tempMinYesterday = NAN, tempMaxYesterday = NAN, gustMaxYesterday = NAN;
        float radToday = 0, radYesterday = NAN; // kWh/m2
        float pvToday = 0, pvYesterday = NAN;   // kWh
        float sunshineToday = 0, sunshineYesterday = NAN; // h
    };

    struct Facade
    {
        bool active = false;
        uint16_t azimuth = 180;
        uint8_t range = 80;
        uint8_t minElevation = 5;
        uint8_t maxElevation = 90;
        uint16_t threshold = 200;
        uint32_t onDelayMs = 120000;
        uint32_t offDelayMs = 900000;
        bool sun = false;
        bool timing = false;
        uint32_t since = 0;
        float irradiance = NAN;
    };

    MeasuredValue &val(WxId id) { return _values[(uint8_t)id]; }
    void set(WxId id, float value) { val(id).set(value); }

    void processWn90();
    float calcTemperature(float stationTemp, const char **source = nullptr);
    void invalidateWn90();
    void processSds();
    void updateRain();
    void updateParticles();
    void updateForecast();
    void updateWindAlarms();
    void updateStatusLed();
    void updateSunAndTwilight();
    void updateWarnings();
    void updateMinMax(float temp, float gust);
    void checkMinMaxDay();
    void updateSeason();
    void updateSolar();
    void updateAstro();
    void updateVentilation();
    void updateIrrigation();
    void updateWarnings2();
    void updateDwd();
    bool sunny(uint8_t zambretti);
    void updateFault(uint16_t ko, bool &state, bool faulty, const char *name);
    void sendValues();
    void publishMqtt();
    void publishDwd();
    std::shared_ptr<const WebStatus::Snapshot> buildStatusSnapshot();
    std::string buildInfluxBody();
    Wunderground::Data wundergroundData();

    void showValues();
    void showValuesLoop();
    void showSensors();
    void showRaw();
    void showRain();
    void showPressure();
    void showForecast();
    void showMinMax();
    void showSeason();
    void showSolar();
    void showAstro();
    void showClimate();
    void formatValue(char *buf, size_t len, const MeasuredValue &v);

    Wn90Sensor _wn90;
    Sds011Sensor _sds;
    OneWireSensor _oneWire;
    RainStatistics _rain;
    ParticleStats _pm;
    PressureTrend _pressure;
    MeasuredValue _values[WX_VALUE_COUNT];

    bool _configured = false;
    bool _sendAllowed = false;
    bool _sdsEnabled = false;
    bool _oneWireEnabled = false;
    bool _calcWithOneWire = false; // 1-Wire-Temperatur fuer abgeleitete Werte verwenden
    float _tempOffset = 0;
    int16_t _altitude = 0;

    // Wettersymbol
    float _heavyRain = 10;
    uint8_t _stormBft = 7;
    uint8_t _uvHigh = 6;
    float _sunnyRatio = 0.6f;
    float _lightRatio = NAN; // geglaettet: Helligkeit / Helligkeit bei klarem Himmel
    bool _sunny = false;
    uint32_t _forecastTimer = 0;

    WindStats _windStats;
    WindAlarm _alarms[3];
    uint32_t _alarmTimer = 0;

    float _twilightNight = 30, _twilightDay = 60;
    uint32_t _twilightDelayMs = 120000;
    int8_t _night = -1; // -1 unbekannt
    bool _twilightTiming = false;
    uint32_t _twilightSince = 0;

    float _iceThreshold = 1.0f;
    bool _frost = false;
    bool _ice = false;
    uint32_t _lastMoisture = 0;
    bool _moistureSeen = false;

    MinMax _minMax;

    float _radFactor = 1.0f;
    float _albedo = 0.2f;
    float _pvPeak = 0;
    uint8_t _pvTilt = 30;
    uint16_t _pvAzimuth = 180;
    float _pvPr = 0.8f;
    Facade _facades[6];
    uint32_t _solarLast = 0;
    float _ghi = NAN;

    // Sonnenzeiten und Mond
    bool _sunDnElevation = false;
    int16_t _sunDnOffsetRise = 0, _sunDnOffsetSet = 0; // min
    float _sunDnElevRise = 0, _sunDnElevSet = 0;
    float _sunshineThreshold = 120;
    uint32_t _astroDayKey = 0;
    Astro::SunDay _sunDay = {};
    float _moonRise = NAN, _moonSet = NAN;
    float _nextFullMoon = NAN, _nextNewMoon = NAN; // Tage seit 2000
    bool _dayNightSun = false;

    // Lueftungsempfehlung je Raum (Eingaenge vom Bus)
    struct Room
    {
        bool active = false;
        float minDiff = 1, minRh = 50, minIndoorT = 10, minOutdoorT = -5;
        float temp = NAN, hum = NAN;
        uint32_t tempTime = 0, humTime = 0;
        bool vent = false;
    };
    static constexpr uint8_t ROOMS = 6;
    Room _rooms[ROOMS];
    Irrigation _irrigation;
    DegreeDays _degreeDays;
    uint32_t _irrigationLast = 0;
    float _windHeightFactor = 1.0f; // Umrechnung Wind auf 2 m (FAO-56)
    Warnings _warnings;
    std::string _dwdEvent;
    float _dwdEventSeq = 0; // Aenderungszaehler fuer das Text-KO
    uint32_t _dwdMqttSeq = 0; // zuletzt per MQTT gesendeter Stand der DWD-Warnungsliste
    bool _dwdMqttFaulty = false;
    bool _dwdMqttConnected = false;
    uint32_t _dwdErrorsLogged = 0;
    Season _season;
    HaDiscovery _ha;
    WebStatus _web;
    InfluxWriter _influx;
    uint32_t _influxErrorsLogged = 0;
    Wunderground _wunderground;
    uint32_t _wundergroundErrorsLogged = 0;
    std::string _influxMeasurement, _influxFloor, _influxRoom, _influxSensor;

    bool _faultWn90 = false;
    bool _faultSds = false;
    bool _fault1W = false;

    // Statusanzeige auf der RGB-LED (ETS): 0 nur Prog-Modus, 1 + Stoerungen, 2 alle Zustaende.
    // Unkonfiguriert mit Stoerungen, damit z. B. ein fehlendes WLAN bei der Inbetriebnahme sichtbar ist.
    uint8_t _ledMode = 1;
    uint8_t _ledBrightness = 10;
    bool _ledHeartbeat = false;

    uint8_t _nextSend = 0;
    uint32_t _lastSendTime = 0;
    uint32_t _showTimer = 0;
    uint8_t _showNext = WX_VALUE_COUNT; // naechster Wert fuer "wx values", WX_VALUE_COUNT = keine Ausgabe
    // Mindestabstand zwischen zwei Telegrammen (ETS), damit z. B. nach dem Start nicht alle Werte gleichzeitig kommen
    uint32_t _sendSpacing = 100;
    uint32_t _rainTimer = 0;
    uint32_t _mqttInterval = 0;
    uint32_t _mqttTimer = 0;
    // MQTT-Themen (WX_MQTT_TOPICS): faellige Themen als Bitmaske, Pruefsumme und Zeitpunkt des letzten Versands
    uint8_t _mqttDue = 0;
    bool _mqttConnected = false;
    uint32_t _mqttHash[WX_MQTT_TOPIC_COUNT] = {};
    uint32_t _mqttSent[WX_MQTT_TOPIC_COUNT] = {};
};

extern WeatherModule openknxWeatherModule;
