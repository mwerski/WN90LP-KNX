#pragma once
#include "HttpTask.h"
#include <mutex>
#include <string>

// Uebertraegt Messwerte an Weather Underground (Personal Weather Station, "PWS Upload Protocol").
// Bewusst ohne TLS: ein Handshake braucht ca. 34 KB am Stueck. Stations-ID und Schluessel gehen daher im Klartext
// durchs Internet; sie duerfen weder im Log noch in Fehlertexten erscheinen.
class Wunderground : public HttpJob
{
  public:
    // Messwerte in SI-Einheiten, NAN = nicht vorhanden (Feld entfaellt)
    struct Data
    {
        float temp = NAN;       // Grad C
        float humidity = NAN;   // %
        float dewPoint = NAN;   // Grad C
        float wind = NAN;       // m/s
        float gust = NAN;       // m/s
        float windDir = NAN;    // Grad
        float pressure = NAN;   // hPa, auf Meereshoehe
        float rain1h = NAN;     // mm
        float rainToday = NAN;  // mm
        float uv = NAN;
        float radiation = NAN;  // W/m2
        float pm25 = NAN;       // ug/m3
        float pm10 = NAN;       // ug/m3
    };

    void setup(const std::string &stationId, const std::string &key, uint8_t intervalMin);
    bool enabled() const { return _enabled; }
    bool due();
    // Startet die Uebertragung; ohne einen einzigen gueltigen Messwert geschieht nichts
    void submit(const Data &data);

    uint32_t okCount() const { return _ok; }
    uint32_t errorCount() const { return _errors; }
    int lastCode() const { return _lastCode; }
    bool lastOk() const { return _lastSuccess; }
    uint32_t lastOkAge() const { return _lastOk ? (millis() - _lastOk) / 1000 : 0; }
    uint8_t failStreak() const { return _failStreak; }
    uint32_t waitSeconds() const { return _waitMs / 1000; }
    std::string lastError();

    // Abfrageteil der URL mit den Messwerten (US-Einheiten), jedes Feld beginnt mit '&'
    static std::string fields(const Data &d);

    void runHttp() override;
    void httpNoMemory() override;

  private:
    void finish(int code, bool success, const char *error);

    static constexpr uint32_t MAX_WAIT_MS = 3600000UL;

    bool _enabled = false;
    std::string _login; // ID und PASSWORD, bereits kodiert
    uint32_t _intervalMs = 300000;
    uint32_t _timer = 0;
    volatile uint32_t _waitMs = 60000;
    volatile uint8_t _failStreak = 0;

    std::mutex _lock;
    std::string _fields;    // unter _lock
    std::string _lastError; // unter _lock, wird nur aus der Hauptschleife geloggt
    volatile uint32_t _ok = 0;
    volatile uint32_t _errors = 0;
    volatile int _lastCode = 0;
    volatile bool _lastSuccess = false;
    volatile uint32_t _lastOk = 0;
};
