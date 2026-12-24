#include "Wunderground.h"
#include "HttpUtil.h"
#include "OpenKNX.h"
#include <HTTPClient.h>
#include <WiFi.h>

#define WU_URL "http://weatherstation.wunderground.com/weatherstation/updateweatherstation.php"

void Wunderground::setup(const std::string &stationId, const std::string &key, uint8_t intervalMin)
{
    if (stationId.empty() || key.empty())
    {
        logError("Weather", "Wunderground: Stations-ID oder Schluessel fehlt, Uebertragung deaktiviert");
        return;
    }
    _login = "?ID=" + urlEncode(stationId) + "&PASSWORD=" + urlEncode(key);
    _intervalMs = (uint32_t)max<uint8_t>(intervalMin, 1) * 60000UL;
    // Erste Uebertragung nach einer Minute, dann liegen alle Messwerte vor
    _waitMs = 60000;
    _timer = millis();
    _enabled = httpTask.begin();
    logInfo("Weather", "Wunderground: Station %s alle %u min%s", stationId.c_str(), intervalMin, _enabled ? "" : " (Task-Fehler)");
}

bool Wunderground::due()
{
    const uint32_t wait = _waitMs;
    if (!_enabled || httpTask.busy() || !WiFi.isConnected() || !delayCheck(_timer, wait))
        return false;
    _timer = millis();
    return true;
}

std::string Wunderground::fields(const Data &d)
{
    std::string out;
    auto add = [&out](const char *name, float value, uint8_t decimals) {
        if (!std::isfinite(value))
            return;
        char buf[48];
        snprintf(buf, sizeof(buf), "&%s=%.*f", name, decimals, value);
        out += buf;
    };
    constexpr float MPH = 2.236936f;      // je m/s
    constexpr float INHG = 0.02952998f;   // je hPa
    constexpr float INCH = 1.0f / 25.4f;  // je mm
    out.reserve(320);
    add("tempf", d.temp * 1.8f + 32.0f, 2);
    add("humidity", d.humidity, 0);
    add("dewptf", d.dewPoint * 1.8f + 32.0f, 2);
    add("windspeedmph", d.wind * MPH, 2);
    add("windgustmph", d.gust * MPH, 2);
    add("winddir", d.windDir, 0);
    add("baromin", d.pressure * INHG, 3);
    add("rainin", d.rain1h * INCH, 3);
    add("dailyrainin", d.rainToday * INCH, 3);
    add("UV", d.uv, 1);
    add("solarradiation", d.radiation, 0);
    add("AqPM2.5", d.pm25, 1);
    add("AqPM10", d.pm10, 1);
    return out;
}

void Wunderground::submit(const Data &data)
{
    std::string f = fields(data);
    if (!_enabled || f.empty())
        return;
    {
        std::lock_guard<std::mutex> guard(_lock);
        _fields = std::move(f);
    }
    httpTask.start(this, Diag::ActWunderground);
}

void Wunderground::runHttp()
{
    std::string url = WU_URL + _login + "&action=updateraw&dateutc=now&softwaretype=OpenKNX";
    {
        std::lock_guard<std::mutex> guard(_lock);
        url += _fields;
        _fields.clear();
    }
    WiFiClient client;
    HTTPClient http;
    http.setConnectTimeout(5000);
    http.setTimeout(10000);
    // Keine Weiterleitung folgen: sie koennte auf HTTPS zeigen (Speicherbedarf)
    http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    // Kurze Antwort, danach Verbindung schliessen
    http.setReuse(false);
    int code = -1;
    bool success = false;
    std::string error;
    if (http.begin(client, url.c_str()))
    {
        code = http.GET();
        // Bei Erfolg antwortet der Server mit "success"
        if (code == HTTP_CODE_OK)
        {
            const String text = http.getString();
            success = text.indexOf("success") >= 0;
            if (!success)
                error.assign(text.c_str(), min<size_t>(text.length(), 80));
        }
        else if (code == HTTP_CODE_UNAUTHORIZED)
            error = "Stations-ID oder Schluessel falsch";
        else if (code < 0)
            error = HTTPClient::errorToString(code).c_str();
        http.end();
    }
    finish(code, success, error.c_str());
}

void Wunderground::httpNoMemory()
{
    finish(-200, false, "");
}

void Wunderground::finish(int code, bool success, const char *error)
{
    _lastCode = code;
    _lastSuccess = success;
    if (success)
    {
        _lastOk = millis();
        _failStreak = 0;
        _waitMs = _intervalMs;
        _ok = _ok + 1;
        return;
    }
    {
        std::lock_guard<std::mutex> guard(_lock);
        try
        {
            _lastError = code == -200 ? "Speichermangel" : error;
        }
        catch (const std::bad_alloc &)
        {
            _lastError.clear();
        }
    }
    if (_failStreak < 255)
        _failStreak = _failStreak + 1;
    // Bei Fehlern seltener versuchen: Wartezeit verdoppeln bis max. 1 h
    const uint32_t wait = _waitMs;
    const uint32_t base = max(wait, _intervalMs);
    _waitMs = min<uint32_t>(_failStreak > 1 ? base * 2 : base, MAX_WAIT_MS);
    // Zuletzt: die Hauptschleife meldet den Fehler, sobald sich der Zaehler aendert
    _errors = _errors + 1;
}

std::string Wunderground::lastError()
{
    std::lock_guard<std::mutex> guard(_lock);
    return _lastError;
}
