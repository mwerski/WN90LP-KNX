#include "InfluxWriter.h"
#include "HttpUtil.h"
#include "OpenKNX.h"
#include <HTTPClient.h>
#include <WiFi.h>

void InfluxWriter::setup(const std::string &host, uint16_t port, const std::string &db, const std::string &rp,
                         const std::string &user, const std::string &password, uint32_t intervalMs)
{
    if (host.empty() || db.empty())
    {
        logError("Weather", "InfluxDB: Server oder Datenbank fehlt, Schreiben deaktiviert");
        return;
    }
    _url = "http://" + host + ":" + std::to_string(port) + "/write?db=" + urlEncode(db) + "&precision=s";
    if (!rp.empty())
        _url += "&rp=" + urlEncode(rp);
    _user = user;
    _password = password;
    _intervalMs = max<uint32_t>(intervalMs, 10000);
    _waitMs = _intervalMs;
    _timer = millis();
    _enabled = httpTask.begin();
    logInfo("Weather", "InfluxDB: %s alle %lu s%s", _url.c_str(), _intervalMs / 1000, _enabled ? "" : " (Task-Fehler)");
}

bool InfluxWriter::due()
{
    if (!_enabled || httpTask.busy() || !WiFi.isConnected() || !delayCheck(_timer, _waitMs))
        return false;
    _timer = millis();
    return true;
}

void InfluxWriter::submit(std::string &&body)
{
    if (!_enabled || body.empty())
        return;
    {
        std::lock_guard<std::mutex> guard(_lock);
        _body = std::move(body);
    }
    httpTask.start(this, Diag::ActInflux);
}

void InfluxWriter::runHttp()
{
    std::string body;
    {
        std::lock_guard<std::mutex> guard(_lock);
        body.swap(_body);
    }

    WiFiClient client;
    HTTPClient http;
    // Grosszuegig wegen schwachem WLAN (Messdaten 3-4 KB je Anfrage)
    http.setConnectTimeout(5000);
    http.setTimeout(15000);
    int code = -1;
    if (http.begin(client, _url.c_str()))
    {
        if (!_user.empty())
            http.setAuthorization(_user.c_str(), _password.c_str());
        http.addHeader("Content-Type", "text/plain; charset=utf-8");
        code = http.POST((uint8_t *)body.data(), body.size());
        if (code != 204)
        {
            // Kein Log aus dieser Task (Logger nicht task-sicher); die Hauptschleife meldet den Fehler
            String detail = code > 0 ? http.getString() : HTTPClient::errorToString(code);
            std::lock_guard<std::mutex> guard(_lock);
            try
            {
                _lastError.assign(detail.c_str(), min<size_t>(detail.length(), 120));
            }
            catch (const std::bad_alloc &)
            {
                _lastError.clear();
            }
        }
        http.end();
    }
    _lastCode = code;
    if (code == 204)
    {
        _ok = _ok + 1;
        _lastOk = millis();
        _failStreak = 0;
        _waitMs = _intervalMs;
    }
    else
        failed();
}

void InfluxWriter::failed()
{
    // Bei Fehlern seltener versuchen: Intervall verdoppeln bis max. 5 min (schont Netz und Log)
    if (_failStreak < 255)
        _failStreak = _failStreak + 1;
    _waitMs = min<uint32_t>(_waitMs * 2, 300000UL);
    // Zuletzt: die Hauptschleife meldet den Fehler, sobald sich der Zaehler aendert
    _errors = _errors + 1;
}

void InfluxWriter::httpNoMemory()
{
    _lastCode = -200;
    {
        std::lock_guard<std::mutex> guard(_lock);
        _lastError.clear();
    }
    failed();
}

std::string InfluxWriter::lastError()
{
    std::lock_guard<std::mutex> guard(_lock);
    return _lastError;
}
