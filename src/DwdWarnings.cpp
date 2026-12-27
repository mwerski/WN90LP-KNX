#include "Diag.h"
#include "DwdWarnings.h"
#include "DwdRootCa.h"
#include "MeasuredValue.h"
#include "OpenKNX.h"
#include <ArduinoJson.h>
#include <algorithm>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <WiFi.h>
#include <mbedtls/ssl.h>

#define DWD_HOST "maps.dwd.de"

DwdWarnings dwdWarnings;
std::string DwdWarnings::s_event;

// "2026-10-15T22:52:00Z" -> Unixzeit (0 bei Fehler)
static int64_t parseIso(const char *s)
{
    int y, mo, d, h, mi, se;
    if (!s || sscanf(s, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &se) != 6)
        return 0;
    return (int64_t)MeasuredValue::daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + se;
}

// Auf hoechstens max Bytes kuerzen, ohne ein UTF-8-Zeichen zu zerschneiden
static std::string clip(const char *s, size_t max)
{
    std::string out = s ? s : "";
    if (out.size() <= max)
        return out;
    size_t n = max - 3;
    while (n > 0 && ((uint8_t)out[n] & 0xC0) == 0x80)
        n--;
    out.resize(n);
    return out + "...";
}

static uint8_t severityLevel(const char *s)
{
    if (!s)
        return 0;
    if (!strcmp(s, "Extreme"))
        return 4;
    if (!strcmp(s, "Severe"))
        return 3;
    if (!strcmp(s, "Moderate"))
        return 2;
    if (!strcmp(s, "Minor"))
        return 1;
    return 0;
}

void DwdWarnings::setup(uint32_t warnCell, uint8_t intervalMin)
{
    if (warnCell < 100000000)
    {
        logError("Weather", "DWD: ungueltige Warnzellen-ID %lu, Abruf deaktiviert", warnCell);
        return;
    }
    // Landkreise (1xxxxxxxx) und Gemeinden (sonst) liegen in verschiedenen Ebenen mit unterschiedlichem Filterfeld
    const bool district = warnCell / 100000000 == 1;
    char url[400];
    snprintf(url, sizeof(url),
             "https://" DWD_HOST "/geoserver/dwd/ows?service=WFS&version=2.0.0&request=GetFeature&typeName=dwd:%s"
             "&propertyName=EVENT,SEVERITY,HEADLINE,DESCRIPTION,INSTRUCTION,ONSET,EXPIRES&CQL_FILTER=%s%%3D%%27%09lu%%27&outputFormat=application/json",
             district ? "Warnungen_Landkreise" : "Warnungen_Gemeinden", district ? "GC_WARNCELLID" : "WARNCELLID", warnCell);
    _url = url;
    _intervalMs = (uint32_t)max<uint8_t>(intervalMin, 2) * 60000UL;
    // Speicherreserve frueh belegen, solange der Speicher noch nicht zerstueckelt ist
    reserve();
    // TLS braucht reichlich Stack
    _enabled = xTaskCreate(taskEntry, "DwdWarnings", 12288, this, 1, &_task) == pdPASS;
    logInfo("Weather", "DWD-Warnungen fuer Warnzelle %lu alle %u min", warnCell, intervalMin);
}

void DwdWarnings::loop(int64_t nowUtc, bool blocked)
{
    if (!_enabled || _busy)
        return;
    // Fehlende Reserve jede Minute erneut versuchen (nur ausserhalb eines Abrufs)
    if (reserved() < 2 && delayCheck(_reserveTimer, RETRY_MS))
    {
        _reserveTimer = millis();
        reserve();
    }
    if (!WiFi.isConnected())
        return;
    // Erster Abruf 30 s nach dem Start, danach im Intervall (nach einem Fehler frueher).
    // Wartezeit vorab berechnen: delayCheck ist ein Makro ohne Klammern um die Dauer
    const uint32_t wait = _retry ? RETRY_MS : _intervalMs;
    if (_first ? millis() < 30000 : !delayCheck(_timer, wait))
        return;
    _waiting = blocked;
    if (blocked)
        return;
    _first = false;
    _timer = millis();
    _requestNow = nowUtc;
    _busy = true;
    Diag::activity(Diag::ActDwd, true);
    xTaskNotifyGive(_task);
}

void DwdWarnings::taskEntry(void *arg)
{
    static_cast<DwdWarnings *>(arg)->run();
}

void DwdWarnings::run()
{
    while (true)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        try
        {
            fetch(_requestNow);
        }
        catch (const std::bad_alloc &)
        {
            // Speichermangel (TLS braucht viel): Abruf als Fehler werten, naechstes Intervall erneut
            std::lock_guard<std::mutex> guard(_lock);
            _result.lastCode = -200;
            _result.error = codeText(-200);
            _result.errors++;
            _result.errOther++;
            scheduleRetry(false);
        }
        // TLS-Puffer sind freigegeben: Reserve wieder belegen
        reserve();
        Diag::activity(Diag::ActDwd, false);
        _busy = false;
    }
}

void DwdWarnings::fetch(int64_t nowUtc)
{
    NetworkClientSecure client;
    client.setCACert(DWD_ROOT_CA);
    client.setTimeout(10);
    HTTPClient http;
    // HTTP/1.0: ohne "Transfer-Encoding: chunked". getStream() liefert den rohen Datenstrom; bei chunked
    // las ArduinoJson die erste Laengenangabe (z. B. "263") als gueltiges Dokument - "ok", aber keine Warnungen.
    http.useHTTP10(true);
    http.setConnectTimeout(8000);
    // Der Server braucht zeitweise 7 bis 14 s bis zur Antwort (Dez. 2026), mit 10 s scheiterten 31 % der Abrufe
    http.setTimeout(30000);

    int code = -1;
    Result r;
    {
        std::lock_guard<std::mutex> guard(_lock);
        r = _result; // Zaehler und letzte Daten behalten
    }
    std::string detail;
    IPAddress ip;
    // Namensaufloesung vorab pruefen: HTTPClient meldet sonst auch DNS-Fehler als "connection refused"
    if (!Network.hostByName(DWD_HOST, ip))
        detail = "DNS-Aufloesung fehlgeschlagen";
    else if (http.begin(client, _url.c_str()))
    {
        // Speicher vor dem Aufbau: TLS braucht je 16 KB Ein- und Ausgabepuffer als zusammenhaengende Bloecke
        // (Reserve erst unmittelbar vor dem Aufbau freigeben, damit sie nicht anderweitig belegt wird)
        releaseReserve();
        const uint32_t freeKb = ESP.getFreeHeap() / 1024;
        const uint32_t blockKb = ESP.getMaxAllocHeap() / 1024;
        const uint32_t start = millis();
        // Ohne ausreichend grossen Block scheitert der Handshake sicher: Aufbau gar nicht erst versuchen
        if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < TLS_BLOCK)
        {
            char buf[128];
            snprintf(buf, sizeof(buf), "Speicher fuer TLS zu zerstueckelt, frei %lu KB, groesster Block %lu KB",
                     (unsigned long)freeKb, (unsigned long)blockKb);
            detail = buf;
            code = -201;
            r.errSkip++;
        }
        else
            code = http.GET();
        if (code == HTTPC_ERROR_CONNECTION_REFUSED)
        {
            // TCP- oder TLS-Aufbau gescheitert. Der Client merkt sich den Rueckgabewert des Aufbaus:
            // -1 = TCP (Socket, Verbindung, Zeitueberschreitung), sonst mbedTLS-Fehlercode des Handshakes
            char tls[64];
            const int tlsCode = client.lastError(tls, sizeof(tls));
            if (tlsCode == -1)
            {
                snprintf(tls, sizeof(tls), "TCP-Aufbau gescheitert");
                r.errTcp++;
            }
            else if (tlsCode == MBEDTLS_ERR_SSL_ALLOC_FAILED)
                r.errTlsMem++;
            else
                r.errTls++;
            char buf[192];
            snprintf(buf, sizeof(buf), "nach %lu ms, %s, %s (-0x%04X), vorher frei %lu KB, groesster Block %lu KB",
                     millis() - start, ip.toString().c_str(), tls, (unsigned)-tlsCode, (unsigned long)freeKb,
                     (unsigned long)blockKb);
            detail = buf;
        }
        if (code == 200)
        {
            // Nur die benoetigten Felder einlesen (Datenstrom-Filter)
            JsonDocument filter;
            JsonObject props = filter["features"][0]["properties"].to<JsonObject>();
            for (const char *k : {"EVENT", "SEVERITY", "HEADLINE", "DESCRIPTION", "INSTRUCTION", "ONSET", "EXPIRES"})
                props[k] = true;
            JsonDocument doc;
            const DeserializationError err = deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
            // Antwort muss ein Objekt mit features sein, sonst als Fehler werten
            if (err || !doc["features"].is<JsonArray>())
                code = -100;
            else
            {
                uint8_t levelNow = 0, levelAll = 0, countNow = 0;
                std::vector<Warning> list;
                for (JsonObject f : doc["features"].as<JsonArray>())
                {
                    JsonObject p = f["properties"];
                    Warning w;
                    w.level = severityLevel(p["SEVERITY"]);
                    const int64_t on = parseIso(p["ONSET"]);
                    const int64_t ex = parseIso(p["EXPIRES"]);
                    // Ohne Uhrzeit gelten alle gelieferten Warnungen als aktuell
                    w.now = nowUtc == 0 || ((on == 0 || on <= nowUtc) && (ex == 0 || nowUtc < ex));
                    levelAll = max(levelAll, w.level);
                    if (w.now)
                    {
                        countNow++;
                        levelNow = max(levelNow, w.level);
                    }
                    w.event = p["EVENT"] | "";
                    w.headline = p["HEADLINE"] | "";
                    w.description = clip(p["DESCRIPTION"], MAX_TEXT);
                    w.instruction = clip(p["INSTRUCTION"], MAX_TEXT);
                    w.onset = p["ONSET"] | "";
                    w.expires = p["EXPIRES"] | "";
                    list.push_back(std::move(w));
                }
                // Massgebliche Warnung zuerst: gueltige vor angekuendigten, dann hoechste Stufe, dann frueherer Beginn
                // (ISO-Zeiten in UTC lassen sich als Text vergleichen)
                std::stable_sort(list.begin(), list.end(), [](const Warning &a, const Warning &b) {
                    if (a.now != b.now)
                        return a.now;
                    if (a.level != b.level)
                        return a.level > b.level;
                    return a.onset < b.onset;
                });
                if (list.size() > MAX_WARNINGS)
                    list.resize(MAX_WARNINGS);
                r.valid = true;
                r.levelNow = levelNow;
                r.levelAll = levelAll;
                r.countNow = countNow;
                r.event = list.empty() ? "" : list[0].event;
                r.headline = list.empty() ? "" : list[0].headline;
                r.onset = list.empty() ? "" : list[0].onset;
                r.expires = list.empty() ? "" : list[0].expires;
                {
                    std::lock_guard<std::mutex> guard(_lock);
                    if (!(list == _warnings))
                    {
                        _warnings = std::move(list);
                        _warningsSeq++;
                    }
                }
                r.updated = millis();
            }
        }
        http.end();
    }
    r.lastCode = code;
    if (code == 200)
        r.ok++;
    else
    {
        r.errors++;
        // Fehler ohne eigene Ursache (DNS, HTTP-Status, Antwort) als sonstige zaehlen
        if (r.errTcp + r.errTlsMem + r.errTls + r.errSkip + r.errOther < r.errors)
            r.errOther++;
        r.error = codeText(code);
        if (!detail.empty())
            r.error += ", " + detail;
    }
    scheduleRetry(code == 200);
    std::lock_guard<std::mutex> guard(_lock);
    _result = r;
}

void DwdWarnings::reserve()
{
    // Nur internes RAM: mbedTLS belegt seine Puffer dort
    for (auto &block : _reserve)
        if (!block)
            block = heap_caps_malloc(RESERVE_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

void DwdWarnings::releaseReserve()
{
    for (auto &block : _reserve)
    {
        heap_caps_free(block);
        block = nullptr;
    }
}

void DwdWarnings::scheduleRetry(bool success)
{
    if (success)
        _retries = 0;
    _retry = !success && _retries < RETRIES;
    if (_retry)
        _retries++;
}

std::string DwdWarnings::codeText(int code)
{
    char buf[48];
    if (code > 0)
        snprintf(buf, sizeof(buf), "HTTP %d", code);
    else if (code == -100)
        return "Antwort ungueltig";
    else if (code == -200)
        return "Speichermangel";
    else if (code == -201)
        return "Abruf ausgelassen";
    else if (code == 0)
        return "noch kein Abruf";
    else
        snprintf(buf, sizeof(buf), "%s (%d)", HTTPClient::errorToString(code).c_str(), code);
    return buf;
}

std::vector<DwdWarnings::Warning> DwdWarnings::warnings()
{
    std::lock_guard<std::mutex> guard(_lock);
    return _warnings;
}

uint32_t DwdWarnings::warningsSeq()
{
    std::lock_guard<std::mutex> guard(_lock);
    return _warningsSeq;
}

DwdWarnings::Result DwdWarnings::result()
{
    std::lock_guard<std::mutex> guard(_lock);
    return _result;
}

bool DwdWarnings::faulty()
{
    std::lock_guard<std::mutex> guard(_lock);
    // Stoerung, wenn seit drei Intervallen kein erfolgreicher Abruf (bzw. noch nie nach 3 Intervallen)
    const uint32_t since = _result.updated ? millis() - _result.updated : millis();
    return _enabled && since > 3 * _intervalMs + 60000;
}

const char *DwdWarnings::eventText(bool utf8)
{
    s_event = dwdWarnings.result().event;
    if (s_event.empty())
        s_event = "Keine Warnung";
    if (utf8)
        return s_event.c_str();
    // UTF-8 -> ISO 8859-1 (2-Byte-Folgen C2/C3), auf 14 Zeichen begrenzt
    static char iso[15];
    uint8_t n = 0;
    for (const uint8_t *s = (const uint8_t *)s_event.c_str(); *s && n < 14; s++)
    {
        if ((*s == 0xC2 || *s == 0xC3) && s[1])
        {
            iso[n++] = (char)(((*s & 0x03) << 6) | (s[1] & 0x3F));
            s++;
        }
        else if (*s < 0x80)
            iso[n++] = (char)*s;
    }
    iso[n] = 0;
    return iso;
}
