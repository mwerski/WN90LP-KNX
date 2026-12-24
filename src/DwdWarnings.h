#pragma once
#include <Arduino.h>
#include <mutex>
#include <string>
#include <vector>

// Amtliche Warnungen des DWD fuer eine Warnzelle (WarnCellID), per HTTPS vom GeoServer maps.dwd.de
// (offene Daten, WFS dwd:Warnungen_Gemeinden bzw. dwd:Warnungen_Landkreise). Benoetigt Internetzugang.
// Der Abruf laeuft in einer eigenen Task; die Hauptschleife liest nur das Ergebnis.
class DwdWarnings
{
  public:
    struct Result
    {
        bool valid = false;        // mindestens ein erfolgreicher Abruf
        uint8_t levelNow = 0;      // hoechste derzeit gueltige Warnung (0-4)
        uint8_t levelAll = 0;      // inkl. angekuendigter Warnungen
        uint8_t countNow = 0;
        std::string event;         // Ereignis der hoechsten gueltigen (sonst angekuendigten) Warnung, UTF-8
        std::string headline;
        std::string onset, expires; // ISO 8601 (UTC)
        uint32_t updated = 0;      // millis() des letzten Erfolgs
        int lastCode = 0;
        std::string error = "noch kein Abruf"; // Grund des letzten Fehlschlags (bleibt nach Erfolg stehen)
        uint32_t ok = 0, errors = 0;
        // Fehler nach Ursache: TCP-Aufbau, TLS-Speichermangel, sonstiger TLS-Fehler, ausgelassen (Speicher zu
        // zerstueckelt), sonstige (DNS, HTTP-Status, ungueltige Antwort, Abbruch beim Lesen)
        uint32_t errTcp = 0, errTlsMem = 0, errTls = 0, errSkip = 0, errOther = 0;
    };

    // Einzelne Warnung mit Volltexten (fuer MQTT und Statusseite)
    struct Warning
    {
        std::string event, headline, description, instruction; // UTF-8, Texte auf MAX_TEXT gekuerzt
        std::string onset, expires;                            // ISO 8601 (UTC)
        uint8_t level = 0;
        bool now = false; // gilt derzeit (sonst angekuendigt)
        bool operator==(const Warning &o) const
        {
            return level == o.level && now == o.now && event == o.event && headline == o.headline && description == o.description &&
                   instruction == o.instruction && onset == o.onset && expires == o.expires;
        }
    };
    static constexpr uint8_t MAX_WARNINGS = 8;
    static constexpr size_t MAX_TEXT = 600;

    void setup(uint32_t warnCell, uint8_t intervalMin);
    bool enabled() const { return _enabled; }
    bool busy() const { return _busy; }
    // Abruf ist faellig, wartet aber auf das Ende einer anderen Uebertragung
    bool waiting() const { return _waiting; }
    // Aufruf aus der Hauptschleife; startet bei Bedarf einen Abruf (now: Unixzeit, 0 = unbekannt).
    // blocked: eine andere Uebertragung laeuft, faelligen Abruf bis zu deren Ende zurueckstellen
    void loop(int64_t nowUtc, bool blocked);
    Result result();
    bool faulty();
    // Alle Warnungen: gueltige vor angekuendigten, dann hoechste Stufe, dann frueherer Beginn
    std::vector<Warning> warnings();
    // Erhoeht sich bei jeder Aenderung der Warnungsliste
    uint32_t warningsSeq();
    // Text fuer DPT 16 (ISO 8859-1, max. 14 Zeichen) bzw. UTF-8; Puffer gilt bis zum naechsten Aufruf
    static const char *eventText(bool utf8);
    // Kurzbeschreibung eines Ergebniscodes (HTTP-Status, Fehler von HTTPClient oder eigene Codes)
    static std::string codeText(int code);
    // Speicherreserve fuer TLS vorhanden (sonst konnte sie nach dem letzten Abruf nicht neu angelegt werden)
    uint8_t reserved() const { return (_reserve[0] != nullptr) + (_reserve[1] != nullptr); }

  private:
    // TLS braucht je ca. 16,4 KB Ein- und Ausgabepuffer am Stueck. Bei zerstueckeltem Speicher scheitert der
    // Handshake ("Memory allocation failed"), daher werden zwei Bloecke beim Start belegt und nur waehrend des
    // Abrufs freigegeben. Zwei getrennte Bloecke statt eines grossen: 1.5.7 konnte die 36 KB nach einem Abruf
    // nicht wieder am Stueck belegen.
    static constexpr size_t RESERVE_SIZE = 17 * 1024;
    static constexpr size_t TLS_BLOCK = 16 * 1024 + 512;
    void reserve();
    void releaseReserve();
    void *volatile _reserve[2] = {nullptr, nullptr};
    uint32_t _reserveTimer = 0;

    static void taskEntry(void *arg);
    void run();
    void fetch(int64_t nowUtc);
    void scheduleRetry(bool success);

    bool _enabled = false;
    std::string _url;
    uint32_t _intervalMs = 300000;
    uint32_t _timer = 0;
    bool _first = true;
    // Nach einem Fehler bis zu RETRIES Versuche im Minutenabstand, danach wieder im Intervall
    static constexpr uint8_t RETRIES = 3;
    static constexpr uint32_t RETRY_MS = 60000;
    volatile uint8_t _retries = 0;
    volatile bool _retry = false;
    bool _waiting = false; // nur Hauptschleife

    std::mutex _lock;
    Result _result;
    std::vector<Warning> _warnings;
    uint32_t _warningsSeq = 0;
    volatile bool _busy = false;
    volatile int64_t _requestNow = 0;
    TaskHandle_t _task = nullptr;

    static std::string s_event;
};

extern DwdWarnings dwdWarnings;
