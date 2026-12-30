# OpenKNX-WN90LP

OpenKNX-Firmware für die Wetterstation **Ecowitt WN90LP** am **LilyGO T-RSS3** (ESP32-S3, RS485).
Das Gerät arbeitet als **KNX-IP-Gerät über WLAN** und stellt die Messwerte als Kommunikationsobjekte
und optional per MQTT und Influx bereit.

Ausführliche Beschreibung aller ETS-Seiten, Parameter und Kommunikationsobjekte: [doc/Applikationsbeschreibung.md](doc/Applikationsbeschreibung.md),
KO-Nummern: [doc/KO-Liste.md](doc/KO-Liste.md).

## Hardware

- Ecowitt WN90LP (Modbus RTU, Adresse 0x90, 9600 Baud) an der RS485-Schnittstelle des T-RSS3
- optional Feinstaubsensor SDS011 an RXD/TXD der Stiftleiste (RXD des T-RSS3 an TXD des SDS011 und umgekehrt, 5 V)
- optional Temperatursensor DS18B20 an GPIO 11 (3V3, GND, 4,7 kΩ Pull-up von DATA nach 3V3)
- Prog-Taster GPIO 5, Prog-LED ist die WS2812 an GPIO 1
- Statusanzeige auf derselben LED (ETS: Allgemein / Status-LED), nach Vorrang:
  Programmiermodus rot, OTA-Update violett pulsierend, WLAN getrennt blau blinkend,
  Sensorstörung gelb blinkend, Windalarm orange, Lebenszeichen kurz grün alle 10 s

## Funktionen

- Messwerte der WN90LP: Temperatur, Luftfeuchte, Wind, Böe, Windrichtung, Luftdruck, Helligkeit, UV-Index, Regen
- Berechnet: absolute Feuchte, Taupunkt, Frostpunkt, Humidex, Hitzeindex, Windchill (mit 10-min-Windmittel), gefühlte Temperatur, Discomfort-Index, Behaglichkeit je Raum (Frank),
  Beaufort, Luftdruck auf Meereshöhe, Luftdrucktendenz 1 h / 3 h
- Regen: Gesamtmenge, Intensität (mm/h), Mengen der letzten 5 min / 1 h / 6 h / 24 h / 48 h / 72 h, heute,
  gestern, diese Woche (ab Montag), dieser Monat, dieses Jahr (remanent, Ortszeit),
  „Regen“ (ja/nein, mit Mindestmenge im Zeitfenster gegen Fehlauslösung).
  Gesamtmenge, Tageswert, Stunden- und Minutenwerte (5 min / 1 h) bleiben über Neustart und Update erhalten;
  bei Regen speichert die Station zusätzlich ab 1 mm seit dem letzten Speichern (höchstens alle 10 min).
- Feinstaub (SDS011): gleitende Mittel 1 h und 24 h, Tagesmittel gestern, Jahresmittel, „über WHO-Richtwert“,
  Überschreitungstage im Jahr (Schwelle WHO 2021 / EU ab 2030 / EU bis 2029), Luftqualitätsindex des
  Umweltbundesamts (1–5, je Schadstoff und gesamt, mit Text) und Ampel (0 grün, 1 gelb, 2 rot); remanent
- Feinstaub PM2,5 / PM10, auch feuchtekorrigiert
- Optional verwenden die Berechnungen (Taupunkt, Behaglichkeit, Luftdruck auf Meereshöhe …) die 1-Wire-Temperatur
  statt der Temperatur der Wetterstation; bei Ausfall des 1-Wire-Sensors automatisch wieder die Wetterstation.
- Prognose: Wettertendenz (-2..+2 aus der Luftdruckänderung über 3 h), Zambretti-Prognose (1–26) und
  Prognosetext (DPT 16), Wettersymbol für Displays (z. B. Tantron 4"): 0 sonnig, 1 bewölkt, 2 Schauer,
  3 starker Regen, 4 Gewitter (Schätzung aus Regen und Böen), 5 hoher UV-Index.
  Sonnig/bewölkt nutzt den Sonnenstand; dafür in der ETS den Gerätestandort eintragen und eine Uhrzeit bereitstellen.
- Wind: 10-Minuten-Mittel und stärkste Böe der letzten 10 Minuten; drei Windalarm-Stufen (DPT 1.005) mit
  Schwelle, Auslöse- und Rücknahmeverzögerung für Markisen/Jalousien (bei Störung der Wetterstation: Alarm)
- Sonnenstand (Azimut/Elevation) und Tag/Nacht aus der Helligkeit mit Hysterese und Verzögerung
- Minimum/Maximum: Temperatur und stärkste Böe heute und gestern (remanent)
- Warnungen: Frost und Glättegefahr
- Sommer/Winter-Umschaltung: gleitendes Mittel der Tagesmitteltemperaturen (DIN/Mannheimer Stunden
  (T7 + T14 + 2·T21|22) / 4 oder Mittel aller Messwerte) über 1–7 Tage gegen eine Schwelle (Standard 16 °C),
  wahlweise als DPT 1.100 Heizen/Kühlen; dazu mittlere Außentemperatur, Tagesmittel gestern und die Kenntage
  Sommertag, heißer Tag, Frosttag, Eistag
- Strahlung (geschätzt aus der Helligkeit): Globalstrahlung, Bewölkungsgrad, Einstrahlung heute/gestern
- PV-Ertrag (geschätzt): Leistung sowie Ertrag heute/gestern aus kWp, Neigung, Ausrichtung und Performance Ratio
- Bis zu 6 Fassaden: „Sonne auf Fassade“ mit Schwelle und Verzögerungen, Einstrahlung auf die Fassade und
  Profilwinkel für die Lamellennachführung (Direkt-/Diffusaufteilung nach Erbs, Sonnenstand aus OpenKNX)
- Sonnenzeiten (nach dem EDOMI-LBS „Sonnenstand“): Auf-/Untergang, Höchststand, bürgerliche/nautische/astronomische
  Dämmerung (DPT 10.001), Azimut bei Auf-/Untergang, Elevation im Höchststand, Tageslänge, Tagesfortschritt,
  Sonne steigt/fällt, Tag/Nacht nach Sonnenstand (Versatz oder Elevationsschwellen) und je Dämmerungsstufe,
  Strahlung bei klarem Himmel, Sonnenscheindauer heute/gestern (WMO, > 120 W/m²)
- Mond: Phase (Nummer und Text), Beleuchtung, Alter, Azimut/Elevation, Auf-/Untergang, nächster Voll- und Neumond (DPT 11.001)
- Zeitpunkte wahlweise als DPT 10.001 bzw. 11.001, DPT 19.001 (Datum und Uhrzeit) oder Unix-Zeit (DPT 12.001);
  in MQTT und InfluxDB zusätzlich immer als `<feld>_unix`
- Lüftungsempfehlung (Taupunktlüftung) und Behaglichkeit nach Frank für bis zu 6 Räume: Raumtemperatur/-feuchte als Eingangsobjekte, „Lüften sinnvoll“
  mit Mindestunterschied, Hysterese und Freigaben (Raumfeuchte, Raum- und Außentemperatur), absolute Feuchte und Taupunkt innen
- Bewässerung: Referenzverdunstung ET0 (FAO-56 Penman-Monteith), Wasserbilanz mit Pflanzenfaktor und Bodenspeicher,
  „Bewässern“ ab einstellbarem Defizit, Eingang „Bewässerung erfolgt“
- Heiz- und Kühlgradtage (VDI 3807, G20/15) für Monat, Vormonat, Jahr und Vorjahr
- Wetterwarnungen nach DWD-Kriterien aus den eigenen Messwerten (keine amtliche Warnung, keine Vorhersage): Stufe 0–4
  gesamt und je Kategorie (Wind, Starkregen, Dauerregen, Frost/Glätte/Glatteis, Hitze, UV), Warntext, „Unwetter“
- Luftdruckverlauf und alle Statistiken überstehen Neustarts und OTA-Updates (Prognose sofort wieder verfügbar)
- Home Assistant MQTT Discovery (alle aktiven Messwerte als Sensoren)
- Je Messwert in der ETS: aktiv, Datenpunkttyp, zyklisch senden, senden bei absoluter/relativer Änderung
- Störungsobjekte je Sensor, Heartbeat, Uhrzeit/Datum (KNX oder NTP) aus OpenKNX
- WLAN, IP-Einstellungen, mDNS, NTP, OTA, Webserver mit Web-Konsole und MQTT aus OFM-Network

## Projekt einrichten

```
python3 restore/restore.py          # OpenKNX-Bibliotheken nach lib/ klonen
python3 scripts/generate_ets.py     # src/WN90LP.share.xml und src/ValueTable.h erzeugen
OpenKNXproducer create --Debug -h include/knxprod.h -o <ABSOLUTER_PFAD>/src/WN90LP.knxprod src/WN90LP
```

- OpenKNXproducer ≥ 4.3.12. Unter macOS/Linux entstehen nur `include/knxprod.h` und die Debug-XML;
  die `.knxprod` für den ETS-Import erzeugt OpenKNXproducer nur unter **Windows mit installierter ETS**.
  Dort genügt `powershell -ExecutionPolicy Bypass -File scripts\Build-knxprod.ps1` (prüft die Version des
  OpenKNXproducer, holt fehlende Bibliotheken, Ergebnis: `src\WN90LP.knxprod`).
- `knxprod.h` und `.knxprod` müssen aus demselben XML-Stand stammen.
- Messwerte, Texte und Standardwerte der ETS-Applikation stehen in `scripts/generate_ets.py`;
  `src/WN90LP.share.xml` und `src/ValueTable.h` nicht von Hand ändern.

## Firmware bauen und flashen

| Umgebung | Zweck |
|---|---|
| `develop_WN90` | Entwicklung über USB, ausführliche Logs |
| `release_WN90` | Betrieb über USB, mit Watchdog |
| `ota_WN90` | Release per OTA (ArduinoOTA, Port 3232), IP in `platformio.custom.ini` |
| `ota_develop_WN90` | Entwicklung per OTA |

Geräte, die bereits die OpenKNX-Partitionstabelle haben (alte Firmware ab Commit 19d6929), lassen sich
direkt per OTA umstellen; die alte Firmware nimmt ArduinoOTA auf Port 3232 an. Die neue Firmware startet
danach unkonfiguriert und verbindet sich mit den im ESP32 gespeicherten WLAN-Zugangsdaten.

Ältere Geräte mit anderer Partitionstabelle einmal über USB löschen und flashen:

```
pio run -e release_WN90 -t erase
pio run -e release_WN90 -t upload
```

## Inbetriebnahme

1. **WLAN** über die serielle Konsole einrichten: `wifi <SSID> <Passwort>` (Status mit `net`),
   alternativ mit dem WLAN-Assistenten in der ETS.
2. Applikation `WN90LP Wetterstation` (OpenKnxId 0xFE, Applikation 0x02) in die ETS importieren,
   Gerät einfügen, Prog-Taster drücken, physikalische Adresse und Applikation programmieren.
3. In der ETS auf der Netzwerkseite Webserver und bei Bedarf MQTT aktivieren.

Nach einer Änderung der Applikationsversion immer vollständig programmieren (nicht „partiell“).

**Applikation aktualisieren:** neue `.knxprod` importieren, ein Gerät mit der neuen Version irgendwo ins Projekt
einfügen, dann in den Eigenschaften des bestehenden Geräts den **Update-Button** verwenden (das Hilfsgerät danach löschen).
Nicht die Version über die Auswahlliste wechseln – das setzt alle Parameter und Gruppenadressen zurück.

## Update auf eine neue Version

Ändert sich nur die Revision (z. B. 1.6.11 → 1.6.12), genügt Schritt 4. Bei einer neuen Applikationsversion (z. B. 1.6 → 1.7)
müssen Firmware und ETS-Applikation zusammenpassen:

1. ETS-Projekt sichern.
2. `.knxprod` unter Windows aus demselben Stand wie die Firmware erzeugen: `scripts\Build-knxprod.ps1`.
3. `.knxprod` importieren und das Gerät über den **Update-Button** aktualisieren (siehe oben), neue Parameter eintragen.
4. Firmware flashen, per OTA mit `pio run -e ota_WN90 -t upload`.
5. Applikation direkt danach vollständig programmieren. Bis dahin läuft das Gerät mit der neuen Firmware unkonfiguriert.

**OTA nur im Prog-Modus:** Das ist die Voreinstellung in der ETS (Netzwerkseite, OTA-Update). Den Prog-Modus vorher am Taster
oder auf der Webseite des Geräts einschalten; sonst endet der Upload mit „No response from the ESP“. Nach dem Neustart
ist er wieder aus.

Der Develop-Build belegt mit 1.7.0 ca. 98 % des OTA-Slots, der Release-Build ca. 67 %. Für den Betrieb den Release-Build verwenden.

## Amtliche DWD-Warnungen (benötigt Internet)

Benötigt Internetzugang (wie Weather Underground). Auf Wunsch ruft die Station die amtlichen Warnungen des Deutschen
Wetterdienstes für eine Warnzelle (WarnCellID) per HTTPS von `maps.dwd.de` ab (GeoServer, offene Daten; Datenbasis:
Deutscher Wetterdienst). Das Zertifikat wird geprüft (Wurzelzertifikate in `src/DwdRootCa.h`).

- ETS: Wetterstation → DWD-Warnungen (Internet): WarnCellID (9-stellig, Gemeinde 8…, Landkreis 1…; Liste beim DWD unter
  „cap_warncellids_csv“), Abrufintervall (Standard 5 min)
- KOs: Warnstufe aktuell und inkl. angekündigter Warnungen (0–4), Ereignis (DPT 16), Unwetter, Anzahl, Störung des Abrufs
- MQTT in `state/calc` zusätzlich `dwd_headline`, `dwd_onset`, `dwd_expires`; alle Warnungen mit Beschreibung und
  Verhaltenshinweisen unter `openknx/<Präfix>/dwd` (siehe MQTT)
- Statusseite: alle Warnungen mit Zeitraum, Beschreibung und Verhaltenshinweisen; bei gestörtem Abruf als letzter
  bekannter Stand gekennzeichnet, Fehlergrund und Alter der Daten in der Kopfzeile
- Ohne Internet meldet nur das KO „Störung DWD-Abruf“; alle anderen Funktionen arbeiten unverändert
- Nach einem fehlgeschlagenen Abruf folgen bis zu drei Versuche im Minutenabstand, danach wieder das Intervall; den Grund
  (DNS, Dauer des Verbindungsversuchs, freier Speicher) zeigen Statusseite, Log und `wx sensors`

## Logikmodul

Das OpenKNX-Logikmodul (OFM-LogicModule) stellt 30 Logikkanäle bereit (KOs 300–389): UND/ODER, Schwellwerte,
Verzögerungen, Treppenlicht, Zeitschaltuhren mit Sonnenauf-/untergang und Feiertagen, Formeln. Ein Logikeingang kann
direkt ein KO der Wetterstation nutzen („Bestehendes KO“, Nummern in [doc/KO-Liste.md](doc/KO-Liste.md)).
Voraussetzungen: Der Wert ist in der ETS aktiv, der DPT im Logikkanal passt, und der Wert wird gesendet
(zyklisch oder bei Änderung) – nur gesendete Werte erreichen die Logik. Dokumentation:
`lib/OFM-LogicModule/doc/Applikationsbeschreibung-Logik.md`. Konsolenbefehl: `logic`.

## InfluxDB

Optional schreibt das Gerät alle gültigen Messwerte selbst per HTTP in eine InfluxDB 1.x (`/write`, ohne TLS);
Einstellungen in der ETS unter Wetterstation → InfluxDB. Das Schema entspricht dem früheren Node-RED-Flow:
Measurement `weather`, Tags `floor`, `room` und `sensor` (`wn90`, `wn90_1wire`, `wn90_sds011`), Feldnamen wie
`temp`, `brightness`, `pressureTrend1`, `raincounter_1h` …, alle Zahlen als Gleitkommawerte, Zeitstempel vom Server.
Zustand und Fehler zeigen `wx sensors` und die Statusseite.

## Weather Underground (benötigt Internet)

Optional überträgt das Gerät die Messwerte an Weather Underground (Personal Weather Station); Einstellungen in der ETS unter
Wetterstation → Weather Underground: Stations-ID, Schlüssel, Intervall (Standard 5 min). Die Übertragung ist
unverschlüsselt (HTTP). Zustand und Fehler zeigen `wx sensors` und die Statusseite; Feldliste in der
[Applikationsbeschreibung](doc/Applikationsbeschreibung.md#weather-underground-internet).

## Statusseite

Bei aktivem Webserver (ETS, Netzwerkseite) zeigt `http://<IP>/weather` (Menüpunkt „Wetter“) alle Messwerte
gruppiert nach ETS-Seiten mit aktuellem und zuletzt gesendetem Wert sowie den Zustand der Sensoren, der Uhrzeit
und von MQTT. Die Seite fragt alle 5 Sekunden ab, die Werte erneuert das Gerät alle 10 Sekunden (nur solange die Seite offen ist); die Rohdaten liefert `/weather.json` (aktuelle Werte je Index), die festen Angaben dazu `/weather-meta.json`.

## Konsole

Die Befehle funktionieren seriell und in der Web-Konsole (`http://<IP>/console`):

| Befehl | Ausgabe |
|---|---|
| `wx` | Übersicht der `wx`-Befehle (ab 1.7.1) |
| `wx values` | alle Messwerte, aktiv in der ETS, zuletzt gesendeter Wert |
| `wx sensors` | Zustand WN90LP (Modbus), SDS011, 1-Wire, Uhrzeit, DWD, InfluxDB, Wunderground, Speicher- und Absturzdiagnose |
| `wx raw` | Rohwerte der Modbus-Register 0x0165–0x016E |
| `wx rain` | Regenstatistik |
| `wx pm` | Feinstaub: Mittelwerte, Index, Überschreitungstage |
| `wx pressure` | Luftdruckverlauf und Tendenz |
| `wx forecast` | Zambretti-Prognose und Wettersymbol mit Begründung |
| `wx minmax` | Minimum/Maximum, Windalarme, Dämmerung, Frost/Glätte |
| `wx season` | Sommer/Winter, Messtermine und Tagesmittel, Kenntage |
| `wx solar` | Globalstrahlung, Sonnenstand, PV-Schätzung, Fassaden |
| `wx astro` | Sonnenzeiten, Dämmerung und Mond |
| `wx climate` | Lüftungsempfehlung, Bewässerung, Gradtage |
| `wx 1w scan` | 1-Wire-Bus durchsuchen |
| `wx perf` | Laufzeiten je Programmteil, freier Speicher, Speichertiefstwert, ausgelassene Ausgaben |

Über das Diagnose-KO: `wx t`, `wx h`, `wx w`, `wx p`, `wx r`.

## MQTT

Bei aktivem MQTT (ETS, Netzwerkseite) sendet das Gerät die gültigen Messwerte als JSON-Objekte (retained),
aufgeteilt nach ETS-Seiten auf vier Themen unter `openknx/<Präfix>/`:

| Thema | Inhalt | Versand |
|---|---|---|
| `state` | Temperatur, Feuchte, Wind, Windalarm, Luftdruck, Helligkeit/UV, Regen, Feinstaub, Warnungen der Station, `wifi_rssi`, `uptime`, `fault_*` | im eingestellten Intervall |
| `state/calc` | Behaglichkeit, Prognose, Strahlung/PV, Fassaden, Lüftung, Bewässerung, DWD-Kriterien, DWD-Status (`dwd_headline` …) | bei Änderung, spätestens alle 15 min |
| `state/astro` | Sonne und Mond: Position, Dämmerung, Sonnenzeiten, Sonnenscheindauer, Mondphase | bei Änderung, spätestens alle 15 min |
| `state/stats` | Minimum/Maximum, Sommer/Winter und Kenntage, Gradtage | bei Änderung, spätestens alle 15 min |

Jedes Thema enthält immer alle gültigen Werte seiner Gruppe (Feldnamen wie `temperature`, `humidity`,
`windspeed`, `pressure`, `raincounter`, `rain_today`, `pm25` …). Die Zuordnung steht in `MQTT_TOPICS`/`GROUP_TOPIC`
in `scripts/generate_ets.py`.
Texte (Prognose, Mondphase, Warnungen) stehen wie am KO gekürzt auf 14 Zeichen im Feld selbst
(z. B. `forecast_text`) und ungekürzt in `<feld>_long` (z. B. `forecast_text_long` = „Unbeständig,
wahrscheinlich Besserung“). Die Statusseite zeigt die Volltexte; DWD-Ereignisse sind immer ungekürzt.

Bei aktiven DWD-Warnungen zusätzlich `openknx/<Präfix>/dwd` (retained, nur bei Änderung und nach jedem Verbinden):

```json
{"status":"ok","updated":"2026-10-25T13:05:00Z","level_now":2,"count_now":1,"warnings":[
 {"event":"STURMBÖEN","level":2,"now":true,"headline":"Amtliche WARNUNG vor STURMBÖEN",
  "description":"Es treten Windböen ...","instruction":"Gefahr durch: ...",
  "onset":"2026-10-25T10:00:00Z","expires":"2026-10-25T17:00:00Z"}]}
```

Gültige Warnungen stehen vor angekündigten (`now` = false), dann nach Stufe. Bei gestörtem Abruf `status` = `error`
mit `error` (Grund); die Liste bleibt der letzte bekannte Stand. Texte sind auf 600 Byte gekürzt; passt nicht alles in
eine Nachricht (max. ca. 7,9 KB), entfallen nachrangige Warnungen und `more` nennt ihre Anzahl.

Mit „Home Assistant MQTT Discovery“ (ETS, Wetterstation → Allgemein) meldet das Gerät nach jedem Verbinden
alle aktiven Messwerte unter `homeassistant/sensor|binary_sensor/<Knoten>/<Feld>/config` an (retained).
