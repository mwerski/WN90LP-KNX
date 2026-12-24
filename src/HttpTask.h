#pragma once
#include "Diag.h"
#include <Arduino.h>

// Auftrag fuer die gemeinsame HTTP-Task (InfluxDB, Wunderground)
class HttpJob
{
  public:
    virtual ~HttpJob() = default;
    // Laeuft in der HTTP-Task: kein Logging (Logger nicht task-sicher), Ergebnis unter Mutex ablegen
    virtual void runHttp() = 0;
    // Speichermangel waehrend runHttp()
    virtual void httpNoMemory() = 0;
};

// Eine Task fuer alle unverschluesselten HTTP-Anfragen: spart je Dienst den Stack, und es laeuft immer nur eine
// Anfrage. Die Hauptschleife sperrt sie gegen den DWD-Abruf (TLS), siehe WeatherModule::loop().
class HttpTask
{
  public:
    // Legt die Task beim ersten Aufruf an; false, wenn das scheitert
    bool begin();
    bool busy() const { return _busy; }
    // Nur aus der Hauptschleife und nur, wenn busy() false liefert
    void start(HttpJob *job, Diag::Activity activity);

  private:
    static void taskEntry(void *arg);
    void run();

    TaskHandle_t _task = nullptr;
    HttpJob *volatile _job = nullptr;
    volatile Diag::Activity _activity = Diag::ActInflux;
    volatile bool _busy = false;
};

extern HttpTask httpTask;
