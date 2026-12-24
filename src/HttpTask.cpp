#include "HttpTask.h"
#include <new>

HttpTask httpTask;

bool HttpTask::begin()
{
    if (!_task && xTaskCreate(taskEntry, "HttpTask", 6144, this, 1, &_task) != pdPASS)
        _task = nullptr;
    return _task != nullptr;
}

void HttpTask::start(HttpJob *job, Diag::Activity activity)
{
    if (!_task || _busy)
        return;
    _job = job;
    _activity = activity;
    _busy = true;
    Diag::activity(activity, true);
    xTaskNotifyGive(_task);
}

void HttpTask::taskEntry(void *arg)
{
    static_cast<HttpTask *>(arg)->run();
}

void HttpTask::run()
{
    while (true)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // Verbindung und Daten sind nach runHttp() freigegeben: danach darf der DWD-Abruf beginnen
        try
        {
            _job->runHttp();
        }
        catch (const std::bad_alloc &)
        {
            _job->httpNoMemory();
        }
        Diag::activity(_activity, false);
        _busy = false;
    }
}
