// Action execution.
//
// Every action has an id and a status (pending -> running -> completed | failed | cancelled).
// Motion actions run one at a time, in order, on a dedicated task. The HTTP request that
// invoked an action is kept open and answered only when the action has FINISHED, with the
// final status and output, so a controller can chain actions simply by calling them one
// after the other. Alternatively: invoke with ?async=true, then GET /actions/{id}?wait=30
// (long poll), or listen to the "actionStatus" server-sent events on /events.
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>

struct ActionJob {
  uint32_t id = 0;
  String name;
  JsonDocument input;
  String status = "pending";  // pending | running | completed | failed | cancelled
  JsonDocument output;
  String error;
  int httpCode = 200;
  uint32_t createdMs = 0, startedMs = 0, finishedMs = 0;
  bool finished() const { return status == "completed" || status == "failed" || status == "cancelled"; }
  void toJson(JsonObject o) const;
};

using JobPtr = std::shared_ptr<ActionJob>;

struct ActionSpec {
  const char* name;
  const char* title;
  const char* description;
  bool motion;      // true: moves the arm; runs on the motion task, one at a time, answered when finished
  bool safe;        // true: no robot motion
  // validates input; returns "" if ok (runs on the web server task, must be quick)
  String (*validate)(JsonVariantConst in);
  // motion actions: runs on the motion task; the others run at once on the calling task.
  // Fill `out`; return "" on success or an error message (job fails).
  String (*run)(JsonVariantConst in, JsonObject out);
  // JSON Schema of the input/output for the Thing Description (as JSON text, may be null)
  const char* inputSchema;
  const char* outputSchema;
};

extern const ActionSpec ACTIONS[];          // offered in the Thing Description
extern const int NUM_ACTIONS;
extern const ActionSpec SETUP_ACTIONS[];    // used only by the setup menu on the robot's screen
extern const int NUM_SETUP_ACTIONS;
const ActionSpec* findSpec(const char* name, bool setupToo);

namespace actions {
void begin();                                   // starts the motion task
// fromSetup: submitted by the on-screen setup menu (network actions are refused while it is open)
JobPtr submit(const ActionSpec& spec, JsonVariantConst input, String& err, bool fromSetup = false);
JobPtr find(uint32_t id);
bool busy();   // a motion action is accepted and not finished
int refusalCode(const String& err);   // HTTP code for a submit() refusal: 409 busy / in setup, else 400
bool cancel(uint32_t id);
void stopAll(const char* reason);               // abort the running action, cancel the queue
void serviceWaiters();                          // call from loop(): answers finished requests, sends events
// Keep `req` open and answer it when job `id` finishes (or after timeoutMs with its current status).
void answerWhenDone(JobPtr job, AsyncWebServerRequestPtr req, uint32_t timeoutMs);
AsyncEventSource& events();
bool aborted();                                 // true while a stop is being handled
}  // namespace actions
