#include "Actions.h"
#include "CobotLink.h"
#include "State.h"

const ActionSpec* findSpec(const char* name, bool setupToo) {
  for (int i = 0; i < NUM_ACTIONS; i++)
    if (strcasecmp(name, ACTIONS[i].name) == 0) return &ACTIONS[i];
  if (setupToo)
    for (int i = 0; i < NUM_SETUP_ACTIONS; i++)
      if (strcasecmp(name, SETUP_ACTIONS[i].name) == 0) return &SETUP_ACTIONS[i];
  return nullptr;
}

namespace {
std::mutex jobsMutex;
std::deque<JobPtr> pending;   // handed to the motion task (at most one: the robot keeps no queue)
JobPtr active;                // the motion action accepted and not yet finished
std::deque<JobPtr> history;   // last N jobs (any status) for GET /actions/{id}
uint32_t nextId = 1;
constexpr size_t HISTORY = 24;
volatile bool abortFlag = false;
TaskHandle_t motionTask = nullptr;
AsyncEventSource sse("/events");

struct Waiter {
  JobPtr job;
  AsyncWebServerRequestPtr req;
  uint32_t deadline;
};
std::vector<Waiter> waiters;
std::vector<JobPtr> toAnnounce;   // status changes to publish as events


void remember(JobPtr j) {
  history.push_back(j);
  while (history.size() > HISTORY) history.pop_front();
}

void announce(JobPtr j) { toAnnounce.push_back(j); }

void finish(JobPtr j, const String& err, int failCode) {
  std::lock_guard<std::mutex> lk(jobsMutex);
  j->finishedMs = millis();
  if (err.isEmpty()) {
    j->status = "completed";
    j->httpCode = 200;
  } else {
    j->status = abortFlag ? "cancelled" : "failed";
    j->error = err;
    j->httpCode = abortFlag ? 409 : failCode;
  }
  announce(j);
}

void motionLoop(void*) {
  for (;;) {
    JobPtr job;
    {
      std::lock_guard<std::mutex> lk(jobsMutex);
      if (!pending.empty()) {
        job = pending.front();
        pending.pop_front();
        job->status = "running";
        job->startedMs = millis();
        announce(job);
      }
    }
    if (!job) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    abortFlag = false;
    const ActionSpec* spec = findSpec(job->name.c_str(), true);
    bool inSetup;
    {
      StateLock l;
      inSetup = robotState.mode == Mode::Setup;   // a test move from the setup menu: go back to it afterwards
      robotState.mode = Mode::Busy;
      robotState.action = job->name;
      robotState.actionId = job->id;
      robotState.phase = "";
      robotState.lastError = "";
    }
    String err;
    JsonObject out = job->output.to<JsonObject>();
    err = spec ? spec->run(job->input.as<JsonVariantConst>(), out) : String("unknown action");
    bool wasAborted = abortFlag;
    {
      StateLock l;
      robotState.action = "";
      robotState.phase = "";
      robotState.targetLoc = -1;
      robotState.lastError = err;
      if (inSetup) robotState.mode = Mode::Setup;
      else robotState.mode = err.isEmpty() || wasAborted ? Mode::Idle : Mode::Error;
    }
    {
      // free the robot BEFORE the answer can go out: a client that sends the next action as soon as it
      // gets this one's answer must find the robot free
      std::lock_guard<std::mutex> lk(jobsMutex);
      if (active == job) active.reset();
    }
    finish(job, err, 500);
    abortFlag = false;
  }
}

void sendJob(AsyncWebServerRequest* req, JobPtr j, int code) {
  JsonDocument d;
  {
    std::lock_guard<std::mutex> lk(jobsMutex);
    j->toJson(d.to<JsonObject>());
  }
  String body;
  serializeJson(d, body);
  AsyncWebServerResponse* r = req->beginResponse(code, "application/json", body);
  r->addHeader("Location", String("/actions/") + j->id);
  req->send(r);
}
}  // namespace

void ActionJob::toJson(JsonObject o) const {
  o["id"] = id;
  o["action"] = name;
  o["status"] = status;
  o["href"] = String("/actions/") + id;
  if (!input.isNull()) o["input"] = input;
  if (!output.isNull() && output.size()) o["output"] = output;
  if (!error.isEmpty()) o["error"] = error;
  if (startedMs) o["startedMs"] = startedMs;
  if (finishedMs) o["durationMs"] = finishedMs - (startedMs ? startedMs : createdMs);
}

namespace actions {

AsyncEventSource& events() { return sse; }
bool aborted() { return abortFlag; }

void begin() { xTaskCreatePinnedToCore(motionLoop, "motion", 12288, nullptr, 2, &motionTask, 1); }

JobPtr submit(const ActionSpec& spec, JsonVariantConst input, String& err, bool fromSetup) {
  if (!fromSetup && !spec.safe) {
    StateLock l;
    if (robotState.mode == Mode::Setup) {
      err = "in setup: someone is using the menu on the robot's screen";
      return nullptr;
    }
  }
  err = spec.validate ? spec.validate(input) : String();
  if (!err.isEmpty()) return nullptr;
  auto j = std::make_shared<ActionJob>();
  j->name = spec.name;
  j->input.set(input);
  j->createdMs = millis();
  if (!spec.motion) {
    {
      std::lock_guard<std::mutex> lk(jobsMutex);
      j->id = nextId++;
      j->status = "running";
      j->startedMs = millis();
      remember(j);
    }
    JsonObject out = j->output.to<JsonObject>();
    String e = spec.run(input, out);
    finish(j, e, 409);
    return j;
  }
  std::lock_guard<std::mutex> lk(jobsMutex);
  if (active) {   // one motion at a time, no queue: refuse
    err = String("busy: ") + active->name + " (action " + active->id + ") is still running";
    return nullptr;
  }
  j->id = nextId++;
  active = j;
  pending.push_back(j);
  remember(j);
  announce(j);
  return j;
}

int refusalCode(const String& err) {
  return err.startsWith("busy") || err.startsWith("in setup") ? 409 : 400;
}

bool busy() {
  std::lock_guard<std::mutex> lk(jobsMutex);
  return active != nullptr;
}

JobPtr find(uint32_t id) {
  std::lock_guard<std::mutex> lk(jobsMutex);
  for (auto& j : history)
    if (j->id == id) return j;
  return nullptr;
}

bool cancel(uint32_t id) {
  JobPtr running;
  {
    std::lock_guard<std::mutex> lk(jobsMutex);
    for (auto it = pending.begin(); it != pending.end(); ++it)
      if ((*it)->id == id) {
        (*it)->status = "cancelled";
        (*it)->error = "cancelled before it started";
        (*it)->httpCode = 409;
        (*it)->finishedMs = millis();
        announce(*it);
        if (active == *it) active.reset();
        pending.erase(it);
        return true;
      }
    for (auto& j : history)
      if (j->id == id && j->status == "running") running = j;
  }
  if (running) {
    abortFlag = true;
    cobot.stop();
    return true;
  }
  return false;
}

void stopAll(const char* reason) {
  abortFlag = true;
  cobot.stop();
  std::lock_guard<std::mutex> lk(jobsMutex);
  for (auto& j : pending) {
    j->status = "cancelled";
    j->error = reason;
    j->httpCode = 409;
    j->finishedMs = millis();
    announce(j);
    if (active == j) active.reset();
  }
  pending.clear();
}

void answerWhenDone(JobPtr job, AsyncWebServerRequestPtr req, uint32_t timeoutMs) {
  std::lock_guard<std::mutex> lk(jobsMutex);
  waiters.push_back({job, req, (uint32_t)(millis() + timeoutMs)});
}

void serviceWaiters() {
  std::vector<JobPtr> news;
  std::vector<std::pair<Waiter, int>> ready;   // waiter + http code
  {
    std::lock_guard<std::mutex> lk(jobsMutex);
    news.swap(toAnnounce);
    for (auto it = waiters.begin(); it != waiters.end();) {
      if (it->req.expired()) { it = waiters.erase(it); continue; }
      bool done = it->job->finished();
      bool late = (int32_t)(millis() - it->deadline) >= 0;
      if (done || late) {
        ready.push_back({*it, done ? it->job->httpCode : 202});
        it = waiters.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (auto& w : ready)
    if (auto req = w.first.req.lock()) sendJob(req.get(), w.first.job, w.second);
  for (auto& j : news) {
    JsonDocument d;
    {
      std::lock_guard<std::mutex> lk(jobsMutex);
      JsonObject o = d.to<JsonObject>();
      o["id"] = j->id;
      o["action"] = j->name;
      o["status"] = j->status;
      if (!j->error.isEmpty()) o["error"] = j->error;
      if (j->finished() && !j->output.isNull()) o["output"] = j->output;
    }
    String s;
    serializeJson(d, s);
    sse.send(s.c_str(), "actionStatus", j->id);
  }
}

}  // namespace actions
