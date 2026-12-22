// W3C Web of Things interface: Thing Description + HTTP binding.
//
//   GET  /.well-known/wot, /td         Thing Description (JSON-LD)
//   GET  /properties[/name]            read properties (status, lastColor, colors, led)
//   POST /actions/{name}               invoke; the response comes when the action has FINISHED
//        ?async=true (or Prefer: respond-async) -> 201 + Location: /actions/{id} right away
//   GET  /actions/{id}[?wait=seconds]  action status (long poll with wait)
//   DELETE /actions/{id}               cancel
//   GET  /events                       server-sent events "actionStatus"
#include "Thing.h"
#include <WiFi.h>
#include "Actions.h"
#include "State.h"
#include "config.h"

using namespace AsyncWebRequestMethod;

namespace {
AsyncWebServer server(80);
constexpr uint32_t SYNC_TIMEOUT_MS = 180000;   // longest wait for a synchronous action

void sendJson(AsyncWebServerRequest* req, int code, JsonDocument& d) {
  String s;
  serializeJson(d, s);
  req->send(code, "application/json", s);
}

void sendError(AsyncWebServerRequest* req, int code, const String& msg) {
  JsonDocument d;
  d["status"] = "failed";
  d["error"] = msg;
  sendJson(req, code, d);
}

// ------------------------------------------------------------------ properties
struct PropSpec {
  const char* name;
  const char* description;
  void (*read)(JsonVariant out);
};

void pStatus(JsonVariant v) {
  StateLock l;
  const RobotState& s = robotState;
  JsonObject o = v.to<JsonObject>();
  o["state"] = modeName(s.mode);
  o["action"] = s.action;
  if (s.actionId) o["actionId"] = s.actionId;
  if (s.phase.length()) o["phase"] = s.phase;
  if (s.mode == Mode::Busy && s.targetLoc >= 0) {
    o["target"]["location"] = cfg::LOCATIONS[s.targetLoc].name;
    o["target"]["level"] = s.targetLevel;
  }
  if (s.atLoc >= 0) {
    o["at"]["location"] = cfg::LOCATIONS[s.atLoc].name;
    o["at"]["level"] = s.atLevel;
  } else {
    o["at"] = nullptr;
  }
  o["holding"] = s.holding;
  if (!s.lastError.isEmpty()) o["lastError"] = s.lastError;
  o["calibrated"] = workspace.calibrated();
  o["colorSensor"] = s.sensorPresent;
}
void pLastColor(JsonVariant v) {
  StateLock l;
  const ColorReading& rd = robotState.lastColor;
  JsonObject o = v.to<JsonObject>();
  o["color"] = rd.ok && rd.name.length() ? rd.name.c_str() : nullptr;
  if (rd.ok) {
    o["certainty"] = rd.margin;
    o["ageMs"] = millis() - rd.atMs;
  }
}
void pColors(JsonVariant v) {
  JsonArray a = v.to<JsonArray>();
  for (const auto& c : cfg::COLOR_NAMES)
    if (colorSensor.knows(c.name)) a.add(c.name);
}
void pLed(JsonVariant v) {
  StateLock l;
  JsonObject o = v.to<JsonObject>();
  o["mode"] = robotState.ledAuto ? "status" : "manual";
  o["r"] = robotState.led[0];
  o["g"] = robotState.led[1];
  o["b"] = robotState.led[2];
}

const PropSpec PROPS[] = {
    {"status", "state (idle, busy, error, setup, offline), running action, where the robot is (at), whether it holds a cube",
     pStatus},
    {"lastColor", "last colour read", pLastColor},
    {"colors", "the colours the robot has been taught (it can only answer with these)", pColors},
    {"led", "head LED colour and mode", pLed},
};
constexpr int NUM_PROPS = sizeof(PROPS) / sizeof(PROPS[0]);

// ------------------------------------------------------------------ Thing Description
void buildTD(JsonDocument& td, const String& host) {
  JsonArray ctx = td["@context"].to<JsonArray>();
  ctx.add("https://www.w3.org/2022/wot/td/v1.1");
  JsonObject ext = ctx.add<JsonObject>();
  ext["htv"] = "http://www.w3.org/2011/http#";
  ext["@language"] = "en";
  td["@type"] = "Thing";
  td["id"] = String("urn:dev:mac:") + WiFi.macAddress();
  td["title"] = "myCobot 280 blocksworld";
  td["description"] =
      "Robot arm over a printed ring: bays bay1..bay9, towers T1..T3 (levels 0..3), a colour station. goTo a place, "
      "then grab or release there; at the station, readColor. Every action answers when it has finished, so chain "
      "them by calling one after the other. One motion at a time: while one runs, the next is refused with 409. "
      "?async=true answers 201 + Location at once; GET /actions/{id}?wait=30 waits for it; DELETE cancels.";
  td["base"] = String("http://") + host + "/";
  td["securityDefinitions"]["nosec_sc"]["scheme"] = "nosec";
  td["security"] = "nosec_sc";

  JsonObject props = td["properties"].to<JsonObject>();
  for (int i = 0; i < NUM_PROPS; i++) {
    const PropSpec& p = PROPS[i];
    JsonObject o = props[p.name].to<JsonObject>();
    o["description"] = p.description;
    o["type"] = strcmp(p.name, "colors") == 0 ? "array" : "object";
    o["readOnly"] = true;
    o["observable"] = false;
    JsonObject f = o["forms"].to<JsonArray>().add<JsonObject>();
    f["href"] = String("properties/") + p.name;
    f["contentType"] = "application/json";
    f["op"] = "readproperty";
  }

  JsonObject acts = td["actions"].to<JsonObject>();
  for (int i = 0; i < NUM_ACTIONS; i++) {
    const ActionSpec& a = ACTIONS[i];
    JsonObject o = acts[a.name].to<JsonObject>();
    o["title"] = a.title;
    o["description"] = a.description;
    o["safe"] = a.safe;
    o["idempotent"] = false;
    o["synchronous"] = true;
    if (a.inputSchema) {
      JsonDocument s;
      if (!deserializeJson(s, a.inputSchema)) o["input"] = s;
    }
    JsonObject outSchema = o["output"].to<JsonObject>();
    outSchema["type"] = "object";
    outSchema["description"] = "{id, action, status: completed|failed|cancelled, output?, error?}";
    if (a.outputSchema) {
      JsonDocument s;
      if (!deserializeJson(s, a.outputSchema)) outSchema["properties"]["output"] = s;
    }
    JsonObject f = o["forms"].to<JsonArray>().add<JsonObject>();
    f["href"] = String("actions/") + a.name;
    f["contentType"] = "application/json";
    f["op"] = "invokeaction";
    f["htv:methodName"] = "POST";
  }

  JsonObject ev = td["events"]["actionStatus"].to<JsonObject>();
  ev["description"] = "Every status change of every action: pending, running, completed, failed, cancelled";
  JsonObject data = ev["data"].to<JsonObject>();
  data["type"] = "object";
  JsonObject dp = data["properties"].to<JsonObject>();
  dp["id"]["type"] = "integer";
  dp["action"]["type"] = "string";
  dp["status"]["type"] = "string";
  dp["error"]["type"] = "string";
  dp["output"]["type"] = "object";
  JsonObject ef = ev["forms"].to<JsonArray>().add<JsonObject>();
  ef["href"] = "events";
  ef["op"] = "subscribeevent";
  ef["subprotocol"] = "sse";
  ef["contentType"] = "text/event-stream";
}

String hostOf(AsyncWebServerRequest* req) {
  String h = req->host();
  return h.length() ? h : WiFi.localIP().toString();
}

// ------------------------------------------------------------------ handlers
void handleAction(AsyncWebServerRequest* req, JsonVariantConst body) {
  String name = req->url().substring(strlen("/actions/"));
  const ActionSpec* spec = findSpec(name.c_str(), false);
  if (!spec) return sendError(req, 404, "unknown action " + name);
  String err;
  JobPtr job = actions::submit(*spec, body, err);
  if (!job) return sendError(req, actions::refusalCode(err), err);
  bool async = (req->hasParam("async") && req->getParam("async")->value() == "true");
  if (const AsyncWebHeader* pref = req->getHeader("Prefer"))
    if (pref->value().indexOf("respond-async") >= 0) async = true;
  if (job->finished() || async) {
    JsonDocument d;
    job->toJson(d.to<JsonObject>());
    String s;
    serializeJson(d, s);
    int code = job->finished() ? job->httpCode : 201;
    AsyncWebServerResponse* r = req->beginResponse(code, "application/json", s);
    r->addHeader("Location", String("/actions/") + job->id);
    return req->send(r);
  }
  actions::answerWhenDone(job, req->pause(), SYNC_TIMEOUT_MS);   // answered by loop() when finished
}

void handleActionStatus(AsyncWebServerRequest* req) {
  uint32_t id = req->url().substring(strlen("/actions/")).toInt();
  JobPtr job = actions::find(id);
  if (!job) return sendError(req, 404, "no such action (only the last 24 are kept)");
  if (req->method() == HTTP_DELETE) {
    bool ok = actions::cancel(id);
    JsonDocument d;
    d["cancelled"] = ok;
    return sendJson(req, ok ? 200 : 409, d);
  }
  uint32_t waitS = req->hasParam("wait") ? req->getParam("wait")->value().toInt() : 0;
  if (waitS > 0 && !job->finished()) {
    actions::answerWhenDone(job, req->pause(), min<uint32_t>(waitS, 120) * 1000);
    return;
  }
  JsonDocument d;
  job->toJson(d.to<JsonObject>());
  sendJson(req, 200, d);
}

}  // namespace

namespace thing {

void begin() {
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type, Prefer");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");

  auto td = [](AsyncWebServerRequest* req) {
    JsonDocument d;
    buildTD(d, hostOf(req));
    String s;
    serializeJson(d, s);
    req->send(200, "application/td+json", s);
  };
  server.on(AsyncURIMatcher::exact("/.well-known/wot"), HTTP_GET, td);
  server.on(AsyncURIMatcher::exact("/td"), HTTP_GET, td);

  server.on(AsyncURIMatcher::exact("/properties"), HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument d;
    for (int i = 0; i < NUM_PROPS; i++) PROPS[i].read(d[PROPS[i].name].to<JsonVariant>());
    sendJson(req, 200, d);
  });
  server.on(AsyncURIMatcher::prefix("/properties/"), HTTP_GET, [](AsyncWebServerRequest* req) {
    String name = req->url().substring(strlen("/properties/"));
    for (int i = 0; i < NUM_PROPS; i++)
      if (name == PROPS[i].name) {
        JsonDocument d;
        PROPS[i].read(d.to<JsonVariant>());
        return sendJson(req, 200, d);
      }
    sendError(req, 404, "unknown property " + name);
  });

  // POST actions: collect the body ourselves so an empty body is fine too.
  auto collect = [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
    if (total > 4096) return;
    if (index == 0) {
      req->_tempObject = calloc(total + 1, 1);
    }
    if (req->_tempObject) memcpy((uint8_t*)req->_tempObject + index, data, len);
  };
  auto bodyOf = [](AsyncWebServerRequest* req, JsonDocument& d) -> bool {
    if (!req->_tempObject) return true;  // no body
    const char* s = (const char*)req->_tempObject;
    if (!*s) return true;
    return !deserializeJson(d, s);
  };

  server.on(AsyncURIMatcher::prefix("/actions/"), HTTP_POST,
            [bodyOf](AsyncWebServerRequest* req) {
              JsonDocument d;
              if (!bodyOf(req, d)) return sendError(req, 400, "invalid JSON");
              handleAction(req, d.as<JsonVariantConst>());
            },
            nullptr, collect);
  server.on(AsyncURIMatcher::prefix("/actions/"), HTTP_GET, handleActionStatus);
  server.on(AsyncURIMatcher::prefix("/actions/"), HTTP_DELETE, handleActionStatus);

  server.on(AsyncURIMatcher::exact("/"), HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/plain",
              "myCobot 280 blocksworld Thing\n\n"
              "Thing Description: /.well-known/wot\n"
              "Properties:        /properties\n"
              "Events (SSE):      /events\n");
  });
  server.onNotFound([](AsyncWebServerRequest* req) {
    if (req->method() == HTTP_OPTIONS) return req->send(204);
    sendError(req, 404, "not found");
  });

  server.addHandler(&actions::events());
  server.begin();
}

}  // namespace thing
