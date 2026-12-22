#pragma once
#include <Arduino.h>
#include <memory>
namespace AsyncWebRequestMethod { enum : uint32_t { HTTP_DELETE = 1, HTTP_GET = 2, HTTP_POST = 8, HTTP_PUT = 16, HTTP_OPTIONS = 64, HTTP_ALL = 0xff }; }
typedef uint32_t WebRequestMethodComposite;
struct AsyncWebParameter { const String& value() const { static String s; return s; } };
struct AsyncWebHeader { const String& value() const { static String s; return s; } };
struct AsyncWebServerResponse { int code = 0; String body; void addHeader(const String&, const String&) {} };
class AsyncWebServerRequest;
using AsyncWebServerRequestPtr = std::weak_ptr<AsyncWebServerRequest>;
class AsyncWebServerRequest {
 public:
  void* _tempObject = nullptr;
  const String& url() const { static String s; return s; }
  const String& host() const { static String s; return s; }
  WebRequestMethodComposite method() const { return 0; }
  bool hasParam(const char*, bool = false, bool = false) const { return false; }
  const AsyncWebParameter* getParam(const char*, bool = false, bool = false) const { return nullptr; }
  const AsyncWebHeader* getHeader(const char*) const { return nullptr; }
  int sentCode = 0; String sentBody;
  void send(int c, const char* = "", const String& b = String()) { sentCode = c; sentBody = b; }
  void send(int c, const char*, const char* b) { sentCode = c; sentBody = b; }
  void send(AsyncWebServerResponse* r) { sentCode = r->code; sentBody = r->body; delete r; }
  AsyncWebServerResponse* beginResponse(int c, const char*, const String& b) { auto r = new AsyncWebServerResponse; r->code = c; r->body = b; return r; }
  AsyncWebServerRequestPtr pause() { return {}; }
};
typedef std::function<void(AsyncWebServerRequest*)> ArRequestHandlerFunction;
typedef std::function<void(AsyncWebServerRequest*, const String&, size_t, uint8_t*, size_t, bool)> ArUploadHandlerFunction;
typedef std::function<void(AsyncWebServerRequest*, uint8_t*, size_t, size_t, size_t)> ArBodyHandlerFunction;
struct AsyncURIMatcher { static AsyncURIMatcher exact(String) { return {}; } static AsyncURIMatcher prefix(String) { return {}; } };
struct AsyncCallbackWebHandler {};
struct AsyncWebHandler {};
struct AsyncEventSource : AsyncWebHandler { AsyncEventSource(const char*) {} void send(const char*, const char* = nullptr, uint32_t = 0, uint32_t = 0) {} };
struct AsyncWebServer {
  AsyncWebServer(int) {}
  AsyncCallbackWebHandler& on(AsyncURIMatcher, WebRequestMethodComposite, ArRequestHandlerFunction, ArUploadHandlerFunction = nullptr, ArBodyHandlerFunction = nullptr) { static AsyncCallbackWebHandler h; return h; }
  void onNotFound(ArRequestHandlerFunction) {} AsyncWebHandler& addHandler(AsyncWebHandler* h) { return *h; } void begin() {}
};
struct DefaultHeaders { static DefaultHeaders& Instance() { static DefaultHeaders d; return d; } void addHeader(const String&, const String&) {} };
