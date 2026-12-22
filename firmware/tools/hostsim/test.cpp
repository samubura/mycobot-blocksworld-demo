#include "Thing.cpp"
#include <cassert>
#include <iostream>
const char* HOSTNAME_STR = "mycobot";
static float wrap(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
int main() {
  initState();
  // ---- Euler round trip and pocket yaw following
  float th0 = radians(185.0f), zoff = -14.0f;
  auto truePose = [&](int loc, float rz0, Pose& p) {   // where the gripper really has to be
    const auto& L = cfg::LOCATIONS[loc];
    p[0] = cosf(th0) * L.x - sinf(th0) * L.y;
    p[1] = sinf(th0) * L.x + cosf(th0) * L.y;
    p[2] = cfg::graspZ(L.kind, 0) + zoff;
    p[3] = -179.2f; p[4] = 0.8f; p[5] = rz0;
  };
  int b5 = cfg::findLocation("bay5");
  Pose ref; truePose(b5, -37.0f, ref);
  Pose taught = ref; taught[2] = cfg::TEACH_TOUCH_Z + zoff;   // taught resting on the plate
  std::cout << workspace.teachReference(b5, taught).c_str() << "\n";
  Pose back; workspace.graspPose(b5, 0, back);
  for (int k = 0; k < 6; k++) assert(fabsf(wrap(back[k] - ref[k])) < 0.05f);
  float refPolar = degrees(atan2f(cfg::LOCATIONS[b5].y, cfg::LOCATIONS[b5].x));
  for (int i = 0; i < cfg::NUM_LOCATIONS; i++) {
    Pose t, g; truePose(i, 0, t); workspace.graspPose(i, 0, g);
    float polar = degrees(atan2f(cfg::LOCATIONS[i].y, cfg::LOCATIONS[i].x));
    float err = hypotf(t[0] - g[0], t[1] - g[1]);
    printf("%-8s xy err %.2f  z %.1f  rx %.1f ry %.2f rz %.1f  (rz - rzRef) %.1f vs polar diff %.1f\n", cfg::LOCATIONS[i].name,
           err, g[2], g[3], g[4], g[5], wrap(g[5] + 37), polar - refPolar);
    assert(err < 0.1f && fabsf(g[2] - t[2]) < 0.01f);
    assert(fabsf(wrap(g[5] + 37 - (polar - refPolar))) < 1.0f);   // ry 0.8 shifts it a little
  }
  // two references with noise -> rigid fit
  int t2 = cfg::findLocation("T2");
  Pose r2; truePose(t2, 0, r2); r2[0] += 0.7f; r2[1] -= 0.4f; r2[2] = cfg::TEACH_TOUCH_Z + zoff;
  std::cout << workspace.teachReference(t2, r2).c_str() << "\n";
  JsonDocument cal; workspace.toJson(cal.to<JsonObject>());
  serializeJson(cal, std::cout); std::cout << "\n";
  // transit pose for a location stays at radius 185 in the ring frame
  Pose tp; workspace.transitPoseFor(cfg::findLocation("T1"), tp);
  float rx, ry; workspace.robotToRing(tp[0], tp[1], rx, ry);
  printf("transit for T1: ring r=%.1f  table z=%.1f\n", hypotf(rx, ry), workspace.tableZ(tp[2]));
  // ---- validators
  const char* inputs[][2] = {{"goTo", "{\"location\":\"T1\",\"level\":3}"}, {"goTo", "{\"location\":\"bay3\",\"level\":1}"},
                             {"goTo", "{\"location\":\"bank3\"}"},             {"goTo", "{\"location\":\"home\"}"},
                             {"setLed", "{\"r\":1,\"g\":2,\"b\":3}"},         {"setLed", "{\"r\":300}"},
                             {"grab", "{}"}};
  for (auto& io : inputs) {
    JsonDocument in; deserializeJson(in, io[1]);
    printf("validate %-7s %-30s -> '%s'\n", io[0], io[1], findSpec(io[0], false)->validate(in.as<JsonVariantConst>()).c_str());
  }
  assert(findSpec("probe", false) == nullptr && findSpec("probe", true) != nullptr);
  // ---- Thing Description
  JsonDocument td; buildTD(td, "192.168.1.42");
  String s; serializeJson(td, s);
  printf("TD: %u bytes, %u properties, %u actions\n", s.length(), (unsigned)td["properties"].size(), (unsigned)td["actions"].size());
  FILE* f = fopen("/tmp/td.json", "w"); serializeJsonPretty(td, s = String()); fputs(s.c_str(), f); fclose(f);
  // every input schema must parse
  for (int i = 0; i < NUM_ACTIONS; i++)
    if (ACTIONS[i].inputSchema) { JsonDocument d; assert(!deserializeJson(d, ACTIONS[i].inputSchema)); }
  for (int i = 0; i < NUM_ACTIONS; i++)
    if (ACTIONS[i].outputSchema) { JsonDocument d; assert(!deserializeJson(d, ACTIONS[i].outputSchema)); }
  // every property reads
  for (int i = 0; i < NUM_PROPS; i++) {
    JsonDocument d; PROPS[i].read(d.to<JsonVariant>());
    std::cout << PROPS[i].name << ": "; serializeJson(d, std::cout); std::cout << "\n";
  }
  puts("ALL OK");
}
