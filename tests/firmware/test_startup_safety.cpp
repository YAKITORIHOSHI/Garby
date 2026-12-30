// Start-up safety (2026-11-27, docs/startup-safety-2026-11-27.md): the HX711's settling time
// before the scale takes its zero, the boot report the Pi's log reads (firmware and last
// reset), and both STEP pins held low from the first instruction of setup().
#include <utility>
#include <vector>
#include "stubs/Arduino.h"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.cpp"
#include "../../MAIN_EXECUTOR_CODE/pointsRun.ino"
#include "../../MAIN_EXECUTOR_CODE/MAIN_EXECUTOR_CODE.ino"

static unsigned failures = 0;
static void check(bool ok, const char* label) {
  if (!ok) { std::printf("FAIL %s\n", label); ++failures; } else std::printf("PASS %s\n", label);
}

static size_t count(const std::string& text, const std::string& part) {
  size_t found = 0;
  for (size_t at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) ++found;
  return found;
}

// HX711 datasheet: 400 ms of settling after power-up at 10 samples/s. The stub is always
// ready; for its first 400 ms it reads 50 000 counts, then the settled 200 000 (plus noise).
// Before 2026-11-27 the zero was the mean of the first five conversions: 50 000, so the empty
// bin then weighed 1.5 kg.
static void theZeroIsTakenFromSettledConversions() {
  fakeNow = 1000000;
  scale = HX711();
  scale.ready = true;
  scale.rawCounts = 50000;
  const uint32_t started = fakeNow;
  struct Done {};
  bool weighedEarly = false;
  long noise = 0;
  tickHook = [&]() {
    const uint32_t ms = fakeNow - started;
    noise = (noise + 7) % 23;
    scale.rawCounts = ms < 400 ? 50000 : 200000 + noise;
    float kg;
    if (ms < 500 && getLoadCellSample(kg)) weighedEarly = true;
    if (ms > 3000) throw Done{};
  };
  try { loadCellWorkerTask(nullptr); } catch (const Done&) {}
  tickHook = nullptr;
  float kg = -1.0f;
  check(!weighedEarly, "nothing is weighed before the HX711 has settled after power-up");
  check(loadZeroCounts >= 200000 && loadZeroCounts < 200023,
        "the zero is the mean of settled conversions only");
  check(getLoadCellSample(kg) && kg == 0.0f, "the empty bin then weighs 0 kg, not 1.5 kg");
  scale.ready = false;
}

static void theBootReportReachesEachPiSession() {
  fullReset();
  garbyState = GarbyState::IDLE;
  fakeNow = 2000000;
  ESP_Serial.tx.clear();
  const std::string line = std::string("[EXECUTOR BOOT:FW=") + EXECUTOR_BUILD_ID + ":RESET=UNKNOWN:UP_S=";
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  check(count(ESP_Serial.tx, line) == 1, "a new Bluetooth session hears the firmware and the last reset");
  processESPMessage("[ROBOT STATUS]");
  check(count(ESP_Serial.tx, line) == 1, "not again in the same connection burst");
  fakeNow += 5000;
  processESPMessage("[ROBOT STATUS]");
  check(count(ESP_Serial.tx, line) == 2, "once more with a status reply 5 s later, in case it was lost");
  fakeNow += 5000;
  processESPMessage("[ROBOT STATUS]");
  check(count(ESP_Serial.tx, line) == 2, "and then no more in that session");
  processESPMessage("[BLE CONNECTION ESTABLISHED]");
  check(count(ESP_Serial.tx, line) == 3, "the next session hears it again");
  check(ESP_Serial.tx.find(line + "2005]") != std::string::npos ||
            ESP_Serial.tx.find(line + "2010]") != std::string::npos,
        "the report carries the seconds since this board started");
}

static void theStepPinsAreHeldLowFirst() {
  std::vector<std::pair<int, int>> writes;
  bool spokeFirst = false;
  Serial.tx.clear();
  pinWriteHook = [&](int pin, int level) {
    if (writes.empty()) spokeFirst = !Serial.tx.empty();
    writes.push_back({pin, level});
  };
  setup();
  pinWriteHook = nullptr;
  check(writes.size() >= 2 && writes[0] == std::make_pair((int)STEP_PIN1, (int)LOW) &&
            writes[1] == std::make_pair((int)STEP_PIN2, (int)LOW) && !spokeFirst,
        "setup holds both STEP pins low before anything else, the console included");
}

int main() {
  theZeroIsTakenFromSettledConversions();
  theBootReportReachesEachPiSession();
  theStepPinsAreHeldLowFirst();
  if (failures) return 1;
  std::printf("Start-up safety checks PASS\n");
  return 0;
}
