#include "ha_api.h"

#include <WiFi.h>
#include <ArduinoJson.h>

#include "app_globals.h"
#include "app_types.h"
#include "app_version.h"
#include "auto_level.h"
#include "arduino_ota.h"
#include "config_manager.h"
#include "error_handler.h"
#include "logger.h"
#include "mode_ctrl.h"
#include "mqtt_api.h"
#include "mqtt_contract.h"   // KEMPER_STATE_MAX — бюджет тела state
#include "mutex_guard.h"
#include "service_ui.h"
#include "task_diag.h"   // 3.0.0: ST-линии, датчик скорости, PRES_SW
#include "task_monitor.h"
#include "task_pool.h"
#include "valve_ctrl.h"

/* Общие глобалы, объявленные в .ino / wifi_setup.cpp. */
extern uint32_t uptimeHours;
extern char sta_ssid[33];

/* ── Состояние модуля ──
 * HTTP-сервера здесь больше нет: остались таймеры (авто-стоп ручного,
 * отложенное сохранение, отложенная перезагрузка) и очередь импульса. */
static volatile bool haSuspended = false;   // OTA: сеть не трогаем
static bool haConfigDirty = false;
static uint32_t haConfigDirtyMs = 0;
static uint32_t haManualStopAt = 0;
static uint32_t haRestartAt = 0;
static uint32_t haCmdCount = 0;             // исполнено команд (диагностика в state)

struct PendingPulse {
  bool valid = false;
  Pad pad = PAD_FRONT_LEFT;
  bool inflate = true;
  uint32_t ms = 0;
};
static PendingPulse s_pulse;

/* ── Вспомогательные ── */
static const char *modeName(SystemMode m) {
  switch (m) {
    case SystemMode::AUTO: return "AUTO";
    case SystemMode::MANUAL: return "MANUAL";
    case SystemMode::MOVEMENT: return "MOVEMENT";
  }
  return "?";
}

static const char *stateName(SystemState s) {
  switch (s) {
    case SystemState::BOOT: return "BOOT";
    case SystemState::CALIBRATING: return "CALIBRATING";
    case SystemState::RUNNING: return "RUNNING";
    case SystemState::ERROR: return "ERROR";
    case SystemState::OTA_MODE: return "OTA_MODE";
  }
  return "?";
}

static const char *errName(ErrorHandler::Error e) {
  switch (e) {
    case ErrorHandler::Error::LOW_PRESSURE: return "LOW_PRESSURE";
    case ErrorHandler::Error::LOW_RECEIVER: return "LOW_RECEIVER";
    case ErrorHandler::Error::MPU: return "MPU";
    case ErrorHandler::Error::SENSOR: return "SENSOR";
    case ErrorHandler::Error::VALVE: return "VALVE";
    case ErrorHandler::Error::WATCHDOG: return "WATCHDOG";
    case ErrorHandler::Error::OTA: return "OTA";
    default: return "NONE";
  }
}

static const char *padKey(Pad p) {
  switch (p) {
    case PAD_FRONT_LEFT: return "fl";
    case PAD_FRONT_RIGHT: return "fr";
    case PAD_REAR_LEFT: return "rl";
    case PAD_REAR_RIGHT: return "rr";
    default: return "?";
  }
}

static bool parsePad(const String &s, Pad &out) {
  if (s == "fl" || s == "FL") { out = PAD_FRONT_LEFT; return true; }
  if (s == "fr" || s == "FR") { out = PAD_FRONT_RIGHT; return true; }
  if (s == "rl" || s == "RL") { out = PAD_REAR_LEFT; return true; }
  if (s == "rr" || s == "RR") { out = PAD_REAR_RIGHT; return true; }
  return false;
}

/** Записать причину отказа в буфер вызывающего (без String: путь короткий). */
static bool failWith(char *err, size_t cap, const char *why) {
  if (err && cap) {
    snprintf(err, cap, "%s", why ? why : "?");
  }
  return false;
}

/** Причина, по которой пневматика сейчас недоступна (nullptr = можно). */
static const char *pneumaticBlock() {
  if (otaInProgress || otaValveLock) return "ota_in_progress";
  if (emergencyIsLatched()) return "emergency_latched";
  if (valveTestActive()) return "valve_test_active";
  if (!calibrationCompleted) return "not_calibrated";
  if (cfg_errorHasCriticalPneumatic()) return "critical_error";
  if (cfg_errorIsActive(ERR_SENSOR_CODE)) return "sensor_error";
  return nullptr;
}

/* ── Телеметрия (тело state, бывший GET /api/state) ── */
void haStateJson(String &out) {
  DynamicJsonDocument doc(KEMPER_STATE_MAX);
  doc["version"] = VERSION;
  doc["uptime_s"] = millis() / 1000UL;

  JsonObject sys = doc.createNestedObject("system");
  sys["heap_free"] = ESP.getFreeHeap();
  sys["heap_min"] = ESP.getMinFreeHeap();
  sys["max_alloc"] = ESP.getMaxAllocHeap();
  sys["uptime_h"] = uptimeHours;

  {
    MutexGuard guard(xStateMutex, pdMS_TO_TICKS(50));
    if (guard) {
      doc["mode"] = modeName(currentSystemMode);
      doc["state"] = stateName(currentState);
      doc["angles"]["x"] = angleX;
      doc["angles"]["y"] = angleY;
      doc["temperature_c"] = temperature;
      JsonObject pr = doc.createNestedObject("pressure");
      JsonObject pv = doc.createNestedObject("pressure_valid");
      for (int i = 0; i < PAD_COUNT; i++) {
        pr[padKey(Pad(i))] = pressure[i];
        pv[padKey(Pad(i))] = pressureValid[i];
      }
      pr["master"] = masterPressure;
      pv["master"] = masterValid;
      doc["calibration"]["completed"] = calibrationCompleted;
      doc["calibration"]["valid"] = calibrationValid;
      doc["moving"] = isMoving;
      doc["movement_mode_active"] = movementModeActive;
      doc["manual"]["active"] = manualControlActive;
      doc["manual"]["pad"] = manualControlActive ? padKey(manualPadIndex) : "";
      doc["manual"]["inflate"] = manualInflate;
      doc["manual"]["elapsed_ms"] =
          manualControlActive ? (millis() - manualStartTime) : 0;
      doc["manual"]["max_ms"] = (uint32_t)cfg_getManualMaxTimeSec() * 1000UL;
      JsonArray tg = doc["manual"].createNestedArray("targets");
      JsonArray ts = doc["manual"].createNestedArray("target_set");
      for (int i = 0; i < PAD_COUNT; i++) {
        tg.add(manualTargetPressure[i]);
        ts.add(manualTargetSet[i]);
      }
    } else {
      doc["mode"] = modeName(currentSystemMode);
      doc["state"] = stateName(currentState);
    }
  }

  doc["test_state"] = valveTestActive() ? "ACTIVE" : (currentTestState == TestState::COMPLETED ? "COMPLETED" : "IDLE");
  doc["mpu_ok"] = mpuOk;
  doc["jhm_ready"] = jhmReady;

  /* ── 3.0.0: диагностика железа (task_diag) ── */
  {
    /* Движение: «по IMU» (как было) и «по датчику скорости» — оба + ИЛИ. */
    doc["moving_by_speed"] = movingBySpeed;
    doc["moving_any"] = (isMoving || movingBySpeed);

    /* Датчик скорости (IO8, PCNT): частота, км/ч, валидность. */
    doc["speed_hz"] = speedHz;
    doc["speed_kmh"] = speedKmh;
    doc["speed_valid"] = speedValid;

    /* /ST BTS724G: активный низкий, 0 = неисправность пары каналов.
       Ошибка VALVE поднимается/снимается в task_diag с антидребезгом. */
    const uint16_t fmask = diagValveFaultMask();
    doc["valve_faults_mask"] = fmask;
    doc["valve_faults_text"] = String(diagValveFaultsText());
    JsonArray fa = doc.createNestedArray("valve_faults");
    for (uint8_t i = 0; i < 4; i++) {
      if (fmask & DIAG_ST_LINES[i].mask) fa.add(DIAG_ST_LINES[i].name);
    }

    /* Сухой контакт PRES_SW (активный низкий): замкнут = низкое давление в ресивере. */
    doc["pres_sw_enabled"] = ConfigManager::getPresSwEnabled();
    doc["pres_sw_ok"] = presSwOk;
    doc["pres_sw_critical"] = presSwCritical;
  }
  doc["leveling"]["stage"] = autoLevelingController.stageName();
  doc["leveling"]["attempts_hour"] = levelingAttemptsThisHour;
  doc["leveling"]["niv_count"] = cfg_getNivCount();

  {
    JsonObject err = doc.createNestedObject("errors");
    const int n = ErrorHandler::getActiveErrorCount();
    JsonArray arr = err.createNestedArray("active");
    for (int i = 0; i < n; i++) {
      arr.add(errName(ErrorHandler::getActiveErrorAt(i)));
    }
    err["count"] = n;
  }

  {
    JsonObject w = doc.createNestedObject("wifi");
    w["connected"] = (WiFi.status() == WL_CONNECTED);
    w["ssid"] = sta_ssid;
    w["ip"] = WiFi.localIP().toString();
    w["rssi"] = WiFi.RSSI();
  }

  {
    JsonObject o = doc.createNestedObject("ota");
    o["in_progress"] = otaInProgress;
    o["progress"] = otaProgress;
    o["status"] = otaStatus;
  }

  /* HTTP-сервера нет: поле server заменено на состояние брокера, requests — на
     число исполненных команд. HA-шаблоны адресуют тело ниже этих полей. */
  doc["ha"]["enabled"] = haEnabled;
  doc["ha"]["mqtt"] = haIsOnline();
  doc["ha"]["cmds"] = haCmdCount;

  if (doc.overflowed()) {
    MQTT_LOGW("state: JSON переполнил бюджет %u Б — тело усечено", (unsigned)KEMPER_STATE_MAX);
  }
  serializeJson(doc, out);
}

/* ── Настройки (бывшие GET/POST /api/config) ── */
void haConfigJson(String &out) {
  DynamicJsonDocument doc(6144);
  {
    MutexGuard guard(xConfigMutex, pdMS_TO_TICKS(200));
    if (!guard) { out = "{\"error\":\"config_busy\"}"; return; }
    ConfigManager::toJson(doc.to<JsonObject>(), false);
  }
  serializeJson(doc, out);
}

bool haApplyConfigJson(const char *data, size_t len, char *why, size_t whyCap,
                       String *applied, String *rejected) {
  DynamicJsonDocument doc(2048);
  DeserializationError je = deserializeJson(doc, data, len);
  if (je || !doc.is<JsonObjectConst>()) return failWith(why, whyCap, "bad_json");
  if (!doc.as<JsonObjectConst>().size()) return failWith(why, whyCap, "empty_object");

  String apl, rej, err;
  ConfigManager::applyJsonObject(doc.as<JsonObjectConst>(), true, &apl, &rej, &err);
  if (applied) *applied = apl;
  if (rejected) *rejected = rej;
  if (err.length()) {
    // 10.16.1: запрещённые/неизвестные поля — явный отказ со списком.
    return failWith(why, whyCap, err.c_str());
  }
  haConfigDirty = true;
  haConfigDirtyMs = millis();
  return true;
}

/* ── Режим (бывший POST /api/mode) ── */
bool haSetMode(const char *mode, char *err, size_t errCap) {
  if (!mode || !mode[0]) return failWith(err, errCap, "mode_must_be_auto_or_manual");
  SystemMode target;
  if (strcasecmp(mode, "auto") == 0) target = SystemMode::AUTO;
  else if (strcasecmp(mode, "manual") == 0) target = SystemMode::MANUAL;
  else return failWith(err, errCap, "mode_must_be_auto_or_manual");

  if (!switchSystemMode(target, "mqtt")) {
    return failWith(err, errCap, "mode_switch_rejected");
  }
  return true;
}

/* ── Ручное управление (бывший POST /api/manual) ── */
bool haManualCommand(const char *data, size_t len, char *err, size_t errCap,
                     char *dataOut, size_t dataCap) {
  if (dataOut && dataCap) dataOut[0] = '\0';
  DynamicJsonDocument doc(512);
  if (deserializeJson(doc, data, len)) return failWith(err, errCap, "bad_json");
  const String action = doc["action"] | "";

  if (action == "stop") {
    stopManualOperation();
    haManualStopAt = 0;
    if (dataOut && dataCap) snprintf(dataOut, dataCap, "{\"action\":\"stop\"}");
    return true;
  }

  const char *blocked = pneumaticBlock();
  if (blocked) return failWith(err, errCap, blocked);

  Pad pad;
  if (!parsePad(doc["pad"] | "", pad)) return failWith(err, errCap, "bad_pad");
  const bool inflate = doc["inflate"] | false;

  if (action == "start") {
    const ManualStartResult r = startManualOperation(pad, inflate);
    if (r != ManualStartResult::Ok) return failWith(err, errCap, manualStartResultStr(r));
    haManualStopAt = millis() + (uint32_t)cfg_getManualMaxTimeSec() * 1000UL;
    if (dataOut && dataCap) {
      snprintf(dataOut, dataCap,
               "{\"action\":\"start\",\"pad\":\"%s\",\"inflate\":%s,\"auto_stop_ms\":%lu}",
               padKey(pad), inflate ? "true" : "false",
               (unsigned long)((uint32_t)cfg_getManualMaxTimeSec() * 1000UL));
    }
    return true;
  }

  if (action == "pulse") {
    if (s_pulse.valid) return failWith(err, errCap, "pulse_busy");
    float secs = doc["seconds"] | 2.0f;
    const float maxS = (float)cfg_getManualMaxTimeSec();
    secs = constrain(secs, 0.2f, maxS);
    s_pulse.valid = true;
    s_pulse.pad = pad;
    s_pulse.inflate = inflate;
    s_pulse.ms = (uint32_t)(secs * 1000.0f);
    if (dataOut && dataCap) {
      snprintf(dataOut, dataCap,
               "{\"action\":\"pulse\",\"pad\":\"%s\",\"inflate\":%s,\"ms\":%lu,\"queued\":true}",
               padKey(pad), inflate ? "true" : "false", (unsigned long)s_pulse.ms);
    }
    return true;
  }

  return failWith(err, errCap, "action_must_be_start_stop_or_pulse");
}

/* ── Действия (бывший POST /api/action) ──
 * Набор имён сохранён ОДИН-В-ОДИН с REST-обработчиком: reset_errors, stop_all,
 * emergency_stop, save, restart. */
bool haSaveConfig() {
  const bool ok = ConfigManager::save();
  if (ok) haConfigDirty = false;
  return ok;
}

void haRequestRestart(uint32_t delayMs) { haRestartAt = millis() + delayMs; }

void haNoteCommand() { haCmdCount++; }

bool haActionCommand(const char *name, char *err, size_t errCap) {
  if (!name || !name[0]) return failWith(err, errCap, "unknown_action");
  if (strcmp(name, "reset_errors") == 0) {
    resetSystemErrors();
  } else if (strcmp(name, "stop_all") == 0) {
    stopManualOperation();
    haManualStopAt = 0;
    closeAllValves();
  } else if (strcmp(name, "emergency_stop") == 0) {
    emergencyStop();
  } else if (strcmp(name, "save") == 0) {
    if (!haSaveConfig()) return failWith(err, errCap, "save_failed");
  } else if (strcmp(name, "restart") == 0) {
    haRequestRestart();
  } else {
    return failWith(err, errCap, "unknown_action");
  }
  return true;
}

/* ── Публичный API ── */
bool haIsEnabled() { return haEnabled; }

/* Индикатор в статус-баре — только когда брокер реально на связи. */
bool haIsOnline() { return haEnabled && !haSuspended && mqttUp(); }

const char *haStatusText() {
  static char buf[64];
  if (!haEnabled) return "Выкл";
  MqttCfg c = ConfigManager::mqtt();
  if (!c.host[0]) return "нет брокера";
  (void)c;  // адрес брокера в меню не выводим: строка обрезается, а адрес смотрят в консоли (HA STATUS)
  return mqttUp() ? "онлайн" : "нет связи";
}

void haSetEnabled(bool enabled) {
  haEnabled = enabled;
  cfg_setHaEnabled(enabled);
  const bool ok = ConfigManager::save();
  SERIAL_DBG("[HA] MQTT %s (save=%d)\n", enabled ? "ON" : "OFF", ok ? 1 : 0);
  /* Модуль применит флаг на ближайшем такте HaTask: включение поднимет клиента,
     выключение опубликует avail=offline и освободит буферы — без перезагрузки. */
  mqttOnCfgChanged();
}

void haOtaBegin() {
  haSuspended = true;
}

void haOtaEnd() {
  haSuspended = false;
}

void haTick() {
  const uint32_t now = millis();

  // Авто-стоп ручного удержания по лимиту из конфига.
  if (haManualStopAt != 0) {
    if (!manualControlActive) {
      haManualStopAt = 0;
    } else if ((int32_t)(now - haManualStopAt) >= 0) {
      SERIAL_DBGLN("[HA] manual timeout > stop");
      stopManualOperation();
      haManualStopAt = 0;
    }
  }

  // Отложенная запись конфига (защита флеша от частых записей cfg/<field>/set).
  if (haConfigDirty && (now - haConfigDirtyMs) >= 10000UL) {
    haConfigDirty = false;
    ConfigManager::save();
    SERIAL_DBGLN("[HA] config saved (deferred)");
  }

  // Отложенная перезагрузка (успеть отдать ack).
  if (haRestartAt != 0 && (int32_t)(now - haRestartAt) >= 0) {
    haRestartAt = 0;
    ESP.restart();
  }
}

void haTask(void *pvParameters) {
  (void)pvParameters;
  for (;;) {
    TaskPool::markRun(taskIndex_HA);
    TaskMonitor::updateTaskStatus(TaskMonitor::TASK_HA);

    haTick();

    if (s_pulse.valid) {
      PendingPulse p = s_pulse;
      s_pulse.valid = false;
      if (pneumaticBlock() == nullptr) {
        const bool ok = pulsePad(p.pad, p.inflate, p.ms, nullptr, nullptr);
        SERIAL_DBG("[HA] pulse %s %s %ums > %s\n", padKey(p.pad),
                   p.inflate ? "inflate" : "deflate", (unsigned)p.ms, ok ? "ok" : "fail");
      } else {
        SERIAL_DBGLN("[HA] pulse rejected (state)");
      }
    }

    /* Сетевой канал данных: MQTT. При выключенном «HA MQTT» mqttTick() выходит
       по первой проверке флага — ни сети, ни лога, ни попыток подключения. */
    if (!haSuspended) mqttTick(millis());
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* ── Serial-консоль ──
 * Токен X-Api-Key был частью удалённого HTTP-API и здесь больше не нужен;
 * параметры брокера вводятся с консоли, потому что веб-формы у платы нет:
 *   HA HOST <ip|имя>  HA PORT <n>  HA USER <s>  HA PASS <s>  HA PREFIX <s> */
bool haHandleSerialCommand(const char *line) {
  if (line == nullptr) return false;
  if (strncmp(line, "HA", 2) != 0 && strncmp(line, "ha", 2) != 0) return false;
  if (line[2] != ' ' && line[2] != '\0') return false;

  const char *rest = line + 2;
  while (*rest == ' ') rest++;

  if (strcasecmp(rest, "STATUS") == 0 || *rest == '\0') {
    MqttCfg c = ConfigManager::mqtt();
    Serial.printf("[HA] enabled=%d mqtt=%d broker=%s:%u user=%s pass=%s prefix=%s ip=%s\n",
                  haEnabled ? 1 : 0, mqttUp() ? 1 : 0, c.host[0] ? c.host : "(нет)",
                  (unsigned)c.port, c.user[0] ? "set" : "none",
                  c.pass[0] ? "set" : "none", c.prefix,
                  WiFi.localIP().toString().c_str());
    return true;
  }
  if (strcasecmp(rest, "STATE") == 0) {
    String out;
    haStateJson(out);
    Serial.printf("[HA] %s\n", out.c_str());
    return true;
  }
  if (strcasecmp(rest, "CONFIG") == 0) {
    String out;
    haConfigJson(out);
    Serial.printf("[HA] %s\n", out.c_str());
    return true;
  }
  if (strcasecmp(rest, "ON") == 0) {
    haSetEnabled(true);
    Serial.println("[HA] MQTT ON");
    return true;
  }
  if (strcasecmp(rest, "OFF") == 0) {
    haSetEnabled(false);
    Serial.println("[HA] MQTT OFF");
    return true;
  }
  /* HA HOST|PORT|USER|PASS|PREFIX <значение> — параметры брокера. */
  static const struct { const char *cmd; const char *field; } kSet[] = {
      {"HOST", "host"}, {"PORT", "port"}, {"USER", "user"},
      {"PASS", "pass"}, {"PREFIX", "prefix"}};
  for (const auto &s : kSet) {
    const size_t n = strlen(s.cmd);
    if (strncasecmp(rest, s.cmd, n) != 0) continue;
    if (rest[n] != ' ' && rest[n] != '\0') continue;
    const char *val = rest + n;
    while (*val == ' ') val++;
    if (!cfg_setMqttField(s.field, val)) {
      Serial.printf("[HA] %s: неверное значение\n", s.cmd);
      return true;
    }
    const bool ok = ConfigManager::save();
    mqttOnCfgChanged();  // применяется на такте HaTask, без перезагрузки
    Serial.printf("[HA] %s = %s (save=%d)\n", s.cmd, val, ok ? 1 : 0);
    return true;
  }
  Serial.println("[HA] usage: HA ON|OFF|STATUS|STATE|CONFIG|HOST|PORT|USER|PASS|PREFIX <v>");
  return true;
}
