// Клиент встроенного esp-mqtt ядра (без внешних библиотек).
// <mqtt_client.h> здесь — ЗАГОЛОВОК ЯДРА: в каталоге скетча нет файла с таким
// именем, поэтому поиск доходит до esp32-libs/.../mqtt/esp-mqtt/include
// (см. объяснение в mqtt_api.h). Наш интерфейс — "mqtt_api.h".
//
// ЛЕВЕЛЕР БЕЗ HTTP: этот файл — единственный сетевой канал данных. Логика,
// которая жила в обработчиках REST (/api/state, /api/config, /api/mode,
// /api/manual, /api/action), вызывается здесь из ha_api.cpp один-в-один:
// сборка состояния, чтение/запись конфига, разбор действий, коды ошибок — те же
// функции, новый транспорт.
#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <math.h>
#include <mqtt_client.h>

#include "app_globals.h"
#include "app_types.h"
#include "config_manager.h"
#include "error_handler.h"
#include "ha_api.h"
#include "logger.h"
#include "mqtt_api.h"
#include "mqtt_contract.h"
#include "mutex_guard.h"
#include "service_ui.h"   // valveTestActive() — тест клапанов блокирует пневматику
#include "state_json.h"
#include "task_diag.h"    // presSwCritical, speedHz/Kmh/Valid, ST-линии
#include "valve_ctrl.h"

// ============================================================================
// Всё состояние модуля статическое: при выключенном MQTT это просто байты в
// .bss (heap не тронут), при включённом — единственная работающая копия. Клиент
// живёт в задаче HaTask: публикация, разбор команд и ack — только там.
// ============================================================================
namespace {

// Снимок состояния: KEMPER_STATE_MAX по контракту + запас на '\0'.
constexpr size_t kStateCap = KEMPER_STATE_MAX + 128;
constexpr size_t kTopicCap = 96;     // <prefix>/<линия>/<узел>/<лист> и homeassistant/...
constexpr int kInBufSize = 2048;     // входящие: команды и cfg/<field>/set короткие
constexpr int kOutBufSize = KEMPER_STATE_MAX + 512;  // state проходит целиком
constexpr uint32_t kStateMinGapMs = 1000;   // публикация при изменении — не чаще 1 Гц
constexpr uint32_t kStopGraceMs = 300;      // окно, чтобы offline ушёл до stop
constexpr uint32_t kRestartDelayMs = 400;   // ack успевает уйти до перезагрузки
constexpr uint32_t kCreateRetryMs = 30000;  // init/start отказал — не долбим в цикле
constexpr size_t kNameMax = 24;   // имя команды или поля cfg
constexpr size_t kDataMax = 192;  // payload команды: у контракта они короткие
constexpr size_t kInQueue = 4;    // очередь из event-задачи в HaTask
constexpr size_t kWhyMax = 48;    // код причины отказа из ha_api.cpp

// Backoff переподключения: 5 -> 10 -> 20 -> 40 -> 60 с (потолок), сброс при успехе.
const uint32_t kBackoffMs[] = {5000, 10000, 20000, 40000, 60000};
constexpr uint8_t kBackoffCount = (uint8_t)(sizeof(kBackoffMs) / sizeof(kBackoffMs[0]));

char s_state[kStateCap];   // снимок состояния (stateJson) — общий скретч модуля
char s_topic[kTopicCap];   // текущий топик публикации
char s_ack[224];           // ack: id(40) + err + data

esp_mqtt_client_handle_t s_client = nullptr;
bool s_on = false;         // «HA MQTT»: единственный флаг, который читает такт
bool s_connected = false;
MqttCfg s_cfg = {};        // снимок секции MQTT (правится только в HaTask)
uint32_t s_retryAt = 0;    // когда пробовать переподключение
uint8_t s_backoff = 0;     // индекс в kBackoffMs
uint32_t s_stopAt = 0;     // 0 — остановка не запланирована
// Меню и консоль работают в других задачах: они только поднимают флаг, а снимок
// настроек и включение/выключение применяются в HaTask (§Выключатель 4).
volatile bool s_cfgDirty = false;
bool s_pubAll = false;     // после подключения: avail/meta/disco/cfg/state
bool s_bootSent = false;   // event boot — один раз за старт устройства
uint32_t s_lastStateMs = 0;
bool s_evValid = false;    // базовый срез событий взят (после подключения)

// Сигнатура состояния: дешёвое сравнение вместо сборки JSON на каждом такте.
struct StateSig {
  int16_t ax, ay;
  int16_t p[PAD_COUNT];
  int16_t master;
  uint8_t mode, state, manualPad, errs, test;
  bool moving, movementMode, manual, inflate, calib, presCrit, ota, mqttUser;
};
StateSig s_sig = {};
bool s_sigValid = false;

// Детекторы событий (сравнение раз в 5 мс).
bool s_movSig = false;
bool s_alarmSig = false;

// Очередь сообщений из задачи esp-mqtt: производитель один (задача клиента),
// потребитель один (HaTask) — индексы подходят без мьютекса.
struct InMsg {
  char name[kNameMax];
  uint16_t len;
  bool cfg;  // true — cfg/<field>/set, false — cmd/<name>
  char data[kDataMax];
};
InMsg s_in[kInQueue];
volatile uint8_t s_inHead = 0;
volatile uint8_t s_inTail = 0;

// Дедуп команд: KEMPER_ACK_IDS последних id (контракт: 8 запоминаются).
char s_ids[KEMPER_ACK_IDS][40];
uint8_t s_idNext = 0;
uint8_t s_idCount = 0;

void escJson(char* out, size_t cap, const char* src) {
  size_t p = 0;
  for (const char* s = src; s && *s && p + 3 < cap; s++) {
    if (*s == '"' || *s == '\\') out[p++] = '\\';
    out[p++] = *s;
  }
  out[p] = '\0';
}

// ---------------------------------------------------------------------------
// Публикация (только из HaTask: mqttTick и его каллеры)
// ---------------------------------------------------------------------------
void pubRaw(const char* topic, const char* payload, bool retain) {
  if (!s_client || !s_connected || !topic || !payload) return;
  const int rc = esp_mqtt_client_publish(s_client, topic, payload, (int)strlen(payload), 1, retain ? 1 : 0);
  if (rc < 0) MQTT_LOGW("mqtt: публикация в %s не принята", topic);
}

void pubState() {
  const size_t n = stateJson(s_state, sizeof(s_state));
  if (n == 0) {
    MQTT_LOGW("mqtt: снимок состояния не собран — публикация пропущена");
    return;
  }
  mqttTopic(s_topic, sizeof(s_topic), "/state");
  pubRaw(s_topic, s_state, true);
  s_lastStateMs = millis();
  // Контракт держит бюджет KEMPER_STATE_MAX (4096) на state. Тело — тот же JSON,
  // что отдавал /api/state; урезать его нельзя: HA-шаблоны адресуют его поля.
  static bool warned = false;
  if (!warned && n > (size_t)KEMPER_STATE_MAX) {
    warned = true;
    MQTT_LOGW("mqtt: state %u Б > KEMPER_STATE_MAX %u — публикуется целиком", (unsigned)n,
         (unsigned)KEMPER_STATE_MAX);
  }
}

// ---------------------------------------------------------------------------
// Клиент esp-mqtt
// ---------------------------------------------------------------------------
void destroyClient() {
  if (s_client) {
    esp_mqtt_client_stop(s_client);
    esp_mqtt_client_destroy(s_client);
    s_client = nullptr;
    MQTT_LOGI("mqtt: клиент остановлен, буферы освобождены");
  }
  s_connected = false;
  s_stopAt = 0;
  s_pubAll = false;
  s_backoff = 0;
  s_sigValid = false;
  s_evValid = false;
}

void handleCmd(const char* name, const char* data, size_t len);
void processInbox();

void onMqttEvent(void* arg, esp_event_base_t base, int32_t eventId, void* eventData);

// Разбор принятого сообщения и постановка в очередь: выполняется в задаче
// esp-mqtt, поэтому здесь только копирование (публиковать отсюда нельзя).
void pushInbox(esp_mqtt_event_handle_t e) {
  const int tl = e->topic_len;
  const int dl = e->data_len;
  if (tl <= 0 || dl < 0 || !e->topic || !e->data) return;
  // Частями (data_len < total_data_len) приходят только крупные payload-ы; у
  // команд и cfg-записей их нет, а склеивать их на 192-байтном буфере нельзя.
  if (e->total_data_len != dl || e->current_data_offset != 0) {
    MQTT_LOGW("mqtt: сообщение %d/%d Б частями — пропущено", dl, e->total_data_len);
    return;
  }
  if ((size_t)tl >= kTopicCap || (size_t)dl >= kDataMax) {
    MQTT_LOGW("mqtt: сообщение %d Б вне лимита (%u/%u)", dl, (unsigned)kTopicCap, (unsigned)kDataMax);
    return;
  }
  char topic[kTopicCap];
  memcpy(topic, e->topic, (size_t)tl);
  topic[tl] = '\0';
  // Топик: <prefix>/<node>/cmd/<name> либо <prefix>/<node>/cfg/<field>/set
  char* last = strrchr(topic, '/');
  if (!last) return;
  *last = '\0';
  const char* leaf = last + 1;
  char* prev = strrchr(topic, '/');
  const char* pseg = prev ? prev + 1 : topic;
  bool isCfg = false;
  const char* name = nullptr;
  if (strcmp(pseg, "cmd") == 0) {
    name = leaf;
  } else if (strcmp(leaf, "set") == 0 && prev) {
    *prev = '\0';
    char* prev2 = strrchr(topic, '/');
    const char* fseg = prev2 ? prev2 + 1 : topic;
    if (strcmp(fseg, "cfg") != 0) return;
    name = pseg;
    isCfg = true;
  } else {
    return;  // чужие топики (в т.ч. собственные state/event при эхе) игнорируем
  }
  if (!name[0] || strlen(name) >= kNameMax) return;
  const uint8_t next = (uint8_t)((s_inHead + 1) % kInQueue);
  if (next == s_inTail) {
    MQTT_LOGW("mqtt: очередь команд заполнена, %s отброшена", name);
    return;
  }
  InMsg& m = s_in[s_inHead];
  mqttCopyStr(m.name, sizeof(m.name), name);
  m.cfg = isCfg;
  memcpy(m.data, e->data, (size_t)dl);
  m.data[dl] = '\0';
  m.len = (uint16_t)dl;
  s_inHead = next;
}

void onMqttEvent(void* arg, esp_event_base_t base, int32_t eventId, void* eventData) {
  (void)arg;
  (void)base;
  esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)eventData;
  if (!e) return;
  switch (eventId) {
    case MQTT_EVENT_CONNECTED:
      s_connected = true;
      s_backoff = 0;    // сброс backoff при успехе
      s_pubAll = true;  // avail/meta/discovery/cfg/state — из HaTask
      s_evValid = false;
      MQTT_LOGI("mqtt: подключён к %s:%u", s_cfg.host, (unsigned)s_cfg.port);
      {
        // Без явной подписки esp-mqtt не доставляет DATA: путь приёма команд и
        // записи настроек остаётся мёртвым, хотя публикация работает.
        char sub[96];
        snprintf(sub, sizeof(sub), "%s/%s/%s/cmd/+", s_cfg.prefix, mqttk::kLine, mqttk::kNode);
        esp_mqtt_client_subscribe(e->client, sub, 1);
        snprintf(sub, sizeof(sub), "%s/%s/%s/cfg/+/set", s_cfg.prefix, mqttk::kLine, mqttk::kNode);
        esp_mqtt_client_subscribe(e->client, sub, 1);
        MQTT_LOGI("mqtt: подписан на cmd/+ и cfg/+/set");
      }
      break;
    case MQTT_EVENT_DISCONNECTED:
      if (s_connected) MQTT_LOGW("mqtt: связь с брокером потеряна");
      s_connected = false;
      break;
    case MQTT_EVENT_DATA:
      pushInbox(e);
      break;
    case MQTT_EVENT_ERROR:
      // Не трогаем s_connected: ошибка подписки приходит и на живой связи.
      if (e->error_handle) {
        MQTT_LOGW("mqtt: ошибка (type=%d, connect_rc=%d)", (int)e->error_handle->error_type,
             (int)e->error_handle->connect_return_code);
      } else {
        MQTT_LOGW("mqtt: ошибка транспорта");
      }
      break;
    default:
      break;
  }
}

bool createClient(uint32_t now) {
  static char uri[kTopicCap];
  static char lwtTopic[kTopicCap];
  static const char kOffline[] = "offline";
  mqttTopic(lwtTopic, sizeof(lwtTopic), "/avail");
  snprintf(uri, sizeof(uri), "mqtt://%s:%u", s_cfg.host, (unsigned)s_cfg.port);

  esp_mqtt_client_config_t c = {};   // нули = умолчания ядра для всех прочих полей
  c.broker.address.uri = uri;
  if (s_cfg.user[0]) c.credentials.username = s_cfg.user;
  if (s_cfg.pass[0]) c.credentials.authentication.password = s_cfg.pass;
  c.session.keepalive = 30;  // контракт: keepalive 30 с
  // LWT: брокер сам публикует offline, если устройство пропало без DISCONNECT.
  c.session.last_will.topic = lwtTopic;
  c.session.last_will.msg = kOffline;
  c.session.last_will.msg_len = (int)strlen(kOffline);
  c.session.last_will.qos = 1;
  c.session.last_will.retain = 1;
  // Переподключение ведёт mqttTick (backoff 5->60 с), а не ядро: иначе попытки
  // идут с фиксированным шагом и backoff-лестницы из контракта не будет.
  c.network.disable_auto_reconnect = true;
  c.network.timeout_ms = 5000;
  c.buffer.size = kInBufSize;
  c.buffer.out_size = kOutBufSize;
  // task.stack_size не задаём: умолчание ядра (6144) проверено, а 4 КБ под
  // парсер темы и сокет дали бы риск переполнения стека в поле.

  s_client = esp_mqtt_client_init(&c);
  if (!s_client) {
    MQTT_LOGW("mqtt: esp_mqtt_client_init отказал");
    s_retryAt = now + kCreateRetryMs;
    return false;
  }
  esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY, onMqttEvent, nullptr);
  if (esp_mqtt_client_start(s_client) != ESP_OK) {
    MQTT_LOGW("mqtt: esp_mqtt_client_start отказал");
    esp_mqtt_client_destroy(s_client);
    s_client = nullptr;
    s_retryAt = now + kCreateRetryMs;
    return false;
  }
  s_retryAt = now + kBackoffMs[0];
  s_backoff = 0;
  MQTT_LOGI("mqtt: клиент создан (%s)", uri);
  return true;
}

void onConnectedPublish() {
  // Порядок контракта (§Обязанности 1): avail=online, meta, discovery, затем state.
  mqttTopic(s_topic, sizeof(s_topic), "/avail");
  pubRaw(s_topic, "online", true);  // retained: HA видит состояние узла сразу
  mqttDiscoPublish();               // meta + discovery + гашение исчезнувших
  mqttCfgPublishAll();              // cfg/<field> — чтобы HA знал текущие значения
  s_sigValid = false;
  pubState();
  if (!s_bootSent) {
    s_bootSent = true;
    mqttEventPub("boot");
  }
}

StateSig readSig() {
  StateSig s = {};
  MutexGuard g(xStateMutex, pdMS_TO_TICKS(50));
  if (!g) return s;
  s.ax = (int16_t)lroundf(angleX * 10.0f);
  s.ay = (int16_t)lroundf(angleY * 10.0f);
  for (int i = 0; i < PAD_COUNT; i++) s.p[i] = (int16_t)lroundf(pressure[i] * 10.0f);
  s.master = (int16_t)lroundf(masterPressure * 10.0f);
  s.mode = (uint8_t)currentSystemMode;
  s.state = (uint8_t)currentState;
  s.manualPad = (uint8_t)manualPadIndex;
  s.moving = isMoving;
  s.movementMode = movementModeActive;
  s.manual = manualControlActive;
  s.inflate = manualInflate;
  s.calib = calibrationCompleted;
  s.errs = (uint8_t)ErrorHandler::getActiveErrorCount();
  s.test = valveTestActive() ? 1 : (currentTestState == TestState::COMPLETED ? 2 : 0);
  s.presCrit = presSwCritical;
  s.ota = otaInProgress;
  s.mqttUser = false;
  return s;
}

bool sigEq(const StateSig& a, const StateSig& b) {
  if (a.ax != b.ax || a.ay != b.ay || a.master != b.master || a.mode != b.mode ||
      a.state != b.state || a.manualPad != b.manualPad || a.errs != b.errs ||
      a.test != b.test || a.moving != b.moving || a.movementMode != b.movementMode ||
      a.manual != b.manual || a.inflate != b.inflate || a.calib != b.calib ||
      a.presCrit != b.presCrit || a.ota != b.ota)
    return false;
  for (int i = 0; i < PAD_COUNT; i++) {
    if (a.p[i] != b.p[i]) return false;
  }
  return true;
}

void eventsTick() {
  bool moving, alarm;
  {
    MutexGuard g(xStateMutex, pdMS_TO_TICKS(20));
    if (!g) return;
    moving = movementModeActive || isMoving;
    alarm = emergencyIsLatched() || cfg_errorHasCriticalPneumatic() ||
            cfg_errorIsActive(ERR_SENSOR_CODE);
  }
  if (!s_evValid) {  // базовый срез: не выдаём «событие» на само подключение
    s_movSig = moving;
    s_alarmSig = alarm;
    s_evValid = true;
    return;
  }
  if (moving != s_movSig) {
    s_movSig = moving;
    mqttEventPub(moving ? "motion_start" : "motion_stop");
  }
  if (alarm && !s_alarmSig) mqttEventPub("alarm");
  s_alarmSig = alarm;
}

void stateTick(uint32_t now) {
  const StateSig sig = readSig();
  const bool changed = !s_sigValid || !sigEq(sig, s_sig);
  const uint32_t since = now - s_lastStateMs;
  // Публикуем при изменении, но не чаще 1 Гц по полям, и полный снимок каждые 30 с
  // (heartbeat контракта — признак живости даже когда ничего не меняется).
  if ((changed && since >= kStateMinGapMs) || since >= KEMPER_HEARTBEAT_MS) {
    s_sig = sig;
    s_sigValid = true;
    pubState();
  }
}

// ---------------------------------------------------------------------------
// Обработка входящих (уже в HaTask): команды и записи настроек.
// Гейты — те же, что у бывшего REST: разбор и предохранители живут в ha_api.cpp.
// ---------------------------------------------------------------------------
bool dupSeen(const char* id) {
  for (uint8_t i = 0; i < s_idCount; i++) {
    if (strcmp(s_ids[i], id) == 0) return true;
  }
  return false;
}

void dupAdd(const char* id) {
  mqttCopyStr(s_ids[s_idNext], sizeof(s_ids[0]), id);
  s_idNext = (uint8_t)((s_idNext + 1) % KEMPER_ACK_IDS);
  if (s_idCount < KEMPER_ACK_IDS) s_idCount++;
}

// Причина отказа из ha_api.cpp -> код ошибки ack из фиксированного списка
// контракта (HA не парсит текст, причина едет в data.reason).
const char* ackErr(const char* why) {
  if (!why || !why[0]) return nullptr;
  if (strcmp(why, "bad_json") == 0 || strcmp(why, "empty_object") == 0 ||
      strcmp(why, "bad_pad") == 0 || strcmp(why, "mode_must_be_auto_or_manual") == 0 ||
      strcmp(why, "action_must_be_start_stop_or_pulse") == 0 ||
      strcmp(why, "unknown_action") == 0 || strcmp(why, "rejected_fields") == 0) {
    return KEMPER_ERR_BADARG;
  }
  if (strcmp(why, "max_p") == 0 || strcmp(why, "min_p") == 0 ||
      strcmp(why, "master_low") == 0 || strcmp(why, "critical_error") == 0 ||
      strcmp(why, "sensor_error") == 0) {
    return KEMPER_ERR_PRESSURE;
  }
  if (strcmp(why, "movement") == 0) return KEMPER_ERR_MOVING;
  if (strcmp(why, "movement_not_supported") == 0) return KEMPER_ERR_UNSUPPORTED;
  return KEMPER_ERR_BUSY;
}

// Ответ на команду: ok/err + причина в data.reason.
void ackReason(const char* id, const char* why, const char* data) {
  const char* err = ackErr(why);
  if (!err) {
    mqttAck(id, true, nullptr, data);
    return;
  }
  char d[96];
  if (data && data[0]) {
    snprintf(d, sizeof(d), "%s", data);
  } else {
    snprintf(d, sizeof(d), "{\"reason\":\"%s\"}", why);
  }
  mqttAck(id, false, err, d);
}

void handleCmd(const char* name, const char* data, size_t len) {
  JsonDocument doc;
  const bool parsed = (len > 0) && deserializeJson(doc, data, len) == DeserializationError::Ok;
  const char* id = parsed ? (doc["id"] | "") : "";
  if (!id[0]) {
    // id обязателен по контракту: без него не работает дедуп и не с чем
    // сопоставить ack, поэтому команда не выполняется.
    mqttAck("", false, KEMPER_ERR_BADARG, "{\"why\":\"id\"}");
    return;
  }
  if (dupSeen(id)) {  // повтор (QoS 1 допускает дубликат доставки) — не исполняем
    MQTT_LOGD("mqtt: команда %s уже исполнялась — пропущена", id);
    return;
  }
  dupAdd(id);
  haNoteCommand();  // счётчик в state: сколько команд исполнено

  char why[kWhyMax] = "";
  char out[160] = "";

  // cmd/manual — бывший POST /api/manual (start|stop|pulse, пад, направление).
  if (strcmp(name, "manual") == 0) {
    if (!haManualCommand(data, len, why, sizeof(why), out, sizeof(out))) {
      ackReason(id, why, nullptr);
      return;
    }
    ackReason(id, nullptr, out[0] ? out : nullptr);
    return;
  }

  // cmd/mode — бывший POST /api/mode ("auto" | "manual").
  if (strcmp(name, "mode") == 0) {
    const char* mode = parsed ? (doc["mode"] | "") : "";
    if (!mode[0]) {
      mqttAck(id, false, KEMPER_ERR_BADARG, "{\"why\":\"mode\"}");
      return;
    }
    if (!haSetMode(mode, why, sizeof(why))) {
      ackReason(id, why, nullptr);
      return;
    }
    snprintf(out, sizeof(out), "{\"mode\":\"%s\"}", mode);
    ackReason(id, nullptr, out);
    return;
  }

  // cmd/action — общий канал служебных действий: набор имён ОДИН-В-ОДИН с
  // REST-обработчиком (reset_errors, stop_all, emergency_stop, save, restart).
  if (strcmp(name, "action") == 0) {
    const char* action = parsed ? (doc["action"] | "") : "";
    if (!haActionCommand(action, why, sizeof(why))) {
      ackReason(id, why, nullptr);
      return;
    }
    snprintf(out, sizeof(out), "{\"action\":\"%s\"}", action);
    ackReason(id, nullptr, out);
    if (strcmp(action, "save") == 0) mqttEventPub("cfg_saved");
    return;
  }

  // cmd/save_config — сохранить конфиг на флеш (как action save).
  if (strcmp(name, "save_config") == 0) {
    if (!haSaveConfig()) {
      mqttAck(id, false, KEMPER_ERR_BUSY, "{\"reason\":\"save_failed\"}");
      return;
    }
    mqttAck(id, true, nullptr, nullptr);
    mqttEventPub("cfg_saved");
    return;
  }

  if (strcmp(name, "restart") == 0) {
    mqttAck(id, true, nullptr, "{\"restart\":true}");
    haRequestRestart(kRestartDelayMs);  // ack успевает уйти, delay() не нужен
    return;
  }

  mqttAck(id, false, KEMPER_ERR_UNSUPPORTED, "{\"why\":\"command\"}");
}

void processInbox() {
  while (s_inTail != s_inHead) {
    char name[kNameMax];
    char data[kDataMax];
    mqttCopyStr(name, sizeof(name), s_in[s_inTail].name);
    const uint16_t len = s_in[s_inTail].len;
    memcpy(data, s_in[s_inTail].data, sizeof(data));
    const bool cfg = s_in[s_inTail].cfg;
    s_inTail = (uint8_t)((s_inTail + 1) % kInQueue);  // слот свободен для задачи клиента
    if (cfg) {
      (void)mqttCfgSetTopic(name, data, len);
    } else {
      handleCmd(name, data, len);
    }
  }
}

}  // namespace

// ============================================================================
// Публичный интерфейс
// ============================================================================
bool mqttUp() { return s_connected; }

void mqttPub(const char* topic, const char* payload, bool retain) { pubRaw(topic, payload, retain); }

char* mqttScratch() { return s_state; }

size_t mqttScratchCap() { return sizeof(s_state); }

void mqttBase(char* out, size_t cap) {
  if (!out || cap == 0) return;
  // <prefix>/<линия>/<узел>: линия отдельным уровнем, чтобы одна подписка HA
  // (или ACL брокера) различала прошивки 2.x и 3.x без разбора payload.
  snprintf(out, cap, "%s/%s/%s", s_cfg.prefix[0] ? s_cfg.prefix : "kemper", mqttk::kLine,
           mqttk::kNode);
}

void mqttTopic(char* out, size_t cap, const char* suffix) {
  if (!out || cap == 0) return;
  char base[kTopicCap];
  mqttBase(base, sizeof(base));
  snprintf(out, cap, "%s%s", base, suffix ? suffix : "");
}

void mqttCfgTopic(char* out, size_t cap, const char* field, bool set) {
  if (!out || cap == 0) return;
  char base[kTopicCap];
  mqttBase(base, sizeof(base));
  snprintf(out, cap, "%s/cfg/%s%s", base, field ? field : "", set ? "/set" : "");
}

void mqttDiscoTopic(char* out, size_t cap, const char* component, const char* object) {
  if (!out || cap == 0) return;
  // homeassistant/<component>/<узел_линия>/<object>/config — корень discovery
  // фиксирован контрактом (KEMPER_TOPIC_DISCO); узел = "<узел>_<линия>".
  snprintf(out, cap, "homeassistant/%s/%s/%s/config", component ? component : "", mqttk::kNodeId,
           object ? object : "");
}

void mqttAck(const char* id, bool ok, const char* err, const char* data) {
  if (!s_connected) return;
  char sid[44];
  escJson(sid, sizeof(sid), id ? id : "");
  const char* d = (data && data[0]) ? data : "{}";
  if (err) {
    snprintf(s_ack, sizeof(s_ack), "{\"id\":\"%s\",\"ok\":false,\"err\":\"%s\",\"data\":%s}", sid, err, d);
  } else {
    snprintf(s_ack, sizeof(s_ack), "{\"id\":\"%s\",\"ok\":%s,\"err\":null,\"data\":%s}", sid,
             ok ? "true" : "false", d);
  }
  mqttTopic(s_topic, sizeof(s_topic), "/ack");
  pubRaw(s_topic, s_ack, false);
}

void mqttEventPub(const char* type) {
  if (!s_connected || !type) return;
  // Часы на левелере не синхронизированы (NTP в прошивке нет): вместо epoch —
  // время работы, как в state. Поле остаётся числом, HA-шаблоны не ломаются.
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"type\":\"%s\",\"ts\":%lu}", type, (unsigned long)(millis() / 1000UL));
  mqttTopic(s_topic, sizeof(s_topic), "/event");
  pubRaw(s_topic, buf, false);
}

// Вызывается только из mqttTick (задача HaTask): единственный владелец состояния.
static void applyCfgSnapshot() {
  MqttCfg snap = ConfigManager::mqtt();
  const bool wasOn = s_on;
  // Сравнение по полям: memcmp по структуре ловил бы неинициализированный padding.
  // Смена адреса/учётных данных/prefix при включённом модуле требует пересоздать
  // клиента: URI и LWT-топик вычисляются один раз, при создании.
  const bool linkChanged =
      snap.enabled && (strcmp(snap.host, s_cfg.host) != 0 || snap.port != s_cfg.port ||
                       strcmp(snap.user, s_cfg.user) != 0 || strcmp(snap.pass, s_cfg.pass) != 0 ||
                       strcmp(snap.prefix, s_cfg.prefix) != 0);
  s_cfg = snap;

  if (!snap.enabled) {
    s_on = false;
    if (s_client && !s_stopAt) {
      // Ручной LWT: retained avail обязан стать offline ДО исчезновения клиента,
      // иначе HA считал бы узел доступным до собственного таймаута. Окно
      // kStopGraceMs даёт сообщению уйти, затем mqttTick освободит клиента.
      if (s_connected) {
        mqttTopic(s_topic, sizeof(s_topic), "/avail");
        pubRaw(s_topic, "offline", true);
      }
      s_stopAt = millis() + kStopGraceMs;
      MQTT_LOGI("mqtt: выключен — avail=offline отправлен, клиент останавливается");
    } else if (!s_client && wasOn) {
      MQTT_LOGI("mqtt: выключен");
    }
    return;
  }

  if (!snap.host[0]) {  // адрес брокера не задан (HA HOST <ip>): клиента не поднимаем
    s_on = false;
    if (!wasOn) MQTT_LOGW("mqtt: адрес брокера не задан — модуль ждёт настройки");
    return;
  }

  s_on = true;
  if (!wasOn) {
    MQTT_LOGI("mqtt: включён (%s:%u, prefix %s) — подключение на этом такте", s_cfg.host,
         (unsigned)s_cfg.port, s_cfg.prefix);
  }
  if (s_client && linkChanged) {
    // Адрес или корень топиков изменились на ходу: корректно закрываем старую
    // сессию и поднимаем новую — без перезагрузки.
    if (s_connected) {
      mqttTopic(s_topic, sizeof(s_topic), "/avail");
      pubRaw(s_topic, "offline", true);
    }
    s_stopAt = millis() + kStopGraceMs;
    MQTT_LOGI("mqtt: параметры связи изменены — клиент пересоздаётся");
  }
}

// Меню/консоль работают в других задачах: здесь только флаг, применяется тактом.
void mqttOnCfgChanged() { s_cfgDirty = true; }

void mqttTick(uint32_t now) {
  // Отложенная смена настроек (пункт «HA MQTT», HA HOST/PORT/…) применяется в
  // задаче HaTask — единственном владельце состояния модуля (§Выключатель 4).
  if (s_cfgDirty) {
    s_cfgDirty = false;
    applyCfgSnapshot();
  }

  // ВЫКЛЮЧЕНО: ни клиента, ни задачи, ни буферов, ни обращений к сети — первая
  // же проверка возвращает управление. Исключение одно: начатое выключение
  // (клиент ещё жив) обязано дойти до stop+destroy, иначе задача esp-mqtt и её
  // буферы остались бы висеть.
  if (!s_on && !s_client) return;

  if (s_stopAt) {  // выключение/пересоздание: ждём окно и освобождаем клиента
    if ((int32_t)(now - s_stopAt) < 0) return;
    destroyClient();
    return;
  }
  if (!s_on) return;

  if (!s_client) {
    // Пауза после отказа init/start: без неё неудачный старт повторялся бы
    // каждый такт (5 мс) — это и есть «долбёжка» ресурсов и лога.
    if ((int32_t)(now - s_retryAt) < 0) return;
    if (!createClient(now)) return;
  }

  processInbox();

  if (!s_connected) {
    if (WiFi.status() != WL_CONNECTED) return;  // сети нет — брокера не трогаем
    if ((int32_t)(now - s_retryAt) >= 0) {
      MQTT_LOGI("mqtt: подключение к %s:%u (пауза %lu с)", s_cfg.host, (unsigned)s_cfg.port,
           (unsigned long)(kBackoffMs[s_backoff] / 1000UL));
      esp_mqtt_client_reconnect(s_client);
      s_retryAt = now + kBackoffMs[s_backoff];
      if (s_backoff + 1 < kBackoffCount) s_backoff++;  // лестница до потолка 60 с
    }
    return;
  }

  if (s_pubAll) {
    s_pubAll = false;
    onConnectedPublish();
  }
  eventsTick();
  stateTick(now);
}
