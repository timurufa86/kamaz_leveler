#pragma once
// Контракт MQTT плат кемпера, версия 1. Идентичный файл лежит во всех трёх прошивках;
// различие — только KEMPER_NODE, который задаётся в mqtt_client.cpp проекта.
//
// Полное описание: kemper_ha/MqttContract.md

#define KEMPER_MQTT_PROTO        1
#define KEMPER_HEARTBEAT_MS      30000UL
/* 4096: реальный снимок состояния этой платы длиннее 1536 (тело собирает
   ha_api.cpp, haStateJson, DynamicJsonDocument 6144), а его ключи адресуют
   HA-шаблоны — урезать тело нельзя. */
/* 6144: бюджет тела state — единственный источник истины для сборщика JSON
   (DynamicJsonDocument) и для буфера снимка (KEMPER_STATE_MAX + запас на '\0'). */
#define KEMPER_STATE_MAX         6144
#define KEMPER_ACK_IDS           8

/* 1-й %s — линия (MAJOR прошивки), 2-й %s — узел устройства. */
#define KEMPER_TOPIC_STATE       "kemper/%s/%s/state"
#define KEMPER_TOPIC_AVAIL       "kemper/%s/%s/avail"
#define KEMPER_TOPIC_EVENT       "kemper/%s/%s/event"
#define KEMPER_TOPIC_META        "kemper/%s/%s/meta"
#define KEMPER_TOPIC_ACK         "kemper/%s/%s/ack"
#define KEMPER_TOPIC_CMD         "kemper/%s/%s/cmd/%s"
#define KEMPER_TOPIC_CMD_ALL     "kemper/%s/%s/cmd/+"
#define KEMPER_TOPIC_CFG         "kemper/%s/%s/cfg/%s"
#define KEMPER_TOPIC_CFG_SET     "kemper/%s/%s/cfg/+/set"
#define KEMPER_TOPIC_DISCO       "homeassistant/%s/%s/%s/config"

// Коды ошибок ack, короткие и стабильные: HA не парсит текст.
#define KEMPER_ERR_BUSY          "busy"
#define KEMPER_ERR_LIMITS        "limits"
#define KEMPER_ERR_MOVING        "moving"
#define KEMPER_ERR_PRESSURE      "pressure"
#define KEMPER_ERR_BADARG        "badarg"
#define KEMPER_ERR_UNSUPPORTED   "unsupported"
