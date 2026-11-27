# Интеграция Kamaz Leveler с Home Assistant (MQTT)

Прошивки **3.3.0 (ESP32-S3)** и **2.1.0 (ESP32)** отдают телеметрию и принимают
команды по MQTT. Веб-сервера, HTTP-эндпоинтов и токена в заголовке у платы нет:
единственный сетевой канал данных — брокер. Сущности в HA создаются сами —
прошивка публикует discovery, — а команды уходят обычным `mqtt.publish`.

Источник истины — код прошивки, не этот документ:

| Файл | Что задаёт |
|---|---|
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/mqtt_contract.h` | шаблоны топиков, коды ошибок ack |
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/mqtt_api.h` | `kLine`, `kNode`, `kNodeId`, `kDeviceId` |
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/mqtt_disco.cpp` | массив `kEnt` — сущности discovery |
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/mqtt_cfg.cpp` | массив `kFields` — поля `cfg/<поле>` |
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/mqtt_client.cpp` | команды `handleCmd`, подписки, LWT |
| `kamaz_3_3_0_fr_adafruiti_OTA_NM/ha_api.cpp` | имена action, подушки `parsePad` |

Соответствие обвязки `ha/*` этой таблице проверяет
`python ha/check_api_paths.py` (подробности — в конце документа).

## Схема

```
 плата линии 3 ─┐                              ┌─ homeassistant/<component>/lvl_3/<объект>/config
 kemper/3/lvl   │        MQTT-брокер (LAN)     │
                ├──────────────► :1883 ◄───────┤  Home Assistant
 плата линии 2 ─┘                              └─ kemper/<линия>/lvl/cmd/<команда>
 kemper/2/lvl
```

Обе линии публикуют в один брокер, поэтому **уровень линии есть в топике и в id
сущности**: HA различает платы, не разбирая payload.

## Включение на плате

1. Меню → **«Дом (HA)»** → пункт **«HA MQTT»** — включить. Флаг хранится в
   настройке `haEnabled`; из HA это тот же выключатель
   `switch.lvl_<линия>_lvl_ha_mqtt`, применяется без перезагрузки.
2. Параметры брокера вводятся **только с Serial-консоли** (115200) — веб-форм у
   платы нет:

| Команда | Действие |
|---|---|
| `HA HOST <ip|имя>` | адрес брокера (без него клиент не поднимается) |
| `HA PORT <n>` | порт, по умолчанию 1883 |
| `HA USER <строка>` / `HA PASS <строка>` | учётные данные брокера |
| `HA PREFIX <строка>` | корень топиков, по умолчанию `kemper` |
| `HA STATUS` | состояние модуля, брокер, prefix, IP платы |
| `HA ON` / `HA OFF` | включить/выключить модуль и сохранить |
| `HA STATE` / `HA CONFIG` | напечатать JSON состояния / настроек |

3. Wi-Fi (STA) настраивается в меню платы; адрес можно закрепить:
   `WIFI IP <ip> <gw> <mask> [dns]`, вернуть DHCP — `WIFI IP DHCP`, текущий
   адрес — `WIFI STATUS`. Статический адрес держите вне пула DHCP.

Модуль переключается без перезагрузки: смена адреса, учётных данных или prefix
пересоздаёт клиента на следующем такте задачи. Keepalive — 30 с, QoS 1,
переподключение — лестница пауз 5…60 с.

## Discovery: сущности создаются сами

При каждом подключении плата публикует (retained):

```
homeassistant/<component>/lvl_<линия>/<объект>/config
```

- `unique_id` = `object_id` = `lvl_<линия>_<объект>` → в HA это
  `entity_id = <domain>.lvl_<линия>_<объект>`;
- `device.identifiers = ["kemper_lvl_<линия>"]`, имя устройства
  **«Левелер Kamaz»**, model `ESP32-S3` (линия 3) или `ESP32` (линия 2),
  `sw_version` из прошивки;
- `availability_topic = kemper/<линия>/lvl/avail`, `availability_mode = all`:
  LWT публикует `offline` (retained), при подключении уходит `online` —
  поэтому «недоступно» в HA означает именно потерю платы или брокера;
- рядом лежит `kemper/<линия>/lvl/meta` — манифест (fw, branch, proto, список
  сущностей). По нему прошивка гасит discovery-конфигурации сущностей, которых в
  новой версии больше нет.

Порядок при подключении: `avail=online` → `meta` → все discovery → все
`cfg/<поле>` → `state`. Вручную в HA ничего заводить не нужно.

Клиент HA должен быть подключён **к тому же брокеру**; отдельной настройки
адреса платы в HA больше нет.

### Сущности линии 3 (ESP32-S3) — 38

| entity_id | Подпись | Единица |
|---|---|---|
| `sensor.lvl_3_angle_x` | Крен | ° |
| `sensor.lvl_3_angle_y` | Тангаж | ° |
| `sensor.lvl_3_mode` | Режим | AUTO / MANUAL / MOVEMENT |
| `sensor.lvl_3_state` | Состояние | текст прошивки |
| `sensor.lvl_3_pressure_fl` | Перед левый | bar |
| `sensor.lvl_3_pressure_fr` | Перед правый | bar |
| `sensor.lvl_3_pressure_rl` | Зад левый | bar |
| `sensor.lvl_3_pressure_rr` | Зад правый | bar |
| `sensor.lvl_3_master` | Магистраль | bar |
| `sensor.lvl_3_temp` | Температура | °C |
| `sensor.lvl_3_speed` | Скорость | km/h |
| `sensor.lvl_3_stage` | Этап выравнивания | — |
| `sensor.lvl_3_errors` | Ошибок | — |
| `sensor.lvl_3_uptime` | Время работы | s |
| `sensor.lvl_3_heap` | Свободная память | B |
| `sensor.lvl_3_wifi_rssi` | Wi-Fi уровень | dBm |
| `sensor.lvl_3_valve_faults` | Неисправные каналы BTS | — |
| `sensor.lvl_3_ota_status` | Статус обновления | — |
| `sensor.lvl_3_heap_min` | Мин. свободная память | B |
| `sensor.lvl_3_wifi_ip` | Wi-Fi адрес | — |
| `binary_sensor.lvl_3_moving` | Движение | — |
| `binary_sensor.lvl_3_movement_mode` | Режим движения | — |
| `binary_sensor.lvl_3_manual_active` | Ручная операция | — |
| `binary_sensor.lvl_3_calibrated` | Откалиброван | — |
| `binary_sensor.lvl_3_pres_sw` | Низкое давление в ресивере | — |
| `binary_sensor.lvl_3_ota` | Обновление прошивки | — |

Настройки линии 3 (пишут в `cfg/<поле>/set`):

| entity_id | Поле cfg | Допустимо |
|---|---|---|
| `number.lvl_3_pressure_min` | `pressureMin` | 0.1…5 bar, шаг 0.1 |
| `number.lvl_3_pressure_max` | `pressureMax` | 1…8 bar, шаг 0.1 |
| `number.lvl_3_master_low` | `masterLowBar` | 0…4 bar, шаг 0.1 |
| `number.lvl_3_deadband` | `pressureDeadband` | 0.05…0.5 bar, шаг 0.05 |
| `number.lvl_3_inflate_delay` | `inflateDelay` | 1…10 s |
| `number.lvl_3_release_delay` | `releaseDelay` | 1…10 s |
| `number.lvl_3_manual_max` | `manualMaxTimeSec` | 1…30 s |
| `number.lvl_3_niv_count` | `nivCount` | 1…20 |
| `switch.lvl_3_movement_enabled` | `movementEnabled` | true/false |
| `switch.lvl_3_speed_enabled` | `speedEnabled` | true/false |
| `switch.lvl_3_pres_sw_enabled` | `presSwEnabled` | true/false |
| `switch.lvl_3_ha_mqtt` | `haEnabled` | true/false |

### Сущности линии 2 (ESP32) — 33

Те же 33 сущности, что у линии 3 (с префиксом `lvl_2_`), **без** датчика
скорости, сухого контакта ресивера и контроля каналов BTS — у платы 2.x нет
`lvl_speed`, `lvl_pres_sw`, `lvl_valve_faults`, `lvl_speed_enabled`, `lvl_pres_sw_enabled`: их нет ни в её
`kEnt`, ни в `kFields` (нет `speedEnabled`/`presSwEnabled`).

## Топики

| Топик | Кто пишет | Retain | Содержимое |
|---|---|---|---|
| `kemper/<линия>/lvl/state` | плата | да | JSON состояния (см. ниже) |
| `kemper/<линия>/lvl/avail` | плата + LWT | да | `online` / `offline` |
| `kemper/<линия>/lvl/event` | плата | нет | `{"type":"boot\|alarm\|motion_start\|motion_stop\|cfg_saved","ts":<uptime_s>}` |
| `kemper/<линия>/lvl/meta` | плата | да | `{"fw","branch","proto","entities":[…"component:lvl_<линия>/объект"]}` |
| `kemper/<линия>/lvl/ack` | плата | нет | ответ на команду и на запись настройки |
| `kemper/<линия>/lvl/cmd/<команда>` | HA | нет | команда (JSON с `id`) |
| `kemper/<линия>/lvl/cfg/<поле>` | плата | да | принятое значение (число / `true`/`false`) |
| `kemper/<линия>/lvl/cfg/<поле>/set` | HA | нет | новое значение: `{"id","value"}` или голый скаляр |

Плата подписана только на `cmd/+` и `cfg/+/set` своей линии.

### state

```json
{"v":1,"ts":0,"line":"3","fw":"3.4.0","branch":"3.3.0",
 "version":"…","uptime_s":1234,"mode":"AUTO","state":"…","test_state":…,
 "angles":{"x":0.12,"y":-0.34},"temperature_c":31.5,
 "pressure":{"fl":…,"fr":…,"rl":…,"rr":…,"master":…},
 "pressure_valid":{…},"calibration":{"completed":true,"valid":true},
 "mpu_ok":true,"jhm_ready":true,"moving":false,"movement_mode_active":false,
 "leveling":{"stage":…,"attempts_hour":…,"niv_count":…},
 "manual":{"active":false,"pad":"","inflate":false,"elapsed_ms":0,"max_ms":…,
           "targets":[…],"target_set":[…]},
 "errors":{"active":[…],"count":0},
 "wifi":{"connected":true,"ssid":"…","ip":"…","rssi":-61},
 "system":{"heap_free":…,"heap_min":…,"max_alloc":…,"uptime_h":…},
 "ota":{"in_progress":false,"progress":0,"status":"…"},
 "ha":{"enabled":true,"server":true,"requests":…},
 "speed_hz":…,"speed_kmh":…,"valve_faults":[…],"valve_faults_mask":0,
 "valve_faults_text":"…","pres_sw_enabled":true,"pres_sw_ok":true,"pres_sw_critical":false}
```

У платы линии 2 полей `speed_hz`, `speed_kmh`, `speed_valid` и `pres_sw_*` в
`state` нет: у неё нет ни датчика импульсов, ни сухого контакта ресивера.

Публикуется при изменении (не чаще 1 Гц по полям) и полным снимком каждые 30 с —
это heartbeat контракта. `ts` = 0: часов на плате нет (NTP отсутствует), время
работы смотрите в `uptime_s`. Размер снимка ограничен бюджетом
`KEMPER_STATE_MAX` (6144 Б у линии 3, 4096 Б у линии 2).

## Команды

Топик `kemper/<линия>/lvl/cmd/<команда>`, payload — JSON. Поле `id`
**обязательно** и должно быть уникальным: без него команда отвергается
(`err=badarg`), а повтор того же `id` игнорируется (защита от дублей QoS 1).
Ответ приходит в `…/ack`.

| Команда | Payload | Действие |
|---|---|---|
| `mode` | `{"id":"…","mode":"auto"}` / `"manual"` | переключить АВТО/РУЧНОЙ |
| `manual` | `{"id","action":"start","pad":"fl","inflate":true}` | начать ручную операцию на подушке |
| `manual` | `{"id","action":"stop"}` | остановить ручную операцию |
| `manual` | `{"id","action":"pulse","pad":"rr","inflate":false,"seconds":2}` | импульс (0.2…`manualMaxTimeSec`), ставится в очередь |
| `action` | `{"id","action":"reset_errors"}` | сбросить ошибки |
| `action` | `{"id","action":"stop_all"}` | закрыть все клапаны |
| `action` | `{"id","action":"emergency_stop"}` | аварийный стоп (защёлка) |
| `action` | `{"id","action":"save"}` | сохранить настройки на флеш |
| `action` | `{"id","action":"restart"}` | перезагрузка платы |
| `save_config` | `{"id":"…"}` | сохранить настройки на флеш |
| `restart` | `{"id":"…"}` | перезагрузка (ack успевает уйти) |

Подушки (`parsePad`): `fl`, `fr`, `rl`, `rr`. Запись настройки:
`kemper/<линия>/lvl/cfg/<поле>/set` с payload `{"id":"…","value":1.2}`
(либо голое значение `1.2` / `true`).

### ack

```json
{"id":"<тот же id>","ok":true,"err":null,"data":{"mode":"auto"}}
{"id":"<тот же id>","ok":false,"err":"pressure","data":{"reason":"…"}}
```

| `err` | Значение |
|---|---|
| `busy` | занято другой операцией или не удалось сохранить настройки |
| `limits` | нарушены пределы/взаимоисключения настроек |
| `moving` | идёт режим ДВИЖЕНИЕ |
| `pressure` | предохранитель по давлению (магистраль/ресивер) |
| `badarg` | нет `id`, нет поля cfg, значение отвергнуто |
| `unsupported` | неизвестная команда или поле cfg |

Успешная запись настройки дополнительно публикует `cfg/<поле>` (retained) уже с
принятым значением — диапазоны могут нормализовать присланное число.

## Обвязка в Home Assistant

Файлы репозитория:

| Файл | Куда | Что даёт |
|---|---|---|
| `ha/kamaz_leveler_package.yaml` | `/config/packages/` | хелперы — параметры ручных команд |
| `ha/scripts_kamaz.yaml` | `/config/scripts.yaml` | 12 скриптов-команд (`mqtt.publish`) |
| `ha/kamaz_leveler_dashboard.yaml` | YAML-дашборд | разделы «Линия 3 (ESP32-S3)» и «Линия 2 (ESP32)» |
| `ha/kamaz-tilt.js` | `/config/www/` + ресурс модуля | карточка `custom:kamaz-tilt` |

Порядок:

1. Настройки → Устройства и службы → добавить интеграцию **MQTT** на тот же
   брокер, что у платы.
2. Скопировать пакет и в `configuration.yaml` указать:
   ```yaml
   homeassistant:
     packages: !include_dir_named packages
   ```
3. Скрипты — в `/config/scripts.yaml`, перезагрузить скрипты.
4. Дашборд — вставить YAML или создать панель в YAML-режиме.
5. Карточка наклона: `kamaz-tilt.js` в `/config/www/`, ресурс
   `/local/kamaz-tilt.js` типа «JavaScript-модуль», перезапуск HA.
6. Проверка соответствия обвязки прошивке: `python ha/check_api_paths.py`.

Пакет на обе линии один: сущности не объявляются в YAML вовсе (их создаёт
discovery), а скрипты принимают поле `line` (`"3"` по умолчанию, `"2"` — вторая
плата). Хелперы пакета: `input_select.kamaz_manual_pad`,
`input_boolean.kamaz_manual_inflate`, `input_number.kamaz_pulse_sec`.

Все скрипты строят payload через `to_json` и добавляют `id`
(метка времени + случайное число), поэтому дубли QoS 1 не выполняются дважды.
Пример вызова из автоматизации:

```yaml
action: script.kamaz_pulse
data:
  line: "3"
  pad: fl
  inflate: true
  seconds: 1.5
```

### Дашборд и карточка наклона

`ha/kamaz_leveler_dashboard.yaml` содержит два раздела: «Линия 3 (ESP32-S3)» и
«Линия 2 (ESP32)». Карточка выбирается линией — id сущностей и топики несут
уровень линии, поэтому раздел линии 3 показывает только `lvl_3_*`, раздел
линии 2 — только `lvl_2_*`; в разделе линии 2 нет сущностей скорости и сухого
контакта, которых у платы нет.

Карточка `custom:kamaz-tilt` — зеркальная шкала наклона (зелёный в центре,
жёлтый, красный к краям). Параметры: `entity`, `line` (3 или 2 — из него
собирается `sensor.lvl_<линия>_lvl_angle_x`, если `entity` не задан), `label`,
`max` (10), `green` (0.5), `yellow` (1.5), `unit`. Если сущности нет, она
`unavailable` или `hass` ещё не пришёл — рисуется шкала и «—».

```yaml
- type: custom:kamaz-tilt
  entity: sensor.lvl_3_angle_x
  label: Крен
- type: custom:kamaz-tilt
  line: "2"
  label: Крен
```

## Что можно записать из HA

Только поля `kFields` (mqtt_cfg.cpp): `pressureMin`, `pressureMax`,
`masterLowBar`, `pressureDeadband`, `inflateDelay`, `releaseDelay`,
`manualMaxTimeSec`, `nivCount`, `movementEnabled`, `haEnabled` — и у линии 3
дополнительно `speedEnabled`, `presSwEnabled`.

Остальные настройки (пороги нивелира, тайминги движения, фильтры IMU, нули
углов, статический IP, учётные данные брокера) правятся **только с консоли или
меню платы**: писать их из HA нельзя, попытка вернёт `err=unsupported`.
Проверки диапазонов и взаимоисключений выполняет сама плата — те же, что были у
прежнего сервера настроек.

## Ограничения

- **Без TLS**: брокер в локальной сети, учётные данные и данные идут открытым
  текстом. Не выставляйте брокер в интернет.
- **Часов нет**: `ts` в `state`/`event` — не epoch, а 0 и время работы;
  фактическое время события ставит HA.
- **В discovery только сущности из `kEnt`** (38 у линии 3, 33 у линии 2). Поля
  state вне этого набора (`max_alloc`, `pressure_valid.*`, `wifi.ssid`,
  `manual.pad`/`inflate`/`elapsed_ms`/`targets`, `leveling.attempts_hour`, `ota.progress`,
  счётчик запросов `ha.requests`, флаги `mpu_ok`/`jhm_ready`) в HA не попадают —
  их видно в самом `state` (`mosquitto_sub -t 'kemper/+/lvl/state'`); чтобы
  завести их в HA, нужно расширять `kEnt` в прошивке.
- **Команды не retained**: пока плата offline, `cmd/*` и `cfg/*/set` копятся
  только в брокере без подписчика и не исполняются задним числом.
- **Контракт с уровнем линии нужен на обеих платах**: обвязка адресует
  `kemper/2/lvl/…` и `lvl_2_*`. Плата линии 2 должна работать на
  прошивке с этим контрактом (2.1.0+); на прежней (2.0.2 и ниже) её сущности в HA
  не появятся. Сверить конкретную плату с деревом прошивок — `python ha/check_api_paths.py`.
- Одно устройство = одна линия: два экземпляра платы линии 3 в одном брокере
  конфликтуют по топикам (узел `lvl` фиксирован).

## Во время OTA

Обновление идёт по HTTPS на GitHub. На время прошивки такт MQTT приостанавливается
(`haOtaBegin`): публикации прекращаются, а брокер по LWT/keepalive помечает
устройство `offline`. После успешной установки плата перезагружается и публикует
`avail=online`, meta, discovery и `cfg` заново — дашборд восстанавливается без
действий в HA.

## Диагностика

| Симптом | Что проверить |
|---|---|
| Все сущности линии `unavailable` | `mosquitto_sub -t 'kemper/+/lvl/avail' -v` — ждём `online`; питание, Wi-Fi, адрес брокера (`HA STATUS`) |
| Сущностей нет вовсе | включён ли «HA MQTT»; задан ли `HA HOST`; `mosquitto_sub -t 'homeassistant/+/+/+/config' -v` — есть ли discovery |
| Команда без ответа | `mosquitto_sub -t 'kemper/<линия>/lvl/ack' -v`; есть ли `id` в payload; тот ли `line` |
| `err=badarg` | нет `id`; нет поля cfg; значение с кавычками/мусором |
| `err=unsupported` | имя команды или поля не из контракта (см. таблицы выше) |
| `err=pressure` / `moving` | предохранители пневматики: магистраль/ресивер, режим ДВИЖЕНИЕ |
| `state` не обновляется | RSSI в state; `HA STATUS`; сеть STA |
| Дубль команды отвергнут | повтор того же `id` — это защита, повторяйте с новым `id` |

## Безопасность пневматики

- Ручные команды запрещены, пока идёт OTA, взведена аварийная защёлка, идёт тест
  клапанов, нет калибровки, есть критическая ошибка или отказ датчика — ответ
  `ok:false` с `err` (`moving`/`pressure`/`busy`).
- Удержание автоматически снимается по `manualMaxTimeSec`.
- `stop_all` доступен всегда; `emergency_stop` взводит защёлку (сброс — Кн1+Кн4
  на плате или `reset_errors`).
- Импульс ставится в очередь и исполняется задачей платы — не в обработчике
  сообщения.

## Сверка обвязки с прошивкой

```bash
python ha/check_api_paths.py            # 0 — расхождений нет
python ha/check_api_paths.py --strict   # предупреждения тоже код 1
python ha/check_api_paths.py --dump     # плюс разобранный контракт прошивки
```

Скрипт читает `mqtt_contract.h`, `mqtt_api.h`, `mqtt_disco.cpp`, `mqtt_cfg.cpp`,
`mqtt_client.cpp` и `ha_api.cpp` обеих линий и проверяет:

- каждый топик `kemper/<линия>/lvl/…` из `ha/scripts_kamaz.yaml` — что лист,
  команда и поле cfg существуют в прошивке;
- каждый `entity_id` из дашборда и карточки — что такой объект есть в `kEnt`
  соответствующей линии (и что `unique_id` собирается с уровнем линии);
- каждый payload — что в нём есть `id`, а `mode`/`action`/`pad` из допустимых
  наборов; `qos=1`, `retain: false`;
- что хелперы и `script.*`, на которые ссылаются карточки и скрипты, объявлены;
- что ни в обвязке, ни в этом документе не осталось следов снятого HTTP-слоя.
