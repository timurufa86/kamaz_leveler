#!/usr/bin/env python3
"""Сверка MQTT-обвязки Home Assistant Kamaz Leveler с контрактом прошивки.

Источник истины — ФАЙЛЫ ПРОШИВКИ (скрипт их только читает):
  <линия>/mqtt_contract.h  шаблоны топиков kemper/<линия>/<узел>/<лист>
  <линия>/mqtt_api.h       kLine / kNode / kNodeId / kDeviceId
  <линия>/mqtt_disco.cpp   массив kEnt (сущности discovery) и сборка unique_id
  <линия>/mqtt_cfg.cpp     массив kFields (поля cfg/<поле>)
  <линия>/mqtt_client.cpp  команды handleCmd(), формат ack, LWT
  <линия>/ha_api.cpp       имена action (haActionCommand) и подушки (parsePad)

Проверяется (границы обвязки ha/** и docs/HA_INTEGRATION.md):
  ha/scripts_kamaz.yaml            топики mqtt.publish, имена команд, поля cfg,
                                   поля payload (обязательный id), подушки, mode
  ha/kamaz_leveler_package.yaml    хелперы, на которые ссылаются скрипты и карточки
  ha/kamaz_leveler_dashboard.yaml  entity_id линий 3 и 2, script.*, input_*
  ha/kamaz-tilt.js                 сущности, из которых карточка собирает entity_id
  docs/HA_INTEGRATION.md           что документ не обещает HTTP-транспорт

Отдельно проверяется, что предупреждение «прошивка линии 2 отстаёт от контракта»
не становится ложным: у прошивки линии 2 нет уровня линии в топике.

Запуск:
  python ha/check_api_paths.py            сверка; код 0 — ошибок нет
  python ha/check_api_paths.py --strict    предупреждения тоже дают код 1
  python ha/check_api_paths.py --dump      плюс разобранный контракт прошивки
  python ha/check_api_paths.py --line 3    сверять только указанные линии
                                           (остальные пропускаются с пометкой)
"""

from __future__ import annotations

import itertools
import re
import sys
from pathlib import Path

import yaml

HA_DIR = Path(__file__).resolve().parent
ROOT = HA_DIR.parent
DOC = ROOT / "docs" / "HA_INTEGRATION.md"
PKG = HA_DIR / "kamaz_leveler_package.yaml"
DASH = HA_DIR / "kamaz_leveler_dashboard.yaml"
SCRIPTS = HA_DIR / "scripts_kamaz.yaml"
CARD = HA_DIR / "kamaz-tilt.js"

FW_DIRS = {
    "3": ROOT / "kamaz_3_3_0_fr_adafruiti_OTA_NM",
    "2": ROOT / "kamaz_2_0_2_fr_adafruiti_OTA_NM",
}
DOMAINS = ("sensor", "binary_sensor", "number", "switch")
LEAVES = ("state", "avail", "event", "meta", "ack")
# Маркеры снятого HTTP-слоя. Собираются конкатенацией, чтобы сам этот файл не
# попадал под поиск, которым его же и проверяют.
REST_MARKERS = ("/ap" + "i/", "X-Api" + "-Key", "HA " + "TOKEN", "rest_" + "command", "kamaz_" + "token")


class Report:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.warns: list[str] = []
        self.lag: dict[str, set[str]] = {}
        self.stats: dict[str, int] = {}

    def err(self, where: str, msg: str) -> None:
        self.errors.append(f"{where}: {msg}")

    def warn(self, where: str, msg: str) -> None:
        line = f"{where}: {msg}"
        if line not in self.warns:
            self.warns.append(line)

    def bump(self, key: str, n: int = 1) -> None:
        self.stats[key] = self.stats.get(key, 0) + n


def _text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def _block(text: str, start: str, end: str = "};") -> str:
    i = text.index(start)
    return text[i : text.index(end, i)]


def load_yaml(path: Path):
    class Loader(yaml.SafeLoader):
        pass

    Loader.add_constructor("!secret", lambda l, n: "!secret " + l.construct_scalar(n))
    Loader.add_constructor("!include", lambda l, n: "!include " + l.construct_scalar(n))
    with path.open(encoding="utf-8") as fh:
        return yaml.load(fh, Loader=Loader)


# ── разбор прошивки ───────────────────────────────────────────────────────────
def parse_firmware(line: str) -> dict:
    d = FW_DIRS[line]
    contract = _text(d / "mqtt_contract.h")
    api = _text(d / "mqtt_api.h")
    disco = _text(d / "mqtt_disco.cpp")
    cfg = _text(d / "mqtt_cfg.cpp")
    client = _text(d / "mqtt_client.cpp")
    haapi = _text(d / "ha_api.cpp")
    confman = _text(d / "config_manager.h")

    consts = dict(re.findall(r'constexpr const char\*\s+(k\w+)\s*=\s*"([^"]*)"', api))
    templ = dict(re.findall(r'#define\s+(KEMPER_TOPIC_\w+)\s+"([^"]*)"', contract))
    errs = [v for _, v in re.findall(r'#define\s+(KEMPER_ERR_\w+)\s+"([^"]*)"', contract)]
    m = re.search(r'char prefix\[\d+\] = "([^"]*)"', confman)
    prefix = m.group(1) if m else "kemper"

    node = consts.get("kNode", "lvl")
    kline = consts.get("kLine")
    node_id = consts.get("kNodeId", node)
    device = consts.get("kDeviceId", f"kemper_{node}")

    ents = re.findall(
        r'\{"(sensor|binary_sensor|number|switch)",\s*"([a-z0-9_]+)"',
        _block(disco, "const Entity kEnt[] = {"),
    )
    fields = re.findall(r'\{"(\w+)",\s*VK_\w+\}', _block(cfg, "const Field kFields[] = {"))
    cmds = sorted(set(re.findall(r'strcmp\(name,\s*"(\w+)"\)\s*==\s*0', client)))
    actions = sorted(set(re.findall(r'strcmp\(name,\s*"(\w+)"\)\s*==\s*0', _block(haapi, "bool haActionCommand("))))
    pads = sorted(set(re.findall(r's == "([a-z]{2})"', haapi)))
    modes = sorted(set(re.findall(r'strcasecmp\(mode,\s*"(\w+)"\)\s*==\s*0', haapi)))

    # Способ сборки unique_id: snprintf(uid, ..., "%s_%s", mqttk::kNodeId, e.object)
    # или (старый контракт) unique_id = object напрямую.
    uid = "{object}"
    obj_mode = "raw"   # objPath(): object без ведущего "lvl_" (mqtt_disco.cpp)
    m = re.search(r'snprintf\(uid,\s*sizeof\(uid\),\s*"([^"]+)"\s*,(.*?)\);', disco, re.S)
    if m:
        fmt, args = m.group(1), [a.strip() for a in m.group(2).split(",")]
        it = iter(args)
        parts = []
        for chunk in re.split(r"(%s)", fmt):
            if chunk != "%s":
                parts.append(chunk)
                continue
            arg = next(it, "")
            if "kNodeId" in arg:
                parts.append("{node_id}")
            elif "kNode" in arg:
                parts.append("{node}")
            elif "kLine" in arg:
                parts.append("{line}")
            elif "objPath" in arg:
                parts.append("{object}")
                obj_mode = "path"
            elif "object" in arg:
                parts.append("{object}")
            else:
                parts.append("{" + arg + "}")
        uid = "".join(parts)

    dev = re.search(r'\\"device\\".*?Левелер[^\\"]*', disco, re.S)
    name = re.search(r"Левелер[^\\\"]*", dev.group(0)) if dev else None
    return {
        "line": line,
        "dir": d.name,
        "prefix": prefix,
        "node": node,
        "kline": kline,
        "node_id": node_id,
        "device": device,
        "device_name": name.group(0) if name else "",
        "layers": templ.get("KEMPER_TOPIC_STATE", "").count("%s") >= 2 and kline is not None,
        "templates": templ,
        "errs": errs,
        "ents": ents,
        "fields": fields,
        "cmds": cmds,
        "actions": actions,
        "pads": pads,
        "modes": modes,
        "uid": uid,
        "obj_mode": obj_mode,
    }


def obj_name(fw: dict, object_: str) -> str:
    """objPath() в mqtt_disco.cpp: хвост object_id после первого '_'."""
    if fw["obj_mode"] == "path" and "_" in object_:
        return object_.split("_", 1)[1]
    return object_


def uid_of(fw: dict, object_: str) -> str:
    return fw["uid"].format(
        node_id=fw["node_id"], node=fw["node"], line=fw["line"], object=obj_name(fw, object_)
    )


# ── проверки топиков и сущностей ──────────────────────────────────────────────
def check_topic(rep: Report, fws: dict, topic: str, where: str) -> tuple[str, str] | None:
    parts = topic.split("/")
    line = parts[1] if len(parts) > 2 else ""
    if line in SKIP_LINES:
        rep.bump("topics_skipped")
        return None
    if line not in fws:
        rep.err(where, f"топик {topic}: линия «{line}» не описана ни одной прошивкой (ожидается 3 или 2)")
        return None
    fw = fws[line]
    if parts[0] != fw["prefix"]:
        rep.err(where, f"топик {topic}: корень «{parts[0]}» не совпадает с prefix прошивки «{fw['prefix']}»")
        return None
    if len(parts) < 4 or parts[2] != fw["node"]:
        rep.err(where, f"топик {topic}: узел не «{fw['node']}» (mqtt_api.h: kNode)")
        return None
    if not fw["layers"]:
        rep.warn(
            "прошивка линии 2",
            f"нет уровня линии в топике: прошивка публикует {fw['prefix']}/{fw['node']}/…, "
            f"обвязка адресует {fw['prefix']}/2/{fw['node']}/… (порт контракта не сделан)",
        )
    leaf = "/".join(parts[3:])
    rep.bump("topics")
    if leaf in LEAVES:
        return ("leaf", leaf)
    if leaf.startswith("cmd/"):
        name = leaf[4:]
        if name not in fw["cmds"]:
            rep.err(where, f"топик {topic}: команды «{name}» нет в mqtt_client.cpp (есть: {', '.join(fw['cmds'])})")
            return None
        return ("cmd", name)
    if leaf.startswith("cfg/"):
        name = leaf[4:]
        is_set = name.endswith("/set")
        name = name[: -len("/set")] if is_set else name
        if name not in fw["fields"]:
            rep.err(where, f"топик {topic}: поля «{name}» нет в mqtt_cfg.cpp (есть: {', '.join(fw['fields'])})")
            return None
        return ("cfg" + ("/set" if is_set else ""), name)
    rep.err(where, f"топик {topic}: лист «{leaf}» не описан контрактом ({', '.join(LEAVES)}, cmd/*, cfg/*, cfg/*/set)")
    return None


def check_entity(rep: Report, fws: dict, domain: str, ident: str, where: str) -> None:
    m = re.match(r"lvl_(\d+)_", ident)
    if m and m.group(1) in SKIP_LINES:
        rep.bump("entities_skipped")
        return
    rep.bump("entities")
    best = None
    for line, fw in fws.items():
        for comp, obj in fw["ents"]:
            if comp == domain and uid_of(fw, obj) == ident:
                best = (line, obj)
                break
        if best:
            break
    if best:
        rep.bump(f"entities_line_{best[0]}")
        return
    # Возможно, объект в kEnt есть, а прошивка собрала unique_id по-старому
    # (без уровня линии и/или без objPath): тогда это отставание контракта,
    # а не ошибка обвязки.
    for line, fw in fws.items():
        ents = {(comp, obj) for comp, obj in fw["ents"]}
        for pref in [fw["uid"].split("{object}")[0], f"lvl_{line}_", "lvl_"]:
            if not pref or not ident.startswith(pref):
                continue
            rest = ident[len(pref) :]
            for cand in (rest, "lvl_" + rest):
                if (domain, cand) in ents:
                    rep.lag.setdefault(line, set()).add(f"{domain}.{ident} → {uid_of(fw, cand)}")
                    rep.bump(f"entities_line_{line}")
                    return
    rep.err(
        where,
        f"{domain}.{ident}: такой сущности нет ни в одном kEnt прошивки (unique_id линии 3: "
        f"{_any_fw()['uid'].replace('{node_id}', _any_fw()['node_id']).replace('{object}', '<объект>')})",
    )


# ── разбор скриптов ───────────────────────────────────────────────────────────
def walk_actions(node, scoped):
    if isinstance(node, dict):
        loc = dict(scoped)
        if isinstance(node.get("variables"), dict):
            for k, v in node["variables"].items():
                loc[k] = v if isinstance(v, str) else str(v)
        act = node.get("action") or node.get("perform_action")
        if isinstance(act, str) and act.strip() == "mqtt.publish":
            data = node.get("data") or {}
            yield loc, data.get("topic"), data.get("payload"), data.get("retain"), data.get("qos")
        for key, val in node.items():
            if key in ("variables", "data"):
                continue
            yield from walk_actions(val, loc)
    elif isinstance(node, list):
        cur = dict(scoped)
        for item in node:
            yield from walk_actions(item, cur)
            # HA: variables одного элемента sequence видны следующим элементам
            if isinstance(item, dict) and isinstance(item.get("variables"), dict):
                for k, v in item["variables"].items():
                    cur[k] = v if isinstance(v, str) else str(v)


SUBST = re.compile(r"\{\{\s*(\w+)\s*(?:\|[^}]*)?\}\}")
ANY_TPL = re.compile(r"\{\{(.*?)\}\}")


def expand_topic(rep: Report, topic: str, scoped: dict, fields: dict, where: str) -> list[str]:
    for _ in range(4):
        def sub(m):
            return scoped.get(m.group(1), m.group(0))

        new = SUBST.sub(sub, topic)
        if new == topic:
            break
        topic = new
    slots = []
    for m in ANY_TPL.finditer(topic):
        body = m.group(1)
        if "line" in body:
            slots.append(["3", "2"])
        elif "field" in body:
            opts = ((fields.get("field") or {}).get("selector") or {}).get("select") or {}
            options = opts.get("options")
            if not options:
                rep.err(where, "топик с {{ field }}, но у поля field нет selector.select.options")
                return []
            slots.append([str(o) for o in options])
        else:
            rep.err(where, f"топик {topic}: не удалось развернуть шаблон «{{{{{body}}}}}» — сверка невозможна")
            return []
    text = ANY_TPL.sub("\0", topic)
    out = []
    for combo in itertools.product(*slots) if slots else [()]:
        it = iter(combo)
        out.append(re.sub("\0", lambda _m: next(it), text))
    return out


PAYLOAD_KEY = re.compile(r"'(\w+)':\s*('[^']*'|[\w.]+)")


def payload_keys(payload: str) -> dict:
    return {k: v.strip("'") for k, v in PAYLOAD_KEY.findall(payload)}


def check_payload(rep: Report, fw_cmd: tuple[str, str], keys: dict, where: str) -> None:
    kind, name = fw_cmd
    if "id" not in keys:
        rep.err(where, f"payload команды {name} без поля id — прошивка отвергнет (err=badarg)")
        return
    rep.bump("payloads")
    if kind == "cmd":
        if name == "mode":
            if keys.get("mode") not in fw_modes(rep):
                rep.err(where, f"payload mode: «{keys.get('mode')}» не из набора {fw_modes(rep)}")
        elif name == "manual":
            action = keys.get("action")
            if action in ("start", "pulse"):
                for req in ("pad", "inflate"):
                    if req not in keys:
                        rep.err(where, f"payload manual/{action} без поля {req}")
            elif action == "stop":
                pass
            else:
                rep.err(where, f"payload manual: action «{action}» не из набора start|stop|pulse")
        elif name == "action":
            action = keys.get("action")
            if action not in fw_actions(rep):
                rep.err(where, f"payload action: «{action}» не из набора {fw_actions(rep)}")
    elif kind == "cfg/set" and "value" not in keys:
        rep.err(where, "payload cfg/<поле>/set без поля value")


_FW = {}
_IDS = {}
SKIP_LINES: set[str] = set()


def _any_fw() -> dict:
    return _FW["3"] if "3" in _FW else next(iter(_FW.values()))


def fw_modes(_rep=None):
    return _any_fw()["modes"]


def fw_actions(_rep=None):
    return _any_fw()["actions"]


# ── основная сверка ───────────────────────────────────────────────────────────
REQUIRED_FW_FILES = (
    "mqtt_contract.h",
    "mqtt_api.h",
    "mqtt_disco.cpp",
    "mqtt_cfg.cpp",
    "mqtt_client.cpp",
    "ha_api.cpp",
    "config_manager.h",
)


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    # --line 3 / --line 3,2: сверить только перечисленные линии, остальные
    # пропустить с пометкой (код 0 при этом НЕ означает «обе линии чисты»).
    selected = list(FW_DIRS)
    if "--line" in sys.argv:
        i = sys.argv.index("--line")
        raw = sys.argv[i + 1] if i + 1 < len(sys.argv) else ""
        selected = [s.strip() for s in raw.split(",") if s.strip()]
        bad = [s for s in selected if s not in FW_DIRS]
        if not selected or bad:
            print(f"--line: ожидаются линии {', '.join(FW_DIRS)}; получено «{raw}»")
            return 2
        SKIP_LINES.update(set(FW_DIRS) - set(selected))

    # Прошивка может переписываться прямо сейчас: без её файлов сверять нечего,
    # поэтому no traceback, а внятное сообщение и код 1.
    missing = [
        f"{FW_DIRS[line].name}/{name}"
        for line in selected
        for name in REQUIRED_FW_FILES
        if not (FW_DIRS[line] / name).exists()
    ]
    if missing:
        print("=== Kamaz Leveler: сверка MQTT-обвязки HA с прошивкой ===")
        print()
        print("ИТОГ: FAIL — не найдены файлы прошивки, сверка невозможна:")
        for m in missing:
            print(f"  x {m}")
        print()
        print("Проверяются только файлы прошивки (контракт), обвязка ha/** не тронута.")
        return 1
    strict = "--strict" in sys.argv
    dump = "--dump" in sys.argv
    rep = Report()

    fws = {line: parse_firmware(line) for line in selected}
    _FW.update(fws)
    _IDS.update({line: {(c, o) for c, o in fw["ents"]} for line, fw in fws.items()})

    print("=== Kamaz Leveler: сверка MQTT-обвязки HA с прошивкой ===")
    print()
    if SKIP_LINES:
        print(f"пропущены по --line: линии {', '.join(sorted(SKIP_LINES))} — их сущности и топики не проверялись")
        print()
    for line, fw in fws.items():
        print(f"прошивка линии {line}: {fw['dir']}")
        print(
            f"  prefix={fw['prefix']} node={fw['node']} node_id={fw['node_id']} "
            f"device={fw['device']} (\"{fw['device_name']}\")"
        )
        shown = fw["uid"].replace("{node_id}", fw["node_id"]).replace(
            "{object}", "<объект>" if fw["obj_mode"] == "raw" else "<объект без lvl_>"
        )
        print(f"  unique_id = {shown}")
        print(
            f"  сущностей discovery: {len(fw['ents'])}, полей cfg: {len(fw['fields'])}, "
            f"команд: {len(fw['cmds'])}, action: {len(fw['actions'])}"
        )
        print(f"  контракт с уровнем линии: {'да' if fw['layers'] else 'НЕТ — прошивка отстаёт'}")
        if dump:
            print(f"  kEnt: {', '.join(f'{c}:{o}' for c, o in fw['ents'])}")
            print(f"  kFields: {', '.join(fw['fields'])}")
            print(f"  cmds: {', '.join(fw['cmds'])} | actions: {', '.join(fw['actions'])} "
                  f"| pads: {', '.join(fw['pads'])} | modes: {', '.join(fw['modes'])} "
                  f"| err: {', '.join(fw['errs'])}")
            print(f"  темы: {fw['templates']}")
        print()

    # 1. Скрипты: топики, payload, qos/retain
    scripts = load_yaml(SCRIPTS) or {}
    print(f"ha/scripts_kamaz.yaml: скриптов {len(scripts)}")
    helper_refs = set()
    script_names = set(scripts)
    publishes = 0
    for name, body in scripts.items():
        where = f"скрипт {name}"
        fields = (body or {}).get("fields") or {}
        for scoped, topic, payload, retain, qos in walk_actions(body.get("sequence"), {}):
            publishes += 1
            if not isinstance(topic, str) or not isinstance(payload, str):
                rep.err(where, "mqtt.publish без топика или payload")
                continue
            if qos != 1:
                rep.err(where, f"mqtt.publish qos={qos}: контракт требует QoS 1")
            if retain is not False:
                rep.err(where, f"mqtt.publish retain={retain}: команды не retained")
            keys = payload_keys(payload)
            for concrete in expand_topic(rep, topic, scoped, fields, where):
                cmd = check_topic(rep, fws, concrete, where)
                if cmd:
                    check_payload(rep, cmd, keys, f"{where} ({concrete})")
        # ссылки на хелперы и вложенные скрипты внутри тела
        raw = yaml.safe_dump(body, allow_unicode=True)
        helper_refs.update(re.findall(r"\b(input_(?:select|number|boolean|text))\.([a-z0-9_]+)", raw))
        for target in re.findall(r"\bscript\.([a-z0-9_]+)", raw):
            if target not in script_names:
                rep.err(where, f"вызывает script.{target}, которого нет в ha/scripts_kamaz.yaml")
    rep.stats["scripts"] = len(scripts)
    rep.stats["publishes"] = publishes
    # подушки из selector'ов скриптов
    for name, body in scripts.items():
        sel = ((((body or {}).get("fields") or {}).get("pad") or {}).get("selector") or {}).get("select") or {}
        for opt in sel.get("options") or []:
            pads_ok = _any_fw()["pads"]
            if str(opt) not in pads_ok:
                rep.err(f"скрипт {name}", f"подушка «{opt}» не принимается parsePad (есть: {', '.join(pads_ok)})")
        sel = ((((body or {}).get("fields") or {}).get("field") or {}).get("selector") or {}).get("select") or {}
        for opt in sel.get("options") or []:
            missing = [line for line, fw in fws.items() if str(opt) not in fw["fields"]]
            if len(missing) == len(fws):
                rep.err(f"скрипт {name}", f"поле cfg «{opt}» нет в kFields ни одной прошивки (mqtt_cfg.cpp)")
            elif missing:
                rep.warn(
                    "поля cfg",
                    f"«{opt}» нет в kFields прошивки линии {', '.join(missing)}: запись вернёт err=unsupported "
                    f"(у платы нет этой подсистемы либо контракт отстаёт)",
                )
    print()

    # 2. Пакет: хелперы
    package = load_yaml(PKG) or {}
    declared = set()
    for domain in ("input_select", "input_number", "input_boolean", "input_text"):
        for key in (package.get(domain) or {}):
            declared.add((domain, key))
    print(f"ha/kamaz_leveler_package.yaml: хелперов {len(declared)}")
    for domain, key in sorted(declared):
        print(f"  {domain}.{key}")

    # 3. Дашборд и карточка: сущности плат и ссылки на обвязку
    dash_text = _text(DASH)
    card_text = _text(CARD)
    ENT_RX = re.compile(r"\b(" + "|".join(DOMAINS) + r")\.([a-z0-9_]+)")
    found = set()
    for path, text in ((DASH, dash_text), (CARD, card_text)):
        for domain, ident in ENT_RX.findall(text):
            # "sensor.lvl_" — огрызок конкатенации в карточке, разбирается ниже
            if ident.startswith("lvl_") and not ident.endswith("_"):
                found.add((domain, ident, path.name))
    for domain, ident, src in sorted(found):
        check_entity(rep, fws, domain, ident, src)
    # карточка собирает entity_id из line: "sensor.lvl_" + line + "_lvl_angle_x"
    for suffix in re.findall(r'"sensor\.lvl_" \+ line \+ "([a-z0-9_]+)"', card_text):
        obj = suffix.lstrip("_")
        for line, fw in fws.items():
            sensor_objs = {obj_name(fw, o) for c, o in fw["ents"] if c == "sensor"}
            if obj not in sensor_objs:
                rep.err("ha/kamaz-tilt.js", f"карточка строит сущность из объекта «{obj}», которого нет в kEnt линии {line}")
                continue
            rep.bump("entities")
            if fws[line]["layers"]:
                rep.bump(f"entities_line_{line}")

    script_refs = set(re.findall(r"\bscript\.([a-z0-9_]+)", dash_text + card_text))
    for ref in sorted(script_refs):
        if ref.endswith("_"):
            continue  # огрызок из комментария вида script.kamaz_*
        if ref not in script_names:
            rep.err("ha/kamaz_leveler_dashboard.yaml", f"script.{ref} не объявлен в ha/scripts_kamaz.yaml")
    helper_refs.update(re.findall(r"\b(input_(?:select|number|boolean|text))\.([a-z0-9_]+)", dash_text + card_text))
    for domain, key in sorted(helper_refs):
        if (domain, key) not in declared:
            rep.err("ha/kamaz_leveler_package.yaml", f"{domain}.{key} используется, но не объявлен в пакете")
    rep.stats["scripts_referenced"] = len(script_refs)
    print()

    # 4. Никаких следов снятого HTTP-слоя (обвязка и документ)
    for path in (PKG, DASH, SCRIPTS, CARD, DOC):
        if not path.exists():
            rep.err(path.name, "файл отсутствует")
            continue
        text = _text(path)
        for marker in REST_MARKERS:
            if marker in text:
                rep.err(path.name, f"остался HTTP-след «{marker}» — веб-сервера в прошивке нет")
    rep.stats["rest_markers"] = len(REST_MARKERS)

    # ── отчёт ────────────────────────────────────────────────────────────────
    print("Проверено:")
    print(f"  топиков mqtt.publish: {rep.stats.get('topics', 0)}")
    print(f"  payload'ов команд: {rep.stats.get('payloads', 0)}")
    print(f"  entity_id плат: {rep.stats.get('entities', 0)} (линия 3: {rep.stats.get('entities_line_3', 0)}, "
          f"линия 2: {rep.stats.get('entities_line_2', 0)})")
    print(f"  скриптов: {rep.stats.get('scripts', 0)}, mqtt.publish в них: {rep.stats.get('publishes', 0)}, "
          f"ссылок script.*: {rep.stats.get('scripts_referenced', 0)}")
    print(f"  маркеров снятого HTTP-слоя: {rep.stats.get('rest_markers', 0)}")
    print()

    for line, items in sorted(rep.lag.items()):
        rep.warn(
            f"прошивка линии {line}",
            f"отстаёт от контракта: {len(items)} сущностей обвязки адресуют lvl_{line}_*, а прошивка собирает "
            f"unique_id без уровня линии (пример: {sorted(items)[0]}) — они появятся после порта прошивки",
        )
    if rep.warns:
        print(f"ПРЕДУПРЕЖДЕНИЯ ({len(rep.warns)}):")
        for w in rep.warns:
            print(f"  ! {w}")
        print()
    if rep.errors:
        print(f"ОШИБКИ ({len(rep.errors)}):")
        for e in rep.errors:
            print(f"  x {e}")
        print()
        print("ИТОГ: FAIL")
        return 1
    if strict and rep.warns:
        print("ИТОГ: FAIL (--strict: предупреждения считаются ошибками)")
        return 1
    print(f"ИТОГ: ok — 0 ошибок, {len(rep.warns)} предупреждений")
    return 0


if __name__ == "__main__":
    sys.exit(main())
