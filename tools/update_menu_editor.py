"""Refreshes the extension data inside tools/MenuEditor.html from src/DarkExt.json.

Run after changing DarkExt.json or the Link* calls in src/Extension.cpp:
    python tools/update_menu_editor.py
"""
import json, re, pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
EXT = json.loads((ROOT / "src/DarkExt.json").read_text(encoding="utf-8"))
LANG = EXT["UK English"]
LINKS = (ROOT / "src/Extension.cpp").read_text(encoding="utf-8")
HTML = ROOT / "tools/MenuEditor.html"


def fn_names(kind):
    return {int(i): n for i, n in re.findall(r"Link%s\((\d+),\s*(\w+)\)" % kind, LINKS)}


def walk(menu, names, groups, labels, group="(top level)"):
    """DarkExt menu -> editor menu spec; also records each entry's submenu."""
    out = []
    for e in menu:
        if e == "Separator" or e == ["Separator"]:
            out.append("---")
        elif isinstance(e[0], int) and len(e) > 2 and e[2]:  # greyed heading
            out.append("(" + e[1] + ")")
        elif isinstance(e[0], str):  # submenu: [name, entries...]
            out.append({"sub": e[0], "items": walk(e[1:], names, groups, labels, e[0])})
        else:  # [id, text]
            groups[e[0]], labels[e[0]] = group, e[1]
            out.append(names[e[0]])
    return out


def build(kind, key, menu_key):
    names, groups, labels = fn_names(kind), {}, {}
    spec = walk(LANG[menu_key], names, groups, labels)
    items = []
    for i, d in enumerate(LANG[key]):
        x = {"fn": names[i], "label": labels.get(i, names[i]), "title": d["Title"],
             "params": [list(p) for p in d.get("Parameters", [])], "group": groups.get(i, "(not in menu)")}
        if kind == "Condition":
            x["trigger"] = bool(d.get("Triggered", False))
        if kind == "Expression":
            x["ret"] = d.get("Returns", "Integer")
        items.append(x)
    return items, spec


KINDS = {"Editbox Number": "spin", "Checkbox": "checkbox", "Text": "heading", "Folder": "heading", "Editbox String": "edit",
         "Combo Box": "combo", "Color": "color"}
data = {"menus": {}, "hidden": {}}
for kind, key, menu_key, out in [("Action", "Actions", "ActionMenu", "actions"),
                                  ("Condition", "Conditions", "ConditionMenu", "conditions"),
                                  ("Expression", "Expressions", "ExpressionMenu", "expressions")]:
    data[out], data["menus"][out] = build(kind, key, menu_key)
    # entries kept for old events but left out of the menu: the editor leaves them out altogether
    data["hidden"][out] = [x["fn"] for x in data[out] if x["group"] == "(not in menu)"]
data["props"] = [{"kind": KINDS.get(p["Type"], p["Type"].lower()), "title": p["Title"], "info": p.get("Info", "")}
                 for p in LANG["Properties"] if p["Type"] != "FolderEnd"]

html = HTML.read_text(encoding="utf-8")
html, n = re.subn(r"^const DATA = .*;$", lambda m: "const DATA = " + json.dumps(data, ensure_ascii=False) + ";",
                  html, count=1, flags=re.M)
assert n == 1, "DATA line not found in MenuEditor.html"
HTML.write_text(html, encoding="utf-8")
print("MenuEditor.html: %d actions, %d conditions, %d expressions, %d properties" %
      (len(data["actions"]), len(data["conditions"]), len(data["expressions"]), len(data["props"])))
