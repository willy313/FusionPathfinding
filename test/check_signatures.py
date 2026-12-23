#!/usr/bin/env python3
"""Checks DarkExt.json against the C++ declarations: IDs, parameter types/counts, return types, %n titles.

IDs: events in a Fusion project remember the ID of an action, condition or expression and the types of its parameters,
so once a version is released these must never change. Before the first release the IDs must simply count up from the
top of each menu to the bottom. On release, run

    python test/check_signatures.py --release

and commit test/released_ids.json, which it writes. From then on every entry in it must stay as it is, new ones take the
next free ID, and they may stand anywhere in the menu. Run it again for each later release, to add the new ones.
"""
import json, re, sys, os
src = os.path.join(os.path.dirname(__file__), '..', 'src')
j = json.load(open(os.path.join(src, 'DarkExt.json'), encoding='utf-8'))['UK English']
cpp = open(os.path.join(src, 'Extension.cpp'), encoding='utf-8').read()
hpp = open(os.path.join(src, 'Extension.hpp'), encoding='utf-8').read()
errors = []

# function name -> (return type, [param types])
decl = {}
for m in re.finditer(r'^\t(void|bool|float|int|const TCHAR\*)\s+(\w+)\(([^)]*)\);', hpp, re.M):
    ret, name, params = m.groups()
    ret = ret.replace(' ', '')
    types = []
    for p in [x.strip() for x in params.split(',') if x.strip()]:
        t = re.sub(r'\s*\w+$', '', p).replace(' ', '')   # drop the parameter name
        types.append(t)
    decl[name] = (ret, types)

RELEASED = os.path.join(os.path.dirname(__file__), 'released_ids.json')
released = json.load(open(RELEASED, encoding='utf-8')) if os.path.exists(RELEASED) else None
now = {}  # what the IDs mean in this version, in the form of released_ids.json

links = {k: {int(i): n for i, n in re.findall(r'Link%s\((\d+),\s*(\w+)\)' % k, cpp)} for k in ('Action', 'Condition', 'Expression')}
TYPE = {'Integer': 'int', 'Float': 'float', 'Object': 'RunObject*', 'Text': 'constTCHAR*'}

def flat_ids(menu):
    out = []
    for e in menu:
        if isinstance(e, str): continue                      # "Separator"
        if isinstance(e[0], int):
            if len(e) > 2 and e[2]: continue                 # greyed heading, not a real entry
            out.append(e[0])
        else: out += flat_ids(e[1:])
    return out

for kind, key, menukey in (('Action', 'Actions', 'ActionMenu'), ('Condition', 'Conditions', 'ConditionMenu'), ('Expression', 'Expressions', 'ExpressionMenu')):
    items = j[key]
    if sorted(links[kind]) != list(range(len(items))):
        errors.append(f'{kind}: linked IDs {sorted(links[kind])} != 0..{len(items)-1}')
    # every ID is in the menu exactly once; until the first release they also count up from the top to the bottom
    ids = flat_ids(j[menukey])
    if (ids if released is None else sorted(ids)) != list(range(len(items))):
        errors.append(f'{kind}: menu IDs {ids} are not 0..{len(items)-1}' + (' from top to bottom' if released is None else ', each once'))
    now[kind] = [{'function': links[kind].get(i), 'parameters': [p[0] for p in item.get('Parameters', [])], 'returns': item.get('Returns')}
                 for i, item in enumerate(items)]
    for i, was in enumerate((released or {}).get(kind, [])):
        if i >= len(items): errors.append(f'{kind} {i} ({was["function"]}) was released, but is gone')
        elif now[kind][i] != was: errors.append(f'{kind} {i} was released as {was}, but is now {now[kind][i]}')
    for i, item in enumerate(items):
        fn = links[kind].get(i)
        if fn not in decl: errors.append(f'{kind} {i}: function {fn} not declared in Extension.hpp'); continue
        ret, ptypes = decl[fn]
        # an Object parameter reaches an action as RunObject*, but a condition as a plain object-list number
        jparams = [('int' if (kind == 'Condition' and p[0] == 'Object') else TYPE[p[0]]) for p in item.get('Parameters', [])]
        if jparams != ptypes: errors.append(f'{kind} {i} ({fn}): JSON params {jparams} != C++ params {ptypes}')
        want_ret = {'Action': 'void', 'Condition': 'bool'}.get(kind) or TYPE[item['Returns']]
        if ret != want_ret: errors.append(f'{kind} {i} ({fn}): return {ret}, expected {want_ret}')
        if kind != 'Expression':
            refs = {int(x) for x in re.findall(r'%(\d)', item['Title'])}
            if refs - set(range(len(jparams))): errors.append(f'{kind} {i}: title references missing parameter: {item["Title"]}')
        else:
            if not item['Title'].endswith('('): errors.append(f'Expression {i}: title must end with "("')

# The ID the code triggers "On warning" with
m = re.search(r'OnWarningId = (\d+);', hpp)
if not m or links['Condition'].get(int(m.group(1))) != 'OnWarning':
    errors.append('OnWarningId in Extension.hpp is not the ID linked to OnWarning')

# LENGTH: Fusion shows a parameter prompt as the title of its dialog. A very long one came out blank, so keep them short.
MAX_PROMPT, MAX_TITLE = 70, 90
for kind in ('Actions', 'Conditions', 'Expressions'):
    for i, item in enumerate(j[kind]):
        if len(item['Title']) > MAX_TITLE: errors.append(f'{kind} {i}: title is {len(item["Title"])} characters (max {MAX_TITLE}): {item["Title"]}')
        for k, prm in enumerate(item.get('Parameters', [])):
            if len(prm[1]) > MAX_PROMPT: errors.append(f'{kind} {i} parameter {k}: prompt is {len(prm[1])} characters (max {MAX_PROMPT}): {prm[1]}')

# Properties named in C++ must exist in the JSON
titles = {p['Title'] for p in j['Properties'] if p['Type'] not in ('Group',)}
for name in re.findall(r'(?:GetPropertyNum|IsPropChecked|GetPropertyStr)\("([^"]+)"sv\)', cpp):
    if name not in titles: errors.append(f'property "{name}" used in C++ is not in DarkExt.json')

if errors:
    print('\n'.join('FAIL: ' + e for e in errors)); sys.exit(1)
print(f'ok: {len(j["Actions"])} actions, {len(j["Conditions"])} conditions, {len(j["Expressions"])} expressions, {len(titles)} properties all consistent')
if '--release' in sys.argv[1:]:
    with open(RELEASED, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(now, f, indent=1)
        f.write('\n')
    print('written: test/released_ids.json (commit it with the release)')
