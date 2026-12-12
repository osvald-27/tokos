"""Checks the files in contracts/ against each other.

Run from the repository root:  python3 tools/code-generation/check_contracts.py

1. Every YAML and JSON file parses.
2. Every enum list written inside a schema or in the OpenAPI file equals a list in contracts/enums,
   unless the object next to it has "x-local": true.
3. Every $ref inside openapi.yaml points at something that exists.
4. Job state transitions only mention states that exist.
5. No enum name or code is read by YAML as a boolean (OFF, N and similar must be quoted).
"""
import glob
import json
import sys

import yaml

problems = []


def load_enums():
    enums = {}
    for path in sorted(glob.glob("contracts/enums/*.yaml")):
        doc = yaml.safe_load(open(path, encoding="utf-8"))
        values = doc["values"]
        keys = {"name", "code", "meaning", "owner", "next", "http", "status_after",
                "allowed_in_status", "bit", "writer"}
        for v in values:
            extra = set(v) - keys
            if extra:
                problems.append(f"{path}: {v.get('name')} has unexpected keys {sorted(extra)}")
        for v in values:
            for field in ("name", "code"):
                if field in v and not isinstance(v[field], str):
                    problems.append(f"{path}: {field} {v[field]!r} is not a string, quote it in the YAML")
        if doc.get("wire") == "letter":
            enums[doc["name"]] = {v["code"] for v in values}
        else:
            enums[doc["name"]] = {v["name"] for v in values}
        if doc["name"] == "AckKind":
            enums["AckRejectReason"] = set(doc["reject_reasons"])
        if doc["name"] == "JobState":
            names = {v["name"] for v in values}
            for v in values:
                for nxt in v["next"]:
                    if nxt not in names:
                        problems.append(f"{path}: {v['name']} points at unknown state {nxt}")
    return enums


def walk(node, where, found, local):
    if isinstance(node, dict):
        is_local = bool(node.get("x-local"))
        for key, val in node.items():
            if key == "enum" and isinstance(val, list):
                if not is_local:
                    found.append((where, [x for x in val if x is not None]))
            else:
                walk(val, f"{where}/{key}", found, local)
    elif isinstance(node, list):
        for i, item in enumerate(node):
            walk(item, f"{where}[{i}]", found, local)


def collect_refs(node, refs):
    if isinstance(node, dict):
        for key, val in node.items():
            if key == "$ref" and isinstance(val, str):
                refs.append(val)
            else:
                collect_refs(val, refs)
    elif isinstance(node, list):
        for item in node:
            collect_refs(item, refs)


def main():
    enums = load_enums()
    known = [frozenset(v) for v in enums.values()]
    docs = {}
    for path in sorted(glob.glob("contracts/schemas/*.json")):
        docs[path] = json.load(open(path, encoding="utf-8"))
    api = yaml.safe_load(open("contracts/api/openapi.yaml", encoding="utf-8"))
    docs["contracts/api/openapi.yaml"] = api
    for path, doc in docs.items():
        found = []
        walk(doc, path, found, False)
        for where, values in found:
            if any(not isinstance(x, str) for x in values):
                problems.append(f"{where}: enum has a non string member {values}, quote it")
                continue
            if frozenset(values) not in known:
                problems.append(f"{where}: enum {values} matches no file in contracts/enums")
    refs = []
    collect_refs(api, refs)
    for ref in refs:
        node = api
        for part in ref.lstrip("#/").split("/"):
            if not isinstance(node, dict) or part not in node:
                problems.append(f"openapi.yaml: broken reference {ref}")
                break
            node = node[part]
    try:
        import jsonschema
        for path, doc in docs.items():
            if path.endswith(".json"):
                jsonschema.Draft202012Validator.check_schema(doc)
    except ImportError:
        print("note: jsonschema is not installed, schema syntax was not checked")
    if problems:
        print("\n".join(problems))
        sys.exit(1)
    print(f"contracts ok: {len(enums)} enums, {len(docs)} schema documents, {len(refs)} references")


main()
