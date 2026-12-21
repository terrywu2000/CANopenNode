#!/usr/bin/env python3
"""Compare a CANopen EDS object dictionary with an EtherCAT ESI XML dictionary."""

from __future__ import annotations

import argparse
import csv
import json
import re
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
from typing import TypedDict


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_EDS = SCRIPT_DIR / "Kinco_FD_20250417_V1.2.eds"
DEFAULT_ESI = SCRIPT_DIR / "Kinco_FD_RX.xml"
DEFAULT_OUTPUT = SCRIPT_DIR / "Kinco_FD_EDS_ESI_OD_Comparison.csv"

CSV_FIELDS = [
    "Index",
    "EDS对象名称",
    "ESI对象名称",
    "Subindex",
    "EDS子名称",
    "ESI子名称",
    "EDS中存在此项",
    "ESI XML中存在此项",
    "EDS默认值(DefaultValue)",
    "ESI默认值原始(DefaultData)",
    "ESI默认值数值解析(DefaultData小端)",
    "ESI默认值文本(DefaultValue)",
    "ESI值文本(Value，非默认值)",
    "ESI最小值原始(MinData)",
    "ESI最大值原始(MaxData)",
    "ESI值字段及来源(JSON)",
    "ESI默认值解析状态",
    "默认值比较结果",
    "EDS数据类型",
    "ESI数据类型",
    "EDS访问属性",
    "ESI访问属性",
]

INTEGER_WIDTHS = {
    "SINT": 1,
    "USINT": 1,
    "INT": 2,
    "UINT": 2,
    "DINT": 4,
    "UDINT": 4,
    "LINT": 8,
    "ULINT": 8,
}


class EsiEntry(TypedDict):
    name: str
    type: str
    access: str
    values: list[dict[str, str]]
    type_note: str


def local_name(tag: str) -> str:
    """Return an XML tag's local name, ignoring any namespace."""
    return tag.rsplit("}", 1)[-1]


def child_text(element: ET.Element | None, name: str, default: str = "") -> str:
    if element is None:
        return default
    child = next((item for item in element if local_name(item.tag) == name), None)
    if child is None or child.text is None:
        return default
    return child.text.strip()


def parse_eds(path: Path) -> tuple[dict[int, dict[str, str]], dict[int, dict[int, dict[str, str]]]]:
    text = path.read_text(encoding="utf-8-sig")
    sections: dict[str, dict[str, str]] = {}
    matches = list(re.finditer(r"^\[([^]]+)\]\s*$", text, re.MULTILINE))

    for position, match in enumerate(matches):
        end = matches[position + 1].start() if position + 1 < len(matches) else len(text)
        values: dict[str, str] = {}
        for line in text[match.end() : end].splitlines():
            line = line.strip()
            if line and not line.startswith(";") and "=" in line:
                key, value = line.split("=", 1)
                values[key.strip().lower()] = value.strip()

        section_name = match.group(1).lower()
        if section_name in sections:
            raise ValueError(f"Duplicate EDS section: [{match.group(1)}]")
        sections[section_name] = values

    objects = {
        int(name, 16): values
        for name, values in sections.items()
        if re.fullmatch(r"[0-9a-f]{4}", name)
    }
    subentries: dict[int, dict[int, dict[str, str]]] = defaultdict(dict)
    for name, values in sections.items():
        match = re.fullmatch(r"([0-9a-f]{4})sub([0-9a-f]{1,2})", name)
        if not match:
            continue
        index = int(match.group(1), 16)
        subindex = int(match.group(2), 16)
        if index not in objects:
            raise ValueError(f"EDS subindex section [{name}] has no parent object section")
        if subindex in subentries[index]:
            raise ValueError(f"Duplicate EDS subindex section: [{name}]")
        subentries[index][subindex] = values

    return objects, dict(subentries)


def esi_access(element: ET.Element) -> str:
    flags = next((item for item in element if local_name(item.tag) == "Flags"), None)
    return child_text(flags, "Access")


VALUE_FIELDS = ("DefaultData", "DefaultValue", "Value", "MinData", "MaxData")


def value_fields(element: ET.Element, source: str) -> list[dict[str, str]]:
    result = []
    info = next((child for child in element if local_name(child.tag) == "Info"), None)
    for container, suffix in ((element, ""), (info, "/Info")):
        if container is None:
            continue
        for field in container:
            if local_name(field.tag) in VALUE_FIELDS:
                result.append(
                    {
                        "source": source + suffix + "/" + local_name(field.tag),
                        "field": local_name(field.tag),
                        "value": (field.text or "").strip(),
                    }
                )
    return result


def object_info_subitems(obj: ET.Element) -> list[ET.Element]:
    info = next((child for child in obj if local_name(child.tag) == "Info"), None)
    if info is None:
        return []
    return [child for child in info if local_name(child.tag) == "SubItem"]


def parse_esi_subentries(
    obj: ET.Element, data_types: dict[str, ET.Element]
) -> dict[int, EsiEntry] | None:
    type_name = child_text(obj, "Type")
    data_type = data_types.get(type_name)
    subitems = (
        [item for item in data_type if local_name(item.tag) == "SubItem"]
        if data_type is not None
        else []
    )
    entries: dict[int, EsiEntry] = {}

    for item in subitems:
        first_subindex = int(child_text(item, "SubIdx"))
        item_name = child_text(item, "Name")
        item_type = child_text(item, "Type")
        item_data_type = data_types.get(item_type)
        array_info = (
            next((child for child in item_data_type if local_name(child.tag) == "ArrayInfo"), None)
            if item_data_type is not None
            else None
        )
        access = esi_access(item) or esi_access(obj)

        if array_info is not None:
            element_count = int(child_text(array_info, "Elements"))
            element_type = child_text(item_data_type, "BaseType") or item_type
            # A SubItem's SubIdx is the first OD subindex; array elements follow consecutively.
            for offset in range(element_count):
                subindex = first_subindex + offset
                if subindex in entries:
                    raise ValueError(f"Duplicate ESI subindex {subindex} in {child_text(obj, 'Index')}")
                entries[subindex] = {
                    "name": item_name,
                    "type": element_type,
                    "values": value_fields(item, "DataType/SubItem") if element_count == 1 else [],
                    "access": access,
                    "type_note": "",
                }
        else:
            if first_subindex in entries:
                raise ValueError(f"Duplicate ESI subindex {first_subindex} in {child_text(obj, 'Index')}")
            entries[first_subindex] = {
                "name": item_name,
                "type": item_type,
                "values": value_fields(item, "DataType/SubItem"),
                "access": access,
                "type_note": "",
            }

    info_subitems = object_info_subitems(obj)
    if info_subitems:
        by_name: dict[str, list[int]] = defaultdict(list)
        for subindex, entry in entries.items():
            by_name[entry["name"]].append(subindex)
        for item in info_subitems:
            name = child_text(item, "Name")
            matches = by_name.get(name, [])
            explicit = child_text(item, "SubIdx")
            zero_name = re.fullmatch(r"SubIndex\s+0+", name, re.IGNORECASE)
            if explicit:
                subindex = int(explicit, 0)
            elif len(matches) == 1:
                subindex = matches[0]
            elif zero_name:
                subindex = 0
            else:
                raise ValueError(
                    f"Cannot uniquely match ESI {child_text(obj, 'Index')} "
                    f"Info/SubItem {name!r} to a datatype subindex"
                )
            if subindex not in entries:
                if not zero_name:
                    raise ValueError(
                        f"ESI {child_text(obj, 'Index')} Info/SubItem {name!r} "
                        f"references undefined subindex {subindex}"
                    )
                entries[subindex] = {
                    "name": name,
                    "type": "USINT",
                    "access": esi_access(obj),
                    "values": [],
                    "type_note": "SubIndex 000 type inferred as USINT",
                }
            entries[subindex]["values"].extend(value_fields(item, "Object/Info/SubItem"))

    if subitems or info_subitems:
        return entries

    # Handle an object that directly references an ESI array data type.
    if data_type is None:
        return None
    array_info = next((child for child in data_type if local_name(child.tag) == "ArrayInfo"), None)
    if array_info is None:
        return None

    element_count = int(child_text(array_info, "Elements"))
    element_type = child_text(data_type, "BaseType") or type_name
    entries[0] = {
        "name": "Highest_sub_index_supported",
        "type": "USINT",
        "values": [],
        "access": esi_access(obj),
        "type_note": "",
    }
    for subindex in range(1, element_count + 1):
        entries[subindex] = {
            "name": "Elements",
            "type": element_type,
            "values": [],
            "access": esi_access(obj),
            "type_note": "",
        }
    return entries


def parse_esi(path: Path) -> tuple[dict[int, ET.Element], dict[str, ET.Element]]:
    root = ET.parse(path).getroot()
    objects_node = next(item for item in root.iter() if local_name(item.tag) == "Objects")
    data_types_node = next(item for item in root.iter() if local_name(item.tag) == "DataTypes")

    data_types: dict[str, ET.Element] = {}
    for item in data_types_node:
        if local_name(item.tag) != "DataType":
            continue
        name = child_text(item, "Name")
        if name in data_types:
            raise ValueError(f"Duplicate ESI data type: {name}")
        if name:
            data_types[name] = item

    objects: dict[int, ET.Element] = {}
    for obj in objects_node:
        if local_name(obj.tag) != "Object":
            continue
        raw_index = child_text(obj, "Index")
        if not re.fullmatch(r"#x[0-9a-fA-F]+", raw_index):
            raise ValueError(f"Unexpected ESI Index: {raw_index!r}")
        index = int(raw_index[2:], 16)
        if index in objects:
            raise ValueError(f"Duplicate ESI object index: {raw_index}")
        objects[index] = obj
    return objects, data_types


def decode_esi_integer(raw_value: str, type_name: str) -> str:
    type_name = type_name.upper()
    width = INTEGER_WIDTHS.get(type_name)
    if not raw_value or width is None:
        return ""
    try:
        data = bytes.fromhex(raw_value)
    except ValueError:
        return ""
    if len(data) < width or any(byte != 0 for byte in data[width:]):
        return ""
    signed = type_name in {"SINT", "INT", "DINT", "LINT"}
    return str(int.from_bytes(data[:width], byteorder="little", signed=signed))


def parse_numeric_default(value: str) -> int | None:
    value = value.strip()
    if not value:
        return None
    try:
        if value.lower().startswith("#x"):
            return int(value[2:], 16)
        return int(value, 0)
    except ValueError:
        try:
            return int(value, 10)
        except ValueError:
            return None


def apply_esi_values(
    row: dict[str, str | bool],
    values: list[dict[str, str]],
    type_name: str,
    type_note: str = "",
) -> None:
    row["esi_evidence"] = json.dumps(values, ensure_ascii=False) if values else ""
    row["esi_decoded_value"] = ""
    for field, key in (
        ("DefaultData", "esi_raw_value"),
        ("DefaultValue", "esi_default_text"),
        ("Value", "esi_value_text"),
        ("MinData", "esi_min_data"),
        ("MaxData", "esi_max_data"),
    ):
        candidates = [v["value"] for v in values if v["field"] == field]
        row[key] = " | ".join(dict.fromkeys(candidates))

    raw = str(row["esi_raw_value"])
    text = str(row["esi_default_text"])
    data_candidates = {v["value"] for v in values if v["field"] == "DefaultData"}
    text_candidates = {v["value"] for v in values if v["field"] == "DefaultValue"}
    if len(data_candidates) > 1 or len(text_candidates) > 1:
        status = "同类默认值冲突"
    elif raw:
        decoded = decode_esi_integer(raw, type_name)
        row["esi_decoded_value"] = decoded
        if not decoded:
            status = "DefaultData未解析"
        elif text and (numeric := parse_numeric_default(text)) is None:
            status = "DefaultValue未解析"
        elif text and numeric != int(decoded):
            status = "DefaultData与DefaultValue冲突"
        else:
            status = "DefaultData已解析"
    elif text:
        numeric = parse_numeric_default(text)
        if numeric is None:
            status = "DefaultValue未解析"
        else:
            row["esi_decoded_value"] = str(numeric)
            status = "DefaultValue已解析"
    else:
        status = "未提供默认值"
    row["esi_value_status"] = status + (f"；{type_note}" if type_note else "")
    row["esi_default_comparable"] = status in {"DefaultData已解析", "DefaultValue已解析"}


def default_comparison(row: dict[str, str | bool]) -> str:
    if not row["eds_exists"] or not row["esi_exists"]:
        return "单方缺少条目"
    eds_value = str(row["eds_value"])
    if not eds_value:
        return "EDS未提供默认值"
    if not row["esi_default_comparable"]:
        return "ESI默认值缺失或无法比较"
    eds_number = parse_numeric_default(eds_value)
    if eds_number is None:
        return "EDS默认值非数值或无法解析"
    return "相同" if eds_number == int(str(row["esi_decoded_value"])) else "不同"


def empty_row() -> dict[str, str | bool]:
    return {
        "eds_object_name": "",
        "esi_object_name": "",
        "eds_sub_name": "",
        "esi_sub_name": "",
        "eds_exists": False,
        "esi_exists": False,
        "eds_value": "",
        "esi_raw_value": "",
        "esi_decoded_value": "",
        "esi_default_text": "",
        "esi_value_text": "",
        "esi_min_data": "",
        "esi_max_data": "",
        "esi_evidence": "",
        "esi_value_status": "",
        "esi_default_comparable": False,
        "eds_type": "",
        "esi_type": "",
        "eds_access": "",
        "esi_access": "",
    }


def build_rows(
    eds_objects: dict[int, dict[str, str]],
    eds_subentries: dict[int, dict[int, dict[str, str]]],
    esi_objects: dict[int, ET.Element],
    data_types: dict[str, ET.Element],
) -> dict[tuple[int, int | None], dict[str, str | bool]]:
    rows: dict[tuple[int, int | None], dict[str, str | bool]] = {}

    for index, object_data in eds_objects.items():
        subentries = eds_subentries.get(index) or {None: object_data}
        for subindex, entry_data in subentries.items():
            row = rows.setdefault((index, subindex), empty_row())
            row.update(
                eds_object_name=object_data.get("parametername", ""),
                eds_sub_name=entry_data.get("parametername", "") if subindex is not None else "",
                eds_exists=True,
                eds_value=entry_data.get("defaultvalue", ""),
                eds_type=entry_data.get("datatype", ""),
                eds_access=entry_data.get("accesstype", ""),
            )

    for index, obj in esi_objects.items():
        object_name = child_text(obj, "Name")
        object_type = child_text(obj, "Type")
        subentries = parse_esi_subentries(obj, data_types)

        if not subentries:
            row = rows.setdefault((index, None), empty_row())
            row.update(
                esi_object_name=object_name,
                esi_exists=True,
                esi_type=object_type,
                esi_access=esi_access(obj),
            )
            apply_esi_values(row, value_fields(obj, "Object"), object_type)
            continue

        for subindex, entry in subentries.items():
            row = rows.setdefault((index, subindex), empty_row())
            row.update(
                esi_object_name=object_name,
                esi_sub_name=entry["name"],
                esi_exists=True,
                esi_type=entry["type"],
                esi_access=entry["access"],
            )
            apply_esi_values(row, entry["values"], entry["type"], entry["type_note"])

    # Show each source's object name even when that source lacks the particular subindex.
    for (index, _), row in rows.items():
        if index in eds_objects:
            row["eds_object_name"] = eds_objects[index].get("parametername", "")
        if index in esi_objects:
            row["esi_object_name"] = child_text(esi_objects[index], "Name")
    return rows


def write_csv(path: Path, rows: dict[tuple[int, int | None], dict[str, str | bool]]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(CSV_FIELDS)
        for (index, subindex), row in sorted(
            rows.items(), key=lambda item: (item[0][0], -1 if item[0][1] is None else item[0][1])
        ):
            writer.writerow(
                [
                    f"0x{index:04X}",
                    row["eds_object_name"],
                    row["esi_object_name"],
                    "" if subindex is None else subindex,
                    row["eds_sub_name"],
                    row["esi_sub_name"],
                    "是" if row["eds_exists"] else "否",
                    "是" if row["esi_exists"] else "否",
                    row["eds_value"],
                    row["esi_raw_value"],
                    row["esi_decoded_value"],
                    row["esi_default_text"],
                    row["esi_value_text"],
                    row["esi_min_data"],
                    row["esi_max_data"],
                    row["esi_evidence"],
                    row["esi_value_status"],
                    default_comparison(row),
                    row["eds_type"],
                    row["esi_type"],
                    row["eds_access"],
                    row["esi_access"],
                ]
            )


def report_summary(
    output: Path,
    rows: dict[tuple[int, int | None], dict[str, str | bool]],
    eds_objects: dict[int, dict[str, str]],
    eds_subentries: dict[int, dict[int, dict[str, str]]],
    esi_objects: dict[int, ET.Element],
    data_types: dict[str, ET.Element],
) -> None:
    eds_indexes = set(eds_objects)
    esi_indexes = set(esi_objects)
    eds_entries = {
        (index, subindex)
        for index in eds_indexes
        for subindex in (eds_subentries.get(index) or {None: None})
    }
    esi_entries = set()
    for index, obj in esi_objects.items():
        subentries = parse_esi_subentries(obj, data_types)
        esi_entries.update(
            (index, subindex) for subindex in (subentries or {None: None})
        )

    compared_values = []
    for (index, subindex), row in rows.items():
        eds_value = parse_numeric_default(str(row["eds_value"]))
        esi_value = parse_numeric_default(str(row["esi_decoded_value"]))
        if row["esi_default_comparable"] and eds_value is not None and esi_value is not None:
            compared_values.append((index, subindex, eds_value, esi_value))

    mismatches = [item for item in compared_values if item[2] != item[3]]
    print(f"CSV written: {output}")
    print(
        "Object indexes: "
        f"EDS={len(eds_indexes)}, ESI={len(esi_indexes)}, "
        f"common={len(eds_indexes & esi_indexes)}, "
        f"EDS-only={len(eds_indexes - esi_indexes)}, "
        f"ESI-only={len(esi_indexes - eds_indexes)}"
    )
    print(
        "Index/subindex entries: "
        f"EDS={len(eds_entries)}, ESI={len(esi_entries)}, "
        f"common={len(eds_entries & esi_entries)}, "
        f"EDS-only={len(eds_entries - esi_entries)}, "
        f"ESI-only={len(esi_entries - eds_entries)}"
    )
    print(
        f"Comparable numeric defaults: {len(compared_values)}; "
        f"different values: {len(mismatches)}"
    )
    for index, subindex, eds_value, esi_value in sorted(
        mismatches, key=lambda item: (item[0], -1 if item[1] is None else item[1])
    ):
        suffix = "" if subindex is None else f":{subindex}"
        print(f"  0x{index:04X}{suffix}: EDS={eds_value}, ESI={esi_value}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compare a CANopen EDS dictionary with an EtherCAT ESI XML dictionary."
    )
    parser.add_argument(
        "--eds",
        type=Path,
        default=DEFAULT_EDS,
        help=f"EDS input file (default: {DEFAULT_EDS.name} beside this script)",
    )
    parser.add_argument(
        "--esi",
        type=Path,
        default=DEFAULT_ESI,
        help=f"ESI XML input file (default: {DEFAULT_ESI.name} beside this script)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=f"CSV output file (default: {DEFAULT_OUTPUT.name} beside this script)",
    )
    args = parser.parse_args()

    for input_path in (args.eds, args.esi):
        if not input_path.is_file():
            parser.error(f"Input file not found: {input_path}")
        if args.output.resolve() == input_path.resolve():
            parser.error(f"Output must not overwrite an input file: {input_path}")

    eds_objects, eds_subentries = parse_eds(args.eds)
    esi_objects, data_types = parse_esi(args.esi)
    rows = build_rows(eds_objects, eds_subentries, esi_objects, data_types)
    write_csv(args.output, rows)
    report_summary(args.output, rows, eds_objects, eds_subentries, esi_objects, data_types)


if __name__ == "__main__":
    main()
