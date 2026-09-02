#!/usr/bin/env python3

import copy
import xml.etree.ElementTree as ET
from pathlib import Path


OSM_OBJECT_TAGS = ("node", "way", "relation")
SEMANTIC_ID_TAG_RULES = {
    "traffic_light_id": "relation",
}


def collect_ids(root):
    ids = {tag: set() for tag in OSM_OBJECT_TAGS}

    for elem in root:
        if elem.tag in ids and "id" in elem.attrib:
            ids[elem.tag].add(int(elem.attrib["id"]))

    return ids


def count_elements(root):
    return {tag: len(root.findall(tag)) for tag in OSM_OBJECT_TAGS}


def get_max_abs_id(*roots):
    max_id = 0

    for root in roots:
        for elem in root:
            if elem.tag in OSM_OBJECT_TAGS and "id" in elem.attrib:
                max_id = max(max_id, abs(int(elem.attrib["id"])))

    return max_id


def build_id_maps(root, offset):
    id_maps = {tag: {} for tag in OSM_OBJECT_TAGS}

    for elem in root:
        if elem.tag in id_maps and "id" in elem.attrib:
            old_id = int(elem.attrib["id"])
            id_maps[elem.tag][old_id] = old_id + offset

    return id_maps


def get_tag_map(element):
    return {
        tag.attrib.get("k", ""): tag.attrib.get("v", "")
        for tag in element.findall("tag")
        if "k" in tag.attrib and "v" in tag.attrib
    }


def set_tag_value(element, key, value):
    for tag in element.findall("tag"):
        if tag.attrib.get("k") == key:
            tag.set("v", str(value))
            return

    tag = ET.SubElement(element, "tag")
    tag.set("k", key)
    tag.set("v", str(value))


def apply_id_offset(root, offset):
    id_maps = build_id_maps(root, offset)

    for elem in root:
        if elem.tag in id_maps and "id" in elem.attrib:
            old_id = int(elem.attrib["id"])
            elem.attrib["id"] = str(id_maps[elem.tag][old_id])

    for way in root.findall("way"):
        for nd in way.findall("nd"):
            old_ref = int(nd.attrib["ref"])
            if old_ref not in id_maps["node"]:
                raise ValueError(
                    f"Way {way.attrib.get('id')} references missing node {old_ref}"
                )
            nd.attrib["ref"] = str(id_maps["node"][old_ref])

    for relation in root.findall("relation"):
        for member in relation.findall("member"):
            member_type = member.attrib.get("type")
            old_ref = int(member.attrib["ref"])

            if member_type in id_maps:
                if old_ref not in id_maps[member_type]:
                    raise ValueError(
                        f"Relation {relation.attrib.get('id')} references missing "
                        f"{member_type} {old_ref}"
                    )
                member.attrib["ref"] = str(id_maps[member_type][old_ref])

    return root, id_maps


def rewrite_semantic_id_tags(root, id_maps):
    rewritten_tags = []

    for elem in root:
        tags = get_tag_map(elem)
        for tag_key, target_type in SEMANTIC_ID_TAG_RULES.items():
            tag_value = tags.get(tag_key)
            if tag_value is None:
                continue

            try:
                old_id = int(tag_value)
            except ValueError:
                continue

            if old_id not in id_maps[target_type]:
                raise ValueError(
                    f"Element {elem.tag} {elem.attrib.get('id')} has {tag_key}={old_id}, "
                    f"but imported map does not contain that {target_type}."
                )

            new_id = id_maps[target_type][old_id]
            set_tag_value(elem, tag_key, str(new_id))
            rewritten_tags.append(
                {
                    "element_type": elem.tag,
                    "element_id": elem.attrib.get("id", ""),
                    "tag_key": tag_key,
                    "old_value": str(old_id),
                    "new_value": str(new_id),
                }
            )

    return rewritten_tags


def check_duplicate_ids(root):
    seen = {tag: set() for tag in OSM_OBJECT_TAGS}
    duplicates = {tag: set() for tag in OSM_OBJECT_TAGS}

    for elem in root:
        if elem.tag in seen and "id" in elem.attrib:
            elem_id = int(elem.attrib["id"])
            if elem_id in seen[elem.tag]:
                duplicates[elem.tag].add(elem_id)
            seen[elem.tag].add(elem_id)

    return duplicates


def check_missing_references(root):
    ids = collect_ids(root)
    missing = []

    for way in root.findall("way"):
        way_id = way.attrib.get("id")
        for nd in way.findall("nd"):
            ref = int(nd.attrib["ref"])
            if ref not in ids["node"]:
                missing.append(
                    {
                        "owner_type": "way",
                        "owner_id": way_id,
                        "ref_type": "node",
                        "ref_id": ref,
                    }
                )

    for relation in root.findall("relation"):
        relation_id = relation.attrib.get("id")
        for member in relation.findall("member"):
            member_type = member.attrib.get("type")
            ref = int(member.attrib["ref"])
            if member_type in ids and ref not in ids[member_type]:
                missing.append(
                    {
                        "owner_type": "relation",
                        "owner_id": relation_id,
                        "ref_type": member_type,
                        "ref_id": ref,
                    }
                )

    return missing


def check_semantic_reference_integrity(root, only_way_ids=None):
    ids = collect_ids(root)
    issues = []
    only_way_ids = None if only_way_ids is None else set(only_way_ids)

    for way in root.findall("way"):
        if only_way_ids is not None and way.attrib.get("id") not in only_way_ids:
            continue
        tags = get_tag_map(way)
        traffic_light_id = tags.get("traffic_light_id")
        if traffic_light_id is None:
            continue

        try:
            relation_id = int(traffic_light_id)
        except ValueError:
            issues.append(
                {
                    "element_type": "way",
                    "element_id": way.attrib.get("id", ""),
                    "tag_key": "traffic_light_id",
                    "tag_value": traffic_light_id,
                    "issue": "non_integer_value",
                }
            )
            continue

        if relation_id not in ids["relation"]:
            issues.append(
                {
                    "element_type": "way",
                    "element_id": way.attrib.get("id", ""),
                    "tag_key": "traffic_light_id",
                    "tag_value": traffic_light_id,
                    "issue": "missing_relation",
                }
            )
            continue

        relation = None
        for candidate in root.findall("relation"):
            if candidate.attrib.get("id") == traffic_light_id:
                relation = candidate
                break

        if relation is None:
            continue

        relation_tags = get_tag_map(relation)
        if relation_tags.get("type") != "regulatory_element" or relation_tags.get(
            "subtype"
        ) != "traffic_light":
            issues.append(
                {
                    "element_type": "way",
                    "element_id": way.attrib.get("id", ""),
                    "tag_key": "traffic_light_id",
                    "tag_value": traffic_light_id,
                    "issue": "wrong_relation_type",
                }
            )

    return issues


def snapshot_top_level_elements(root):
    def normalize_xml(element):
        cloned = copy.deepcopy(element)
        for node in cloned.iter():
            node.tail = None
        return ET.tostring(cloned, encoding="unicode")

    return [
        normalize_xml(element)
        for element in root
        if element.tag in OSM_OBJECT_TAGS
    ]


def merge_osm(base_osm_path, add_osm_path, output_osm_path, offset=None):
    base_osm_path = Path(base_osm_path)
    add_osm_path = Path(add_osm_path)
    output_osm_path = Path(output_osm_path)

    if not base_osm_path.is_file():
        raise FileNotFoundError(f"Base OSM file not found: {base_osm_path}")
    if not add_osm_path.is_file():
        raise FileNotFoundError(f"OSM file to add not found: {add_osm_path}")

    base_tree = ET.parse(base_osm_path)
    base_root = base_tree.getroot()
    add_tree = ET.parse(add_osm_path)
    add_root = add_tree.getroot()
    base_snapshot = snapshot_top_level_elements(base_root)

    base_counts = count_elements(base_root)
    add_counts_before = count_elements(add_root)

    if offset is None:
        max_id = get_max_abs_id(base_root, add_root)
        offset = ((max_id // 1_000_000) + 1) * 1_000_000

    if offset == 0:
        raise ValueError("Offset cannot be 0.")

    add_root, id_maps = apply_id_offset(add_root, offset)
    rewritten_semantic_tags = rewrite_semantic_id_tags(add_root, id_maps)
    imported_way_ids = [
        element.attrib["id"]
        for element in add_root.findall("way")
        if "id" in element.attrib
    ]

    for elem in add_root:
        if elem.tag in OSM_OBJECT_TAGS:
            base_root.append(copy.deepcopy(elem))

    duplicates = check_duplicate_ids(base_root)
    missing_refs = check_missing_references(base_root)
    semantic_issues = check_semantic_reference_integrity(
        base_root,
        only_way_ids=imported_way_ids,
    )

    if any(duplicates[tag] for tag in duplicates):
        raise ValueError(f"Duplicate IDs found after merge: {duplicates}")
    if missing_refs:
        raise ValueError(f"Missing references found after merge: {missing_refs[:20]}")
    if semantic_issues:
        raise ValueError(
            "Semantic reference issues found after merge: "
            f"{semantic_issues[:20]}"
        )

    current_base_snapshot = snapshot_top_level_elements(base_root)[: len(base_snapshot)]
    if current_base_snapshot != base_snapshot:
        raise ValueError(
            "Base map was modified during merge. Imported data must not rewrite "
            "or alter any existing base-map elements."
        )

    try:
        ET.indent(base_tree, space="  ", level=0)
    except AttributeError:
        pass

    output_osm_path.parent.mkdir(parents=True, exist_ok=True)
    base_tree.write(output_osm_path, encoding="UTF-8", xml_declaration=True)

    merged_counts = count_elements(base_root)

    return {
        "base_counts": base_counts,
        "add_counts": add_counts_before,
        "merged_counts": merged_counts,
        "offset": offset,
        "duplicates": duplicates,
        "missing_references": missing_refs,
        "rewritten_semantic_tags": rewritten_semantic_tags,
        "semantic_issues": semantic_issues,
        "base_map_unchanged": True,
        "output_path": str(output_osm_path),
    }
