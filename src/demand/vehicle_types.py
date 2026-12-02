"""Calibrated microscopic SUMO <vType> definitions and Construct Validity guards."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

PASSENGER_VTYPE_ID = "passenger_krauss"
EV_TIER1_VTYPE_ID = "ev_tier1"
EV_TIER2_VTYPE_ID = "ev_tier2"
PEDESTRIAN_VTYPE_ID = "ped_striping"

PASSENGER_VTYPE_ATTRS: dict[str, str] = {
    "id": PASSENGER_VTYPE_ID,
    "vClass": "passenger",
    "carFollowModel": "Krauss",
    "laneChangeModel": "LC2013",
    "length": "5.0",
    "width": "1.8",
    "minGap": "2.5",
    "accel": "2.6",
    "decel": "4.5",
    "emergencyDecel": "9.0",
    "sigma": "0.5",
    "tau": "1.0",
    "emissionClass": "HBEFA4/PC_petrol_Euro-4",
}

EV_BASE_VTYPE_ATTRS: dict[str, str] = {
    "vClass": "emergency",
    "carFollowModel": "Krauss",
    "laneChangeModel": "LC2013",
    "length": "6.5",
    "width": "2.16",
    "minGap": "2.5",
    "accel": "2.6",
    "decel": "4.5",
    "emergencyDecel": "9.0",
    "speedFactor": "1.5",
    "guiShape": "emergency",
    "emissionClass": "HBEFA4/LCV_diesel_N1-III_Euro-6ab",
}

PEDESTRIAN_VTYPE_ATTRS: dict[str, str] = {
    "id": PEDESTRIAN_VTYPE_ID,
    "vClass": "pedestrian",
    "maxSpeed": "1.25",
    "width": "0.48",
    "length": "0.25",
    "minGap": "0.25",
}


def append_calibrated_vtypes(routes_root: ET.Element) -> None:
    """Append passenger, Tier-1/Tier-2 emergency (NO bluelight), and pedestrian vTypes."""
    ET.SubElement(routes_root, "vType", attrib=dict(PASSENGER_VTYPE_ATTRS))

    ev1 = ET.SubElement(
        routes_root,
        "vType",
        attrib={"id": EV_TIER1_VTYPE_ID, **EV_BASE_VTYPE_ATTRS, "color": "1.0,0.1,0.1"},
    )
    ET.SubElement(ev1, "param", attrib={"key": "criticality_tier", "value": "1"})

    ev2 = ET.SubElement(
        routes_root,
        "vType",
        attrib={"id": EV_TIER2_VTYPE_ID, **EV_BASE_VTYPE_ATTRS, "color": "1.0,0.55,0.0"},
    )
    ET.SubElement(ev2, "param", attrib={"key": "criticality_tier", "value": "2"})

    ET.SubElement(routes_root, "vType", attrib=dict(PEDESTRIAN_VTYPE_ATTRS))


def assert_no_bluelight_in_xml(xml_path: Path | str) -> None:
    """Raise ValueError if any prohibited 'bluelight' device/parameter exists in XML."""
    path = Path(xml_path)
    raw_text = path.read_text(encoding="utf-8")
    if "bluelight" in raw_text.lower():
        raise ValueError(
            f"Construct Validity Violation: prohibited 'bluelight' configuration found in {path}"
        )

    tree = ET.parse(path)
    for elem in tree.iter():
        for k, v in elem.attrib.items():
            if "bluelight" in k.lower() or "bluelight" in v.lower():
                raise ValueError(
                    f"Construct Validity Violation: prohibited attribute {k}='{v}' in {path}"
                )
