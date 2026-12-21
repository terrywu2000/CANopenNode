import csv
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import compare_eds_esi as comparison


class CompareEdsEsiTests(unittest.TestCase):
    def test_real_esi_object_info_values_are_matched_by_name(self):
        eds_objects, eds_subentries = comparison.parse_eds(comparison.DEFAULT_EDS)
        esi_objects, data_types = comparison.parse_esi(comparison.DEFAULT_ESI)
        rows = comparison.build_rows(eds_objects, eds_subentries, esi_objects, data_types)

        self.assertEqual(eds_subentries[0x2010][0xA]["parametername"], "Input Status")
        self.assertEqual(eds_subentries[0x2010][0x10]["parametername"], "Dout2 Function")
        self.assertEqual(rows[(0x2010, 0x10)]["eds_sub_name"], "Dout2 Function")
        self.assertEqual(rows[(0x2010, 0)]["esi_decoded_value"], "39")
        self.assertEqual(rows[(0x2010, 1)]["esi_decoded_value"], "65535")
        self.assertIn("Object/Info/SubItem/Info/DefaultData", rows[(0x2010, 1)]["esi_evidence"])
        self.assertEqual(rows[(0x3011, 2)]["esi_raw_value"], "1")
        self.assertEqual(rows[(0x3011, 2)]["esi_value_status"], "DefaultData未解析")
        self.assertEqual(rows[(0x6083, None)]["esi_min_data"], "00000000")
        self.assertEqual(comparison.default_comparison(rows[(0x6083, None)]), "不同")

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "comparison.csv"
            comparison.write_csv(path, rows)
            with path.open(encoding="utf-8-sig", newline="") as stream:
                written = list(csv.DictReader(stream))
            keys = [
                (int(row["Index"], 16), int(row["Subindex"]) if row["Subindex"] else -1)
                for row in written
            ]
            self.assertEqual(keys, sorted(keys))
            self.assertEqual(sum(bool(row["ESI默认值原始(DefaultData)"]) for row in written), 525)

    def test_subitem_matching_does_not_depend_on_order_and_rejects_unknown(self):
        datatype = ET.fromstring(
            """<DataType><Name>RECORD</Name>
               <SubItem><SubIdx>1</SubIdx><Name>A</Name><Type>UINT</Type></SubItem>
               <SubItem><SubIdx>3</SubIdx><Name>B</Name><Type>UINT</Type></SubItem>
               </DataType>"""
        )
        obj = ET.fromstring(
            """<Object><Index>#x2000</Index><Type>RECORD</Type><Info>
               <SubItem><Name>B</Name><Info><DefaultData>0200</DefaultData></Info></SubItem>
               <SubItem><Name>A</Name><Info><DefaultData>0100</DefaultData></Info></SubItem>
               </Info></Object>"""
        )
        entries = comparison.parse_esi_subentries(obj, {"RECORD": datatype})
        self.assertIsNotNone(entries)
        self.assertEqual(entries[1]["values"][0]["value"], "0100")
        self.assertEqual(entries[3]["values"][0]["value"], "0200")
        obj.find("./Info/SubItem/Name").text = "Unknown"
        with self.assertRaisesRegex(ValueError, "Cannot uniquely match"):
            comparison.parse_esi_subentries(obj, {"RECORD": datatype})

    def test_default_value_and_value_are_not_conflated(self):
        row = comparison.empty_row()
        row.update(eds_exists=True, esi_exists=True, eds_value="16")
        values = [
            {"field": "DefaultValue", "value": "#x10", "source": "Object/Info/DefaultValue"},
            {"field": "Value", "value": "99", "source": "Object/Info/Value"},
        ]
        comparison.apply_esi_values(row, values, "UINT")
        self.assertEqual(row["esi_value_text"], "99")
        self.assertEqual(row["esi_decoded_value"], "16")
        self.assertEqual(comparison.default_comparison(row), "相同")

        values.append({"field": "DefaultData", "value": "1100", "source": "Object/Info/DefaultData"})
        comparison.apply_esi_values(row, values, "UINT")
        self.assertEqual(row["esi_value_status"], "DefaultData与DefaultValue冲突")
        self.assertEqual(comparison.default_comparison(row), "ESI默认值缺失或无法比较")

    def test_conflicting_sources_and_invalid_default_data_are_not_compared(self):
        row = comparison.empty_row()
        row.update(eds_exists=True, esi_exists=True, eds_value="1")
        values = [
            {"field": "DefaultData", "value": "0100", "source": "DataType/SubItem/Info/DefaultData"},
            {"field": "DefaultData", "value": "0200", "source": "Object/Info/SubItem/Info/DefaultData"},
        ]
        comparison.apply_esi_values(row, values, "UINT")
        self.assertEqual(row["esi_value_status"], "同类默认值冲突")
        self.assertEqual(comparison.default_comparison(row), "ESI默认值缺失或无法比较")
        comparison.apply_esi_values(row, [dict(values[0], value="1")], "UINT")
        self.assertEqual(row["esi_value_status"], "DefaultData未解析")
        self.assertEqual(comparison.default_comparison(row), "ESI默认值缺失或无法比较")


if __name__ == "__main__":
    unittest.main()
