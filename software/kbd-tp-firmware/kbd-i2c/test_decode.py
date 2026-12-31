import json
from pathlib import Path
import struct
import unittest
import decode

HERE = Path(__file__).resolve().parent
MAP = json.loads((HERE / "keymap.json").read_text())


def fixture(indices, fn=0, scans=123):
    b = bytearray(decode.SIZE)
    struct.pack_into("<3I", b, 0, decode.MAGIC, 2*scans, scans)
    raw = [0]*18
    for i in indices:
        k = MAP["keys"][i]
        if k["column_index"] != 255:
            raw[k["column_index"]] |= 1 << k["row_bit"]
    struct.pack_into("<18I", b, 12, *raw)
    struct.pack_into("<2I", b, 84, fn, len(indices))
    b[92:108] = bytes(indices[:16] + [255] * max(0,16-len(indices)))
    for i in indices:
        b[108+i] = 1
    struct.pack_into("<I", b, 216, 2*scans)
    return b


class DecoderTests(unittest.TestCase):
    def test_all_105_individually(self):
        for i in range(105):
            data = fixture([i], fn=int(MAP["keys"][i]["column_index"] == 255))
            state = decode.decode(data)
            self.assertTrue(state["stable"])
            self.assertEqual([k["index"] for k in state["pressed"]], [i])
            self.assertEqual([k["index"] for k in state["ever_pressed"]], [i])
            self.assertTrue(all(x["mapped"] for x in state["raw_down"]))

    def test_mdw_and_raw_roundtrip(self):
        data = fixture([0,66,67,70], fn=1)
        words = struct.unpack("<55I", data)
        lines = ["Open On-Chip Debugger: log ignored"]
        for i in range(0,55,4):
            lines.append(f"0x{decode.BASE + i*4:08x}: " + " ".join(f"{x:08x}" for x in words[i:i+4]))
        self.assertEqual(decode.parse_words("\n".join(lines)), data)
        self.assertEqual(decode.parse_words(" ".join(f"0x{x:08x}" for x in words)), data)

    def test_capacity(self):
        state = decode.decode(fixture(list(range(105)), fn=1))
        self.assertEqual(len(state["pressed"]), 16)
        self.assertEqual(state["pressed_count"], 105)
        self.assertEqual(len(state["ever_pressed"]), 105)

    def test_torn(self):
        data = fixture([])
        struct.pack_into("<I", data, 4, 247)
        self.assertFalse(decode.decode(data)["stable"])

    def test_empty(self):
        state = decode.decode(fixture([]))
        self.assertEqual(state["pressed"], [])
        self.assertEqual(state["ever_pressed"], [])

    def test_special_mapping(self):
        logical_fn = [k for k in MAP["keys"] if k["key"] == "MODIFIERKEY_FN"][0]
        physical_fn = [k for k in MAP["keys"] if k["column_index"] == 255][0]
        self.assertEqual(logical_fn["fpc"], [19,28])
        self.assertEqual(physical_fn["key"], "MODIFIERKEY_LEFT_CTRL")
        space = [k for k in MAP["keys"] if k["key"] == "KEY_SPACE"][0]
        self.assertEqual(space["fpc"], [14,35])

    def test_invalid(self):
        for text in ("", "12345678", "0x20000000: 4b425444", "not hex"):
            with self.assertRaises(ValueError):
                decode.parse_words(text)
        with self.assertRaises(ValueError):
            decode.decode(bytes(220))
        with self.assertRaises(ValueError):
            decode.decode(bytes(12))


if __name__ == "__main__":
    unittest.main()
