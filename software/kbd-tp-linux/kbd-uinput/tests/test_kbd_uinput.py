import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import kbd_uinput as k

C = k.CODES
def block(keys=(), seq=0, flags=None, ver=1, count=105):
    bm = 0
    for i in keys: bm |= 1 << i
    b = bytearray(k.REG_SIZE)
    b[0], b[1], b[2], b[3] = 0x4B, 0x42, ver, seq
    b[4] = (1 if k.FN_INDEX in keys else 0) if flags is None else flags
    b[5:19] = bm.to_bytes(14, "little")
    b[0x15], b[0x16] = count, 5
    x = 0
    for v in b[:0x17]: x ^= v
    b[0x17] = x
    return bytes(b)

class Dev:
    def __init__(self, seq): self.seq = list(seq)
    def read_block(self):
        v = self.seq.pop(0)
        if isinstance(v, Exception): raise v
        return v

class Out:
    def __init__(self): self.batches = []
    def send(self, ev):
        if ev: self.batches.append(ev)

class T(unittest.TestCase):
    def setUp(self): self.km = k.load_keymap(); self.st = k.KeyState(self.km)
    def up(self, keys, flags=0):
        fl, seq, bm = k.decode_block(block(keys, flags=flags)); return self.st.update(bm, fl)

    def test_keymap_complete(self):
        self.assertEqual(len(self.km), 105)
        self.assertEqual(self.km[0], C["KEY_ESC"]); self.assertEqual(self.km[70], C["KEY_SPACE"])
        self.assertEqual(self.km[66], C["KEY_FN"]); self.assertEqual(self.km[67], C["KEY_LEFTCTRL"])
        self.assertEqual(self.km[68], C["KEY_LEFTMETA"]); self.assertEqual(self.km[63], C["KEY_DOT"])
        self.assertEqual(self.km[13], C["KEY_GRAVE"]); self.assertEqual(self.km[104], C["KEY_BACKSPACE"])

    def test_decode_ok_and_bit_layout(self):
        fl, seq, bm = k.decode_block(block([0, 8, 104], seq=7))
        self.assertEqual(bm, 1 | 1 << 8 | 1 << 104); self.assertEqual(seq, 7)
        b = block([104]); self.assertEqual(b[5 + 13], 1 << 0)   # idx 104 -> byte 13 bit 0
        b = block([9]); self.assertEqual(b[5 + 1], 1 << 1)

    def test_decode_rejects(self):
        g = bytearray(block([1]))
        for mut in (lambda b: b.__setitem__(0, 0), lambda b: b.__setitem__(8, b[8] ^ 1),
                    lambda b: b.__setitem__(2, 2), lambda b: b.__delitem__(slice(20, 24))):
            b = bytearray(g); mut(b)
            with self.assertRaises(ValueError): k.decode_block(bytes(b))
        with self.assertRaises(ValueError): k.decode_block(block([1], count=104))

    def test_press_release(self):
        self.assertEqual(self.up([0]), [(C["KEY_ESC"], 1)])
        self.assertEqual(self.up([0]), [])
        self.assertEqual(self.up([]), [(C["KEY_ESC"], 0)])

    def test_chord(self):
        ev = self.up([54, 42])   # LeftShift + A
        self.assertEqual(sorted(ev), sorted([(C["KEY_LEFTSHIFT"], 1), (C["KEY_A"], 1)]))
        self.assertEqual(self.up([54]), [(C["KEY_A"], 0)])

    def test_fn_layer(self):
        self.assertEqual(self.up([66, 101]), [(C["KEY_FN"], 1), (C["KEY_CALC"], 1)])
        self.assertEqual(self.up([101]), [(C["KEY_FN"], 0)] + [])   # Fn up; calc still held
        self.assertEqual(self.up([]), [(C["KEY_CALC"], 0)])        # release matches the layered code
        self.assertEqual(self.up([104]), [(C["KEY_BACKSPACE"], 1)])  # no Fn: base
        self.up([]); self.assertEqual(self.up([66]), [(C["KEY_FN"], 1)])
        self.assertEqual(self.up([66, 104]), [(C["KEY_SLEEP"], 1)])
        self.up([]); self.assertEqual(self.up([101]), [(C["KEY_KPEQUAL"], 1)])

    def test_fn_fkeys_and_arrows(self):
        self.assertEqual(self.up([66, 1]), [(C["KEY_FN"], 1), (C["KEY_MUTE"], 1)])
        self.up([]); self.assertEqual(self.up([1]), [(C["KEY_F1"], 1)])
        self.up([]); self.assertEqual(self.up([66, 73]), [(C["KEY_FN"], 1), (C["KEY_HOME"], 1)])
        self.up([]); self.assertEqual(self.up([73]), [(C["KEY_LEFT"], 1)])
        self.up([]); self.assertEqual(self.up([66, 7]), [(C["KEY_FN"], 1), (C["KEY_LEFTMETA"], 1), (C["KEY_P"], 1)])
        self.assertEqual(self.up([66]), [(C["KEY_P"], 0), (C["KEY_LEFTMETA"], 0)])
        self.up([])
        self.assertEqual(self.up([66, 10]), [(C["KEY_FN"], 1), (C["KEY_LEFTMETA"], 1), (C["KEY_LEFTSHIFT"], 1), (C["KEY_S"], 1)])
        self.up([]); self.assertEqual(self.up([66, 70]), [(C["KEY_FN"], 1)])  # Fn+Space swallowed

    def test_fnlock_swaps_fkeys(self):
        self.assertEqual(self.up([66, 0]), [(C["KEY_FN"], 1)])  # Fn+Esc: no Esc, lock on
        self.assertTrue(self.st.fnlock)
        self.up([]); self.assertEqual(self.up([1]), [(C["KEY_MUTE"], 1)])
        self.up([]); self.assertEqual(self.up([66, 1]), [(C["KEY_FN"], 1), (C["KEY_F1"], 1)])
        self.up([])
        self.assertEqual(self.up([66, 0]), [(C["KEY_FN"], 1)])
        self.assertFalse(self.st.fnlock)

    def test_paren_injects_shift(self):
        self.assertEqual(self.up([102]), [(C["KEY_LEFTSHIFT"], 1), (C["KEY_9"], 1)])
        self.assertEqual(self.up([]), [(C["KEY_9"], 0), (C["KEY_LEFTSHIFT"], 0)])
        self.up([65]); self.assertEqual(self.up([65, 103]), [(C["KEY_0"], 1)])  # RightShift held: no injection
        self.assertEqual(self.up([65]), [(C["KEY_0"], 0)])

    def test_ghost_blocks_presses_not_releases(self):
        self.up([42])
        self.assertEqual(self.up([42, 43], flags=2), [])
        self.assertEqual(self.up([43], flags=2), [(C["KEY_A"], 0)])
        self.assertEqual(self.up([43], flags=0), [(C["KEY_S"], 1)])

    def test_release_all(self):
        self.up([54, 102, 42])
        ev = self.st.release_all()
        self.assertEqual(sorted(ev), sorted([(C["KEY_LEFTSHIFT"], 0)] + [(C["KEY_9"], 0), (C["KEY_A"], 0)]))
        self.assertEqual(self.up([]), [])

    def test_run_loop_loss_and_recovery(self):
        errs = [OSError(5, "nack")] * k.LOSS_AFTER
        dev = Dev([block([42])] + errs + [block([])])
        out = Out(); n = [0]
        def stop():
            n[0] += 1; return not dev.seq
        k.RETRY_SLEEP = 0
        k.run(dev, out, self.km, hz=100000, stop=stop, log=lambda m: None)
        flat = [e for b in out.batches for e in b]
        self.assertEqual(flat, [(C["KEY_A"], 1), (C["KEY_A"], 0)])   # released on loss, nothing doubled after recovery

    def test_bad_checksum_ignored(self):
        b = bytearray(block([42])); b[0x17] ^= 0xFF
        dev = Dev([bytes(b)] * 3 + [block([42])]); out = Out()
        k.run(dev, out, self.km, hz=100000, stop=lambda: not dev.seq, log=lambda m: None)
        self.assertEqual([e for x in out.batches for e in x][:1], [(C["KEY_A"], 1)])

    def test_uinput_ioctl_numbers(self):
        self.assertEqual(k.UI_DEV_CREATE, 0x5501); self.assertEqual(k.UI_SET_EVBIT, 0x40045564)
        self.assertEqual(k.UI_SET_KEYBIT, 0x40045565); self.assertEqual(k.UI_DEV_SETUP, 0x405C5503)

if __name__ == "__main__": unittest.main()
