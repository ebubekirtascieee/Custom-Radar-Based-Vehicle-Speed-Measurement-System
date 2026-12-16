"""Check the byte stream written by tb_spectrum_tx.v."""
import sys
def crc8(d):
    c = 0
    for x in d:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c
def pval(f, k):
    if k == 0: return 0
    b = 1000 + k * k * 37 + f * 11
    return b << 20 if k == 40 + f else b
def enc(p):
    if p == 0: return 0
    m = p.bit_length() - 1
    return (m << 8) | (((p << (53 - m)) >> 45) & 0xFF)

raw = bytes(int(l, 16) for l in open(sys.argv[1]))
i, pk, bad = 0, [], 0
while i < len(raw) - 1:
    if raw[i:i+2] == b"\xcc\x77":
        p = raw[i:i+14]; ok = crc8(p[2:13]) == p[13]
        pk.append(("TEL", int.from_bytes(p[2:4], "little"), p[12], ok)); i += 14
    elif raw[i:i+2] == b"\xcc\x78":
        fid = int.from_bytes(raw[i+2:i+4], "little"); n = int.from_bytes(raw[i+4:i+6], "little")
        p = raw[i:i+6+2*n+1]; ok = crc8(p[2:-1]) == p[-1]
        vals = [int.from_bytes(p[6+2*k:8+2*k], "little") for k in range(n)]
        f = fid - 0x1000
        mism = [k for k in range(n) if vals[k] != enc(pval(f, k))]
        pk.append(("SPEC", fid, n, ok, len(mism), max(range(n), key=lambda k: vals[k])))
        bad += len(mism) + (not ok); i += len(p)
    else:
        print("stray byte", hex(raw[i])); bad += 1; i += 1
for p in pk: print(p)
kinds = [p[0] for p in pk]
exp = ["TEL", "SPEC", "TEL", "TEL", "SPEC", "TEL"]
print("sequence", "OK" if kinds == exp else f"WRONG (expected {exp})")
print("PASS" if bad == 0 and kinds == exp and all(p[3] for p in pk) else "FAIL")
